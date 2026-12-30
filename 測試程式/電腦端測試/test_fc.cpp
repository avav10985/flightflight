// Drone_FC_Full 電腦端測試:直接把 .ino 原始碼包進來跑,不是抄一份邏輯
#include "arduino_stub.h"
#include <stddef.h>
void writeMotors();      // Arduino 會自動產生原型,電腦端要自己補
void emergencyStop(const char*);
#include FC_INO

// ---- 模擬環境 ----
bool   linkOn = false;                       // 手把有沒有在送
Signal stick = { 0, 127, 127, 127, 0, 0, 0, 0 };
std::function<void(float)> physics;          // 每圈呼叫一次(dt 秒)

void pushPacket() {
  std::vector<uint8_t> f(sizeof(Signal));
  memcpy(f.data(), &stick, sizeof(Signal));
  g_air.rx.push_back(f);
}
void run(int ms) {
  static uint64_t nextTx = 0;
  uint64_t end = g_us + (uint64_t)ms * 1000, last = g_us;
  while (g_us < end) {
    if (linkOn && g_us >= nextTx) { pushPacket(); nextTx = g_us + 20000; }
    if (physics) physics((g_us - last) / 1e6f);
    last = g_us;
    loop();
  }
}
int  maxEsc() { return std::max({ esc1.us, esc2.us, esc3.us, esc4.us }); }

// 飛機真實姿態 → 感測器原始值。
// 晶片裝法(2026-05-25 使用者實際傾斜飛機測出來的):X 朝左、Y 朝後、Z 朝上;陀螺儀是右手定則。
//   右傾 → 左邊抬高 → X 軸看到 +g;機頭朝上 → Y(朝後)看到 -g
//   右傾角速度 = 繞「前」軸右手正轉 = -gy;抬頭 = -gx;右轉(俯視順時針)= -gz
void setAttitude(float rollR, float pitchU, float rateRollR = 0, float rateUp = 0, float rateYawR = 0) {
  g_imu.ax = (int16_t)(16384 * sin(rollR * DEG_TO_RAD));
  g_imu.ay = (int16_t)(-16384 * sin(pitchU * DEG_TO_RAD));
  g_imu.az = (int16_t)(16384 * cos(rollR * DEG_TO_RAD) * cos(pitchU * DEG_TO_RAD));
  g_imu.gy = (int16_t)(-rateRollR * 131);
  g_imu.gx = (int16_t)(-rateUp * 131);
  g_imu.gz = (int16_t)(-rateYawR * 131);
}
void sendMode(uint8_t m, uint8_t thr = 0) { linkOn = true; stick = { thr, 127, 127, 127, m, 0, 0, 0 }; }
void armUp(uint8_t thr) {                    // 正常流程:00 解鎖 → 01 油門收底武裝 → 推油門
  physics = nullptr; setAttitude(0, 0);
  sendMode(0); run(1000);
  sendMode(1); run(200);
  CHECK(armed);
  stick.throttle = thr; run(500);
}

int main() {
  puts("[封包大小與排列]");
  CHECK(sizeof(Signal) == 12); CHECK(offsetof(Signal, paramID) == 6); CHECK(offsetof(Signal, paramVal) == 8);
  CHECK(sizeof(Telemetry) == 32); CHECK(offsetof(Telemetry, status) == 10); CHECK(offsetof(Telemetry, lat_e7) == 12); CHECK(offsetof(Telemetry, kp_rp_m) == 20);

  puts("[MPU6050 沒接:校準不可成功、不可武裝]");
  g_nvs = { { "cal_ok", 1 }, { "gx_off", -690 }, { "gy_off", 0 }, { "gz_off", 0 }, { "lvl_r", 1.5f }, { "lvl_p", 0 } };
  g_imu.dead = true;
  setup();
  CHECK(lastCalFailed); NEAR(g_nvs["gx_off"], -690, 0.1);     // 好的校準沒有被 0 蓋掉
  sendMode(0); run(500); sendMode(1); run(500);
  CHECK(!armed); CHECK(maxEsc() == 1000);
  linkOn = false; g_imu.dead = false; setAttitude(0, 0);
  safetyReleased = false; lastRxTime = 0; g_nvs.clear(); clearCalibration();

  puts("[開機 LOCK:沒撥過 00 不可武裝]");
  run(1500);
  CHECK(!safetyReleased);                                     // 沒連線不算「撥到 00」
  sendMode(1); run(500);
  CHECK(!armed); CHECK(maxEsc() == 1000);
  sendMode(0); run(1000); CHECK(safetyReleased); CHECK(!armed);
  sendMode(1, 100); run(300); CHECK(!armed);                  // 油門沒收底
  sendMode(1, 0); run(300); CHECK(!armed);                    // 還沒做過完整校準
  sendMode(0); run(50); CHECK(g_nvs.count("cal_ok") == 0);    // 只做快速校準不可以標成「校準過」
  Serial.type("calfull\n"); run(50); CHECK(!calBad());
  sendMode(1, 0); run(300); CHECK(armed);

  puts("[最近一次校準失敗(晃到)→ 不可武裝,重做成功才行]");
  {
    float jig = 0; physics = [&](float) { jig += 1; g_imu.gx = (int16_t)(2000 * sin(jig)); };
    g_onBlock = [&] { jig += 1; g_imu.gx = (int16_t)(2000 * sin(jig)); };
    sendMode(0); run(600); CHECK(lastCalFailed); CHECK(tele.status & STATUS_CAL_FAILED);
    physics = nullptr; g_onBlock = nullptr; g_imu.gx = 0;
    sendMode(1); run(300); CHECK(!armed);
    sendMode(0); run(600); CHECK(!lastCalFailed); sendMode(1); run(300); CHECK(armed);
  }

  puts("[歪著、倒著不可當成水平;NVS 裡的舊壞值也不可採用]");
  sendMode(0); run(300);
  for (float a : { 90.f, 180.f, -30.f }) { setAttitude(a, 0); Serial.type("calfull\n"); run(50); CHECK(lastCalFailed); NEAR(levelOffsetRoll, 0, 0.1); }
  setAttitude(5.4f, 0.6f); Serial.type("calfull\n"); run(50); CHECK(!lastCalFailed); NEAR(levelOffsetRoll, 5.4, 0.1);   // 你的飛機實際的安裝誤差
  { auto keep = g_nvs; g_nvs["lvl_r"] = -135; g_nvs["lvl_p"] = 35.26f; CHECK(!loadCalibration()); g_nvs = keep; CHECK(loadCalibration()); }
  setAttitude(0, 0); Serial.type("calfull\n"); run(50); CHECK(!calBad());

  puts("[只有 01 和 10 可以武裝]");
  for (int m : { 0, 1, 2, 10, 11, 12, 20, 21, 22 }) CHECK(modeFlyable(m) == (m == 1 || m == 10));

  puts("[搖桿方向 → 馬達]");
  armUp(120);
  stick.roll = 200; run(100);  CHECK(esc1.us > esc2.us && esc3.us > esc4.us);  // 右:左邊兩顆加速
  stick.roll = 127; stick.pitch = 50; run(100); CHECK(esc3.us > esc1.us && esc4.us > esc2.us);  // 前推:後面兩顆加速
  stick.pitch = 127; stick.yaw = 212; run(100); CHECK(esc2.us > esc1.us && esc3.us > esc4.us);  // 右轉:逆時針槳 M2/M3 加速
  stick.yaw = 42; run(100);    CHECK(esc1.us > esc2.us && esc4.us > esc3.us);  // 左轉
  stick.yaw = 127;

  puts("[被外力弄歪 → 修正方向]");
  setAttitude(15, 0); run(1000);  CHECK(roll > 2);  CHECK(esc2.us > esc1.us && esc4.us > esc3.us);  // 右傾 → 右邊加速
  setAttitude(0, -15); run(1000); CHECK(pitch < -2); CHECK(esc1.us > esc3.us && esc2.us > esc4.us); // 低頭 → 前面加速
  setAttitude(0, 0, 0, 0, 60); run(1000); CHECK(yawRate > 50); CHECK(esc1.us > esc2.us && esc4.us > esc3.us);  // 被轉右 → 要往左修
  setAttitude(0, 0, 0, 0, -60); run(1000); CHECK(yawRate < -50); CHECK(esc2.us > esc1.us && esc3.us > esc4.us);
  setAttitude(0, 0);

  puts("[閉迴路:亂推一下之後三軸都要自己停下來]");
  {
    armUp(120);
    // 簡化剛體:左右推力差 → roll、前後推力差 → pitch、槳的反扭矩差 → yaw
    float R = 8, P = -6, wr = 0, wp = 0, wy = 60, worst = 0;
    roll = R; pitch = P;
    physics = [&](float dt) {
      float m1 = esc1.us, m2 = esc2.us, m3 = esc3.us, m4 = esc4.us;
      wr += ((m1 + m3) - (m2 + m4)) * 6.0f * dt - wr * 0.5f * dt;
      wp += ((m1 + m2) - (m3 + m4)) * 6.0f * dt - wp * 0.5f * dt;
      wy += ((m2 + m3) - (m1 + m4)) * 1.0f * dt;              // 逆時針槳(M2/M3)變快 → 機身右轉
      wy = constrain(wy, -240.f, 240.f);
      R += wr * dt; P += wp * dt;
      worst = fmaxf(worst, fabsf(wy));
      setAttitude(R, P, wr, wp, wy);
    };
    run(6000);
    printf("  6 秒後:roll %.2f° pitch %.2f° yaw %.2f°/s(最大 %.0f)\n", R, P, wy, worst);
    NEAR(R, 0, 1); NEAR(P, 0, 1); NEAR(wy, 0, 3); CHECK(worst < 70);
    physics = nullptr; setAttitude(0, 0);
  }

  puts("[羅盤估計:右轉 90° 要增加 90]");
  bodyYawEst = 10; setAttitude(0, 0, 0, 0, 45); run(2000); NEAR(bodyYawEst, 100, 2);
  setAttitude(0, 0);

  puts("[失聯 1 秒:先停馬達,才能寫 NVS;不可在掉落中校準]");
  armUp(150); CHECK(maxEsc() > 1400);
  {
    float gx0 = gyroOffsetX; g_imu.gx = 300;                  // 若誤觸校準,offset 會變成 300
    linkOn = false; g_air.rx.clear();
    int seen = 0; bool blocked = false;
    run(900); CHECK(armed);                                   // 1 秒內不動作
    g_onBlock = [&] { blocked = true; seen = std::max(seen, maxEsc()); };
    run(400); g_onBlock = nullptr;
    CHECK(!armed); CHECK(maxEsc() == 1000); CHECK(blocked); CHECK(seen == 1000);
    NEAR(gyroOffsetX, gx0, 0.5);
    g_imu.gx = 0;
  }
  puts("[重新連上:油門推著或收底都不可武裝,要先撥回 00]");
  sendMode(1, 150); run(300); CHECK(!armed); CHECK(maxEsc() == 1000);
  sendMode(1, 0); run(300); CHECK(!armed);
  sendMode(0); run(600); sendMode(1); run(300); CHECK(armed);

  puts("[空中撥到 00:馬達先停再寫 NVS]");
  armUp(150);
  {
    int seen = 0; g_onBlock = [&] { seen = std::max(seen, maxEsc()); };
    sendMode(0, 150); run(100); g_onBlock = nullptr;
    CHECK(!armed); CHECK(maxEsc() == 1000); CHECK(seen == 1000);
  }

  puts("[飛行中 MPU6050 斷線 → 0.12 秒內停馬達;線又接上也要撥回 00]");
  armUp(150); g_imu.dead = true; run(120); CHECK(!armed); CHECK(maxEsc() == 1000);
  g_imu.dead = false; sendMode(1, 0); run(300); CHECK(imuOK); CHECK(!armed);
  sendMode(0); run(600); sendMode(1); run(300); CHECK(armed);

  puts("[翻倒 → 停馬達、上鎖;還倒著時怎麼撥都不可武裝]");
  armUp(150);
  for (float a = 0; a <= 50; a += 2) { setAttitude(a, 0, 160, 0); run(10); }
  setAttitude(50, 0); run(200); CHECK(armed);                 // 50° 還不停
  for (float a = 50; a <= 90; a += 2) { setAttitude(a, 0, 200, 0); run(10); }
  setAttitude(90, 0); run(50); CHECK(!armed); CHECK(maxEsc() == 1000);
  sendMode(1); run(500); CHECK(!armed);
  sendMode(0); stick.flags = 1; run(600); CHECK(lastCalFailed);   // V2 手把撥 00 會要求完整校準,側躺時要拒絕
  sendMode(1); run(500); CHECK(!armed);
  setAttitude(0, 0); sendMode(0); run(600); CHECK(!lastCalFailed); sendMode(1); run(300); CHECK(armed);

  puts("[馬達最低轉速與油門上限]");
  armUp(25); stick.roll = 255; Kp_rp = 10; run(200);          // 低油門 + 大修正:低的那邊不可停轉
  CHECK(esc2.us == 1100 && esc4.us == 1100); CHECK(esc1.us > 1200);
  stick.throttle = 255; run(200); CHECK(esc1.us > 1900); CHECK(esc2.us < 1700);   // 油門到頂還有往上修的空間
  stick.throttle = 0; run(100); CHECK(maxEsc() == 1000);      // 收底 = 停
  Kp_rp = 1.0f; stick.roll = 127;

  puts("[看門狗:只在武裝時開,1 秒;寫 NVS 前先關]");
  CHECK(armed); CHECK(g_wdtOn); CHECK(g_wdt.timeout_ms == 1000 && g_wdt.trigger_panic);
  { bool bad = false; g_onBlock = [&] { bad |= g_wdtOn; }; sendMode(0); run(600); g_onBlock = nullptr; CHECK(!bad); CHECK(!g_wdtOn); }

  puts("[不合理的 PID 值拒收;武裝中不寫 NVS;同一個指令隔一次還要有效]");
  {
    auto param = [&](byte id, float v) { stick.paramID = id; stick.paramVal = v; run(100); stick.paramID = 0; run(100); };
    armUp(120);
    for (float v : { NAN, -1.0f, 1e9f, INFINITY }) { param(1, v); NEAR(Kp_rp, 1.0, 0.001); }
    Serial.type("kd -2\n"); run(20); NEAR(Kd_rp, 0.3, 0.001); Serial.type("ypp nan\n"); run(20); NEAR(Kp_y, 0.8, 0.001);
    param(1, 1.4f); NEAR(Kp_rp, 1.4, 0.001);
    g_nvs.erase("kp_rp"); param(102, 1); CHECK(g_nvs.count("kp_rp") == 0);   // 武裝中:拒絕
    sendMode(0); run(600); param(102, 1); NEAR(g_nvs["kp_rp"], 1.4, 0.001);  // 同樣的 (102, 1):要存
    param(1, 1.0f); g_nvs.erase("kp_rp");
  }
  CHECK(g_imu.dlpf);

  puts("[長度不對的封包不算有訊號]");
  armUp(150); linkOn = false; g_air.rx.clear();
  for (int i = 0; i < 75; i++) { g_air.rx.push_back({ 150, 127, 127, 127, 1, 0, 0, 0, 0, 0, 0 }); run(20); }   // 少了補位的 11 bytes
  CHECK(!armed); CHECK(maxEsc() == 1000);

  puts("[nRF24 掉電(SPI 讀回全 0)不可卡死,1 秒後停馬達]");
  armUp(150); linkOn = false; g_air.misoLow = true; g_air.polls = 0;
  try { run(1300); CHECK(!armed); CHECK(maxEsc() == 1000); }
  catch (Hang& h) { g_fail++; printf("  ✗ 卡死在 %s,馬達停在 %d µs\n", h.where, maxEsc()); }
  g_air.misoLow = false;

  puts("[序列埠:武裝中拒絕危險指令,半行字不可卡住]");
  armUp(150);
  for (const char* c : { "cal\n", "calfull\n", "calclear\n", "magcal\n", "esccal\n", "esccalmin\n" }) {
    uint64_t t0 = g_us; Serial.type(c); run(20);
    CHECK(armed); CHECK(g_us - t0 < 60000); CHECK(!escCalActive); CHECK(maxEsc() > 1300 && maxEsc() < 1900);
  }
  { uint64_t t0 = g_us; Serial.type("kp 1."); run(20); CHECK(g_us - t0 < 60000);
    Serial.type("3\n"); run(20); NEAR(Kp_rp, 1.3, 0.001); Kp_rp = 1.0f; }
  stick = { 150, 127, 127, 127, 1, 0, 101, 1 }; run(100); CHECK(armed); stick.paramID = 0;   // 手把送完整校準也一樣拒絕
  { Serial.type("p"); size_t n = Serial.log.size(); run(1100); CHECK(Serial.log.find(">> RP:", n) != std::string::npos); }  // 沒換行:1 秒後照樣執行

  puts("[ESC 行程校準期間不可武裝,結束後恢復正常]");
  sendMode(0); run(500); Serial.type("esccal\n"); run(50); CHECK(esc1.us == 2000 && esc4.us == 2000);
  sendMode(1); run(300); CHECK(!armed); CHECK(esc1.us == 2000);
  Serial.type("esccalmin\n"); run(700); CHECK(maxEsc() <= 1000 || armed); CHECK(!escCalActive);
  sendMode(0); run(200); CHECK(maxEsc() == 1000);

  puts("[calclear 只清 IMU,PID 和磁力計留著;清掉後不可武裝]");
  Kp_rp = 1.7f; savePIDToNVS(); magOffsetX = 111; magOffsetY = -222; saveMagCal();
  Serial.type("calclear\n"); run(20);
  CHECK(g_nvs.count("gx_off") == 0); CHECK(g_nvs.count("cal_ok") == 0);
  Kp_rp = 1.0f; magOffsetX = magOffsetY = 0; loadPIDFromNVS(); loadMagCal();
  NEAR(Kp_rp, 1.7, 0.001); NEAR(magOffsetX, 111, 0.1); NEAR(magOffsetY, -222, 0.1);
  sendMode(1); run(300); CHECK(!armed);
  sendMode(0); Serial.type("calfull\n"); run(100); CHECK(!calBad());

  puts("[magcal:轉滿一圈才存,重開機載回來]");
  {
    float ang = 0; bool turning = false;
    Wire.addr = ADDR_QMC5883P; CHECK(magDetect()); magOK = true;
    Wire.magXYZ = [&](int16_t& x, int16_t& y, int16_t& z) { if (turning) ang += 0.05f; x = (int16_t)(500 + 370 * cosf(ang)); y = (int16_t)(-300 + 370 * sinf(ang)); z = 0; };
    Serial.type("magcal\n"); run(50); NEAR(magOffsetX, 111, 0.1);           // 沒轉 → 失敗,保留舊值
    turning = true; Serial.type("magcal\n"); run(50);
    NEAR(magOffsetX, 500, 5); NEAR(magOffsetY, -300, 5);
    magOffsetX = magOffsetY = 0; loadMagCal(); NEAR(magOffsetX, 500, 5); NEAR(magOffsetY, -300, 5);
    magOK = false;
  }

  puts("[導航正負號(只算不飛)]");
  {
    gps.location.ok = true; gps.location.la = 25.0; gps.location.lo = 121.5;
    auto nav = [&](double lat, double lon, float yaw) { targetWP = { lat, lon, 0, true }; navState = NAV_IDLE; gps_fix = true; gps_lat = 25.0; gps_lon = 121.5; bodyYawEst = yaw; navigateMode02(); };
    nav(25.0, 121.501, 0);  CHECK(navRollSet > 14); NEAR(navPitchSet, 0, 0.1);      // 目標在正右 → 右傾
    nav(25.0, 121.499, 0);  CHECK(navRollSet < -14);                               // 正左 → 左傾
    nav(25.001, 121.5, 0);  CHECK(navPitchSet < -14); NEAR(navRollSet, 0, 0.1);     // 正前 → 低頭
    nav(24.999, 121.5, 0);  CHECK(navPitchSet > 14);                               // 正後 → 抬頭
    nav(25.001, 121.5, 90); CHECK(navRollSet < -14);                               // 機頭朝東、目標在北 → 左傾
    nav(25.0, 121.499, 180); CHECK(navRollSet > 14);                               // 機頭朝南、目標在西 → 右傾
    sendMode(0); run(500); sendMode(2); run(300); CHECK(!armed); CHECK(maxEsc() == 1000);   // mode 02 仍然不能飛
    targetWP.active = false; gps.location.ok = false;
  }

  puts("[dt 上限與懸停學習速率]");
  {
    sendMode(0); run(500); roll = pitch = 0; setAttitude(0, 0, 100, 0); readAttitude();
    roll = 0; g_us += 60000; readAttitude(); NEAR(roll, 0.8 * 100 * 0.05, 0.1);   // 卡 60ms → 以 50ms 計(原本只算 10ms)
    armUp(150); levelOffsetRoll = 0; setAttitude(5, 0); roll = 5; run(13000);               // 3 秒確認 + 10 秒學習
    NEAR(levelOffsetRoll, 5 * (1 - exp(-0.01 * 10)), 0.08);                        // 每秒 1%
    setAttitude(0, 0); levelOffsetRoll = 0;
  }

  printf("\n飛控:%d 通過,%d 失敗\n", g_pass, g_fail);
  return g_fail != 0;
}
