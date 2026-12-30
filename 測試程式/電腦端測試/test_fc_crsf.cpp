// Drone_FC_Full 開 ENABLE_CRSF(ELRS 接收機)的電腦端測試
#include "arduino_stub.h"
#define ENABLE_CRSF 1
void writeMotors();      // Arduino 會自動產生原型,電腦端要自己補
void failsafe();
void emergencyStop(const char*);
void crsfSendMode();
#include FC_INO

typedef std::vector<uint8_t> Bytes;

// ---- 測試自己的封包產生器:逐 bit 照規格排,不共用飛控的程式 ----
uint8_t specCrc(const Bytes& b, size_t from) {
  uint8_t c = 0;
  for (size_t i = from; i < b.size(); i++) for (int k = 7; k >= 0; k--) {
    bool top = ((c >> 7) ^ (b[i] >> k)) & 1; c <<= 1; if (top) c ^= 0xD5;
  }
  return c;
}
Bytes frame(uint8_t type, const Bytes& payload) {
  Bytes f = { 0xC8, (uint8_t)(payload.size() + 2), type };
  f.insert(f.end(), payload.begin(), payload.end());
  f.push_back(specCrc(f, 2));
  return f;
}
Bytes channels(const std::vector<int>& ch) {
  Bytes p(22, 0);
  for (int bit = 0; bit < 176; bit++) if ((ch[bit / 11] >> (bit % 11)) & 1) p[bit / 8] |= 1 << (bit % 8);
  return frame(0x16, p);
}
Bytes linkStats(uint8_t lq) { return frame(0x14, { 60, 60, lq, 10, 0, 2, 3, 70, 100, 9 }); }
void rx(const Bytes& b) { for (uint8_t x : b) Serial1.rx.push_back(x); }

// ---- 模擬手把 ----
const int LO = 172, MID = 992, HI = 1811;
bool linkOn = false;
std::vector<int> stick(16, MID);             // [0]roll [1]pitch [2]油門 [3]yaw [4]解鎖 [5]SW_A [6]SW_B [7]校準
void setMode(int m) { int v[3] = { 191, MID, 1792 }; stick[5] = v[m / 10]; stick[6] = v[m % 10]; }   // ELRS 開關實際送 191/992/1792
void setArm(bool on) { stick[4] = on ? 1792 : 191; }
void run(int ms) {
  static uint64_t nextTx = 0;
  for (uint64_t end = g_us + (uint64_t)ms * 1000; g_us < end;) {
    if (linkOn && g_us >= nextTx) { rx(channels(stick)); nextTx = g_us + 20000; }
    loop();
  }
}
int  maxEsc() { return std::max({ esc1.us, esc2.us, esc3.us, esc4.us }); }
void neutral() { stick.assign(16, MID); stick[2] = LO; stick[7] = 191; setArm(false); setMode(0); }
void armUp() {
  neutral(); linkOn = true; run(1200);
  setArm(true); setMode(1); run(200); CHECK(armed);
  stick[2] = 1100; run(300); CHECK(maxEsc() > 1400);
}
Bytes lastOf(uint8_t type, int* count = nullptr) {     // 從送出的資料裡找訊框,順便用規格驗 CRC
  Bytes out; int n = 0;
  for (size_t i = 0; i + 3 < Serial1.tx.size();) {
    size_t len = Serial1.tx[i + 1] + 2; CHECK(Serial1.tx[i] == 0xC8);
    Bytes f(Serial1.tx.begin() + i, Serial1.tx.begin() + i + len);
    CHECK(specCrc(Bytes(f.begin(), f.end() - 1), 2) == f.back());
    if (f[2] == type) { out = f; n++; }
    i += len;
  }
  if (count) *count = n;
  return out;
}
int s16(const Bytes& f, int i) { return (int16_t)(f[i] << 8 | f[i + 1]); }
int s32(const Bytes& f, int i) { return (int32_t)((uint32_t)f[i] << 24 | f[i + 1] << 16 | f[i + 2] << 8 | f[i + 3]); }

int main() {
  puts("[解析:官方範例、CRC、切開、雜訊、重新對齊]");
  {
    CrsfParser p; uint16_t ch[16];
    auto feed = [&](const Bytes& b) { int n = 0; for (uint8_t x : b) if (p.feed(x) == CRSF_CHANNELS) n++; return n; };
    // crsf-wg wiki 的範例:16 個頻道都是 992
    Bytes ex = { 0xC8, 0x18, 0x16, 0xE0, 0x03, 0x1F, 0xF8, 0xC0, 0x07, 0x3E, 0xF0, 0x81, 0x0F, 0x7C, 0xE0, 0x03, 0x1F, 0xF8, 0xC0, 0x07, 0x3E, 0xF0, 0x81, 0x0F, 0x7C, 0xAD };
    CHECK(channels(std::vector<int>(16, 992)) == ex);
    CHECK(feed(ex) == 1); crsfUnpackChannels(p.payload(), ch); for (int v : ch) CHECK(v == 992);
    std::vector<int> r(16); for (int i = 0; i < 16; i++) r[i] = (i * 397 + 172) % 2048;
    CHECK(feed(channels(r)) == 1); crsfUnpackChannels(p.payload(), ch); for (int i = 0; i < 16; i++) CHECK(ch[i] == r[i]);
    for (size_t i = 2; i < ex.size(); i++) { Bytes b = ex; b[i] ^= 0x04; CHECK(feed(b) == 0); }      // 任何一個 byte 錯都不收
    CHECK(feed(Bytes(100, 0)) == 0); CHECK(feed(ex) == 1);
    for (size_t cut = 1; cut < ex.size(); cut++) {                                                 // 任何位置切開都收得到
      CHECK(feed(Bytes(ex.begin(), ex.begin() + cut)) == 0); CHECK(feed(Bytes(ex.begin() + cut, ex.end())) == 1); }
    for (Bytes junk : { Bytes{ 0xC8 }, Bytes{ 0xC8, 0xC8 }, Bytes{ 0xC8, 24, 0x16, 1, 2 }, Bytes{ 0xC8, 0 }, Bytes{ 0xC8, 63 }, Bytes{ 1, 2, 3 } }) {
      Bytes s = junk; s.insert(s.end(), ex.begin(), ex.end()); s.insert(s.end(), ex.begin(), ex.end()); s.insert(s.end(), 64, 0);
      CHECK(feed(s) == 2); }                                                                       // 假開頭後面的兩包都要救回來
    srand(1); for (int i = 0; i < 200000; i++) p.feed((uint8_t)rand());                              // 亂數不可當掉
    feed(Bytes(64, 0)); CHECK(feed(ex) == 1);
  }

  puts("[數值換算]");
  CHECK(crsfToByte(172) == 0); CHECK(crsfToByte(992) == 127); CHECK(crsfToByte(1811) == 255); CHECK(crsfToByte(0) == 0); CHECK(crsfToByte(2047) == 255);
  CHECK(crsfToByte(990) == 127); CHECK(crsfToByte(994) == 127);
  CHECK(crsfToByteReversed(172) == 255); CHECK(crsfToByteReversed(992) == 127); CHECK(crsfToByteReversed(1811) == 0); CHECK(crsfToByteReversed(0) == 255); CHECK(crsfToByteReversed(2047) == 0);
  CHECK(crsfToByteReversed(990) == 127); CHECK(crsfToByteReversed(994) == 127);
  for (int v = 1; v < 2048; v++) { CHECK(crsfToByte(v) >= crsfToByte(v - 1)); CHECK(crsfToByteReversed(v) <= crsfToByteReversed(v - 1)); }
  CHECK(crsfSwitch3(172) == 0); CHECK(crsfSwitch3(191) == 0); CHECK(crsfSwitch3(992) == 1); CHECK(crsfSwitch3(1792) == 2); CHECK(crsfSwitch3(1811) == 2);
  CHECK(!crsfSwitchOn(191)); CHECK(!crsfSwitchOn(992)); CHECK(crsfSwitchOn(1792));

  setup();
  puts("[武裝:四個條件缺一不可]");
  neutral(); setArm(true); setMode(1); linkOn = true; run(1000); CHECK(!armed); CHECK(!safetyReleased);          // 沒撥過 00
  neutral(); run(1200); CHECK(safetyReleased); CHECK(!armed);
  setMode(1); run(300); CHECK(!armed); CHECK(maxEsc() == 1000);                                                 // 頻道 5 沒解鎖
  stick[4] = MID; run(300); CHECK(!armed);                                                                      // 中間值不算解鎖
  stick[2] = 1100; setArm(true); run(300); CHECK(!armed);                                                       // 油門沒收底
  stick[2] = LO; setMode(2); run(300); CHECK(!armed);                                                           // mode 02 不可飛
  setMode(1); run(300); CHECK(armed);
  for (int m : { 0, 1, 2, 10, 11, 12, 20, 21, 22 }) { setMode(m); run(60); CHECK(data.mode == m); }

  puts("[方向]");
  armUp();
  stick[0] = 1500; run(100); CHECK(esc1.us > esc2.us && esc3.us > esc4.us); stick[0] = MID;   // 右 → 左邊加速
  stick[1] = 1500; run(100); CHECK(esc3.us > esc1.us && esc4.us > esc2.us);                    // 前推(大)= 機頭朝下 → 後面加速
  stick[1] = 500;  run(100); CHECK(esc1.us > esc3.us && esc2.us > esc4.us); stick[1] = MID;   // 後拉(小)= 機頭朝上 → 前面加速
  stick[3] = 1500; run(100); CHECK(esc2.us > esc1.us && esc3.us > esc4.us); stick[3] = MID;   // 右轉 → M2/M3 加速
  run(100); CHECK(data.roll == 127 && data.pitch == 127 && data.yaw == 127);

  puts("[飛行中頻道 5 切鎖定:同一圈停馬達]");
  armUp(); setArm(false); linkOn = false; Serial1.rx.clear(); rx(channels(stick)); loop();
  CHECK(!armed); CHECK(maxEsc() == 1000);

  puts("[斷線 1 秒停馬達;搖桿停在飛行位置重新連上,不可武裝]");
  armUp(); linkOn = false; Serial1.rx.clear(); run(950); CHECK(armed); run(80); CHECK(!armed); CHECK(maxEsc() == 1000); CHECK(!safetyReleased);
  linkOn = true; run(500); CHECK(!armed);
  stick[2] = LO; run(1000); CHECK(!armed); CHECK(maxEsc() == 1000);                                             // 油門收底也不行
  setMode(0); run(200); setMode(1); run(300); CHECK(!armed);                                                    // 閃過一下 00 不算(只有 10 包)
  setMode(0); run(1000); setMode(1); run(200); CHECK(armed);                                                    // 真的撥回 00 才行

  neutral(); run(1000); linkOn = false; run(1200); CHECK(!safetyReleased);                                       // 斷線前累積的 00 要作廢
  linkOn = true; run(60); setArm(true); setMode(1); run(200); CHECK(!armed);

  puts("[壞掉的封包不算有訊號]");
  armUp(); linkOn = false; Serial1.rx.clear();
  for (int i = 0; i < 55; i++) { Bytes b = channels(stick); b[10] ^= 1; rx(b); run(20); }
  CHECK(!armed); CHECK(maxEsc() == 1000);

  puts("[連線統計品質 0 = 立刻斷線,之後的舊搖桿值不採用]");
  armUp(); rx(linkStats(80)); run(50); CHECK(armed); CHECK(crsfLQ == 80);
  rx(linkStats(0)); loop(); CHECK(!armed); CHECK(maxEsc() == 1000);
  run(500); CHECK(!armed); CHECK(!linkAlive());                                                                 // 頻道封包還一直來,仍算斷線
  linkOn = false; run(100); Serial1.rx.clear(); rx(linkStats(90)); run(100); CHECK(!safetyReleased);             // 品質回來但沒有新搖桿值 → 不可自己解鎖
  linkOn = true; stick[2] = LO; run(1000); CHECK(!armed);
  neutral(); run(1000); setArm(true); setMode(1); run(200); CHECK(armed);

  puts("[頻道 8 觸發完整校準,開始時先送 CAL]");
  neutral(); run(1500); Serial1.tx.clear(); levelOffsetRoll = 9; stick[7] = 1792; run(300); stick[7] = 191;
  NEAR(levelOffsetRoll, 0, 0.2); CHECK(std::string(Serial1.tx.begin(), Serial1.tx.end()).find("CAL") != std::string::npos);

  puts("[遙測:頻率、內容、傳送空間不夠時不可等]");
  {
    armUp(); gps.location.ok = true; gps.location.la = 25.0339876; gps.location.lo = -121.5645123;
    Serial1.tx.clear(); run(10000);
    int nA, nM, nG, nB; Bytes a = lastOf(0x1E, &nA), m = lastOf(0x21, &nM), g = lastOf(0x02, &nG), b = lastOf(0x09, &nB);
    printf("  10 秒內:姿態 %d、模式 %d、GPS %d、高度 %d\n", nA, nM, nG, nB);
    CHECK(nA >= 95 && nA <= 101); CHECK(nM >= 19 && nM <= 21); CHECK(nG >= 19 && nG <= 21); CHECK(nB >= 19 && nB <= 21);
    CHECK(a.size() == 10); CHECK(m.size() == 11); CHECK(std::string((char*)&m[3]) == "ARM 01");
    CHECK(g.size() == 19); CHECK(s32(g, 3) == 250339876); CHECK(s32(g, 7) == -1215645123); CHECK(s16(g, 15) == 1035); CHECK(g[17] == 8);
    CHECK(b.size() == 7); CHECK(s16(b, 3) == 10000);
    Serial1.txRoom = 5; Serial1.tx.clear(); run(1000); CHECK(!Serial1.txBlocked); CHECK(Serial1.tx.empty()); CHECK(armed); Serial1.txRoom = 128;
    gps.location.ok = false; bmp280OK = false; run(20); Serial1.tx.clear(); run(2000); lastOf(0x02, &nG); lastOf(0x09, &nB); CHECK(nG == 0); CHECK(nB == 0);

    uint8_t f[64];
    auto bytes = [&](size_t n) { return Bytes(f, f + n); };
    a = bytes(crsfEncodeAttitude(f, 45, -45, 270)); CHECK(s16(a, 3) == 7853); CHECK(s16(a, 5) == -7853); CHECK(s16(a, 7) == -15707);  // 官方範例:45° = 7853
    a = bytes(crsfEncodeAttitude(f, 0, 180, 180)); CHECK(s16(a, 5) == 31415);
    CHECK(s16(bytes(crsfEncodeBaro(f, 12.3f)), 3) == 10123); CHECK(s16(bytes(crsfEncodeBaro(f, -5)), 3) == 9950);
    CHECK(s16(bytes(crsfEncodeBaro(f, NAN)), 3) == 0); CHECK((uint16_t)s16(bytes(crsfEncodeBaro(f, 3000)), 3) == (0x8000 | 3000));
    CHECK((uint16_t)s16(bytes(crsfEncodeBaro(f, 2276.7f)), 3) == 32767);
    m = bytes(crsfEncodeFlightMode(f, "12345678901234567")); CHECK(m.size() == 18); CHECK(m[16] == 0);                               // 截到 13 字
  }
  puts("[狀態文字]");
  neutral(); run(1500); Serial1.tx.clear(); run(600); CHECK(std::string((char*)&lastOf(0x21)[3]) == "DISARM 00");
  linkOn = false; run(1200); Serial1.tx.clear(); run(600); CHECK(std::string((char*)&lastOf(0x21)[3]) == "LOCK");
  armUp(); g_imu.dead = true; run(300); CHECK(!armed); CHECK(maxEsc() == 1000); Serial1.tx.clear(); run(600); CHECK(std::string((char*)&lastOf(0x21)[3]) == "IMU ERR");
  g_imu.dead = false; stick[2] = LO; run(500); CHECK(imuOK); CHECK(!armed);             // 線又接上:要撥回 00 才行
  armUp(); roll = 75; g_imu.ax = 16384; g_imu.az = 0; run(20); CHECK(!armed); CHECK(maxEsc() == 1000);   // 翻倒
  stick[2] = LO; g_imu.ax = 0; g_imu.az = 16384; run(1500); CHECK(!armed); Serial1.tx.clear(); run(600); CHECK(std::string((char*)&lastOf(0x21)[3]) == "LOCK");
  armUp();
  neutral(); run(1000); clearCalibration(); setArm(true); setMode(1); run(300); CHECK(!armed);            // 沒校準過
  Serial1.tx.clear(); run(600); CHECK(std::string((char*)&lastOf(0x21)[3]) == "CALFAIL");

  printf("\n飛控(ELRS):%d 通過,%d 失敗\n", g_pass, g_fail);
  return g_fail != 0;
}
