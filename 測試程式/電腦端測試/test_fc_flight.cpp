// 電腦端「試飛」:真正的 Drone_FC_Full.ino 控制一台虛擬的 450 級四軸
// 重點是加速度計:在空中它量到的是推力 + 風阻,不是重力 → 看不到機身傾斜。
// 放在桌上搖(test_fc.cpp)測不出這種問題。
// ⚠️ 重量、推力、慣量是一般 450 級的估計值,不是量出來的。只能證明方向對、不會發散,不能拿來決定 PID。
#include "arduino_stub.h"
#include <random>
void writeMotors();      // Arduino 會自動產生原型,電腦端要自己補
void emergencyStop(const char*);
#include FC_INO

struct V { double x, y, z; };
V operator+(V a, V b) { return { a.x + b.x, a.y + b.y, a.z + b.z }; }
V operator*(V a, double k) { return { a.x * k, a.y * k, a.z * k }; }
V cross(V a, V b) { return { a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x }; }

// 機身座標:x 前、y 左、z 上
struct Quad {
  double mass = 1.2, arm = 0.159, Ixy = 0.013, Iz = 0.024, Tmax = 7.85, kq = 0.016, lag = 0.05, drag = 0.3;
  double vib = 0;                                     // 馬達震動(g)
  double gyroDrift = 0;                               // 校準後又漂掉的陀螺儀誤差(°/s)
  double q[4], T[4], lp[6][2], t = 0; V w, vel, pos, f;
  std::mt19937 rng{ 1 }; std::normal_distribution<double> n{ 0, 1 };

  V rot(V v, double s = 1) { V u = { s * q[1], s * q[2], s * q[3] }, c = cross(u, v) * 2; return v + c * q[0] + cross(u, c); }
  double roll()  { V up = rot({ 0, 0, 1 }, -1); return atan2(up.y, up.z) * RAD_TO_DEG; }      // 右傾 = 正
  double pitch() { return asin(constrain(rot({ 1, 0, 0 }).z, -1.0, 1.0)) * RAD_TO_DEG; }      // 機頭朝上 = 正
  double tilt()  { return acos(constrain(rot({ 0, 0, 1 }).z, -1.0, 1.0)) * RAD_TO_DEG; }
  void reset(double rollDeg = 0) {
    double h = rollDeg * DEG_TO_RAD / 2; q[0] = cos(h); q[1] = sin(h); q[2] = q[3] = 0;
    w = vel = { 0, 0, 0 }; pos = { 0, 0, 10 }; f = { 0, 0, 9.81 };
    for (double& e : T) e = mass * 9.81 / 4;
    memset(lp, 0, sizeof(lp)); lp[2][0] = lp[2][1] = 16384;
  }
  void step(double dt) {
    int us[4] = { esc1.us, esc2.us, esc3.us, esc4.us };
    const double X[4] = { arm, arm, -arm, -arm }, Y[4] = { arm, -arm, arm, -arm };
    const double Q[4] = { +1, -1, -1, +1 };           // M1/M4 順時針槳 → 反扭矩把機身往逆時針(+z)推
    V tq = { 0, 0, 0 }; double sum = 0;
    for (int i = 0; i < 4; i++) {
      double u = (us[i] - 1000) / 1000.0; T[i] += (Tmax * u * u - T[i]) * dt / lag;
      sum += T[i]; tq.x += Y[i] * T[i]; tq.y -= X[i] * T[i]; tq.z += Q[i] * kq * T[i];
    }
    V vb = rot(vel, -1); f = { -drag * vb.x, -drag * vb.y, sum / mass - drag * vb.z };
    V a = rot(f); a.z -= 9.81; vel = vel + a * dt; pos = pos + vel * dt;
    V g = cross(w, { Ixy * w.x, Ixy * w.y, Iz * w.z });
    w = w + V{ (tq.x - g.x) / Ixy, (tq.y - g.y) / Ixy, (tq.z - g.z) / Iz } * dt;
    double d[4] = { -q[1] * w.x - q[2] * w.y - q[3] * w.z, q[0] * w.x + q[2] * w.z - q[3] * w.y,
                    q[0] * w.y - q[1] * w.z + q[3] * w.x, q[0] * w.z + q[1] * w.y - q[2] * w.x }, s = 0;
    for (int i = 0; i < 4; i++) { q[i] += 0.5 * dt * d[i]; s += q[i] * q[i]; }
    for (double& e : q) e /= sqrt(s);
    t += dt; sense(dt);
  }
  // MPU6050:±2g 先截頂,再過晶片的 42Hz 低通(程式有開才有)。軸向:X 朝左、Y 朝後、Z 朝上
  void sense(double dt) {
    double p = 2 * M_PI * 137 * t, k = 16384 / 9.81, r = RAD_TO_DEG * 131, g = vib * 9.81, b = gyroDrift * 131;
    double in[6] = { (f.y + 0.5 * g * sin(p + 1)) * k, (-f.x - 0.5 * g * sin(p + 2)) * k, (f.z + g * sin(p)) * k,
                     w.y * r + b + vib * 655 * sin(p + .5), -w.x * r + b + vib * 655 * sin(p + .9), w.z * r + b };
    double c = g_imu.dlpf ? dt / (dt + 1 / (2 * M_PI * 60)) : 1;      // 兩級 60Hz ≈ 一個 42Hz 低通
    int16_t* out[6] = { &g_imu.ax, &g_imu.ay, &g_imu.az, &g_imu.gx, &g_imu.gy, &g_imu.gz };
    for (int i = 0; i < 6; i++) {
      double v = constrain(in[i] + 40 * n(rng), -32768.0, 32767.0);
      lp[i][0] += (v - lp[i][0]) * c; lp[i][1] += (lp[i][0] - lp[i][1]) * c; *out[i] = (int16_t)lp[i][1];
    }
  }
} quad;

bool air = false; Signal stick = { 0, 127, 127, 127, 0, 0, 0, 0 };
int  lowest = 9999;                                   // 飛行中單顆馬達出現過的最低值
double worst = 0;                                     // 最大真實傾斜

void run(int ms) {
  static uint64_t nextTx = 0;
  for (uint64_t end = g_us + (uint64_t)ms * 1000, last = g_us; g_us < end;) {
    if (g_us >= nextTx) {
      if (air) {                                      // 模擬人用油門顧高度
        double hover = 255 * sqrt(quad.mass * 9.81 / 4 / quad.Tmax);
        stick.throttle = (byte)constrain(hover - quad.vel.z * 25 - (quad.pos.z - 10) * 10, 30.0, 250.0);
      }
      std::vector<uint8_t> p(sizeof(Signal)); memcpy(p.data(), &stick, sizeof(Signal)); g_air.rx.push_back(p); nextTx = g_us + 20000;
    }
    if (air) {
      double dt = (g_us - last) / 1e6; for (int i = 0; i < 8; i++) quad.step(dt / 8);
      worst = fmax(worst, quad.tilt());
    }
    last = g_us; loop();
    if (air && armed) lowest = std::min({ lowest, esc1.us, esc2.us, esc3.us, esc4.us });
  }
}
void takeoff(double tiltDeg = 0) {                    // 地上解鎖武裝 → 直接放到 10 公尺高
  air = false; quad.reset(); g_imu.ax = g_imu.ay = g_imu.gx = g_imu.gy = g_imu.gz = 0; g_imu.az = 16384;
  stick = { 0, 127, 127, 127, 0, 0, 0, 0 }; run(1200); stick.mode = 1; run(300); CHECK(armed);
  stick.throttle = 140; run(40);
  quad.reset(tiltDeg); roll = tiltDeg; air = true; worst = 0;
}

int main() {
  g_imu.az = 16384; setup();
  for (double m : { 0.9, 1.2, 1.6 }) {
    quad.mass = m; printf("[整機 %.1f kg]\n", m);

    takeoff(15); run(2000);                           // 被風吹歪 15°
    printf("  歪 15° 後 2 秒:真實傾斜 %.1f°\n", quad.tilt());
    CHECK(quad.tilt() < 3); CHECK(armed);

    takeoff(); stick.roll = 127 + 64; run(2000);      // 右推約 10°,推 2 秒
    double held = quad.roll(); stick.roll = 127; double back = 0;
    for (int i = 0; i < 40; i++) { run(50); back = fmin(back, quad.roll()); }
    printf("  右推 10° 兩秒:真實右傾 %.1f°,放開 2 秒後 %.1f°,反向甩過頭 %.1f°\n", held, quad.roll(), fabs(back));
    CHECK(held > 8 && held < 17); CHECK(fabs(quad.roll()) < 5); CHECK(back > -3); CHECK(quad.vel.y < -1);   // y 朝左 → 往右飛 = 負

    takeoff(); stick.pitch = 127 - 64; run(2000);     // 往前推
    CHECK(quad.pitch() < -8 && quad.pitch() > -17); CHECK(quad.vel.x > 1);

    takeoff(); quad.w.z = 100 * DEG_TO_RAD; run(3000);   // 被撞得左轉 100°/s
    printf("  被撞左轉 100°/s,3 秒後剩 %.1f°/s\n", quad.w.z * RAD_TO_DEG);
    CHECK(fabs(quad.w.z * RAD_TO_DEG) < 5);
    stick.yaw = 212; run(2000); CHECK(quad.w.z < -20 * DEG_TO_RAD);   // 右肩鍵 → 右轉(從上看順時針)
  }
  quad.mass = 1.2;
  puts("[陀螺儀漂 0.3°/s,懸停 20 秒]");
  takeoff(); quad.gyroDrift = 0.3; run(20000); printf("  最大傾斜 %.1f°\n", worst); CHECK(worst < 4); quad.gyroDrift = 0;
  puts("[馬達震動 1.5g,懸停 20 秒]");
  takeoff(); quad.vib = 1.5; run(20000); printf("  最大傾斜 %.1f°\n", worst); CHECK(worst < 4); CHECK(armed); quad.vib = 0;
  printf("[全程單顆馬達最低 %d µs]\n", lowest); CHECK(lowest >= 1100);

  printf("\n試飛模擬:%d 通過,%d 失敗\n", g_pass, g_fail);
  return g_fail != 0;
}
