// Ground_TX_OOP(手把)電腦端測試:搖桿、模式開關、封包、PC 橋接 checksum
#include "arduino_stub.h"
#include <stddef.h>
#include "config.h"
#undef  ENABLE_PC_MODE11
#define ENABLE_PC_MODE11 1        // 只在測試裡打開,韌體仍是 0
#include "FlightLink.cpp"
#include "Inputs.cpp"
#include "PcBridge.h"

static std::vector<uint8_t> pcFrame(uint8_t thr, uint8_t mode, float val) {
  PcCommand c = { 0xAA, thr, 127, 127, 127, mode, 0, 3, val, 0 };
  uint8_t* b = (uint8_t*)&c; uint8_t sum = 0;
  for (int i = 1; i <= 11; i++) sum += b[i];
  c.checksum = sum;
  return std::vector<uint8_t>(b, b + 13);
}
static void toPc(const std::vector<uint8_t>& f) { for (uint8_t b : f) Serial.rx.push_back(b); }

int main() {
  puts("[封包大小與排列(要和飛控一樣)]");
  CHECK(sizeof(Signal) == 12); CHECK(offsetof(Signal, paramID) == 6); CHECK(offsetof(Signal, paramVal) == 8);
  CHECK(sizeof(Telemetry) == 32); CHECK(offsetof(Telemetry, status) == 10); CHECK(offsetof(Telemetry, lat_e7) == 12); CHECK(offsetof(Telemetry, kp_rp_m) == 20);

  Inputs in; Signal s{};
  auto stick = [](int thr, int pit, int rol) { g_analog[J_THROTTLE] = thr; g_analog[J_PITCH] = pit; g_analog[J_ROLL] = rol; };
  g_digital[SHOULDER_L] = g_digital[SHOULDER_R] = HIGH;

  puts("[模式開關:兩位數編碼]");
  int lv[3] = { 0, 2048, 4095 };
  for (int a = 0; a < 3; a++) for (int b = 0; b < 3; b++) { g_analog[SW_A] = lv[a]; g_analog[SW_B] = lv[b]; CHECK(in.readModeSwitches() == a * 10 + b); }

  puts("[搖桿方向與死區]");
  g_us = 5000000;
  stick(2048, 2048, 2048); in.fillSignal(s, 1); CHECK(s.pitch == 127); CHECK(s.roll == 127);
  stick(2048, 2048 + 35, 2048 - 35); in.fillSignal(s, 1); CHECK(s.pitch == 127); CHECK(s.roll == 127);   // 死區 ±3
  stick(2048, 4095, 0); in.fillSignal(s, 1); CHECK(s.pitch == 0); CHECK(s.roll == 255);                  // 推上=前進(<127)、推右=右傾(>127)
  stick(2048, 0, 4095); in.fillSignal(s, 1); CHECK(s.pitch == 255); CHECK(s.roll == 0);
  stick(4095 - 60, 2048, 2048); in.fillSignal(s, 1); CHECK(s.throttle == 0);                              // 油門底部吸成 0
  stick(0, 2048, 2048); in.fillSignal(s, 1); CHECK(s.throttle == 255);

  puts("[肩鍵 yaw]");
  g_digital[SHOULDER_R] = LOW; in.fillSignal(s, 1); CHECK(s.yaw == 212);
  g_digital[SHOULDER_L] = LOW; in.fillSignal(s, 1); CHECK(s.yaw == 127);
  g_digital[SHOULDER_R] = HIGH; in.fillSignal(s, 1); CHECK(s.yaw == 42);
  in.fillSignal(s, 10); CHECK(s.yaw == 127);                                                             // mode 10 左肩鍵是講話鈕
  g_digital[SHOULDER_L] = HIGH;

  puts("[搖桿中點:開機量一次]");
  {
    Inputs c; auto both = [](int v) { g_analog[J_PITCH] = g_analog[J_ROLL] = v; };
    both(1930); c.begin(); c.fillSignal(s, 1); CHECK(s.pitch == 127 && s.roll == 127);                  // 實測的中點:不可以當成有推
    both(0); c.fillSignal(s, 1); CHECK(s.pitch == 255 && s.roll == 255); both(4095); c.fillSignal(s, 1); CHECK(s.pitch == 0 && s.roll == 0);   // 兩頭仍然推得滿
    Inputs d; both(3000); d.begin(); both(2048); d.fillSignal(s, 1); CHECK(s.pitch == 127 && s.roll == 127);   // 開機時手推著 → 不採用
  }

  puts("[切進 00:校準旗標維持 0.6 秒]");
  in.fillSignal(s, 1); CHECK(s.flags == 0);
  CHECK(in.fillSignal(s, 0)); CHECK(s.flags == 1); CHECK(!in.fillSignal(s, 0));
  g_us += 650000; in.fillSignal(s, 0); CHECK(s.flags == 0);

  puts("[無線電送出的內容]");
  FlightLink link(PIN_NRF_CE, PIN_NRF_CSN, PIPE_OUT, NRF_CHANNEL);
  s = { 10, 20, 30, 40, 1, 0, 4, 1.5f };
  CHECK(link.send(s)); CHECK(g_air.lastTx.size() == 12);
  { float v; memcpy(&v, &g_air.lastTx[8], 4); CHECK(v == 1.5f); CHECK(g_air.lastTx[3] == 40); CHECK(g_air.lastTx[6] == 4); }

  puts("[飛行畫面的「斷線」:1 秒沒收到飛機回傳]");
  g_us += 2000000; CHECK(!link.linkFresh());                                                             // 開機後還沒收過
  g_air.rx.push_back(std::vector<uint8_t>(32, 0)); link.send(s); CHECK(link.linkFresh());
  g_us += 900000; link.send(s); CHECK(link.linkFresh()); g_us += 200000; link.send(s); CHECK(!link.linkFresh());

  puts("[PC 橋接:checksum]");
  CHECK(sizeof(PcCommand) == 13);
  Telemetry t{}; Signal p{};
  toPc(pcFrame(77, 11, 2.5f)); pcBridgeUpdate(p, t);
  CHECK(p.throttle == 77); CHECK(p.mode == 11); CHECK(p.paramID == 3); CHECK(p.paramVal == 2.5f);
  { auto f = pcFrame(200, 11, 0); f[1] ^= 0x10; toPc(f); pcBridgeUpdate(p, t); CHECK(p.throttle == 77); }  // 壞一個 bit → 丟掉
  { auto f = pcFrame(201, 11, 0); f[12]++;      toPc(f); pcBridgeUpdate(p, t); CHECK(p.throttle == 77); }  // checksum 錯 → 丟掉
  toPc(pcFrame(78, 11, 0)); pcBridgeUpdate(p, t); CHECK(p.throttle == 78);                                 // 下一包恢復
  { auto f = pcFrame(79, 11, 0); f.erase(f.begin(), f.begin() + 5); toPc(f); toPc(pcFrame(80, 11, 0)); pcBridgeUpdate(p, t); CHECK(p.throttle == 80); }   // 掉了半包也能重新對齊
  { auto f = pcFrame(0xAA, 11, 0); f.erase(f.begin()); toPc(f); toPc(pcFrame(0xAA, 11, 0)); pcBridgeUpdate(p, t); CHECK(p.throttle == 0xAA); }             // 資料裡剛好有 0xAA
  { auto f = pcFrame(90, 11, 0); for (int i = 0; i < 6; i++) Serial.rx.push_back(f[i]); pcBridgeUpdate(p, t); CHECK(p.throttle == 0xAA);                    // 分兩次到
    for (int i = 6; i < 13; i++) Serial.rx.push_back(f[i]); pcBridgeUpdate(p, t); CHECK(p.throttle == 90); }

  printf("\n手把:%d 通過,%d 失敗\n", g_pass, g_fail);
  return g_fail != 0;
}
