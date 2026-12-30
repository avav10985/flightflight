#pragma once
// ============================================================
// 電腦端測試用的「假 Arduino」:讓 Drone_FC_Full.ino / Ground_TX_OOP 的原始碼
// 不改一個字就能在電腦上編譯執行。時間、感測器、無線電、ESC 都由測試程式控制。
// ============================================================
#include <math.h>
#include <stdarg.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <deque>
#include <functional>
#include <map>
#include <string>
#include <vector>

typedef uint8_t byte;
#define HIGH 1
#define LOW 0
#define INPUT 0
#define OUTPUT 1
#define INPUT_PULLUP 2
#define SERIAL_8N1 0
#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif
#define DEG_TO_RAD 0.017453292519943295
#define RAD_TO_DEG 57.29577951308232
#define constrain(x, lo, hi) ((x) < (lo) ? (lo) : ((x) > (hi) ? (hi) : (x)))
inline long map(long x, long a, long b, long c, long d) { return (x - a) * (d - c) / (b - a) + c; }

// ---- 假時鐘 ----
inline uint64_t g_us = 0;
inline std::function<void()> g_onBlock;   // 程式卡住(delay / 寫 NVS)時呼叫,測試用來偷看 ESC 輸出
inline unsigned long micros() { return (uint32_t)(g_us++); }
inline unsigned long millis() { return (uint32_t)(g_us / 1000); }
inline void blockMs(uint32_t ms) { if (g_onBlock) g_onBlock(); g_us += (uint64_t)ms * 1000; }
inline void delay(uint32_t ms) { blockMs(ms); }

// ---- 看門狗:只記「現在有沒有開」----
struct esp_task_wdt_config_t { uint32_t timeout_ms, idle_core_mask; bool trigger_panic; };
inline esp_task_wdt_config_t g_wdt = {};
inline bool g_wdtOn = false;
inline int  esp_task_wdt_reconfigure(const esp_task_wdt_config_t* c) { g_wdt = *c; return 0; }
inline void enableLoopWDT() { g_wdtOn = true; }
inline void disableLoopWDT() { g_wdtOn = false; }

// ---- 腳位 ----
inline int g_analog[64] = {}, g_digital[64] = {};
inline int  analogRead(int p) { return g_analog[p]; }
inline int  digitalRead(int p) { return g_digital[p]; }
inline void digitalWrite(int, int) {}
inline void pinMode(int, int) {}
inline void analogReadResolution(int) {}

// ---- String ----
class String {
public:
  std::string s;
  String(const char* c = "") : s(c) {}
  explicit String(std::string x) : s(std::move(x)) {}
  size_t length() const { return s.size(); }
  void operator+=(char c) { s += c; }
  bool operator==(const char* c) const { return s == c; }
  bool startsWith(const char* c) const { return s.rfind(c, 0) == 0; }
  String substring(size_t a, size_t b = std::string::npos) const { return String(s.substr(a, b == std::string::npos ? b : b - a)); }
  int indexOf(char c, int from = 0) const { size_t i = s.find(c, from); return i == std::string::npos ? -1 : (int)i; }
  float  toFloat() const { return (float)atof(s.c_str()); }
  double toDouble() const { return atof(s.c_str()); }
  void trim() {
    size_t a = s.find_first_not_of(" \t\r\n"), b = s.find_last_not_of(" \t\r\n");
    s = a == std::string::npos ? "" : s.substr(a, b - a + 1);
  }
};

// ---- Serial ----
class FakeSerial {
public:
  std::deque<uint8_t> rx;
  std::string log;
  void type(const std::string& t) { for (char c : t) rx.push_back((uint8_t)c); }
  void begin(int, int = 0, int = 0, int = 0) {}
  size_t setTxBufferSize(size_t n) { return n; }
  int  available() { return (int)rx.size(); }
  int  read() { if (rx.empty()) return -1; int c = rx.front(); rx.pop_front(); return c; }
  String readStringUntil(char end) {      // 和真的一樣:沒等到結尾字元就卡 1 秒
    std::string out;
    while (!rx.empty()) { char c = (char)read(); if (c == end) return String(out); out += c; }
    blockMs(1000);
    return String(out);
  }
  std::vector<uint8_t> tx;               // 送出去的 bytes(只有測試會看)
  int  txRoom = 128;                     // 傳送 FIFO 剩多少;塞超過 = 真的板子會卡住等
  bool txBlocked = false;
  int  availableForWrite() { return txRoom; }
  size_t write(const uint8_t* p, size_t n) { if ((int)n > txRoom) txBlocked = true; tx.insert(tx.end(), p, p + n); return n; }
  void print(const char* c) { log += c; }
  void println(const char* c = "") { log += c; log += '\n'; }
  void printf(const char* f, ...) { char b[512]; va_list a; va_start(a, f); vsnprintf(b, sizeof(b), f, a); va_end(a); log += b; }
};
inline FakeSerial Serial, Serial1, Serial2;

// ---- I2C(只有磁力計直接用 Wire;預設沒有任何裝置回應)----
class FakeWire {
public:
  int addr = -1;                       // 假磁力計位址(-1 = 沒接)
  std::function<void(int16_t&, int16_t&, int16_t&)> magXYZ;
  std::deque<uint8_t> buf; int cur = 0;
  void begin(int, int) {}
  void setClock(int) {}
  void setTimeOut(int) {}
  void beginTransmission(int a) { cur = a; }
  void write(int) {}
  int  endTransmission(bool = true) { return cur == addr ? 0 : 2; }
  void requestFrom(uint8_t a, uint8_t) {
    buf.clear();
    if (a != addr || !magXYZ) return;
    int16_t v[3]; magXYZ(v[0], v[1], v[2]);
    for (int16_t x : v) { buf.push_back((uint8_t)x); buf.push_back((uint8_t)(x >> 8)); }
  }
  int available() { return (int)buf.size(); }
  int read() { if (buf.empty()) return -1; int c = buf.front(); buf.pop_front(); return c; }
};
inline FakeWire Wire;

// ---- MPU6050 ----
struct FakeImu { int16_t ax = 0, ay = 0, az = 16384, gx = 0, gy = 0, gz = 0; bool dead = false, dlpf = false; };
inline FakeImu g_imu;
#define MPU6050_DLPF_BW_42 3
class MPU6050 {
  int16_t b[6] = {}; int n = 0;        // 讀取失敗時保留上一筆(和真的函式庫一樣)
public:
  void initialize() {}
  void setDLPFMode(int m) { g_imu.dlpf = m == MPU6050_DLPF_BW_42; }
  bool testConnection() { return !g_imu.dead; }
  void getMotion6(int16_t* ax, int16_t* ay, int16_t* az, int16_t* gx, int16_t* gy, int16_t* gz) {
    if (!g_imu.dead) {
      int16_t j = (int16_t)((++n & 1) ? 1 : -1);   // 最小的雜訊
      int16_t v[6] = { g_imu.ax, g_imu.ay, g_imu.az, (int16_t)(g_imu.gx + j), (int16_t)(g_imu.gy + j), (int16_t)(g_imu.gz + j) };
      memcpy(b, v, sizeof(b));
    }
    *ax = b[0]; *ay = b[1]; *az = b[2]; *gx = b[3]; *gy = b[4]; *gz = b[5];
  }
};

// ---- ESC ----
class Servo {
public:
  int us = 0;
  void setPeriodHertz(int) {}
  void attach(int, int, int) {}
  void writeMicroseconds(int v) { us = v; }
};

// ---- NVS ----
inline std::map<std::string, float> g_nvs;
class Preferences {
public:
  void begin(const char*, bool) {}
  void end() {}
  void clear() { g_nvs.clear(); }
  void remove(const char* k) { g_nvs.erase(k); }
  float   getFloat(const char* k, float d) { auto i = g_nvs.find(k); return i == g_nvs.end() ? d : i->second; }
  uint8_t getUChar(const char* k, uint8_t d) { return (uint8_t)getFloat(k, d); }
  void putFloat(const char* k, float v) { blockMs(5); g_nvs[k] = v; }
  void putUChar(const char* k, uint8_t v) { putFloat(k, v); }
};

// ---- nRF24 ----
enum { RF24_250KBPS, RF24_PA_MIN };
struct FakeAir {
  std::deque<std::vector<uint8_t>> rx;           // 等著被讀的封包
  std::vector<uint8_t> lastTx, lastAck;
  bool misoLow = false;                          // 模組掉電:SPI 讀回全 0
  int  polls = 0;
};
inline FakeAir g_air;
struct Hang { const char* where; };
class RF24 {
public:
  RF24(int, int) {}
  bool begin() { return true; }
  bool isChipConnected() { return true; }
  void openReadingPipe(int, uint64_t) {}
  void openWritingPipe(uint64_t) {}
  void setChannel(int) {}
  void setAutoAck(bool) {}
  void enableAckPayload() {}
  void setDataRate(int) {}
  void setPALevel(int) {}
  void startListening() {}
  void stopListening() {}
  bool available() {
    if (g_air.misoLow) { if (++g_air.polls > 100000) throw Hang{ "recvData" }; return true; }
    return !g_air.rx.empty();
  }
  bool isAckPayloadAvailable() { return available(); }
  uint8_t getDynamicPayloadSize() { return g_air.misoLow || g_air.rx.empty() ? 0 : (uint8_t)g_air.rx.front().size(); }
  uint8_t flush_rx() { g_air.rx.clear(); return 0; }
  void read(void* p, uint8_t n) {
    memset(p, 0, n);
    if (g_air.misoLow || g_air.rx.empty()) return;
    auto& f = g_air.rx.front(); memcpy(p, f.data(), f.size() < n ? f.size() : n); g_air.rx.pop_front();
  }
  bool write(const void* p, uint8_t n) { g_air.lastTx.assign((const uint8_t*)p, (const uint8_t*)p + n); return true; }
  void writeAckPayload(int, const void* p, uint8_t n) { g_air.lastAck.assign((const uint8_t*)p, (const uint8_t*)p + n); }
};

// ---- GPS / 氣壓計 ----
class TinyGPSPlus {
public:
  struct { bool ok = false; double la = 0, lo = 0; bool isValid() { return ok; } bool isUpdated() { return ok; }
           double lat() { return la; } double lng() { return lo; } uint32_t age() { return ok ? 0 : 0xFFFFFFFFu; } } location;
  struct { bool isValid() { return true; } int value() { return 8; } } satellites;
  struct { bool isValid() { return false; } double deg() { return 0; } } course;
  struct { double kmph() { return 0; } } speed;
  struct { double meters() { return 35; } } altitude;
  void encode(int) {}
};
class Adafruit_BMP280 {
public:
  enum { MODE_NORMAL, SAMPLING_X2, SAMPLING_X16, FILTER_X16, STANDBY_MS_500 };
  bool  begin(int) { return true; }
  void  setSampling(int, int, int, int, int) {}
  float readAltitude(double) { return 100; }
};

// ---- 測試工具 ----
inline int g_pass = 0, g_fail = 0;
#define CHECK(cond) do { if (cond) g_pass++; else { g_fail++; ::printf("  ✗ 第 %d 行: %s\n", __LINE__, #cond); } } while (0)
#define NEAR(a, b, tol) CHECK(fabs((double)(a) - (double)(b)) <= (tol))
