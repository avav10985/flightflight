// ============================================================
// Drone_FC_Full — 完整版飛控（最終版）
// MCU: LOLIN D32 (ESP32-WROOM-32)
//
// 2026-06-04 升級:從 Drone_FC_PID 移植所有功能,並預埋
// BMP280 / VL53L0X 旗標。這是要燒上飛機的最終版本。
//
// 功能(同 PID):
//   - MPU6050 姿態 + IMU NVS 校準系統(快速 / 完整,動作偵測)
//   - NRF24 雙向 ACK Payload 遙測(32 bytes Telemetry)
//   - PID 自穩 + X 型 4 馬達混控
//   - 9 模式封包(mode/flags/paramID/paramVal)
//   - 電池電壓監測
//   - GPS NEO-6M (UART2 @ 9600)
//   - 多 bit status 回傳手把(armed/cal/calfail/gpsfix)
//
// 預埋骨架(旗標關著,接好硬體再改 1):
//   - ENABLE_BMP280   氣壓計(定高用)
//   - ENABLE_VL53L0X  雷射 × 2(避障用)
//
// GPS 程式碼永久編譯進去(沒接 GPS 不會壞,gps_fix 永遠 false)。
//
// 序列埠指令：
//   kp 1.5     ← Roll/Pitch Kp
//   ki 0.05    ← Roll/Pitch Ki
//   kd 0.3     ← Roll/Pitch Kd
//   ypp 2.0    ← Yaw Kp
//   yi 0.01    ← Yaw Ki
//   p          ← 顯示目前所有 PID 值
//   cal        ← 快速 gyro-only 校準(0.3 秒,寫 NVS)
//   calfull    ← 完整校準 gyro + level(1.5 秒,需平面,寫 NVS)
//   calload    ← 從 NVS 載入校準
//   calclear   ← 清掉 NVS 的 IMU 校準(PID、磁力計校準不動)
//   gps        ← 印當前 GPS lat/lon/sat
//   wp <lat> <lon> <alt>  ← 設目標 waypoint (Mode 02 用,目前只算數學不飛)
//   wpclear    ← 清掉 waypoint
//   wpinfo     ← 印目前 waypoint + 距離 + 方位
//   homenow    ← 把目前位置記為 home(RTH 起點)
//   home       ← 印 home 位置
//   yawreset   ← bodyYawEst 重置為 0(假設機頭朝北)
// ============================================================

// ====== 階段開關(感測器接好就改 1) ======
#define ENABLE_BMP280    1
#define ENABLE_VL53L0X   0   // 2026-12-25 關:rangingTest() 阻塞讀取,4 顆約 132ms,迴圈會掉到約 6Hz。避障要用時先改非阻塞讀取
#define ENABLE_HMC5883   1   // GY-271 磁力計(2026-06-06 加,Mode 02 用)

// ====== 遙控來源:0 = nRF24(V2 手把)、1 = ELRS 接收機(CRSF)======
// 同一時間只能有一個。開 1 時 nRF24 完全不初始化,頻道定義見 recvData()
#ifndef ENABLE_CRSF
#define ENABLE_CRSF      0
#endif

#include <Wire.h>
#include <SPI.h>
#if ENABLE_CRSF
#include "Crsf.h"
#else
#include <RF24.h>
#endif
#include <MPU6050.h>
#include <ESP32Servo.h>
#include <Preferences.h>     // NVS 校準持久化
#include <TinyGPSPlus.h>     // GPS NMEA 解析(GY-NEO6MV2)
#include <esp_task_wdt.h>    // 看門狗

#if ENABLE_BMP280
#include <Adafruit_BMP280.h>
#endif

#if ENABLE_VL53L0X
#include <Adafruit_VL53L0X.h>
#endif

#if ENABLE_HMC5883
// GY-271 模組可能是 HMC5883L 或 QMC5883(中國複製版,接腳一樣但暫存器不同)
// HMC5883L 位址 0x1E,QMC5883 位址 0x0D — 兩個都試,自動偵測
#endif

// ---- 腳位 ----
#define PIN_NRF_CE   4
#define PIN_NRF_CSN  5
#define PIN_ESC1     25   // M1 前左 CW
#define PIN_ESC2     26   // M2 前右 CCW
#define PIN_ESC3     27   // M3 後左 CCW
#define PIN_ESC4     14   // M4 後右 CW
#define PIN_SDA      21
#define PIN_SCL      22
#define PIN_BAT_ADC  34   // 電池分壓中點
// 2026-06-07 GPS 從 UART2 預設腳(16/17)搬到 32/33:對應使用者實際接線
//   GPIO 16/17 釋出可挪用給其他元件
#define PIN_GPS_RX   33   // ESP32 接收 ← GPS TX(GPS 講話,ESP32 聽)
#define PIN_GPS_TX   32   // ESP32 傳送 → GPS RX(ESP32 講話,GPS 聽)

#if ENABLE_CRSF
#define PIN_CRSF_RX  16   // UART1 接收 ← ELRS 接收機 TX
#define PIN_CRSF_TX  17   // UART1 傳送 → ELRS 接收機 RX
#define CRSF_BAUD    420000
#endif

// ---- I²C 地址(感測器才用) ----
#if ENABLE_BMP280
#define ADDR_BMP280    0x76
#endif
#if ENABLE_VL53L0X
#define ADDR_TCA9548A  0x70
#endif
#if ENABLE_HMC5883
#define ADDR_HMC5883   0x1E   // Honeywell HMC5883L 原版
#define ADDR_QMC5883   0x0D   // QST QMC5883 中國複製版
#define ADDR_QMC5883P  0x2C   // QST QMC5883P 新版(2024 年後 GY-271 多數是這個)
#endif

// ---- NRF24 設定 ----
// 2026-06-07 換新 pipe + channel(避開常見預設 0xABCDABCD71 跟 0xE7E7E7E7E7,
// 也避開 NRF 函式庫常見 channel 76 / 100,降低跟附近其他飛機撞頻機率)
const uint64_t PIPE_IN     = 0x4E6F9C2D5BLL;
const uint8_t  NRF_CHANNEL = 88;

// ---- 電池分壓 ----
const float BAT_DIVIDER = 4.0f;   // (30k+10k)/10k

// ====== 飛行 mode 編碼 ======
// 兩個 3 段開關組合,SW_A 當十位、SW_B 當個位(各 0/1/2),
// 9 個有效 byte 值(**不是 0~8 連續整數**):
//
//   00=安全/校準            01=手動自穩(目前唯一可飛)    02=GPS 自動到目標
//   10=語音控制(喚醒「啟動」) 11=PC 控制(USB 橋接)         12=預留
//   20=預留                  21=預留                       22=預留
//
// 計算公式:data.mode = SW_A_value * 10 + SW_B_value
// SW_A / SW_B 值定義:上=0、中=1、下=2

// 地面 → 飛機（指令 + 參數）
struct Signal {
  byte throttle, pitch, roll, yaw;
  byte mode;        // 兩位數編碼,見上面註解
  byte flags;       // bit0=完整校準觸發;其餘保留
  byte paramID;     // 0=無、1=Kp、2=Ki、3=Kd、4=Kp_y、5=Ki_y
  float paramVal;   // 參數值
};
static_assert(sizeof(Signal) == 12, "Signal 在空中是 12 bytes(paramID 後補 1 byte 對齊),要和手把一致");

// 飛機 → 地面（ACK payload 回傳遙測）
struct Telemetry {
  int16_t  roll;        // 角度 ×10(deg × 10)
  int16_t  pitch;       // 角度 ×10
  int16_t  yawRate;     // 角速度 ×10°/s
  int16_t  altitude_dm; // 相對高度 ×10(decimeter,範圍 ±3276.7m)
  int16_t  heading;     // 機頭絕對方位 ×10(0~3599,0=北 900=東 1800=南 2700=西)
  uint8_t  status;      // 見下面 STATUS_* 位元定義
  uint8_t  satCount;    // GPS 衛星數
  int32_t  lat_e7;      // 緯度 × 10^7
  int32_t  lon_e7;      // 經度 × 10^7
  // 2026-06-18 回傳目前 PID(各 ×1000 存 int16),手把開機同步顯示 + 存檔確認
  int16_t  kp_rp_m;     // Kp_rp × 1000
  int16_t  ki_rp_m;     // Ki_rp × 1000
  int16_t  kd_rp_m;     // Kd_rp × 1000
  int16_t  kp_y_m;      // Kp_y  × 1000
  int16_t  ki_y_m;      // Ki_y  × 1000
};   // 30 bytes(對齊補到 32,= NRF24 ACK payload 上限,FC/手把必須一起重燒)
static_assert(sizeof(Telemetry) == 32, "Telemetry 必須是 32 bytes(ACK payload 上限)");
// 2026-06-09 移除 battery_mV(使用者沒裝電池分壓),改放 altitude + heading

// Telemetry.status 位元定義
#define STATUS_ARMED         0x01   // bit0:已 armed
#define STATUS_CALIBRATING   0x02   // bit1:正在校準
#define STATUS_CAL_FAILED    0x04   // bit2:上次校準失敗(動作偵測拒寫)
#define STATUS_GPS_FIX       0x08   // bit3:GPS 有效定位

#if ENABLE_CRSF
CrsfParser    crsf;
bool          crsfArm        = false;   // 頻道 5 解鎖開關
uint8_t       crsfLQ         = 255;     // 上行品質 %,255 = 還沒收過 0x14
uint8_t       crsfZeroFrames = 0;       // 連續收到幾個 mode 00 的頻道封包
const uint8_t CRSF_UNLOCK_FRAMES = 20;
#else
RF24        radio(PIN_NRF_CE, PIN_NRF_CSN);
#endif
MPU6050     mpu;
Servo       esc1, esc2, esc3, esc4;
TinyGPSPlus gps;

#if ENABLE_BMP280
Adafruit_BMP280 bmp;
bool          bmp280OK     = false;
float         baseAltitude = 0;
float         altitude_m   = 0;
#endif

#if ENABLE_VL53L0X
// 4 顆 VL53L0X 透過 TCA9548A 多工器:CH0 前中、CH1 前左、CH2 前右、CH3 底部
Adafruit_VL53L0X tofs[4];
bool          tofOK[4]  = { false, false, false, false };
uint16_t      tofDist[4] = { 0, 0, 0, 0 };       // 各方向距離(mm)
const uint16_t OBSTACLE_THRESHOLD_MM = 1800;     // 任一前雷射 < 1.8m → 避障
const uint16_t LANDING_TRIGGER_MM    = 300;      // 底部 < 30cm → 觸發接地
#endif

Signal        data;
Telemetry     tele;
float         batteryV    = 0;
bool          armed       = false;
bool          safetyReleased = false;   // 開機 LOCK：看到 mode 0 才解鎖

// ---- 語音 demo:單馬達輕轉(paramID 110/111 觸發,只在未武裝時)----
#define DEMO_SPIN_PWM 1100          // 輕轉 PWM(1000=停,夠看得到轉就好)
int           demoMotor = 0;        // 0=無,1~4=轉哪顆
unsigned long demoUntil = 0;        // 自動停止時間
unsigned long lastRxTime  = 0;
unsigned long lastDbgTime = 0;
uint32_t      loopCount   = 0;   // 迴圈計數,debugPrint 換算實測 Hz 用
unsigned long lastHzTime  = 0;
// 正負號慣例(感測器 / 搖桿 / 混控三邊必須一致,改任何一邊前先看這裡):
//   roll  + = 右傾、pitch + = 機頭朝上、yawRate + = 機頭右轉(從上往下看順時針,和羅盤同向)
float         roll = 0, pitch = 0, yawRate = 0;
bool          imuOK = false;     // MPU6050 有在更新(斷線/重置 → false → 不准武裝)
int16_t       rawAx, rawAy, rawAz, rawGx, rawGy, rawGz;
float         gyroOffsetX = 0, gyroOffsetY = 0, gyroOffsetZ = 0;
float         levelOffsetRoll = 0, levelOffsetPitch = 0;
Preferences   imuPrefs;
bool          calLoaded = false;
const int16_t MOTION_GYRO_THRESHOLD = 500;

// 校準狀態旗標(給 telemetry status bit 用)
bool          isCalibrating = false;
bool          lastCalFailed = false;

// ESC 油門行程校準中:主迴圈不可碰馬達,由校準指令獨佔 ESC 輸出
bool          escCalActive = false;

// GPS 狀態
double        gps_lat = 0;
double        gps_lon = 0;
uint8_t       gps_sat = 0;
bool          gps_fix = false;

// ---- PID 增益(2026-06-09 降到保守值:輕推搖桿馬達不會狂轉)----
// 之前 Kp_rp=2.0 太激進,改成 1.0 比較溫和。實飛驗證後再加大。
// Serial 指令 `kp 1.5` 之類可以即時調整,不用重燒。
float Kp_rp = 1.0f, Ki_rp = 0.01f, Kd_rp = 0.3f;
float Kp_y  = 0.8f, Ki_y  = 0.01f;

// ============================================================
// Mode 02 GPS 自動導航 — 純數學 + 狀態機骨架(2026-06-04)
// ----
// 目前狀態:純算 + Serial 印,**不送進 PID,飛機不會自動飛**
// 為什麼:modeFlyable() 還只接受 mode 01,撥到 mode 02 飛機不會 arm
// 還缺什麼才能真飛:
//   1. BMP280 開啟(目前 ENABLE_BMP280=0)→ 高度控制
//   2. VL53L0X 開啟 → 避障 + 底部降落
//   3. 磁力計 GY-271 → 絕對 yaw(短飛行可勉強用 gyro 積分)
//   4. modeFlyable() 加 m==2
//   5. pidControl() 在 mode 2 用 nav* 取代 data.roll/pitch/yaw
//   6. 完整飛測驗證
// ============================================================

struct Waypoint {
  double lat;
  double lon;
  float  alt;     // 相對 home 高度(米),0 = 同高
  bool   active;
};
Waypoint targetWP = {0, 0, 0, false};   // 目標座標
Waypoint homeWP   = {0, 0, 0, false};   // home(起飛位置,失聯 RTL 用)

enum NavState {
  NAV_IDLE,        // 沒目標 / mode != 2 / gps 沒鎖
  NAV_CRUISE,      // 飛去目標(距離 > brake 半徑)
  NAV_APPROACH,    // 接近(距離 < brake 半徑)
  NAV_LANDING,     // 降落中(尚未實作)
  NAV_LANDED,      // 完成
  NAV_FAILED       // 失敗(失聯 / 超時)
};
NavState navState = NAV_IDLE;

const float NAV_MAX_LEAN_DEG     = 15.0f;  // 最大傾角(自動模式不敢太激進)
const float NAV_BRAKE_RADIUS_M   = 3.0f;   // 接近多少米開始煞車
const float NAV_ARRIVE_RADIUS_M  = 1.0f;   // 到達判定半徑
const float NAV_LEAN_GAIN        = 5.0f;   // 距離 → 傾角的比例(度 / 米)

// 導航輸出(目前還沒送進 PID)
float navRollSet = 0, navPitchSet = 0, navYawRateSet = 0;
float distance_to_target = 0;       // 米
float bearing_to_target  = 0;       // 度(0~360,北=0 順時針)
float bodyYawEst         = 0;       // 機頭朝向 0~360°(沒磁力計時用 gyro 積分,有磁力計時用絕對讀值)

// ---- GY-271 磁力計狀態(ENABLE_HMC5883=1 才用)----
#if ENABLE_HMC5883
// 磁力計三種變體分類
enum MagChip { MAG_NONE, MAG_HMC5883L, MAG_QMC5883, MAG_QMC5883P };
bool    magOK     = false;
uint8_t magAddr   = 0;
MagChip magChip   = MAG_NONE;
bool    magIsQMC  = false;    // 為相容舊程式碼保留:QMC5883 或 QMC5883P 都算 QMC

float  magHeadingDeg = 0;     // 從磁力計讀到的絕對方位
// 硬鐵校準偏移(放磁鐵轉一圈量出來,先給 0 待校準)
float magOffsetX = 0, magOffsetY = 0, magOffsetZ = 0;
#endif

// ---- 球面距離 + 方位角數學 ----

const float EARTH_RADIUS_M = 6371000.0f;

// Haversine:兩個 lat/lon 之間的地表距離(米)
float haversineDistance(double lat1, double lon1, double lat2, double lon2) {
  double dLat = (lat2 - lat1) * DEG_TO_RAD;
  double dLon = (lon2 - lon1) * DEG_TO_RAD;
  double rlat1 = lat1 * DEG_TO_RAD;
  double rlat2 = lat2 * DEG_TO_RAD;
  double a = sin(dLat / 2) * sin(dLat / 2) +
             cos(rlat1) * cos(rlat2) * sin(dLon / 2) * sin(dLon / 2);
  double c = 2 * atan2(sqrt(a), sqrt(1 - a));
  return (float)(EARTH_RADIUS_M * c);
}

// 方位角:從點1看點2 的方向(0~360,北=0 順時針)
float bearingDegrees(double lat1, double lon1, double lat2, double lon2) {
  double rlat1 = lat1 * DEG_TO_RAD;
  double rlat2 = lat2 * DEG_TO_RAD;
  double dLon  = (lon2 - lon1) * DEG_TO_RAD;
  double y = sin(dLon) * cos(rlat2);
  double x = cos(rlat1) * sin(rlat2) - sin(rlat1) * cos(rlat2) * cos(dLon);
  double b = atan2(y, x) * RAD_TO_DEG;
  return (float)fmod(b + 360.0, 360.0);
}

// 角度差,規一化到 -180~+180
float angleDiffDeg(float target, float current) {
  float d = fmodf(target - current + 540.0f, 360.0f) - 180.0f;
  return d;
}

// ---- 導航主函式 ----

void navigateMode02() {
  // 沒目標 / 沒 GPS fix → 不動,輸出歸 0
  if (!targetWP.active || !gps_fix) {
    if (navState != NAV_IDLE) navState = NAV_IDLE;
    navRollSet = navPitchSet = navYawRateSet = 0;
    distance_to_target = 0;
    bearing_to_target = 0;
    return;
  }

  // 算距離 + 方位
  distance_to_target = haversineDistance(gps_lat, gps_lon, targetWP.lat, targetWP.lon);
  bearing_to_target  = bearingDegrees(gps_lat, gps_lon, targetWP.lat, targetWP.lon);

  // 狀態機
  switch (navState) {
    case NAV_IDLE:
      navState = NAV_CRUISE;
      break;
    case NAV_CRUISE:
      if (distance_to_target < NAV_BRAKE_RADIUS_M) navState = NAV_APPROACH;
      break;
    case NAV_APPROACH:
      if (distance_to_target < NAV_ARRIVE_RADIUS_M) navState = NAV_LANDING;
      else if (distance_to_target > NAV_BRAKE_RADIUS_M * 2) navState = NAV_CRUISE;
      break;
    case NAV_LANDING:
      // TODO 降落邏輯(等 BMP280 / 底部 VL53L0X 接上)
      break;
    default: break;
  }

  // 計算機體座標的 pitch / roll
  // 飛機朝向跟目標方位的差(機體要轉到面對目標)
  float headingError = angleDiffDeg(bearing_to_target, bodyYawEst);  // -180~+180

  // 距離 → 傾角(線性,有上限)
  float leanAngle = fminf(distance_to_target * NAV_LEAN_GAIN, NAV_MAX_LEAN_DEG);

  // 接近目標時縮小傾角(煞車)
  if (distance_to_target < NAV_BRAKE_RADIUS_M) {
    leanAngle *= distance_to_target / NAV_BRAKE_RADIUS_M;
  }

  // 轉成機體 pitch / roll
  float headingRad = headingError * DEG_TO_RAD;
  navPitchSet = -leanAngle * cosf(headingRad);   // 朝前傾 = 機頭朝下 = pitch 負
  navRollSet  =  leanAngle * sinf(headingRad);   // 目標在右 = 右傾 = roll 正

  // Yaw:暫時不動(目前沒絕對 yaw 參考,加磁力計後改為「轉到面對目標」)
  navYawRateSet = 0;
}

const char* navStateName(NavState s) {
  switch (s) {
    case NAV_IDLE:     return "IDLE";
    case NAV_CRUISE:   return "CRUISE";
    case NAV_APPROACH: return "APPROACH";
    case NAV_LANDING:  return "LANDING";
    case NAV_LANDED:   return "LANDED";
    case NAV_FAILED:   return "FAILED";
    default:           return "????";
  }
}

// ---- 控制迴圈與 ESC 更新率(2026-09-07 加)----
// 原本:ESC 50Hz(ESP32Servo 預設 REFRESH_CPS=50,我們從沒改過)+ 主迴圈自由跑。
// 50Hz = 每 20ms 才修正一次姿態,加上週期會抖 → D 項品質差、姿態鬆散。
// 現在兩者都鎖 250Hz(與 Brokking YMFC-AL 同級)。SimonK ESC 吃得下 400Hz。
const int           ESC_HZ  = 250;
const unsigned long LOOP_US = 1000000UL / ESC_HZ;   // 4000us

const float I_LIMIT     = 100.0f;
// 2026-06-09 從 30° 降到 15°:30° 太激進,輕推搖桿馬達就猛轉
const float MAX_ANGLE   = 20.0f;
// 2026-06-09 從 90°/s 降到 45°/s:同樣保守
const float MAX_YAWRATE = 45.0f;

// 姿態濾波時間常數(秒)= 多久才聽加速度計一次。
// 飛行中加速度計看不到傾斜(推力永遠和機身垂直),太短的話飛機歪了自己也不知道:
// 原本 0.98/0.02 是以 50Hz(約 1 秒)設計的,迴圈改 250Hz 後變成 0.2 秒,
// 電腦模擬推桿 10° 會一路歪到 30° 以上,放開還會來回甩
const float ATT_TAU_FLY = 4.0f;
const float ATT_TAU_GND = 0.2f;    // 沒武裝:放在地上,加速度計可信,快點對齊

const int   THROTTLE_MAX_US = 1800;   // 油門推到頂也留 200µs 給姿態修正
const int   MOTOR_MIN_US    = 1100;   // 飛行中的最低轉速:修正量再大也不可讓馬達停轉
const float TIPOVER_DEG     = 60.0f;  // 搖桿最多 20°,歪到這裡 = 翻倒或失控 → 停馬達
const float LEVEL_MAX_DEG   = 15.0f;  // 水平校準的合理範圍(感測器裝歪 + 地面斜)

float i_roll = 0, i_pitch = 0, i_yaw = 0;
float rollOut = 0, pitchOut = 0, yawOut = 0;

// ============================================================
// TCA9548A 通道切換(VL53L0X 才會用)
// ============================================================
#if ENABLE_VL53L0X
void tcaSelect(uint8_t ch) {
  if (ch > 7) return;
  Wire.beginTransmission(ADDR_TCA9548A);
  Wire.write(1 << ch);
  Wire.endTransmission();
}
#endif

// ============================================================
// GY-271 磁力計(HMC5883L 或 QMC5883)
//
// 接線:VCC→3V3, GND→GND, SCL→GPIO 22, SDA→GPIO 21(跟 BMP280/MPU6050 共用 I²C)
//
// 校準:第一次接好 → Serial 送指令 `magcal` → 把飛機平放繞 360° 轉 2 圈
// → 程式記下 X/Y 最大最小值算 offset → 存 NVS,開機自動載入。
// 沒校準前讀值會有大偏移(地磁 ~ 25~65µT,加上機體鐵磁 100~500µT 漂移)。
// ============================================================
#if ENABLE_HMC5883

// 偵測模組型號(HMC5883L / QMC5883 / QMC5883P 三種)
bool magDetect() {
  // 1. 試 HMC5883L(原版 Honeywell)
  Wire.beginTransmission(ADDR_HMC5883);
  if (Wire.endTransmission() == 0) {
    magAddr  = ADDR_HMC5883; magChip = MAG_HMC5883L; magIsQMC = false;
    // Config A=0x70(8 avg, 15Hz)、B=0x20(±1.3G)、Mode=0x00(continuous)
    Wire.beginTransmission(magAddr);
    Wire.write(0x00); Wire.write(0x70); Wire.write(0x20); Wire.write(0x00);
    Wire.endTransmission();
    return true;
  }
  // 2. 試 QMC5883(舊版中國複製,位址 0x0D)
  Wire.beginTransmission(ADDR_QMC5883);
  if (Wire.endTransmission() == 0) {
    magAddr  = ADDR_QMC5883; magChip = MAG_QMC5883; magIsQMC = true;
    Wire.beginTransmission(magAddr); Wire.write(0x0B); Wire.write(0x01); Wire.endTransmission();
    Wire.beginTransmission(magAddr); Wire.write(0x09); Wire.write(0x1D); Wire.endTransmission();
    return true;
  }
  // 3. 試 QMC5883P(新版 2024+,位址 0x2C,暫存器不同)
  Wire.beginTransmission(ADDR_QMC5883P);
  if (Wire.endTransmission() == 0) {
    magAddr  = ADDR_QMC5883P; magChip = MAG_QMC5883P; magIsQMC = true;
    // QMC5883P 控制:
    //   0x0A control reg 1 = 0xC3(continuous mode, ODR 200Hz, OSR 8, 30Gauss range)
    //   0x0B control reg 2 = 0x00(no soft reset)
    //   0x0D = 0x40(SET/RESET 自動,for self-calibration)
    Wire.beginTransmission(magAddr); Wire.write(0x0D); Wire.write(0x40); Wire.endTransmission();
    Wire.beginTransmission(magAddr); Wire.write(0x0A); Wire.write(0xC3); Wire.endTransmission();
    Wire.beginTransmission(magAddr); Wire.write(0x0B); Wire.write(0x00); Wire.endTransmission();
    return true;
  }
  return false;
}

// 讀原始 XYZ + 算磁北方向(度,0~360 順時針)
bool magRead() {
  if (!magOK) return false;

  int16_t mx, my, mz;
  uint8_t startReg;
  switch (magChip) {
    case MAG_HMC5883L:  startReg = 0x03; break;   // HMC 從 0x03 X→Z→Y(big endian)
    case MAG_QMC5883:   startReg = 0x00; break;   // QMC 從 0x00 X→Y→Z(little endian)
    case MAG_QMC5883P:  startReg = 0x01; break;   // QMC5883P 從 0x01 X→Y→Z(little endian)
    default:            return false;
  }

  Wire.beginTransmission(magAddr);
  Wire.write(startReg);
  if (Wire.endTransmission(false) != 0) return false;
  Wire.requestFrom(magAddr, (uint8_t)6);
  if (Wire.available() < 6) return false;

  if (magChip == MAG_HMC5883L) {
    mx = (Wire.read() << 8) | Wire.read();
    mz = (Wire.read() << 8) | Wire.read();   // HMC 順序 X→Z→Y
    my = (Wire.read() << 8) | Wire.read();
  } else {
    // QMC5883 跟 QMC5883P 都是 little endian X→Y→Z
    mx = Wire.read() | (Wire.read() << 8);
    my = Wire.read() | (Wire.read() << 8);
    mz = Wire.read() | (Wire.read() << 8);
  }

  // 套用硬鐵校準
  float fx = (float)mx - magOffsetX;
  float fy = (float)my - magOffsetY;

  // atan2 算磁北方向(度,0~360 順時針,北=0)
  float heading = atan2f(-fy, fx) * 180.0f / M_PI;   // -fy 因為 NED 慣例
  if (heading < 0) heading += 360.0f;
  magHeadingDeg = heading;
  return true;
}

#endif  // ENABLE_HMC5883

// ============================================================
// IMU 校準系統
//
// 兩種校準:
//   1. 快速 (Quick) - 0.3 秒,只校 gyro 漂移,不動 level
//      → 開機時做、進 mode 0 自動做、flags bit0 觸發
//   2. 完整 (Full)  - 1.5 秒,gyro + level 一起校
//      → 只在首次安裝/Serial 指令觸發,需要儘量水平的地面
//
// 動作偵測:校準採樣期間如果 gyro range 超過 MOTION_GYRO_THRESHOLD,
//          表示有動,拒寫 offset,保留原值。
//
// NVS:命名空間 "imu",key = gx_off/gy_off/gz_off/lvl_r/lvl_p/cal_ok
// ============================================================

bool loadCalibration() {
  imuPrefs.begin("imu", true);   // readonly
  bool ok = imuPrefs.getUChar("cal_ok", 0) == 1;
  if (ok) {
    gyroOffsetX     = imuPrefs.getFloat("gx_off", 0);
    gyroOffsetY     = imuPrefs.getFloat("gy_off", 0);
    gyroOffsetZ     = imuPrefs.getFloat("gz_off", 0);
    levelOffsetRoll  = imuPrefs.getFloat("lvl_r", 0);
    levelOffsetPitch = imuPrefs.getFloat("lvl_p", 0);
  }
  imuPrefs.end();
  // 舊版曾把「感測器沒回應」當成水平存起來(實際發生過 R=-135°)→ 這種值當作沒校準過
  if (fabsf(levelOffsetRoll) > LEVEL_MAX_DEG || fabsf(levelOffsetPitch) > LEVEL_MAX_DEG) {
    levelOffsetRoll = levelOffsetPitch = 0;
    ok = false;
  }
  return ok;
}

void saveCalibration() {
  imuPrefs.begin("imu", false);  // read-write
  imuPrefs.putFloat("gx_off", gyroOffsetX);
  imuPrefs.putFloat("gy_off", gyroOffsetY);
  imuPrefs.putFloat("gz_off", gyroOffsetZ);
  imuPrefs.putFloat("lvl_r", levelOffsetRoll);
  imuPrefs.putFloat("lvl_p", levelOffsetPitch);
  imuPrefs.putUChar("cal_ok", 1);
  imuPrefs.end();
}

// 2026-06-09 手把 paramID 102 觸發:存 PID 5 個值到 NVS
void savePIDToNVS() {
  imuPrefs.begin("imu", false);
  imuPrefs.putFloat("kp_rp", Kp_rp);
  imuPrefs.putFloat("ki_rp", Ki_rp);
  imuPrefs.putFloat("kd_rp", Kd_rp);
  imuPrefs.putFloat("kp_y",  Kp_y);
  imuPrefs.putFloat("ki_y",  Ki_y);
  imuPrefs.end();
}

// 開機時呼叫:從 NVS 讀回 PID,沒存過就用程式預設值
void loadPIDFromNVS() {
  imuPrefs.begin("imu", true);
  Kp_rp = imuPrefs.getFloat("kp_rp", Kp_rp);
  Ki_rp = imuPrefs.getFloat("ki_rp", Ki_rp);
  Kd_rp = imuPrefs.getFloat("kd_rp", Kd_rp);
  Kp_y  = imuPrefs.getFloat("kp_y",  Kp_y);
  Ki_y  = imuPrefs.getFloat("ki_y",  Ki_y);
  imuPrefs.end();
}

#if ENABLE_HMC5883
// magcal 成功後存,開機載入(和 PID 同一個 NVS 命名空間)
void saveMagCal() {
  imuPrefs.begin("imu", false);
  imuPrefs.putFloat("mag_x", magOffsetX);
  imuPrefs.putFloat("mag_y", magOffsetY);
  imuPrefs.end();
}

void loadMagCal() {
  imuPrefs.begin("imu", true);
  magOffsetX = imuPrefs.getFloat("mag_x", 0);
  magOffsetY = imuPrefs.getFloat("mag_y", 0);
  imuPrefs.end();
}
#endif

// 只清 IMU 校準。不能用 imuPrefs.clear():PID 和磁力計校準也存在同一個命名空間,會一起不見
void clearCalibration() {
  imuPrefs.begin("imu", false);
  for (const char* key : { "gx_off", "gy_off", "gz_off", "lvl_r", "lvl_p", "cal_ok" })
    imuPrefs.remove(key);
  imuPrefs.end();
  gyroOffsetX = gyroOffsetY = gyroOffsetZ = 0;
  levelOffsetRoll = levelOffsetPitch = 0;
  calLoaded = false;
  lastCalFailed = false;   // NVS 清乾淨,重置失敗旗標
}

// IMU 採樣 + 動作偵測
// 回傳 true = OK,false = 有動或失敗(outX 不要用)
bool sampleIMU(int N, bool includeLevel,
               float& outGx, float& outGy, float& outGz,
               float& outR,  float& outP) {
  long sx = 0, sy = 0, sz = 0;
  float sumRoll = 0, sumPitch = 0;
  int16_t minGx = 32767, maxGx = -32768;
  int16_t minGy = 32767, maxGy = -32768;
  int16_t minGz = 32767, maxGz = -32768;
  int16_t ax, ay, az, gx, gy, gz;
  for (int i = 0; i < N; i++) {
    mpu.getMotion6(&ax, &ay, &az, &gx, &gy, &gz);
    sx += gx; sy += gy; sz += gz;
    if (gx < minGx) minGx = gx; if (gx > maxGx) maxGx = gx;
    if (gy < minGy) minGy = gy; if (gy > maxGy) maxGy = gy;
    if (gz < minGz) minGz = gz; if (gz > maxGz) maxGz = gz;
    if (includeLevel) {
      sumRoll  += atan2f(ax, az) * 57.2958f;
      sumPitch += atan2f(-ay, sqrtf((float)ax*ax + (float)az*az)) * 57.2958f;
    }
    delay(5);
  }
  if ((maxGx - minGx) > MOTION_GYRO_THRESHOLD ||
      (maxGy - minGy) > MOTION_GYRO_THRESHOLD ||
      (maxGz - minGz) > MOTION_GYRO_THRESHOLD) {
    return false;
  }
  // 全部樣本一模一樣 = 感測器沒回應(正常一定有雜訊),不能當成「很穩」存進 NVS
  if (maxGx == minGx && maxGy == minGy && maxGz == minGz) return false;
  outGx = sx / (float)N;
  outGy = sy / (float)N;
  outGz = sz / (float)N;
  if (includeLevel) {
    outR = sumRoll  / N;
    outP = sumPitch / N;
  }
  return true;
}

// 校準會卡住主迴圈 0.4~2 秒,期間馬達停在最後的轉速、遙控也停不下來 → 武裝中一律拒絕
bool refuseWhenArmed() {
  if (armed) Serial.println("[!] 武裝中,拒絕執行(先撥到 mode 00)");
  return armed;
}

bool calibrateGyroQuick() {
  if (refuseWhenArmed()) return false;
  Serial.println("[*] 快速 gyro 校準 (0.3 秒,請靜止)...");
  isCalibrating = true;
#if ENABLE_CRSF
  crsfSendMode();   // 接下來會卡住,先告訴手把「CAL」
#endif
  float newGx, newGy, newGz, dummy_r, dummy_p;
  if (!sampleIMU(60, false, newGx, newGy, newGz, dummy_r, dummy_p)) {
    Serial.println("[!] 校準失敗:採樣期間有動作或感測器沒回應,保留原 gyro offset");
    isCalibrating = false;
    lastCalFailed = true;
    return false;
  }
  gyroOffsetX = newGx;
  gyroOffsetY = newGy;
  gyroOffsetZ = newGz;
  roll = pitch = yawRate = 0;
  i_roll = i_pitch = i_yaw = 0;
  if (calLoaded) saveCalibration();   // 還沒做過完整校準時不存,免得下次開機把「水平 0°」當成校準過的
  Serial.printf("[*] gyro offset: gx=%.1f gy=%.1f gz=%.1f\n",
                gyroOffsetX, gyroOffsetY, gyroOffsetZ);
  isCalibrating = false;
  lastCalFailed = false;
  return true;
}

bool calibrateFull() {
  if (refuseWhenArmed()) return false;
  Serial.println("[*] 完整校準 (gyro + level, 1.5 秒,放水平面靜止)...");
  isCalibrating = true;
#if ENABLE_CRSF
  crsfSendMode();
#endif
  float newGx, newGy, newGz, newR, newP;
  if (!sampleIMU(300, true, newGx, newGy, newGz, newR, newP)) {
    Serial.println("[!] 校準失敗:採樣期間有動作或感測器沒回應,保留原 offset");
    isCalibrating = false;
    lastCalFailed = true;
    return false;
  }
  if (fabsf(newR) > LEVEL_MAX_DEG || fabsf(newP) > LEVEL_MAX_DEG) {   // 飛機側躺或倒著時按到,不能當成水平
    Serial.printf("[!] 校準失敗:機身歪 R=%.1f° P=%.1f°,放平再做\n", newR, newP);
    isCalibrating = false;
    lastCalFailed = true;
    return false;
  }
  gyroOffsetX = newGx;
  gyroOffsetY = newGy;
  gyroOffsetZ = newGz;
  levelOffsetRoll  = newR;
  levelOffsetPitch = newP;
  roll = pitch = yawRate = 0;
  i_roll = i_pitch = i_yaw = 0;
  saveCalibration();
  calLoaded = true;
  Serial.printf("[*] gyro offset: gx=%.1f gy=%.1f gz=%.1f\n",
                gyroOffsetX, gyroOffsetY, gyroOffsetZ);
  Serial.printf("[*] level offset: R=%.2f° P=%.2f° (寫 NVS)\n",
                levelOffsetRoll, levelOffsetPitch);

#if ENABLE_BMP280
  // 完整校準時順便重設高度基準(把目前高度當 0)
  if (bmp280OK) {
    baseAltitude = bmp.readAltitude(1013.25);
    Serial.printf("[*] 高度基準: %.2f m\n", baseAltitude);
  }
#endif

  isCalibrating = false;
  lastCalFailed = false;
  return true;
}

// 沒有一次成功的校準、或最近一次失敗 → 不可武裝。
// 這顆 MPU6050 不校準時每秒會偏約 5°,飛起來會一直往旁邊倒
bool calBad() { return !calLoaded || lastCalFailed; }

// 舊名相容
void calibrateGyro() { calibrateFull(); }

// ============================================================
// 感測器讀取
// ============================================================
void readGPS() {
  while (Serial2.available()) {
    gps.encode(Serial2.read());
  }
  if (gps.location.isValid() && gps.location.isUpdated()) {
    gps_lat = gps.location.lat();
    gps_lon = gps.location.lng();
    gps_fix = true;
  } else if (gps.location.age() > 5000) {
    // 5 秒沒新資料 → 失效
    gps_fix = false;
  }
  if (gps.satellites.isValid()) {
    gps_sat = gps.satellites.value();
  }
}

#if ENABLE_BMP280
void readBMP280() {
  static unsigned long lastBmpRead = 0;
  // 感測器約 0.5 秒才更新一次(STANDBY_MS_500),每圈讀只是白佔約 1.1ms 的 I²C
  if (!bmp280OK || millis() - lastBmpRead < 250) return;
  lastBmpRead = millis();
  float h = bmp.readAltitude(1013.25);
  altitude_m = h - baseAltitude;   // 相對高度
}
#endif

#if ENABLE_VL53L0X
void readToF() {
  for (int ch = 0; ch < 4; ch++) {
    if (!tofOK[ch]) continue;
    tcaSelect(ch);
    VL53L0X_RangingMeasurementData_t m;
    tofs[ch].rangingTest(&m, false);
    tofDist[ch] = (m.RangeStatus != 4) ? m.RangeMilliMeter : 0;
  }
}

// 避障 helper:三顆前雷射任一 < 1.8m → true
bool tofObstacleDetected() {
  for (int ch = 0; ch < 3; ch++) {                 // CH0/1/2 = 前面三顆
    if (tofOK[ch] && tofDist[ch] > 0 && tofDist[ch] < OBSTACLE_THRESHOLD_MM) return true;
  }
  return false;
}

// 找最 clear 的方向(供 Mode 02 避障旋轉決定):0=中、-1=左、+1=右
int tofClearestDir() {
  uint16_t center = tofOK[0] ? tofDist[0] : 0;
  uint16_t left   = tofOK[1] ? tofDist[1] : 0;
  uint16_t right  = tofOK[2] ? tofDist[2] : 0;
  if (center >= left && center >= right) return  0;
  if (left   >  right)                   return -1;
  return +1;
}

// 底部雷射:接近地面 → 觸發接地降落
bool tofLandingTrigger() {
  return tofOK[3] && tofDist[3] > 0 && tofDist[3] < LANDING_TRIGGER_MM;
}
#endif

void resetData() {
  data.throttle = 0;
  data.pitch = data.roll = data.yaw = 127;
  data.mode  = 0;          // 失聯 → 安全模式
  data.flags = 0;
  data.paramID = 0;
  data.paramVal = 0;
}

void readBattery() {
  int raw = analogRead(PIN_BAT_ADC);
  batteryV = raw * (3.3f / 4095.0f) * BAT_DIVIDER;
}

void buildTelemetry() {
  tele.roll        = (int16_t)(roll * 10);
  tele.pitch       = (int16_t)(pitch * 10);
  tele.yawRate     = (int16_t)(yawRate * 10);
#if ENABLE_BMP280
  tele.altitude_dm = (int16_t)(altitude_m * 10);
#else
  tele.altitude_dm = 0;
#endif
  // bodyYawEst 0~360,clamp 後 ×10 給 int16_t
  float h = bodyYawEst;
  if (h < 0)    h += 360.0f;
  if (h > 360)  h -= 360.0f;
  tele.heading     = (int16_t)(h * 10);

  uint8_t st = 0;
  if (armed)         st |= STATUS_ARMED;
  if (isCalibrating) st |= STATUS_CALIBRATING;
  if (calBad())      st |= STATUS_CAL_FAILED;
  if (gps_fix)       st |= STATUS_GPS_FIX;
  tele.status     = st;

  tele.satCount   = gps_sat;
  tele.lat_e7     = gps_fix ? (int32_t)(gps_lat * 1e7) : 0;
  tele.lon_e7     = gps_fix ? (int32_t)(gps_lon * 1e7) : 0;

  // 目前 PID 回傳(×1000),手把用來開機同步 + 存檔確認
  tele.kp_rp_m = (int16_t)(Kp_rp * 1000);
  tele.ki_rp_m = (int16_t)(Ki_rp * 1000);
  tele.kd_rp_m = (int16_t)(Kd_rp * 1000);
  tele.kp_y_m  = (int16_t)(Kp_y  * 1000);
  tele.ki_y_m  = (int16_t)(Ki_y  * 1000);
}

// 增益的唯一入口(手把、序列埠共用)。負值會越修越歪,NaN 會讓馬達輸出亂掉(可能全速)→ 拒收
void setGain(float& g, float v, const char* name) {
  if (v >= 0 && v <= 30) { g = v; Serial.printf(">> %s=%.3f\n", name, g); }
  else Serial.printf("[!] %s=%.3f 不合理(要 0~30),維持 %.3f\n", name, v, g);
}

void applyCommand() {
  // 封包 ~50Hz 連發,paramID/paramVal 沒變就不重做(避免 Serial 洗版 + 動作重複觸發)
  static byte  lastID  = 0;
  static float lastVal = 0;
  if (data.paramID == lastID && data.paramVal == lastVal) return;
  lastID  = data.paramID;
  lastVal = data.paramVal;

  switch (data.paramID) {
    case 1: setGain(Kp_rp, data.paramVal, "收到 Kp"); break;
    case 2: setGain(Ki_rp, data.paramVal, "收到 Ki"); break;
    case 3: setGain(Kd_rp, data.paramVal, "收到 Kd"); break;
    case 4: setGain(Kp_y, data.paramVal, "收到 Kp_y"); break;
    case 5: setGain(Ki_y, data.paramVal, "收到 Ki_y"); break;
    case 100:
      Serial.println(">> 手把觸發快速校準");
      calibrateGyroQuick();
      break;
    case 101:
      Serial.println(">> 手把觸發完整校準");
      calibrateFull();
      break;
    case 102:
      if (refuseWhenArmed()) break;   // 寫 flash 會卡住控制
      savePIDToNVS();
      Serial.printf(">> PID 已存 NVS: Kp=%.3f Ki=%.3f Kd=%.3f KpY=%.3f KiY=%.3f\n",
                    Kp_rp, Ki_rp, Kd_rp, Kp_y, Ki_y);
      break;
    case 110:   // 語音 demo:輕轉單顆馬達(paramVal % 10 = 馬達編號 1~4)
      if (!armed && data.throttle < 5) {
        demoMotor = ((int)data.paramVal) % 10;
        if (demoMotor < 1 || demoMotor > 4) { demoMotor = 0; break; }
        demoUntil = millis() + 3000;   // 轉 3 秒自動停
        Serial.printf(">> 語音 demo:轉 M%d(3 秒)\n", demoMotor);
      }
      break;
    case 111:   // 語音 demo:停轉
      demoMotor = 0;
      Serial.println(">> 語音 demo:停轉");
      break;
    default: break;
  }
}

// MPU6050 斷線或重置時函式庫不會報錯,數值只會停在最後一筆,PID 會拿著舊姿態一直推馬達。
// 正常的感測器每次讀都有雜訊 → 6 個值連續 100ms 完全沒變就當作故障。
void checkImuAlive() {
  static int16_t last[6] = { 0 };
  static unsigned long lastChange = 0;
  int16_t now[6] = { rawAx, rawAy, rawAz, rawGx, rawGy, rawGz };
  if (memcmp(now, last, sizeof(now)) != 0) {
    memcpy(last, now, sizeof(now));
    lastChange = millis();
    imuOK = true;
  } else if (imuOK && millis() - lastChange > 100) {
    imuOK = false;
    emergencyStop("MPU6050 沒有新資料");   // 這一圈就停,不等下一圈
  }
}

void readAttitude() {
  mpu.getMotion6(&rawAx, &rawAy, &rawAz, &rawGx, &rawGy, &rawGz);
  checkImuAlive();

  float gxCal = rawGx - gyroOffsetX;
  float gyCal = rawGy - gyroOffsetY;
  float gzCal = rawGz - gyroOffsetZ;

  static unsigned long lastT = 0;
  unsigned long now = micros();
  float dt = (now - lastT) / 1000000.0f;
  lastT = now;
  if (dt > 0.05f) dt = 0.05f;   // 迴圈偶爾卡住時取上限(原本改當 0.01,反而少算轉動量)

  // MPU6050 軸對齊修正：pitch 用 -Y、roll 用 +X
  // 並扣除水平基準（解決 MPU6050 沒裝水平）
  float accRoll  = atan2f(rawAx, rawAz) * 57.2958f - levelOffsetRoll;
  float accPitch = atan2f(-rawAy, sqrtf((float)rawAx*rawAx + (float)rawAz*rawAz)) * 57.2958f - levelOffsetPitch;

  float gRoll  = -gyCal / 131.0f;
  float gPitch = -gxCal / 131.0f;
  // 陀螺儀 Z 軸朝上、右手定則:gz 正 = 逆時針(左轉)。取負號才是「正 = 右轉」,
  // 和混控(+yawOut = M2/M3 逆時針槳加速 = 機身右轉)、搖桿(>127 = 右)、羅盤同向。
  // 2026-12-26 前這裡沒有負號 → yaw 是正回饋,越修越歪
  yawRate      = -gzCal / 131.0f;

  float k = dt / ((armed ? ATT_TAU_FLY : ATT_TAU_GND) + dt);   // 用實際 dt 算,迴圈變慢也不會變
  roll  = (1 - k) * (roll  + gRoll  * dt) + k * accRoll;
  pitch = (1 - k) * (pitch + gPitch * dt) + k * accPitch;

  // Yaw 絕對角度估計:有磁力計用 complementary filter 融合(98% gyro 積分 + 2% 磁力計絕對)
  // 沒磁力計就純 gyro 積分,給 Mode 02 GPS 導航算「飛機朝向跟目標方位的差」用
  bodyYawEst += yawRate * dt;
  if (bodyYawEst >= 360.0f) bodyYawEst -= 360.0f;
  if (bodyYawEst < 0.0f)    bodyYawEst += 360.0f;

#if ENABLE_HMC5883
  // 磁力計低頻校正,消除 gyro 漂移
  static unsigned long lastMagRead = 0;
  if (magOK && millis() - lastMagRead > 50) {   // 20 Hz 讀磁力計就夠
    lastMagRead = millis();
    if (magRead()) {
      // complementary filter:2% 用磁力計絕對讀值拉回
      float diff = magHeadingDeg - bodyYawEst;
      // 處理 360 wrap-around 找最短角差
      if (diff > 180.0f)  diff -= 360.0f;
      if (diff < -180.0f) diff += 360.0f;
      bodyYawEst += diff * 0.02f;
      if (bodyYawEst >= 360.0f) bodyYawEst -= 360.0f;
      if (bodyYawEst < 0.0f)    bodyYawEst += 360.0f;
    }
  }
#endif

  // GPS course over ground 校正(飛行中):NEO-6M 移動時直接告訴你「正在朝哪個方向跑」
  // 沒磁力計也能 RTH!地面 hover 時 GPS 速度 < 1km/h 不採用(讀值不準)。
  // 飛行中 GPS course 比磁力計可靠(沒鐵磁干擾、不用校準),權重給高一點(5%)。
  static unsigned long lastGpsCourseRead = 0;
  if (millis() - lastGpsCourseRead > 200) {   // GPS 5 Hz 更新,200ms 一次夠
    lastGpsCourseRead = millis();
    if (gps.course.isValid() && gps.speed.kmph() > 1.0) {
      float gpsCourse = gps.course.deg();   // 0~360°,移動方向(0=北 90=東)
      float diff = gpsCourse - bodyYawEst;
      if (diff > 180.0f)  diff -= 360.0f;
      if (diff < -180.0f) diff += 360.0f;
      bodyYawEst += diff * 0.05f;
      if (bodyYawEst >= 360.0f) bodyYawEst -= 360.0f;
      if (bodyYawEst < 0.0f)    bodyYawEst += 360.0f;
    }
  }

  // ============================================================
  // 飛行中 hover 自動校準 levelOffset
  // 偵測「穩定 hover」狀態,慢慢調 levelOffset 讓 hover 姿態趨近 0°
  // 這比地面 calfull 準很多 — 直接學「飛機真實飛行時的水平」
  // ============================================================
  static unsigned long stableSinceMs = 0;
  static bool          stableActive  = false;

  // 1. 偵測穩定條件
  bool throttleHover = (data.throttle > 130 && data.throttle < 200);   // hover 油門範圍
  bool yawIdle       = (fabsf(yawRate) < 5.0f);                        // 沒在轉
  bool noRotate      = (fabsf(gRoll) < 5.0f && fabsf(gPitch) < 5.0f);  // 沒在傾斜變化
  // 加速度向量大小 ≈ 1G(沒加速):MPU6050 ±2G 模式下 1G ≈ 16384
  float accMag = sqrtf((float)rawAx*rawAx + (float)rawAy*rawAy + (float)rawAz*rawAz);
  bool gravityOnly = (accMag > 15000 && accMag < 17500);   // ±7% 容差

  if (armed && throttleHover && yawIdle && noRotate && gravityOnly) {
    if (!stableActive) {
      stableActive  = true;
      stableSinceMs = millis();
    }
    if (millis() - stableSinceMs > 3000) {
      // 持續穩定 > 3 秒:慢慢調 levelOffset,每秒朝當前讀值靠近 1%(大約 100 秒 sync)
      // 太快會跟 PID 自穩衝突,太慢使用者察覺不到效果
      // 乘 dt:原本寫死「每圈 0.0002」是以 50Hz 算的,250Hz 下會快 5 倍
      levelOffsetRoll  += roll  * 0.01f * dt;
      levelOffsetPitch += pitch * 0.01f * dt;
    }
  } else {
    stableActive  = false;
  }
}

#if ENABLE_CRSF
// ELRS 頻道(172~1811,中間 992)→ 現有的 Signal,後面的控制程式都不用改:
//   1 roll(大=右) 2 pitch(大=前推=機頭朝下) 3 油門 4 yaw(大=右轉) 5 解鎖 6 SW_A 7 SW_B 8 完整校準
// 頻道 2 照市售遙控器的習慣,和 Signal.pitch(小=機頭朝下)相反,所以收進來要反一次
void recvData() {
  for (int n = Serial1.available(); n > 0; n--) {
    switch (crsf.feed(Serial1.read())) {
      case CRSF_LINK_STATS:
        if (crsf.len() < 10) break;
        crsfLQ = crsf.payload()[2];
        // 品質 0 = 斷線。lastRxTime 歸零:之後要重新收到頻道封包才算連上
        if (crsfLQ == 0) { lastRxTime = 0; failsafe(); }
        break;
      case CRSF_CHANNELS: {
        if (crsf.len() < 22 || crsfLQ == 0) break;   // 斷線後還在送的是舊的搖桿值,不採用
        uint16_t ch[16];
        crsfUnpackChannels(crsf.payload(), ch);
        data.roll     = crsfToByte(ch[0]);
        data.pitch    = crsfToByteReversed(ch[1]);
        data.throttle = crsfToByte(ch[2]);
        data.yaw      = crsfToByte(ch[3]);
        crsfArm       = crsfSwitchOn(ch[4]);
        data.mode     = crsfSwitch3(ch[5]) * 10 + crsfSwitch3(ch[6]);
        data.flags    = crsfSwitchOn(ch[7]) ? 1 : 0;
        if (data.mode != 0)            crsfZeroFrames = 0;
        else if (crsfZeroFrames < 255) crsfZeroFrames++;
        lastRxTime = millis();
        break;
      }
    }
  }
}

// 送得下才送,絕不等待(硬體 FIFO 有 128 bytes,一個訊框最多 26)
void crsfSend(const uint8_t* f, size_t n) {
  if (Serial1.availableForWrite() >= (int)n) Serial1.write(f, n);
}

void crsfSendMode() {
  char s[14];
  if (isCalibrating)        strcpy(s, "CAL");
  else if (!imuOK)          strcpy(s, "IMU ERR");
  else if (armed)           snprintf(s, sizeof(s), "ARM %02d", data.mode);
  else if (calBad())        strcpy(s, "CALFAIL");
  else if (!safetyReleased) strcpy(s, "LOCK");
  else                      snprintf(s, sizeof(s), "DISARM %02d", data.mode);
  uint8_t f[CRSF_MAX_FRAME];
  crsfSend(f, crsfEncodeFlightMode(f, s));
}

// 姿態 10Hz,飛行模式 / GPS / 高度各 2Hz。每圈最多送一個,沒有的資料不送
void crsfTelemetry() {
  static unsigned long tAtt = 0, tMode = 0, tGps = 0, tBaro = 0;
  unsigned long now = millis();
  uint8_t f[CRSF_MAX_FRAME];
  if (now - tAtt >= 100) {
    tAtt = now;
    crsfSend(f, crsfEncodeAttitude(f, pitch, roll, bodyYawEst));
  } else if (now - tMode >= 500) {
    tMode = now;
    crsfSendMode();
  } else if (gps_fix && now - tGps >= 500) {
    tGps = now;
    crsfSend(f, crsfEncodeGps(f, gps_lat, gps_lon, gps.speed.kmph(), gps.course.deg(), gps.altitude.meters(), gps_sat));
  }
#if ENABLE_BMP280
  else if (bmp280OK && now - tBaro >= 500) {
    tBaro = now;
    crsfSend(f, crsfEncodeBaro(f, altitude_m));
  }
#endif
}
#else
void recvData() {
  // nRF24 的接收 FIFO 最多 3 包。不能用 while:模組掉電時 SPI 讀回全 0,available() 永遠為真,
  // 程式會卡死在這裡,馬達停在最後的轉速,failsafe 也輪不到
  for (int i = 0; i < 3 && radio.available(); i++) {
    // 長度不對(手把韌體版本不合,或模組沒回應)→ 丟掉,不當成有訊號
    if (radio.getDynamicPayloadSize() != sizeof(Signal)) { radio.flush_rx(); continue; }
    // 收指令前先把遙測排進 ACK，等地面下次 write 過來就一起回傳
    buildTelemetry();
    radio.writeAckPayload(1, &tele, sizeof(tele));
    radio.read(&data, sizeof(Signal));
    lastRxTime = millis();
    applyCommand();   // paramID 0 也要進去:清掉去重紀錄,手把重開後送同一個指令才收得到
  }
}
#endif

// 1 秒內真的收過手把封包。失聯時 resetData() 會把 mode 填成 0,那不是「使用者撥到 00」
bool linkAlive() { return lastRxTime != 0 && millis() - lastRxTime <= 1000; }

void failsafe() {
  if (!linkAlive()) {
    emergencyStop("失聯");
    resetData();
    i_roll = i_pitch = i_yaw = 0;
#if ENABLE_CRSF
    crsfArm = false;
    crsfZeroFrames = 0;
#endif
  }
}

// 可飛模式白名單。其他 mode 一律拒武裝。
// 2026-06-12 加 mode 10(語音):手把端把語音 action 轉成虛擬搖桿值,
// 對飛機來說跟 mode 01 完全相同(收 throttle/pitch/roll/yaw 跑 PID),
// 所有安全機制(failsafe / 油門武裝 / 校準)原封不動。
// 未來:Mode 02(GPS)、11(PC)實作後再加。
inline bool modeFlyable(byte m) { return m == 1 || m == 10; }

void disarm() {
  if (armed) {
    armed = false; i_roll = i_pitch = i_yaw = 0;
    writeMotors();   // 先停馬達再寫 NVS(寫 flash 會卡住)
    disableLoopWDT();
    // 降落 / 失聯 disarm:把 hover 飛行中學到的 levelOffset 寫 NVS,下次開機免重新校準
    saveCalibration();
    Serial.printf(">> disarm,levelOffset 已存 NVS(R=%+.2f P=%+.2f)\n",
                  levelOffsetRoll, levelOffsetPitch);
  }
}

// 不是使用者自己停的(失聯、感測器故障、翻倒)→ 停馬達 + 上鎖。
// 要再撥一次 00 才能武裝:飛機掉在地上、人走過去撿時,訊號恢復不可以自己又武裝
void emergencyStop(const char* why) {
  bool was = armed;
  disarm();
  if (was) Serial.printf("[!] %s → 停馬達、上鎖,撥回 00 才能再武裝\n", why);
  safetyReleased = false;
}

void checkArm() {
  // 手把真的送來 mode 0（校準/安全）一次 → 解除開機 LOCK
  // (要看 linkAlive:沒連線時 mode 也是 0,原本一開機就自動解鎖,LOCK 等於沒作用)
#if ENABLE_CRSF
  // ELRS 的開關是輪流傳的,剛連上時還沒收到的開關可能是預設值、看起來像 00 → 連續 20 包才算
  if (crsfZeroFrames >= CRSF_UNLOCK_FRAMES && linkAlive()) safetyReleased = true;
  if (!crsfArm) { disarm(); return; }   // 頻道 5 鎖定 → 這一圈就停馬達
#else
  if (data.mode == 0 && linkAlive()) safetyReleased = true;
#endif

  bool tipped = fabsf(roll) > TIPOVER_DEG || fabsf(pitch) > TIPOVER_DEG;
  if (armed && tipped) emergencyStop("翻倒(傾斜超過 60°)");

  // 未解鎖 / 安全模式 / 非可飛模式 / 感測器故障 / 沒校準好 / 倒著 / ESC 校準中 → 強制 disarm
  if (!safetyReleased || data.mode == 0 || !modeFlyable(data.mode) || !imuOK || calBad() || tipped || escCalActive) {
    disarm();
    return;
  }

  // 已解鎖 + 可飛模式 + 油門在底 → arm
  if (!armed && data.throttle < 20) {
    armed = true;
    enableLoopWDT();   // 武裝中程式當掉超過 1 秒 → 重開機,ESC 收不到訊號就停(平常不開:校準會卡 2~10 秒)
    demoMotor = 0;   // 語音 demo 剩下的秒數作廢,免得 disarm 後又轉起來
  }
}

// 校準觸發:
//   1. 進 mode 0 的瞬間(從非 0 → 0)+ disarmed + 油門 0 → 自動「快速 gyro」
//   2. flags bit0 邊緣(0→1)+ disarmed + 油門 0 + mode 0 → 觸發「完整校準」
void checkCalibrationTrigger() {
  static byte lastMode = 0xFF;
  static byte lastCalFlag = 0;
  if (!linkAlive()) return;   // 失聯時的 mode 0 是程式自己填的,不要在掉落中校準

  // 1. 進 mode 0 那一瞬間 → 自動快速 gyro
  if (data.mode == 0 && lastMode != 0 &&
      !armed && data.throttle < 5) {
    Serial.println("\n[!] 進 mode 0 觸發快速 gyro 校準");
    calibrateGyroQuick();
  }

  // 2. flags bit0 邊緣 → 完整校準
  byte calFlag = data.flags & 0x01;
  if (!armed && data.mode == 0 && data.throttle < 5 &&
      lastCalFlag == 0 && calFlag == 1) {
    Serial.println("\n[!] flags bit0 觸發完整校準");
    calibrateFull();
  }

  lastMode = data.mode;
  lastCalFlag = calFlag;
}

void pidControl() {
  static unsigned long lastT = 0;
  unsigned long now = micros();
  float dt = (now - lastT) / 1000000.0f;
  lastT = now;
  if (dt > 0.05f) dt = 0.05f;

  if (!armed || data.throttle < 20) {
    i_roll = i_pitch = i_yaw = 0;
    rollOut = pitchOut = yawOut = 0;
    return;
  }

  float rollSet    = (data.roll  - 127) * (MAX_ANGLE   / 127.0f);
  float pitchSet   = (data.pitch - 127) * (MAX_ANGLE   / 127.0f);
  float yawRateSet = (data.yaw   - 127) * (MAX_YAWRATE / 127.0f);

  // 軸對齊：D 項要用 drone 框架的角速度
  float gxRate = -(rawGy - gyroOffsetY) / 131.0f;   // roll rate
  float gyRate = -(rawGx - gyroOffsetX) / 131.0f;   // pitch rate

  // Roll
  float errR = rollSet - roll;
  i_roll += Ki_rp * errR * dt;
  i_roll  = constrain(i_roll, -I_LIMIT, I_LIMIT);
  rollOut = Kp_rp * errR + i_roll - Kd_rp * gxRate;

  // Pitch
  float errP = pitchSet - pitch;
  i_pitch += Ki_rp * errP * dt;
  i_pitch  = constrain(i_pitch, -I_LIMIT, I_LIMIT);
  pitchOut = Kp_rp * errP + i_pitch - Kd_rp * gyRate;

  // Yaw（角速度，無 D）
  float errY = yawRateSet - yawRate;
  i_yaw += Ki_y * errY * dt;
  i_yaw  = constrain(i_yaw, -I_LIMIT, I_LIMIT);
  yawOut = Kp_y * errY + i_yaw;
}

void writeMotors() {
  // ESC 油門行程校準進行中:由 esccal/esccalmin 指令獨佔 ESC 輸出,主迴圈不碰
  if (escCalActive) return;

  if (!armed) {
    // 語音 demo:未武裝時轉指定那顆,時間到自動停
    if (demoMotor >= 1 && demoMotor <= 4 && millis() < demoUntil) {
      esc1.writeMicroseconds(demoMotor == 1 ? DEMO_SPIN_PWM : 1000);
      esc2.writeMicroseconds(demoMotor == 2 ? DEMO_SPIN_PWM : 1000);
      esc3.writeMicroseconds(demoMotor == 3 ? DEMO_SPIN_PWM : 1000);
      esc4.writeMicroseconds(demoMotor == 4 ? DEMO_SPIN_PWM : 1000);
      return;
    }
    demoMotor = 0;
    esc1.writeMicroseconds(1000);
    esc2.writeMicroseconds(1000);
    esc3.writeMicroseconds(1000);
    esc4.writeMicroseconds(1000);
    return;
  }

  int baseT = map(data.throttle, 0, 255, 1000, 2000);
  if (baseT > THROTTLE_MAX_US) baseT = THROTTLE_MAX_US;
  int minT = data.throttle < 20 ? 1000 : MOTOR_MIN_US;   // 油門收底 = 停,和 pidControl() 的門檻一致

  // X 型混控
  int m1 = baseT + pitchOut + rollOut - yawOut;
  int m2 = baseT + pitchOut - rollOut + yawOut;
  int m3 = baseT - pitchOut + rollOut + yawOut;
  int m4 = baseT - pitchOut - rollOut - yawOut;

  m1 = constrain(m1, minT, 2000);
  m2 = constrain(m2, minT, 2000);
  m3 = constrain(m3, minT, 2000);
  m4 = constrain(m4, minT, 2000);

  esc1.writeMicroseconds(m1);
  esc2.writeMicroseconds(m2);
  esc3.writeMicroseconds(m3);
  esc4.writeMicroseconds(m4);
}

void parseSerial() {
  // 不用 readStringUntil():沒收到換行時它會等 1 秒,這 1 秒馬達停在最後的轉速
  static String line;
  static unsigned long lastCharMs = 0;
  bool gotLine = false;
  while (!gotLine && Serial.available()) {
    char c = Serial.read();
    lastCharMs = millis();
    if (c == '\n') gotLine = true;
    else if (line.length() < 80) line += c;
  }
  // 序列埠視窗設「沒有行結尾」時:停 1 秒沒新字也算一行
  if (!gotLine && (line.length() == 0 || millis() - lastCharMs < 1000)) return;
  String s = line;
  line = "";
  s.trim();
  if (s.length() == 0) return;

  // 會卡住迴圈、直接碰馬達、或瞬間改掉姿態基準的指令,武裝中一律拒絕
  if ((s.startsWith("cal") || s.startsWith("esccal") || s == "magcal") && refuseWhenArmed()) return;

  if (s.startsWith("kp ")) {
    setGain(Kp_rp, s.substring(3).toFloat(), "Kp_rp");
  } else if (s.startsWith("ki ")) {
    setGain(Ki_rp, s.substring(3).toFloat(), "Ki_rp");
  } else if (s.startsWith("kd ")) {
    setGain(Kd_rp, s.substring(3).toFloat(), "Kd_rp");
  } else if (s.startsWith("ypp ")) {
    setGain(Kp_y, s.substring(4).toFloat(), "Kp_y");
  } else if (s.startsWith("yi ")) {
    setGain(Ki_y, s.substring(3).toFloat(), "Ki_y");
  } else if (s == "p") {
    Serial.printf(">> RP: Kp=%.3f Ki=%.3f Kd=%.3f | Yaw: Kp=%.3f Ki=%.3f\n",
                  Kp_rp, Ki_rp, Kd_rp, Kp_y, Ki_y);
  } else if (s == "cal") {
    calibrateGyroQuick();
  } else if (s == "calfull") {
    calibrateFull();
  } else if (s == "calload") {
    if (loadCalibration()) {
      calLoaded = true;
      Serial.printf("[*] 從 NVS 載入 OK: gyro(%.1f,%.1f,%.1f) level(%.2f°,%.2f°)\n",
                    gyroOffsetX, gyroOffsetY, gyroOffsetZ,
                    levelOffsetRoll, levelOffsetPitch);
    } else {
      Serial.println("[!] NVS 無校準資料");
    }
  } else if (s == "calclear") {
    clearCalibration();
    Serial.println("[!] IMU 校準已清,offset 歸 0(PID 和磁力計校準保留)");
  } else if (s == "esccal") {
    // SimonK ESC 油門行程校準 — 步驟 1:輸出滿油門
    // ⚠️ 一定要先拔掉所有螺旋槳!此時飛行電池『還沒插』,FC 用 USB 供電。
    escCalActive = true;
    esc1.writeMicroseconds(2000);
    esc2.writeMicroseconds(2000);
    esc3.writeMicroseconds(2000);
    esc4.writeMicroseconds(2000);
    Serial.println(">> ====== ESC 校準:步驟 1/2 滿油門 ======");
    Serial.println(">> ⚠️ 確認螺旋槳已全部拔掉!");
    Serial.println(">> 現在『插上飛行電池』→ ESC 會嗶幾聲(記住最高油門點)");
    Serial.println(">> 聽到嗶聲後,送指令  esccalmin  進入步驟 2");
    Serial.println(">> ⚠️ 這段期間手把停不了馬達!馬達若轉起來,立刻送 esccalmin 或拔電池");
  } else if (s == "esccalmin") {
    // 步驟 2:輸出最低油門 → ESC 記住最低點 + 入彈
    esc1.writeMicroseconds(1000);
    esc2.writeMicroseconds(1000);
    esc3.writeMicroseconds(1000);
    esc4.writeMicroseconds(1000);
    delay(500);
    escCalActive = false;   // 解除獨佔:此後 !armed → 主迴圈持續送 1000(停),安全
    Serial.println(">> ====== ESC 校準:步驟 2/2 最低油門 ======");
    Serial.println(">> ESC 會再嗶(確認最低點)→ 接著入彈長嗶 → 校準完成");
    Serial.println(">> 拔掉飛行電池即可。四顆 ESC 行程已對齊。");
  } else if (s == "gps") {
    if (gps_fix) {
      Serial.printf(">> GPS: lat=%.7f lon=%.7f sat=%d age=%lums\n",
                    gps_lat, gps_lon, gps_sat, (unsigned long)gps.location.age());
    } else {
      Serial.printf(">> GPS: no fix, sat=%d (NEO-6M 冷啟動 30~120 秒,天線朝天)\n",
                    gps_sat);
    }
  } else if (s.startsWith("wp ")) {
    // 格式:wp <lat> <lon> <alt>(空白分隔)
    String args = s.substring(3);
    int sp1 = args.indexOf(' ');
    int sp2 = args.indexOf(' ', sp1 + 1);
    if (sp1 > 0 && sp2 > 0) {
      targetWP.lat = args.substring(0, sp1).toDouble();
      targetWP.lon = args.substring(sp1 + 1, sp2).toDouble();
      targetWP.alt = args.substring(sp2 + 1).toFloat();
      targetWP.active = true;
      navState = NAV_IDLE;   // 重置狀態機,下次 navigateMode02 進 CRUISE
      Serial.printf(">> 目標 WP 已設:(%.7f, %.7f, alt=%.1fm)\n",
                    targetWP.lat, targetWP.lon, targetWP.alt);
    } else {
      Serial.println(">> 用法:wp <lat> <lon> <alt>  例:wp 25.0331 121.5654 10");
    }
  } else if (s == "wpclear") {
    targetWP.active = false;
    navState = NAV_IDLE;
    Serial.println(">> 目標 WP 清掉");
  } else if (s == "wpinfo") {
    if (!targetWP.active) {
      Serial.println(">> 沒設 WP(用 'wp <lat> <lon> <alt>' 設)");
    } else if (!gps_fix) {
      Serial.printf(">> WP=(%.7f, %.7f, %.1fm),但 GPS 沒鎖 → 無法算距離\n",
                    targetWP.lat, targetWP.lon, targetWP.alt);
    } else {
      Serial.printf(">> WP=(%.7f, %.7f, %.1fm) | 距離 %.1fm | 方位 %.1f° | yaw估計 %.1f° | nav %s\n",
                    targetWP.lat, targetWP.lon, targetWP.alt,
                    distance_to_target, bearing_to_target, bodyYawEst,
                    navStateName(navState));
    }
  } else if (s == "homenow") {
    if (gps_fix) {
      homeWP.lat = gps_lat;
      homeWP.lon = gps_lon;
      homeWP.alt = 0;
      homeWP.active = true;
      Serial.printf(">> Home 記在當前位置:(%.7f, %.7f)\n", homeWP.lat, homeWP.lon);
    } else {
      Serial.println(">> GPS 沒鎖,沒辦法記 home");
    }
  } else if (s == "home") {
    if (homeWP.active) {
      Serial.printf(">> Home:(%.7f, %.7f)\n", homeWP.lat, homeWP.lon);
    } else {
      Serial.println(">> Home 還沒記(用 'homenow' 記當前位置)");
    }
  } else if (s == "yawreset") {
    bodyYawEst = 0;
    Serial.println(">> bodyYawEst 重置為 0(假設現在機頭朝北)");
#if ENABLE_HMC5883
  } else if (s == "magshow") {
    if (!magOK) { Serial.println(">> 磁力計未偵測到"); }
    else {
      magRead();
      Serial.printf(">> mag heading = %.1f° (offset X=%.0f Y=%.0f Z=%.0f)\n",
                    magHeadingDeg, magOffsetX, magOffsetY, magOffsetZ);
    }
  } else if (s == "magcal") {
    if (!magOK) { Serial.println(">> 磁力計未偵測到"); }
    else {
      Serial.println(">> 磁力計校準開始 10 秒,把飛機平放繞 360° 轉 2 圈...");
      float xMin = 32767, xMax = -32768;
      float yMin = 32767, yMax = -32768;
      unsigned long endMs = millis() + 10000;
      int samples = 0;
      while (millis() < endMs) {
        // 用 magRead() 直接讀(內部處理三種晶片差異)
        if (magRead()) {
          // magRead 不直接回 raw,改成自己讀:
          // 但簡單做法用 magHeadingDeg 反推不準,直接借 magRead 的 mx/my 計算
          // 改成:重新走一次 register 讀
          int16_t mx = 0, my = 0;
          uint8_t startReg = (magChip == MAG_HMC5883L) ? 0x03
                           : (magChip == MAG_QMC5883P) ? 0x01 : 0x00;
          Wire.beginTransmission(magAddr); Wire.write(startReg);
          if (Wire.endTransmission(false) == 0) {
            Wire.requestFrom(magAddr, (uint8_t)6);
            if (Wire.available() >= 6) {
              if (magChip == MAG_HMC5883L) {
                mx = (Wire.read() << 8) | Wire.read();
                Wire.read(); Wire.read();   // skip Z
                my = (Wire.read() << 8) | Wire.read();
              } else {
                mx = Wire.read() | (Wire.read() << 8);
                my = Wire.read() | (Wire.read() << 8);
                Wire.read(); Wire.read();   // skip Z
              }
              if (mx < xMin) xMin = mx; if (mx > xMax) xMax = mx;
              if (my < yMin) yMin = my; if (my > yMax) yMax = my;
              samples++;
            }
          }
        }
        delay(50);
      }
      // 地磁水平分量在三種晶片上轉一圈的擺幅都 > 700,不到 300 = 沒轉滿一圈或讀取失敗
      if (samples < 100 || xMax - xMin < 300 || yMax - yMin < 300) {
        Serial.printf("[!] 磁力計校準失敗(%d samples),沒轉滿一圈或讀取失敗,保留原 offset\n", samples);
      } else {
        magOffsetX = (xMin + xMax) / 2.0f;
        magOffsetY = (yMin + yMax) / 2.0f;
        saveMagCal();
        Serial.printf(">> 校準完成,%d samples,offset X=%.0f Y=%.0f(寫 NVS)\n", samples, magOffsetX, magOffsetY);
      }
    }
#endif
  } else {
    Serial.println(">> 指令:kp/ki/kd/ypp/yi <值>、p、cal、calfull、calload、calclear、gps、");
    Serial.println(">>      esccal → esccalmin(ESC 油門行程校準,先拔槳!)");
    Serial.println(">>      wp <lat> <lon> <alt>、wpclear、wpinfo、homenow、home、yawreset");
#if ENABLE_HMC5883
    Serial.println(">>      magcal、magshow");
#endif
  }
}

void debugPrint() {
  // 2026-06-07 debug 階段 200ms → 1000ms,Serial 不要跑太快,看得到 reset 前訊息
  if (millis() - lastDbgTime < 1000) return;
  lastDbgTime = millis();

  // 實測迴圈率:驗證 250Hz 節拍有沒有跟上。
  // 明顯低於 250 = 某個工作吃掉太多時間(超過 4000us 預算)。
  unsigned long nowMs  = millis();
  float         loopHz = (nowMs > lastHzTime) ? loopCount * 1000.0f / (nowMs - lastHzTime) : 0;
  loopCount  = 0;
  lastHzTime = nowMs;

  // imu / cal / lock 三個都要是 1 才能武裝
  Serial.printf("%3.0fHz | R%6.1f P%6.1f Yr%6.1f | M%02d imu%d cal%d lock%d arm%d Thr%3d | Bat%.2fV | GPS sat%d %s",
                loopHz, roll, pitch, yawRate,
                data.mode, imuOK, !calBad(), safetyReleased, armed, data.throttle, batteryV,
                gps_sat, gps_fix ? "FIX" : "---");

#if ENABLE_CRSF
  Serial.printf(" | LQ%d SW%d", crsfLQ, crsfArm);
#endif

#if ENABLE_BMP280
  if (bmp280OK) Serial.printf(" | Alt %.2fm", altitude_m);
#endif

#if ENABLE_VL53L0X
  Serial.printf(" | ToF C%4d L%4d R%4d D%4d mm",
                tofDist[0], tofDist[1], tofDist[2], tofDist[3]);
#endif

  // Mode 02 GPS 導航狀態(有目標才印)
  if (targetWP.active) {
    Serial.printf(" | NAV %s d=%.1fm brg=%.0f° yawEst=%.0f° navR=%+.1f navP=%+.1f",
                  navStateName(navState), distance_to_target, bearing_to_target,
                  bodyYawEst, navRollSet, navPitchSet);
  }

  Serial.printf(" | PID r%+5.0f p%+5.0f y%+5.0f\n",
                rollOut, pitchOut, yawOut);
}

// ============================================================
// 感測器初始化
// ============================================================
#if ENABLE_BMP280
void initBMP280() {
  if (bmp.begin(ADDR_BMP280)) {
    bmp.setSampling(Adafruit_BMP280::MODE_NORMAL,
                    Adafruit_BMP280::SAMPLING_X2,
                    Adafruit_BMP280::SAMPLING_X16,
                    Adafruit_BMP280::FILTER_X16,
                    Adafruit_BMP280::STANDBY_MS_500);
    bmp280OK = true;
    delay(100);
    baseAltitude = bmp.readAltitude(1013.25);
    Serial.printf("[+] BMP280: OK,baseAltitude=%.2fm\n", baseAltitude);
  } else {
    Serial.println("[!] BMP280: FAIL");
  }
}
#endif

#if ENABLE_VL53L0X
// 4 顆 VL53L0X 透過 TCA9548A I²C 多工器(避免位址衝突)
// CH0 = 前中、CH1 = 前左、CH2 = 前右、CH3 = 底部(降落輔助)
const char* TOF_NAMES[4] = { "前中", "前左", "前右", "底部" };

void initToF() {
  for (int ch = 0; ch < 4; ch++) {
    tcaSelect(ch);
    delay(50);
    if (tofs[ch].begin(0x29)) {
      tofOK[ch] = true;
      Serial.printf("[+] VL53L0X #%d (%s): OK\n", ch, TOF_NAMES[ch]);
    } else {
      tofOK[ch] = false;
      Serial.printf("[!] VL53L0X #%d (%s): FAIL\n", ch, TOF_NAMES[ch]);
    }
  }
}

// 讀單顆 VL53L0X 距離(mm)。回 -1 = 超出範圍或讀失敗
int16_t tofRead(uint8_t ch) {
  if (ch > 3 || !tofOK[ch]) return -1;
  tcaSelect(ch);
  VL53L0X_RangingMeasurementData_t m;
  tofs[ch].rangingTest(&m, false);
  if (m.RangeStatus != 4) return m.RangeMilliMeter;
  return -1;
}
#endif

void setup() {
  Serial.setTxBufferSize(1024);   // 預設沒有緩衝:每秒那行除錯超過 128 bytes,會卡住主迴圈好幾 ms
  Serial.begin(115200);
  delay(500);
  Serial.println("\n=== Drone_FC_Full (最終版) ===");

  Wire.begin(PIN_SDA, PIN_SCL);
  Wire.setClock(100000);   // 2026-06-07 從 400k 降到 100k:I²C 主幹有 30cm 杜邦,長線材保險
  Wire.setTimeOut(10);     // 預設 50ms:線鬆掉時每次讀取都卡 50ms,停馬達會慢半拍(正常一次最多 1.6ms)
  Serial.println("[1] I2C ready (100 kHz)");

  Serial2.begin(9600, SERIAL_8N1, PIN_GPS_RX, PIN_GPS_TX);
  Serial.println("[1b] GPS UART2 @ 9600 啟動 (NEO-6M 冷啟動 30~120 秒)");

  mpu.initialize();
  mpu.setDLPFMode(MPU6050_DLPF_BW_42);   // 晶片內建 42Hz 低通:不開的話馬達震動會被算成傾斜
  Serial.print("[2] MPU6050: ");
  Serial.println(mpu.testConnection() ? "OK" : "FAIL");

#if ENABLE_BMP280
  initBMP280();
#endif

#if ENABLE_VL53L0X
  initToF();
#endif

#if ENABLE_HMC5883
  if (magDetect()) {
    magOK = true;
    const char* chipName = "?";
    switch (magChip) {
      case MAG_HMC5883L:  chipName = "HMC5883L"; break;
      case MAG_QMC5883:   chipName = "QMC5883"; break;
      case MAG_QMC5883P:  chipName = "QMC5883P"; break;
      default: break;
    }
    loadMagCal();
    Serial.printf("[*] 磁力計 OK,位址 0x%02X(%s),offset X=%.0f Y=%.0f%s\n",
                  magAddr, chipName, magOffsetX, magOffsetY,
                  (magOffsetX == 0 && magOffsetY == 0) ? ",記得執行 magcal 校準" : "(NVS)");
  } else {
    Serial.println("[!] 磁力計沒偵測到,Mode 02 仍可飛但 yaw 會漂");
  }
#endif

  // PID 從 NVS 載入(手把調過會留著);沒存過就用程式預設值
  loadPIDFromNVS();
  Serial.printf("[*] PID 從 NVS: Kp=%.3f Ki=%.3f Kd=%.3f KpY=%.3f KiY=%.3f\n",
                Kp_rp, Ki_rp, Kd_rp, Kp_y, Ki_y);

  // 校準:先試 NVS 載入,沒有再做首次完整校準
  if (loadCalibration()) {
    calLoaded = true;
    Serial.println("[*] 從 NVS 載入校準資料:");
    Serial.printf("    gyro: gx=%.1f gy=%.1f gz=%.1f\n",
                  gyroOffsetX, gyroOffsetY, gyroOffsetZ);
    Serial.printf("    level: R=%.2f° P=%.2f°\n",
                  levelOffsetRoll, levelOffsetPitch);
    // 開機 quick gyro 重校(修正溫度漂移),level 用 NVS 那筆
    calibrateGyroQuick();
  } else {
    Serial.println("[!] NVS 無校準資料,做首次完整校準");
    calibrateFull();
  }

  // 2026-09-07 ESC 更新率 50Hz → 250Hz。必須在 attach() 之前呼叫才有效。
  // ⚠️ 改過更新率後,ESC 油門行程校準要重做(esccal → esccalmin)。
  esc1.setPeriodHertz(ESC_HZ);
  esc2.setPeriodHertz(ESC_HZ);
  esc3.setPeriodHertz(ESC_HZ);
  esc4.setPeriodHertz(ESC_HZ);
  esc1.attach(PIN_ESC1, 1000, 2000);
  esc2.attach(PIN_ESC2, 1000, 2000);
  esc3.attach(PIN_ESC3, 1000, 2000);
  esc4.attach(PIN_ESC4, 1000, 2000);
  esc1.writeMicroseconds(1000);
  esc2.writeMicroseconds(1000);
  esc3.writeMicroseconds(1000);
  esc4.writeMicroseconds(1000);
  Serial.println("[3] ESC 初始化 1000µs");
  delay(2000);

  pinMode(PIN_BAT_ADC, INPUT);

#if ENABLE_CRSF
  Serial1.begin(CRSF_BAUD, SERIAL_8N1, PIN_CRSF_RX, PIN_CRSF_TX);
  Serial.println("[4] ELRS(CRSF)UART1 @ 420000 啟動,nRF24 停用");
#else
  Serial.print("[3.5] NRF24 radio.begin() ... ");
  bool nrfOK = radio.begin();
  Serial.println(nrfOK ? "OK" : "FAIL");
  Serial.printf("[3.5] NRF24 chip connected: %s\n",
                radio.isChipConnected() ? "YES" : "NO ⚠️ 模組沒回應 SPI");
  if (!nrfOK || !radio.isChipConnected()) {
    Serial.println("[!] NRF24 init 失敗,通常是:");
    Serial.println("    1. 100µF 電容沒焊 / 焊接點冷焊");
    Serial.println("    2. CE/CSN/SCK/MISO/MOSI 接線錯");
    Serial.println("    3. NRF24 模組壞了");
    Serial.println("    4. 3V3 軌電壓不夠(量量看)");
  }
  radio.openReadingPipe(1, PIPE_IN);
  radio.setChannel(NRF_CHANNEL);
  radio.setAutoAck(true);          // 雙向必須 true
  radio.enableAckPayload();        // 開啟 ACK 回傳遙測
  radio.setDataRate(RF24_250KBPS);
  // PA_MIN(2026-06-09):兩邊都用最低,先驗對通邏輯,飛實機加電容後再升 PA
  radio.setPALevel(RF24_PA_MIN);
  radio.startListening();
  Serial.println("[4] NRF24 listening（雙向 ACK 遙測已開）");
#endif

  Serial.printf("[5] PID: Kp=%.2f Ki=%.3f Kd=%.2f | Yaw Kp=%.2f Ki=%.3f\n",
                Kp_rp, Ki_rp, Kd_rp, Kp_y, Ki_y);

  esp_task_wdt_config_t wdt = { 1000, 1 << 0, true };   // 1 秒(預設 5 秒)、照舊看核心 0、超時就重開機
  esp_task_wdt_reconfigure(&wdt);

  resetData();
  lastHzTime = millis();   // 迴圈率基準點:setup 的校準阻塞不算進第一筆讀數
  Serial.println("=== Ready (LOCKED：先把模式開關切到 00 解鎖) ===\n");
}

void loop() {
  // ---- 250Hz 節拍鎖(2026-09-07 加)----
  // 迴圈順序刻意完全不動:writeMotors() 本來就排在 debugPrint()/parseSerial() 前面,
  // 那些慢工作只佔用「下一輪開始前」的空檔,由這個閘門吸收掉。
  // 單輪超時(例如校準阻塞 1.5 秒)時 while 條件立刻為假 → 自動追上,不會卡死。
  // unsigned 減法對 micros() 的 71 分鐘溢位也是正確的。
  static unsigned long loopTimer = 0;
  while (micros() - loopTimer < LOOP_US);
  loopTimer = micros();
  loopCount++;

  recvData();
  failsafe();
  checkArm();
  checkCalibrationTrigger();
  readAttitude();
  readBattery();
  readGPS();
#if ENABLE_BMP280
  readBMP280();
#endif
#if ENABLE_VL53L0X
  readToF();
#endif
  // Mode 02 GPS 導航(只計算 + 印,沒送進 PID,飛機不會自動飛)
  // 未來啟用時:在 pidControl 裡偵測 mode==2 → 用 navRollSet 等取代 data.roll/pitch
  navigateMode02();
  pidControl();
  writeMotors();
#if ENABLE_CRSF
  crsfTelemetry();
#endif
  debugPrint();
  parseSerial();
}
