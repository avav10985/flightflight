#pragma once
// ============================================================
// CRSF 封包解析 / 編碼(ELRS 接收機 ⇄ 飛控)。純邏輯,不含任何 Arduino 相依,可在電腦上測。
//
// 訊框:0xC8 | 長度(type 到 CRC 的 byte 數,2~62) | type | payload | CRC8(只算 type+payload)
// 多 byte 數值是 big-endian;只有 0x16 的頻道是 11-bit、LSB 先。
// 依據:https://github.com/tbs-fpv/tbs-crsf-spec/blob/main/crsf.md(2026-12-26 查證)
// ============================================================
#include <math.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

const uint8_t CRSF_SYNC        = 0xC8;
const uint8_t CRSF_GPS         = 0x02;
const uint8_t CRSF_BARO        = 0x09;
const uint8_t CRSF_LINK_STATS  = 0x14;
const uint8_t CRSF_CHANNELS    = 0x16;
const uint8_t CRSF_ATTITUDE    = 0x1E;
const uint8_t CRSF_FLIGHT_MODE = 0x21;
const int     CRSF_MAX_FRAME   = 64;

// 多項式 0xD5、初值 0
inline uint8_t crsfCrc8(const uint8_t* p, size_t n) {
  uint8_t c = 0;
  while (n--) {
    c ^= *p++;
    for (int i = 0; i < 8; i++) c = (c & 0x80) ? (uint8_t)((c << 1) ^ 0xD5) : (uint8_t)(c << 1);
  }
  return c;
}

class CrsfParser {
public:
  // 一次餵一個 byte。湊滿一個 CRC 正確的訊框時回傳它的 type,否則回 0。
  // 對不上時只丟最前面 1 byte 再重找開頭,雜訊裡夾著的好訊框不會被一起丟掉。
  uint8_t feed(uint8_t b) {
    buf_[n_++] = b;
    while (n_ > 0) {
      if (buf_[0] != CRSF_SYNC) { drop(1); continue; }
      if (n_ < 2) return 0;
      uint8_t len = buf_[1];
      if (len < 2 || len > CRSF_MAX_FRAME - 2) { drop(1); continue; }
      if (n_ < len + 2) return 0;
      if (crsfCrc8(buf_ + 2, len - 1) != buf_[len + 1]) { drop(1); continue; }
      len_ = len - 2;
      memcpy(payload_, buf_ + 3, len_);
      uint8_t type = buf_[2];
      drop(len + 2);
      return type;
    }
    return 0;
  }
  const uint8_t* payload() const { return payload_; }
  uint8_t        len() const { return len_; }

private:
  void drop(int k) { n_ -= k; memmove(buf_, buf_ + k, n_); }
  uint8_t buf_[CRSF_MAX_FRAME];
  uint8_t payload_[CRSF_MAX_FRAME];
  int     n_   = 0;
  uint8_t len_ = 0;
};

// ---- 頻道(0x16,22 bytes → 16 個 11-bit)----
inline void crsfUnpackChannels(const uint8_t* p, uint16_t ch[16]) {
  uint32_t acc = 0;
  int bits = 0;
  for (int i = 0; i < 16; i++) {
    while (bits < 11) { acc |= (uint32_t)*p++ << bits; bits += 8; }
    ch[i] = acc & 0x7FF;
    acc >>= 11;
    bits -= 11;
  }
}

// 172 → 0、992 → 127、1811 → 255(Signal 的搖桿 / 油門範圍)
inline uint8_t crsfToByte(uint16_t v) {
  if (v <= 172)  return 0;
  if (v >= 1811) return 255;
  return (uint8_t)((uint32_t)(v - 172) * 255 / 1639);
}

// 反向版:172 → 255、992 → 127、1811 → 0(超出範圍一樣停在端點)
inline uint8_t crsfToByteReversed(uint16_t v) { return crsfToByte(v < 1983 ? 1983 - v : 0); }

// 三段開關取中間當界線:ELRS 送的開關值是 191 / 992 / 1792,不會剛好等於 172 / 1811
inline uint8_t crsfSwitch3(uint16_t v) { return v < 582 ? 0 : v < 1402 ? 1 : 2; }
inline bool    crsfSwitchOn(uint16_t v) { return v >= 1402; }   // 兩段開關:中間值也算「關」

// ---- 遙測編碼:f 至少 CRSF_MAX_FRAME bytes,回傳整個訊框長度 ----
inline void crsfPut16(uint8_t*& p, uint16_t v) { *p++ = v >> 8; *p++ = (uint8_t)v; }
inline void crsfPut32(uint8_t*& p, uint32_t v) { crsfPut16(p, v >> 16); crsfPut16(p, (uint16_t)v); }

inline size_t crsfFinish(uint8_t* f, uint8_t type, const uint8_t* end) {
  size_t body = end - (f + 2);              // type + payload
  f[0] = CRSF_SYNC;
  f[1] = (uint8_t)(body + 1);
  f[2] = type;
  f[2 + body] = crsfCrc8(f + 2, body);
  return body + 3;
}

// 度 → 弧度 ×10000,收進 ±180°(無條件捨去,和官方範例一致:45° = 7853、180° = 31415)
inline int16_t crsfAngle(float deg) {
  deg = fmodf(deg, 360.0f);
  if (deg > 180.0f)  deg -= 360.0f;
  if (deg < -180.0f) deg += 360.0f;
  return (int16_t)(deg * 174.5329252f);
}

// pitch 正 = 機頭朝上、roll 正 = 右傾、heading = 羅盤 0~360(送出時變 ±180)
inline size_t crsfEncodeAttitude(uint8_t* f, float pitch, float roll, float heading) {
  uint8_t* p = f + 3;
  crsfPut16(p, crsfAngle(pitch));
  crsfPut16(p, crsfAngle(roll));
  crsfPut16(p, crsfAngle(heading));
  return crsfFinish(f, CRSF_ATTITUDE, p);
}

inline size_t crsfEncodeGps(uint8_t* f, double lat, double lon, float kmph, float courseDeg, float altM, uint8_t sats) {
  uint8_t* p = f + 3;
  crsfPut32(p, (int32_t)lround(lat * 1e7));
  crsfPut32(p, (int32_t)lround(lon * 1e7));
  crsfPut16(p, (uint16_t)lroundf(kmph * 10));
  crsfPut16(p, (uint16_t)lroundf(courseDeg * 100));
  crsfPut16(p, (uint16_t)lroundf(altM + 1000));
  *p++ = sats;
  return crsfFinish(f, CRSF_GPS, p);
}

// 高度:公寸 +10000;超過 2276.7m 才改用「最高位 = 1、單位公尺」。
// 規格的 payload 是 3 bytes,第 3 byte 是升降速度;我們沒算,送 0
inline size_t crsfEncodeBaro(uint8_t* f, float altM) {
  float dm = altM * 10 + 10000;
  if (!(dm > 0)) dm = 0;                    // 這樣寫連 NaN 也擋得到
  uint8_t* p = f + 3;
  crsfPut16(p, dm < 32767.5f ? (uint16_t)lroundf(dm)
                             : (uint16_t)(0x8000 | (int)fminf(altM, 32766)));
  *p++ = 0;
  return crsfFinish(f, CRSF_BARO, p);
}

// 最多 13 個字 + 結尾 0
inline size_t crsfEncodeFlightMode(uint8_t* f, const char* text) {
  uint8_t* p = f + 3;
  for (int i = 0; i < 13 && text[i]; i++) *p++ = (uint8_t)text[i];
  *p++ = 0;
  return crsfFinish(f, CRSF_FLIGHT_MODE, p);
}
