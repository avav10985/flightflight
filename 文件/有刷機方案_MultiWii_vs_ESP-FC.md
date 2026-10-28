# 有刷飛機:MultiWii(Nano) vs ESP-FC(ESP32) 方案比較

> 建立 2026-10-29。有刷機現況:**只有機架+有刷馬達,沒有主控**(原本是 F3 EVO Brush,已不在)。
> 本文所有腳位/數值都是**實際讀原始碼查證**的,不是憑記憶。

---

## 先說結論

**兩個方案都可行,而且都原生支援有刷。** 差別在:

| | MultiWii + Nano | ESP-FC + ESP32 |
|---|---|---|
| 現成遙控器 | ✅ **你的 6 通道 nRF24 直接可用** | ❌ 要改 ESP-NOW 或加 PPM |
| 驅動板設計 | ❌ 要自己設計 | ✅ KARTIS 有 Gerber |
| 維護狀態 | ❌ 2022 年後停更 | ✅ 872★,今天還在 push |
| 迴圈率 | ~357Hz(影片實測 Cycle Time 2800µs) | I²C 上限 2kHz |
| 設定工具 | MultiWiiConf | Betaflight Configurator |
| 有刷輸出 | ✅ `EXT_MOTOR_32KHZ`(已驗證) | ✅ `Brushed` 協定 |

→ **MultiWii 的優勢是「遙控端零成本」,ESP-FC 的優勢是「維護中 + 驅動板現成」。**

---

## ⚠️ 為什麼 Brokking 的 YMFC-AL 不能用在有刷機上

(這是 B 案的程式,放這裡避免未來有人想省事直接拿來用)

YMFC-AL 輸出 **1000~2000µs 伺服脈衝**(給 ESC)。有刷 MOSFET 吃的是**工作週期**。
在他的 250Hz(週期 4000µs)下:

| 搖桿 | 脈寬 | MOSFET 實際工作週期 |
|---|---|---|
| **零油門** | 1000µs | **25% ← 馬達已經在轉** |
| 滿油門 | 2000µs | 50% ← 只有一半出力 |

**零油門馬達就轉。這不是調參能解決的,是輸出語意不同。**

---

## 方案 A:MultiWii on Arduino Nano

### 專案現況
- repo:`github.com/multiwii/multiwii-firmware`(620★,官方 SVN 的 GitHub 鏡像)
- 最後更新 **2022-05-27**。**已停更**,但程式完整可用。
- 它是 Baseflight → Cleanflight → Betaflight 的祖先。

### ✅ 有刷支援已驗證

`config.h` 有專門區段:

```c
/********  brushed ESC ***************************************************/
  // for 328p proc
  //#define EXT_MOTOR_32KHZ
  //#define EXT_MOTOR_4KHZ
  //#define EXT_MOTOR_1KHZ
```

`Output.cpp` 的 PROMINI 區段(實際輸出):

```c
#elif defined(EXT_MOTOR_32KHZ)
  OCR1A = (motor[0] - 1000) >> 2; //  pin 9     → 0..250
```

搭配 timer 初始化 `ICR1 = 0x00FF`(TOP=255)、phase-correct、無除頻:

- 頻率 = 16MHz ÷ (2×255) ≈ **31.4 kHz**(超出可聽範圍,適合有刷)
- `motor` 1000~2000 → OCR 0~250 → 工作週期 **0% ~ 98%**
- **零油門 = OCR 0 = 0% duty = 馬達真的停** ✅

### 📌 Nano(ATmega328P / PROMINI)完整腳位

**馬達輸出**(`Output.cpp`):

| 馬達 | 腳位 | Timer |
|---|---|---|
| M1 | **D9** | Timer1 ch A |
| M2 | **D10** | Timer1 ch B |
| M3 | **D11** | Timer2 ch A |
| M4 | **D3** | Timer2 ch B |

**遙控輸入**(`def.h` PORTD,用 PCINT):

| 功能 | 腳位 |
|---|---|
| THROTTLE | **D2** |
| ROLL | **D4** |
| PITCH | **D5** |
| YAW | **D6** |
| AUX1 | **D7** |
| AUX2 | D8 或 D12(選配) |

**陀螺儀**:A4 = SDA、A5 = SCL(MPU6050)
**PPM 選項**:`PPM_PIN_INTERRUPT` 走 D2(不想拉 5 條線就用這個)

### 🟢 你現有的接收機直接對得上

`不可上傳/舊6通道遙控/6_Channel_Receiver.ino` 的輸出:

| RX 輸出腳 | 通道 | → 接到 FC Nano |
|---|---|---|
| D4 | throttle | → **D2**(THROTTLE) |
| D2 | roll | → **D4**(ROLL) |
| D3 | pitch | → **D5**(PITCH) |
| D5 | yaw | → **D6**(YAW) |
| D6 | aux1 | → **D7**(AUX1) |
| — | — | **GND 必須共接** |

**5 條訊號線 + 1 條 GND,完全對得上,不用改任何程式。**

> ⚠️ 注意:接收機 Nano 用 **D9=CE、D10=CSN** 接 nRF24,而飛控 Nano 的
> **D9/D10 是馬達 1/2**。這是**兩顆不同的 Nano**,不衝突 ——
> 但千萬不要想把收發和飛控合併在同一顆 Nano 上。

### ❌ 缺什麼
- **MOSFET 驅動板沒有現成設計**。影片(AA Electrotech)裡出現了 5×7cm 洞洞板、
  標示 Motor FL/FR/BL/BR、輸入「7v to 12」,但**他只發布了 RX/TX 的檔案**
  (Drive 資料夾標題就是「Schematics and Codes of RX and TX」),飛控和驅動板沒有。
  他的頻道其餘影片都是逆變器/電焊機,沒有飛控續集。

---

## 方案 B:ESP-FC on ESP32

詳見 [C案_ESP-FC評估.md](C案_ESP-FC評估.md)。重點:

- MIT、872★、**2026-10-28 仍在更新**
- 預編譯 bin 燒 `0x00`,Betaflight Configurator 設定
- 原生 `Brushed` ESC 協定
- KARTIS 的 repo 有 **KartX K1SMD1 驅動板 Gerber**,可直接送 JLCPCB
- 遙控要改:ESP-NOW(手把加發送路徑)或 PPM

---

## 共用:MOSFET 選型

無論走哪個方案,驅動板的 MOSFET 要求一樣:

| 型號 | 連續電流 | 評價 |
|---|---|---|
| **AO3400A** | ~5.7A @ Vgs 4.5V | ✅ KARTIS 用這個,餘裕夠 |
| SI2302 | ~2.6A | ⚠️ 市售 whoop 常用,但偏小 |
| IRLML2502 | ~4.2A | 可用 |
| 2N7002 / BSS138 | <1A | ❌ **訊號用,不能推馬達** |

**KARTIS 的實測警告**:他買過市售流行的黑/紅驅動板,**只有 2A,完全飛不起來**。
這種馬達**最少要 5A**。

每通道還需要:**10kΩ 閘極下拉電阻 + Schottky 二極體**(續流)。

---

## 建議

**先做 ESP-FC**,理由:
1. 還在維護(MultiWii 停更 4 年)
2. 驅動板有現成 Gerber,省掉最花時間的設計
3. 跟主線(無刷機也是 ESP32)技術棧一致,學到的能互通

**但如果你想最快看到它飛**,MultiWii 路線的遙控端是零成本的,
只差一塊驅動板 —— 而驅動板兩個方案都要做,所以可以**先做驅動板,再決定燒哪個韌體**。
驅動板是純硬體,跟韌體無關。

---

## 相關文件

- [C案_ESP-FC評估.md](C案_ESP-FC評估.md) — ESP-FC 細節、腳位對照、ESP-NOW 手把整合
- [Nano對照組_接線與燒錄.md](Nano對照組_接線與燒錄.md) — B 案(Brokking,**無刷專用**)
- [PID調校步驟.md](PID調校步驟.md) — A 案調校 + 硬體除錯(EN 腳 RC、I²C 迴圈預算)
