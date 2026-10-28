# C 案:ESP-FC 評估(ESP32 上的成熟飛控)

> 建立:2026-10-28。來源:KARTISNA 的 ESP32 無人機影片 → 追到他用的其實是 ESP-FC。

## 先釐清:他不是在 ESP32 上跑 Betaflight

**Betaflight 官方只支援 STM32 系列**(近期加 AT32/RP2350),ESP32 從來不是它的 target。

影片作者用的是 **ESP-FC**(`github.com/rtlopez/esp-fc`),它的 README 自己寫:

> "this software is **not the same as Betaflight**, there are some limitations and
> differences in functionality and performance."

**ESP-FC 是獨立寫的飛控韌體,但實作了 MSP 協定 + CLI**,所以 Betaflight Configurator
(v10.10)可以連上去設定它。因為 **Betaflight Configurator 只是一個講 MSP 的 GUI** ——
任何韌體會講 MSP,那個介面就能用。宣稱模擬 Betaflight 4.2 的相容性。

## 專案體質

| | |
|---|---|
| 授權 | MIT |
| Star | 872 ★(fork 206) |
| 起始 | 2016-12,**約 10 年** |
| 最後更新 | 2026-10-28(當天還在 push) |
| 預編譯 binary | ✅ v0.2.1:`espfc_v0.2.1_esp32_0x00.bin`(647KB)、另有 s3/s2/8266 版 |
| 燒錄位址 | `0x00`(可用 esptool-js 網頁燒,不用裝工具鏈) |

## 功能範圍

- **馬達輸出**:PWM、Oneshot125/42、Multishot、**Brushed**、雙向 DShot150/300/600
  → **無刷和有刷都支援**
- **飛行模式**:ACRO / ANGLE / AIRMODE,飛行中調 PID
- **遙控輸入**:PPM、SBUS、IBUS、CRSF/ELRS、**內建 ESP-NOW**、WiFi 設定
- **選配感測器**:BMP180/BMP280/SPL06 氣壓、磁力計、GPS(M8/M9/F9/M10)
- 陀螺儀:MPU6050(I²C)、MPU6000/6500、ICM20602/42688、BMI160(SPI)

## 🟢 腳位對照:I²C 完全一樣

| 功能 | 我們現有 `Drone_FC_Full` | ESP-FC 預設 | 結果 |
|---|---|---|---|
| **I²C SDA** | **21** | **21** | ✅ **相同** |
| **I²C SCL** | **22** | **22** | ✅ **相同** |
| 馬達 1 | 25 | 27 | 可用 CLI 改 |
| 馬達 2 | 26 | 25 | 可用 CLI 改 |
| 馬達 3 | 27 | 4 | 可用 CLI 改 |
| 馬達 4 | 14 | 12 | 可用 CLI 改 |
| 電池 ADC | 34 | 36(VBAT)/39(IBAT) | 可用 CLI 改 |
| GPS UART | 33/32 | 33/32 = 它的 SERIAL_1(預設 MSP) | 改功能為 GPS 即可 |
| PPM 輸入 | — | 35 | 不用(走 ESP-NOW) |
| nRF24 CE/CSN | 4 / 5 | 4=馬達3、5=SPI gyro CS | ⚠️ **衝突,見下** |

**MPU6050 不用重新接線**(21/22 相同)。馬達腳位不同但 ESP-FC 支援 CLI 改腳位
(target 有 `ESPFC_SERIAL_REMAP_PINS`;影片裡作者就是用 `get pin` / `set` 改 SCL/SDA 的)。

## 🔴 會失去什麼

**ESP-FC 沒有 nRF24 支援。** 它的無線是 PPM/SBUS/IBUS/CRSF/ESP-NOW。
所以換 ESP-FC = `Drone_FC_Full` 整支不用,連帶失去:

- nRF24 手把鏈路(封包契約 `Signal`/`Telemetry`)
- 9 模式系統(00/01/02/10/11/12/20/21/22)
- Mode 02 GPS 自動導航(自寫的狀態機)
- 語音單馬達 demo(paramID 110/111)
- 手把選單的遙測 PID 同步 / 存檔確認

**保留得住的**:MPU6050、ESC、GPS、BMP280、磁力計(ESP-FC 都原生支援),
以及手把的硬體與 TFT UI(見下一節)。

## 手把怎麼接:ESP-NOW,不需要橋接硬體

ESP-FC **內建 ESP-NOW 接收**,用 `EspNowRcLink::Transmitter` 函式庫。
KARTIS 的 repo 裡 `For-Transmitter-ESP32/espnow-remote-betafilght-fc/src/tx.cpp`
就是一支完整的參考發射端,規格:

- **8 通道、50Hz、1000~2000µs**
- EMA 濾波(alpha 0.15)+ 5% 死區

我們的 V2 手把是 **ESP32-S3,WiFi 已驗證可用**(Mode 10 雲端語音實測通過,
brown-out 當初靠外掛 LD1117 解掉)。所以手把加一條 ESP-NOW 發送路徑就能直連,
**TFT UI 全部保留,不用做橋接 Nano**。

> 代價:手把要維護兩套通訊(nRF24 給自寫飛控、ESP-NOW 給 ESP-FC),
> 或者用模式開關切換。

## ⚠️ 迴圈率的真相(別被 4kHz 誤導)

- README 標稱「**up to 4kHz** gyro/loop on ESP32」—— 但那是 **SPI 陀螺儀**
- target 檔寫死 `ESPFC_GYRO_I2C_RATE_MAX 2000` → **I²C 陀螺儀上限 2kHz**
- **而我們的 I²C 設在 100kHz**,MPU6050 一次讀 14 bytes ≈ 1.5ms
  → 理論上限只有約 **660Hz**,碰不到 2kHz

所以換 ESP-FC **不會自動得到 2kHz**。要衝高迴圈率得先:
1. I²C 回到 400kHz(但當初降速是為了 30cm 杜邦線的可靠性,要連帶縮短線材), 或
2. 換 SPI 陀螺儀(MPU6000 / ICM42688)

即使如此,**2kHz 上限仍是我們現在 250Hz 的 8 倍**,而且它有完整的濾波器鏈。

## 有刷飛機的實際狀況(2026-10-28 確認)

**現況:只有機架 + 有刷馬達,沒有主控。** 原本的主控是 **F3 EVO Brush**
(SP Racing F3 EVO Brushed,STM32F303 + 板載有刷 MOSFET),現已不在。

### 🔴 F3 這條路是死的 —— 不要想修復原本的方案

查證:現行 Betaflight 的 `src/main/target` **一個 F3 target 都沒有**
(F3 在 Betaflight 4.1 之後因 flash 不足被整批移除;後來 target 也遷到 `betaflight/config`)。

→ 就算再買一片 F3 EVO Brush,只能停在 **Betaflight 3.5.x**,現行 Configurator 不支援。
**有刷那台反而只剩 ESP-FC 這條活路。**

### ⚠️ 這不是「重燒韌體」,是從零組一台飛控

F3 EVO Brush **板載有刷 MOSFET 驅動**;ESP32 沒有。所以要自己做。

**需要的東西:**

| 品項 | 說明 | 有/缺 |
|---|---|---|
| ESP32 開發板 | ESP-FC 官方推薦 ESP32 或 ESP32-S3 | ? |
| MPU6050 (GY-521) | I²C,腳位 21/22 跟我們現有的一致 | ? |
| **4 通道有刷 MOSFET 驅動** | **F3 板載、ESP32 沒有,必須自製** | ❌ 要做 |
| 1S 電池 | 影片建議 ≥25C 放電、≥300mA | ? |
| 5V 升壓模組 | 1S 3.7V → 5V 給 ESP32 | ? |
| 10kΩ + 0.1µF | ESP32 EN 腳 RC(防 brownout 重置) | 零件常備 |

**MOSFET 驅動的料**(影片字幕):每通道 **AO3400A MOSFET + 10kΩ 電阻 + Schottky 二極體**,
配 30AWG 矽膠線、0.5mm 細焊錫、助焊劑、鑷子(SMD 比米粒小,要 ESD 防護)。

**現成的 PCB 設計可用**:KARTIS 的 repo 裡有
`Motor Driver PCB Files/Custom Motor DriverKartX K1SMD1 Motor Driver Gerber files.zip`
+ `kartxmotor_driver.png`。可直接送 JLCPCB,或用雷射雕刻機自己蝕刻(見 [[laser_pcb_plan]])。

> 影片作者警告:**不要隨便買網路上的有刷驅動模組**。他買過流行的黑/紅板,
> 安培數只有 2A,**完全飛不起來** —— 這種馬達最少要給 5A。

## 三案各自解決不同問題(所以「都做」是合理的)

| 目標 | 哪一案 | 狀態 |
|---|---|---|
| **把無刷那台調好飛** | A 案(250Hz 修正) | ✅ 已 push,等現場燒 |
| **判斷無刷「機架」有沒有問題** | B 案(同機架跑 Brokking) | 程式/文件齊備,等組硬體 |
| **學會成熟飛控工具鏈 + 復活有刷機** | C 案(有刷機 + ESP32 + ESP-FC) | 要先做 MOSFET 驅動 |

⚠️ **注意:C 案裝在有刷機上,不能用來診斷無刷那台。**
不同機架(馬達/ESC/槳/重量全不同),飛行差異說明不了無刷機的問題。
**診斷無刷機架的工作仍然要靠 B 案**(或把 ESP-FC 搬到無刷機上)。

## C 案執行順序

1. **做 4 通道有刷 MOSFET 驅動**(自製洞洞板 或 送 KARTIS 的 Gerber)
   - 每通道先單獨測:接電池後碰一下 GPIO 腳,馬達應該轉
2. ESP32 + MPU6050 接線(I²C 21/22,**MPU 不要疊在 ESP32 正上方**,見 [PID調校步驟.md](PID調校步驟.md) 第 7 節)
3. 加 **EN 腳 RC**(10kΩ→3V3、0.1µF→GND)+ 5V 軌 bulk 電容
4. 燒預編譯 bin:`espfc_v0.2.1_esp32_0x00.bin`,位址 `0x00`(esptool-js 網頁燒即可)
5. Betaflight Configurator 連上 → CLI `get pin` 確認/`set` 改腳位 → 加速度計校準(放水平)
6. 遙控:先用 PPM(腳 35)或直接做 ESP-NOW(手把加發送路徑,見上一節)
7. ANGLE 模式 → 拔槳測馬達方向 → 試飛

## 相關文件

- A 案(我們自己的 FC 修 250Hz)+ 硬體除錯:[PID調校步驟.md](PID調校步驟.md)
- B 案(Brokking + 2×Nano 對照組):[Nano對照組_接線與燒錄.md](Nano對照組_接線與燒錄.md)
