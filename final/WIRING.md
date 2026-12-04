# 最終版本配線表

適用：`final/enc_imu_sd_logger` (NUCLEO-F446RE) + `final/esp32_foot_bridge` (ESP32)。
全部接在 NUCLEO **正面的 Morpho 公排針** (CN7 = 左側、CN10 = 右側)。
本檔與 `wiring.svg` 由 `enc_imu_sd_logger/tools/gen_wiring.py` 產生，改接線請改該程式後重新執行。

![配線圖](wiring.svg)

## 各裝置接線

### Encoder ×2 (AS5145 串接) — SPI1

| 裝置端 | MCU 腳位 | 排針 | 備註 |
|---|---|---|---|
| SCK (P2-3) | `PB_3` | **CN10-31** |  |
| MISO / DO (P2-2) | `PB_4` | **CN10-27** | 接 encoder1 |
| CS (P2-4) | `PC_7` | **CN10-19** |  |
| 3.3V (P2-5) | `3.3V` | **CN7-16 或 CN7-5** | 不可接 5V |
| GND (P2-1) | `GND` | **CN10-20** |  |

### SPI IMU (Xsens MTi) — SPI2

| 裝置端 | MCU 腳位 | 排針 | 備註 |
|---|---|---|---|
| SCK | `PB_13` | **CN10-30** |  |
| MISO | `PB_14` | **CN10-28** | 旁邊 CN10-27 是 encoder，別插錯 |
| MOSI | `PB_15` | **CN10-26** |  |
| nCS | `PB_1` | **CN10-24** |  |
| DRDY | `PC_8` | **CN10-2** | 選配；沒接會自動改輪詢 |
| VDD | `3.3V` | **CN7-16 或 CN7-5** |  |
| GND | `GND` | **CN10-9** |  |

### microSD 模組 — SPI3

| 裝置端 | MCU 腳位 | 排針 | 備註 |
|---|---|---|---|
| SCK | `PC_10` | **CN7-1** |  |
| MISO | `PC_11` | **CN7-2** |  |
| MOSI | `PC_12` | **CN7-3** |  |
| CS | `PD_2` | **CN7-4** |  |
| VCC | `5V / 3.3V` | **CN7-18 / CN7-5** | 有穩壓器接 5V，純 3.3V 模組接 CN7-5 |
| GND | `GND` | **CN7-8 / 19 / 20** | 卡片 FAT32 |

### UART IMU A (小腿 左) — USART3 921600

| 裝置端 | MCU 腳位 | 排針 | 備註 |
|---|---|---|---|
| IMU TX | `PC_5 (RX)` | **CN10-6** | TX/RX 交叉接 |
| IMU RX | `PB_10 (TX)` | **CN10-25** |  |
| GND | `GND` | **任一 GND** | IMU 必須 3.3V TTL |

### UART IMU B (小腿 右) — UART4 921600

| 裝置端 | MCU 腳位 | 排針 | 備註 |
|---|---|---|---|
| IMU TX | `PA_1 (RX)` | **CN7-30** | TX/RX 交叉接 |
| IMU RX | `PA_0 (TX)` | **CN7-28** |  |
| GND | `GND` | **任一 GND** | IMU 必須 3.3V TTL |

### 足底 ESP32 橋接 — USART1 115200

| 裝置端 | MCU 腳位 | 排針 | 備註 |
|---|---|---|---|
| ESP32 GPIO17 (TX) | `PA_10 (RX)` | **CN10-33** | 115200 |
| — | `PA_9 (TX)` | **CN10-21** | 保留不接 |
| ESP32 GND | `GND` | **CN10-9 / CN7-19** | 一定要共地 |
| ESP32 電源 | `—` | **—** | 自己的 USB 供電，不要用 NUCLEO 3.3V |

## 注意事項

- Encoder 串接：encoder1 板 P1 ↔ encoder2 板 P2 反接 (P1 第 n 腳 ↔ P2 第 6−n 腳)；encoder2 板 P1-4 (PROG) 接 GND。
- MISO 直接接到的那顆是 encoder1。編碼器板是 3.3V 設計，不可接 5V。
- UART IMU 兩顆都是 921600 baud (main.cpp UIMU_BAUD)，用 MT Manager 設定；輸出要開 Euler、Acceleration、Rate of Turn。
- ESP32 燒 final/esp32_foot_bridge (SEND_TIMESTAMP = true)，用 BLE 連左右腳足底感測器 (NB-FF2405103703 左 / NB-FF240510831F 右)。
- 電源：行動電源接 ST-LINK USB (不亮就短路 JP1)；或 5V 接 CN7-6 E5V / 7~12V 接 CN7-24 VIN，JP5 改到 E5V。不要從 CN7-18 灌電。

## Morpho 排針總表 (只列有用到的腳)

| 排針 | MCU | 用途 |
|---|---|---|
| CN7-1 | `PC10` | microSD 模組 SD SCK |
| CN7-2 | `PC11` | microSD 模組 SD MISO |
| CN7-3 | `PC12` | microSD 模組 SD MOSI |
| CN7-4 | `PD2` | microSD 模組 SD CS |
| CN7-5 | `VDD` | 3.3V (同 CN7-16) |
| CN7-6 | `E5V` | 外部 5V 輸入 (方案 B) |
| CN7-8 | `GND` | SD / 外部電源 GND |
| CN7-13 | `PA13` | SWD |
| CN7-15 | `PA14` | SWD |
| CN7-16 | `+3V3` | Encoder / IMU 3.3V |
| CN7-18 | `+5V` | SD 模組 5V (輸出) |
| CN7-19 | `GND` | GND |
| CN7-20 | `GND` | GND |
| CN7-22 | `GND` | |
| CN7-23 | `PC13` | B1 按鈕 |
| CN7-24 | `VIN` | 外部 7~12V (方案 C) |
| CN7-28 | `PA0` | UART IMU B (小腿 右) TX → IMU B RX |
| CN7-30 | `PA1` | UART IMU B (小腿 右) RX ← IMU B TX |
| CN10-2 | `PC8` | SPI IMU (Xsens MTi) IMU DRDY (選配) |
| CN10-6 | `PC5` | UART IMU A (小腿 左) RX ← IMU A TX |
| CN10-9 | `GND` | IMU / ESP32 GND |
| CN10-11 | `PA5` | LD2 綠燈 |
| CN10-19 | `PC7` | Encoder ×2 (AS5145 串接) Encoder CS |
| CN10-20 | `GND` | Encoder GND |
| CN10-21 | `PA9` | USART1 TX (保留不接) |
| CN10-24 | `PB1` | SPI IMU (Xsens MTi) IMU nCS |
| CN10-25 | `PB10` | UART IMU A (小腿 左) TX → IMU A RX |
| CN10-26 | `PB15` | SPI IMU (Xsens MTi) IMU MOSI |
| CN10-27 | `PB4` | Encoder ×2 (AS5145 串接) Encoder MISO |
| CN10-28 | `PB14` | SPI IMU (Xsens MTi) IMU MISO |
| CN10-29 | `PB5` | SPI1 MOSI (不接) |
| CN10-30 | `PB13` | SPI IMU (Xsens MTi) IMU SCK |
| CN10-31 | `PB3` | Encoder ×2 (AS5145 串接) Encoder SCK |
| CN10-33 | `PA10` | 足底 ESP32 橋接 RX ← ESP32 GPIO17 |
| CN10-35 | `PA2` | USB 序列埠 (ST-LINK) |
| CN10-37 | `PA3` | USB 序列埠 (ST-LINK) |

## 依介面整理

| 裝置 | 介面 | 使用腳位 |
|---|---|---|
| Encoder ×2 | SPI1 | PB_3、PB_4、PC_7 |
| SPI IMU | SPI2 | PB_13、PB_14、PB_15、PB_1、(PC_8) |
| microSD | SPI3 | PC_10、PC_11、PC_12、PD_2 |
| 足底 ESP32 | USART1 | PA_10 (PA_9 保留) |
| UART IMU A | USART3 | PC_5 (RX)、PB_10 (TX) |
| UART IMU B | UART4 | PA_1 (RX)、PA_0 (TX) |
| 板上 | | PA_2/PA_3 USB 序列埠、PA_5 LD2、PC_13 B1、PA_13/PA_14 SWD |
