# Exoskeleton Mbed Project

這個項目使用 Mbed OS 開發外骨骼系統（NUCLEO-F446RE），包含藍牙、編碼器、IMU、足底感測器等模組。

## 目錄結構

```
exoskeleton_mbed/
├── final/                  # 最後版本：實際量測使用的韌體
│   ├── enc_imu_sd_logger/  # STM32 主紀錄器 (encoder + IMU + 足底 → microSD)
│   └── esp32_foot_bridge/  # ESP32 足底感測器 BLE → UART 橋接 (PlatformIO / Arduino)
├── tests/                  # 開發過程的單元測試與實驗韌體
├── docs/                   # 工作紀錄 (WORKLOG_*.md) 與指令小抄 (tip.md)
├── mbed-os/                # 共用的 Mbed OS 原始碼，各專案以 mbed-os 符號連結指向這裡
└── platformio.ini          # 用 src_dir 選擇要編譯的專案
```

## 要求

- Mbed CLI
- GCC ARM 工具鏈 (推薦 GCC 9)
- NUCLEO-F446RE 開發板
- USB 驅動與序列埠通訊工具 (`screen` 或其他序列埠終端)

---

## 安裝與設置

1. **確保 `mbed-os` 目錄存在**（位於 repo 根目錄 `mbed-os/`）。
2. **在專案目錄中創建 `mbed-os` 的符號連結**：
   ```bash
   ln -s ../../mbed-os .
   ```
   （專案都放在 `final/` 或 `tests/` 底下，所以是往上兩層。）
3. **新專案要複製設定檔與描述檔**：
   ```bash
   cp ../../tests/imu_uart/mbed_app.json .
   cp ../../tests/imu_uart/.mbed .
   ```
4. **疑難排解 (解決 Library 衝突與編譯錯誤)**：
   為了避免 Mbed CLI 掃描到 `mbed-os` 內部的測試與模擬器目錄而發生編譯衝突，必須在 `mbed-os` 根目錄下放置 `.mbedignore` 檔案。專案內已設定好全域的 `mbed-os/.mbedignore`。

---

## 編譯

切換至專案資料夾後，執行以下命令編譯：

### macOS
```bash
mbed compile -m NUCLEO_F446RE -t GCC_ARM -f
```

### Ubuntu / Linux
```bash
mbed compile -m NUCLEO_F446RE -t GCC_ARM
```
這會生成二進位檔案於 `BUILD/NUCLEO_F446RE/GCC_ARM/` 目錄中。若要進行乾淨編譯（清除快取），可加入 `-c` 參數。

---

## 燒錄

將生成的 `.bin` 檔案複製到 NUCLEO 開發板的虛擬磁碟：

### macOS
```bash
cp -X BUILD/NUCLEO_F446RE/GCC_ARM/*.bin /Volumes/NOD_F446RE/
```

### Ubuntu / Linux
```bash
cp ./BUILD/NUCLEO_F446RE/GCC_ARM/*.bin /media/xixun/NOD_F446RE/ && sync
```

---

## 串口通信

開發板的 `mbed_app.json` 已將 stdio 波特率設定為 `115200`。

### macOS
1. **尋找設備：**
   ```bash
   ls /dev/cu.usb*
   ```
2. **連線：**
   ```bash
   screen /dev/cu.usbmodem103 115200
   ```

### Ubuntu / Linux
1. **尋找設備：**
   ```bash
   ls -la /dev/ttyACM*
   ```
   *（一般連接後為 `/dev/ttyACM0`）*
2. **使用者群組與權限設定：**
   若遇到 `Permission denied`，請將當前使用者加入 `dialout` 群組（設定後需重新登入系統以生效）：
   ```bash
   sudo usermod -aG dialout $USER
   ```
   或者暫時設定設備權限：
   ```bash
   sudo chmod 666 /dev/ttyACM0
   ```
3. **連線：**
   ```bash
   screen /dev/ttyACM0 115200
   ```

---

## PlatformIO 編譯燒錄說明

由於本工作區包含多個實驗專案，若要使用 PlatformIO 進行特定的專案編譯與燒錄，請務必先修改最外層的 `platformio.ini` 設定檔。

請將設定檔中的 `src_dir` 修改為 **您想要編譯與燒錄的資料夾名稱**（例如：`src_dir = final/enc_imu_sd_logger` 或 `src_dir = tests/nucleo_blink`）。修改完成並存檔後，再按下 PlatformIO 的編譯或上傳（Upload）按鈕。

---

## 模塊說明

### final/ — 最後版本

**配線表與配線圖：[final/WIRING.md](final/WIRING.md)**（[wiring.svg](final/wiring.svg)）

| 資料夾 | 說明 |
|---|---|
| `final/enc_imu_sd_logger/` | 2 顆串接 AS5145 + 1 顆 SPI IMU + 2 顆 UART IMU + 左右腳足底感測器，100 Hz 同步讀取並存到 microSD。接線與操作見 [README](final/enc_imu_sd_logger/README.md)、[FLOW](final/enc_imu_sd_logger/FLOW.md)；`tools/` 內有時間對齊檢查與格式轉換的 Python 腳本。 |
| `final/esp32_foot_bridge/` | ESP32 以 BLE 連左右腳足底感測器，透過 UART (GPIO17 → PA10) 轉送給紀錄器。用 PlatformIO 開此資料夾編譯 (`env:esp32dev`)。 |

### tests/ — 測試與實驗

| 資料夾 | 說明 | 舊名 |
|---|---|---|
| `nucleo_blink/` | 基礎硬體測試 (LED、序列埠) | `Test_NUCLEO_F446RE` |
| `bluetooth/` | 藍牙 UART 通信 | |
| `bt05_delay/` | BT05 藍牙延遲量測 | `Record_bt05_bluetooth_delay` |
| `encoder/` | 單顆 AS5145 編碼器讀取 | |
| `encoder_chain_test/` | AS5145 串接 (daisy chain) 測試與除錯 | |
| `encoder_speed_test/` | 編碼器 SPI 最高讀取頻率測試 | |
| `flex_sensor/` | 彎曲感測器 (類比輸入) | |
| `foot_sensor_uart/` | 足底感測器經 ESP32 UART 讀取 + COP 計算 (紀錄器前身) | `Foot_sensor` |
| `hx711/` | HX711 荷重元讀取 | `Test_HX711` |
| `imu_uart/` | 單顆 UART IMU | |
| `imu_dual_uart/` | 雙 UART IMU（中斷回呼） | |
| `imu_dual_uart_100hz/` | 雙 UART IMU 100 Hz + checksum / 掉包統計 / 鮑率掃描 | `imu_uart_dual_100hz` |
| `imu_spi/` | 單顆 SPI IMU | |
| `imu_dual_spi/` | 雙 SPI IMU (SPI2 + SPI3) | `imu2spi` |
| `imu_spi_test/` | 逐顆 SPI IMU 測試 | |
| `imu_encoder_bt/` | SPI IMU + 編碼器 + 藍牙整合（**Mbed OS 5**，需用 `mbed-os.lib` 指定的版本編譯） | `IMU` |
| `mbed_os5_passive/` | 被動模式版本（**Mbed OS 5**，需用 `mbed-os.lib` 指定的版本編譯） | `mbed-os5-passive` |
| `imu_freq_response/` | IMU vs 絕對編碼器頻率響應 | |
| `motor_control/` | 馬達控制 (sine / feedback) | |
| `multi_imu_sync/` | 最多 5 顆 SPI IMU + encoder 同步讀取檢查 | |
