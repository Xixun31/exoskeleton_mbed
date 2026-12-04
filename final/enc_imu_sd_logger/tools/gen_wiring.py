"""
產生最終版本 (final/enc_imu_sd_logger + final/esp32_foot_bridge) 的配線表與配線圖。

    python3 final/enc_imu_sd_logger/tools/gen_wiring.py

輸出 final/WIRING.md 與 final/wiring.svg。改接線時只改這裡的 PINS / DEVICES，
並確認跟 main.cpp 開頭的腳位宣告一致。
"""
from pathlib import Path
from html import escape

OUT_DIR = Path(__file__).resolve().parents[2]  # final/

# ---------------------------------------------------------------------------
# 裝置 (顏色、名稱)
# ---------------------------------------------------------------------------
DEVICES = {
    "enc":  ("#2563eb", "Encoder ×2 (AS5145 串接)", "SPI1"),
    "imu":  ("#ea580c", "SPI IMU (Xsens MTi)", "SPI2"),
    "sd":   ("#16a34a", "microSD 模組", "SPI3"),
    "imuA": ("#0d9488", "UART IMU A (小腿 左)", "USART3 921600"),
    "imuB": ("#c026d3", "UART IMU B (小腿 右)", "UART4 921600"),
    "foot": ("#7c3aed", "足底 ESP32 橋接", "USART1 115200"),
    "pwr":  ("#dc2626", "電源", ""),
    "gnd":  ("#334155", "GND", ""),
    "board": ("#94a3b8", "板上已用 / 保留", ""),
}

# ---------------------------------------------------------------------------
# NUCLEO-F446RE Morpho 排針 (UM1724)。值：(MCU 名稱, 裝置 key 或 None, 說明)
# ---------------------------------------------------------------------------
CN7 = {
    1: ("PC10", "sd", "SD SCK"),
    2: ("PC11", "sd", "SD MISO"),
    3: ("PC12", "sd", "SD MOSI"),
    4: ("PD2", "sd", "SD CS"),
    5: ("VDD", "pwr", "3.3V (同 CN7-16)"),
    6: ("E5V", "pwr", "外部 5V 輸入 (方案 B)"),
    7: ("BOOT0", None, ""),
    8: ("GND", "gnd", "SD / 外部電源 GND"),
    9: ("NC", None, ""),
    10: ("NC", None, ""),
    11: ("NC", None, ""),
    12: ("IOREF", None, ""),
    13: ("PA13", "board", "SWD"),
    14: ("RESET", None, ""),
    15: ("PA14", "board", "SWD"),
    16: ("+3V3", "pwr", "Encoder / IMU 3.3V"),
    17: ("PA15", None, ""),
    18: ("+5V", "pwr", "SD 模組 5V (輸出)"),
    19: ("GND", "gnd", "GND"),
    20: ("GND", "gnd", "GND"),
    21: ("PB7", None, ""),
    22: ("GND", "gnd", ""),
    23: ("PC13", "board", "B1 按鈕"),
    24: ("VIN", "pwr", "外部 7~12V (方案 C)"),
    25: ("PC14", None, ""),
    26: ("NC", None, ""),
    27: ("PC15", None, ""),
    28: ("PA0", "imuB", "TX → IMU B RX"),
    29: ("PH0", None, ""),
    30: ("PA1", "imuB", "RX ← IMU B TX"),
    31: ("PH1", None, ""),
    32: ("PA4", None, ""),
    33: ("VBAT", None, ""),
    34: ("PB0", None, ""),
    35: ("PC2", None, ""),
    36: ("PC1", None, ""),
    37: ("PC3", None, ""),
    38: ("PC0", None, ""),
}
CN10 = {
    1: ("PC9", None, ""),
    2: ("PC8", "imu", "IMU DRDY (選配)"),
    3: ("PB8", None, ""),
    4: ("PC6", None, ""),
    5: ("PB9", None, ""),
    6: ("PC5", "imuA", "RX ← IMU A TX"),
    7: ("AVDD", None, ""),
    8: ("U5V", None, ""),
    9: ("GND", "gnd", "IMU / ESP32 GND"),
    10: ("NC", None, ""),
    11: ("PA5", "board", "LD2 綠燈"),
    12: ("PA12", None, ""),
    13: ("PA6", None, ""),
    14: ("PA11", None, ""),
    15: ("PA7", None, ""),
    16: ("PB12", None, ""),
    17: ("PB6", None, ""),
    18: ("NC", None, ""),
    19: ("PC7", "enc", "Encoder CS"),
    20: ("GND", "gnd", "Encoder GND"),
    21: ("PA9", "board", "USART1 TX (保留不接)"),
    22: ("PB2", None, ""),
    23: ("PA8", None, ""),
    24: ("PB1", "imu", "IMU nCS"),
    25: ("PB10", "imuA", "TX → IMU A RX"),
    26: ("PB15", "imu", "IMU MOSI"),
    27: ("PB4", "enc", "Encoder MISO"),
    28: ("PB14", "imu", "IMU MISO"),
    29: ("PB5", "board", "SPI1 MOSI (不接)"),
    30: ("PB13", "imu", "IMU SCK"),
    31: ("PB3", "enc", "Encoder SCK"),
    32: ("AGND", None, ""),
    33: ("PA10", "foot", "RX ← ESP32 GPIO17"),
    34: ("PC4", None, ""),
    35: ("PA2", "board", "USB 序列埠 (ST-LINK)"),
    36: ("NC", None, ""),
    37: ("PA3", "board", "USB 序列埠 (ST-LINK)"),
    38: ("NC", None, ""),
}

# 每個裝置的接線 (裝置端訊號, MCU 腳位, 排針, 備註)
WIRES = {
    "enc": [
        ("SCK (P2-3)", "PB_3", "CN10-31", ""),
        ("MISO / DO (P2-2)", "PB_4", "CN10-27", "接 encoder1"),
        ("CS (P2-4)", "PC_7", "CN10-19", ""),
        ("3.3V (P2-5)", "3.3V", "CN7-16 或 CN7-5", "不可接 5V"),
        ("GND (P2-1)", "GND", "CN10-20", ""),
    ],
    "imu": [
        ("SCK", "PB_13", "CN10-30", ""),
        ("MISO", "PB_14", "CN10-28", "旁邊 CN10-27 是 encoder，別插錯"),
        ("MOSI", "PB_15", "CN10-26", ""),
        ("nCS", "PB_1", "CN10-24", ""),
        ("DRDY", "PC_8", "CN10-2", "選配；沒接會自動改輪詢"),
        ("VDD", "3.3V", "CN7-16 或 CN7-5", ""),
        ("GND", "GND", "CN10-9", ""),
    ],
    "sd": [
        ("SCK", "PC_10", "CN7-1", ""),
        ("MISO", "PC_11", "CN7-2", ""),
        ("MOSI", "PC_12", "CN7-3", ""),
        ("CS", "PD_2", "CN7-4", ""),
        ("VCC", "5V / 3.3V", "CN7-18 / CN7-5", "有穩壓器接 5V，純 3.3V 模組接 CN7-5"),
        ("GND", "GND", "CN7-8 / 19 / 20", "卡片 FAT32"),
    ],
    "imuA": [
        ("IMU TX", "PC_5 (RX)", "CN10-6", "TX/RX 交叉接"),
        ("IMU RX", "PB_10 (TX)", "CN10-25", ""),
        ("GND", "GND", "任一 GND", "IMU 必須 3.3V TTL"),
    ],
    "imuB": [
        ("IMU TX", "PA_1 (RX)", "CN7-30", "TX/RX 交叉接"),
        ("IMU RX", "PA_0 (TX)", "CN7-28", ""),
        ("GND", "GND", "任一 GND", "IMU 必須 3.3V TTL"),
    ],
    "foot": [
        ("ESP32 GPIO17 (TX)", "PA_10 (RX)", "CN10-33", "115200"),
        ("—", "PA_9 (TX)", "CN10-21", "保留不接"),
        ("ESP32 GND", "GND", "CN10-9 / CN7-19", "一定要共地"),
        ("ESP32 電源", "—", "—", "自己的 USB 供電，不要用 NUCLEO 3.3V"),
    ],
}

NOTES = [
    "Encoder 串接：encoder1 板 P1 ↔ encoder2 板 P2 反接 (P1 第 n 腳 ↔ P2 第 6−n 腳)；encoder2 板 P1-4 (PROG) 接 GND。",
    "MISO 直接接到的那顆是 encoder1。編碼器板是 3.3V 設計，不可接 5V。",
    "UART IMU 兩顆都是 921600 baud (main.cpp UIMU_BAUD)，用 MT Manager 設定；輸出要開 Euler、Acceleration、Rate of Turn。",
    "ESP32 燒 final/esp32_foot_bridge (SEND_TIMESTAMP = true)，用 BLE 連左右腳足底感測器 (NB-FF2405103703 左 / NB-FF240510831F 右)。",
    "電源：行動電源接 ST-LINK USB (不亮就短路 JP1)；或 5V 接 CN7-6 E5V / 7~12V 接 CN7-24 VIN，JP5 改到 E5V。不要從 CN7-18 灌電。",
]

FONT = "PingFang TC, Noto Sans TC, Microsoft JhengHei, Helvetica, Arial, sans-serif"
MONO = "SF Mono, Menlo, Consolas, monospace"


def color(key):
    return DEVICES[key][0] if key else "#cbd5e1"


# ---------------------------------------------------------------------------
# SVG
# ---------------------------------------------------------------------------
def svg():
    W, H = 2000, 1110
    o = []
    a = o.append
    a(f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {W} {H}" width="{W}" height="{H}" '
      f'font-family="{FONT}">')
    a(f'<rect width="{W}" height="{H}" fill="#ffffff"/>')
    a(f'<text x="40" y="52" font-size="28" font-weight="700" fill="#0f172a">外骨骼紀錄器 最終版本 配線圖</text>')
    a(f'<text x="40" y="82" font-size="15" fill="#475569">NUCLEO-F446RE · final/enc_imu_sd_logger + final/esp32_foot_bridge · '
      f'全部接在板子正面 Morpho 公排針 (CN7 左、CN10 右)，由上往下為第 1 → 38 腳</text>')

    # ---- 板子與排針 --------------------------------------------------------
    row_h, top = 24, 150
    bx, bw = 500, 1000
    bh = 19 * row_h + 90
    a(f'<rect x="{bx}" y="{top-55}" width="{bw}" height="{bh}" rx="18" fill="#f1f5f9" stroke="#94a3b8" stroke-width="2"/>')
    a(f'<text x="{bx+bw/2}" y="{top-25}" text-anchor="middle" font-size="18" font-weight="700" fill="#334155">NUCLEO-F446RE (正面)</text>')

    def header(name, pins, x0, label_left_odd):
        # 兩欄：奇數 (左)、偶數 (右)
        cw = 54
        a(f'<text x="{x0+cw}" y="{top-6}" text-anchor="middle" font-size="15" font-weight="700" fill="#0f172a">{name}</text>')
        for r in range(19):
            y = top + r * row_h
            for c, n in enumerate((2 * r + 1, 2 * r + 2)):
                pname, key, desc = pins[n]
                cx = x0 + c * cw
                fill = color(key) if key else "#ffffff"
                txt = "#ffffff" if key else "#64748b"
                a(f'<rect x="{cx}" y="{y+2}" width="{cw-4}" height="{row_h-4}" rx="4" fill="{fill}" '
                  f'stroke="{color(key) if key else "#cbd5e1"}"/>')
                a(f'<text x="{cx+(cw-4)/2}" y="{y+16}" text-anchor="middle" font-size="11" font-family="{MONO}" '
                  f'fill="{txt}">{escape(pname)}</text>')
                # 腳位號
                side_left = (c == 0)
                nx = cx - 4 if side_left else cx + cw
                anchor = "end" if side_left else "start"
                a(f'<text x="{nx}" y="{y+16}" text-anchor="{anchor}" font-size="10" fill="#94a3b8">{n}</text>')
                if key:
                    lx = cx - 26 if side_left else cx + cw + 22
                    an = "end" if side_left else "start"
                    a(f'<text x="{lx}" y="{y+16}" text-anchor="{an}" font-size="12" fill="{color(key)}" '
                      f'font-weight="600">{escape(desc)}</text>')

    header("CN7", CN7, bx + 185, True)
    header("CN10", CN10, bx + bw - 185 - 104, False)

    # 板上元件標示
    a(f'<text x="{bx+bw/2}" y="{top+19*row_h+22}" text-anchor="middle" font-size="12" fill="#475569">'
      f'B1 按鈕 (PC13)：開始 / 停止　·　LD2 (PA5)：恆亮=準備好、快閃=原點 3 秒、慢閃=測量</text>')

    # ---- 裝置卡片 ----------------------------------------------------------
    def card(key, x, y, w):
        col, title, bus = DEVICES[key]
        rows = WIRES[key]
        h = 52 + 22 * len(rows)
        a(f'<rect x="{x}" y="{y}" width="{w}" height="{h}" rx="10" fill="#ffffff" stroke="{col}" stroke-width="2"/>')
        a(f'<rect x="{x}" y="{y}" width="{w}" height="32" rx="10" fill="{col}"/>')
        a(f'<rect x="{x}" y="{y+20}" width="{w}" height="12" fill="{col}"/>')
        a(f'<text x="{x+12}" y="{y+22}" font-size="15" font-weight="700" fill="#ffffff">{escape(title)}</text>')
        a(f'<text x="{x+w-12}" y="{y+22}" text-anchor="end" font-size="12" fill="#ffffff" font-family="{MONO}">{escape(bus)}</text>')
        for i, (sig, mcu, hdr, _note) in enumerate(rows):
            yy = y + 52 + 22 * i
            a(f'<text x="{x+12}" y="{yy}" font-size="12" fill="#0f172a">{escape(sig)}</text>')
            a(f'<text x="{x+w*0.47}" y="{yy}" font-size="12" font-family="{MONO}" fill="#334155">{escape(mcu)}</text>')
            a(f'<text x="{x+w-12}" y="{yy}" text-anchor="end" font-size="12" font-family="{MONO}" '
              f'font-weight="700" fill="{col}">{escape(hdr)}</text>')
        return y + h

    lw, rx_ = 430, 1530
    y = 110
    y = card("sd", 40, y, lw) + 20
    y = card("imuB", 40, y, lw) + 20
    card_pw_y = y
    # 電源卡 (左下)
    a(f'<rect x="40" y="{card_pw_y}" width="{lw}" height="150" rx="10" fill="#fff7f7" stroke="#dc2626" stroke-width="2"/>')
    a(f'<text x="52" y="{card_pw_y+24}" font-size="15" font-weight="700" fill="#dc2626">電源 (擇一)</text>')
    for i, t in enumerate([
        "A. 行動電源 → ST-LINK USB (不亮就短路 JP1)",
        "B. 外部 5V → CN7-6 E5V，GND → CN7-8，JP5 → E5V",
        "C. 外部 7~12V → CN7-24 VIN，JP5 → E5V",
        "3.3V 輸出：CN7-16 / CN7-5 (同一路)",
        "CN7-18 (5V) 只當輸出，不要灌電進去",
    ]):
        a(f'<text x="52" y="{card_pw_y+50+i*20}" font-size="12" fill="#334155">{escape(t)}</text>')

    y = 110
    y = card("enc", rx_, y, lw) + 20
    y = card("imu", rx_, y, lw) + 20
    y = card("imuA", rx_, y, lw) + 20
    y = card("foot", rx_, y, lw) + 20

    # ---- 下方：串接與資料流 ---------------------------------------------------
    by = 700
    a(f'<line x1="40" y1="{by-20}" x2="{W-40}" y2="{by-20}" stroke="#e2e8f0" stroke-width="2"/>')

    # Encoder daisy chain
    ex = 560
    a(f'<text x="{ex}" y="{by+10}" font-size="16" font-weight="700" fill="#2563eb">Encoder 串接 (daisy chain)</text>')
    def box(x, y, w, h, t, col, sub=""):
        a(f'<rect x="{x}" y="{y}" width="{w}" height="{h}" rx="8" fill="#ffffff" stroke="{col}" stroke-width="2"/>')
        a(f'<text x="{x+w/2}" y="{y+h/2-(6 if sub else -5)}" text-anchor="middle" font-size="13" font-weight="700" fill="{col}">{escape(t)}</text>')
        if sub:
            a(f'<text x="{x+w/2}" y="{y+h/2+14}" text-anchor="middle" font-size="11" fill="#475569">{escape(sub)}</text>')
    def arrow(x1, y1, x2, y2, col, label="", dash=False, ly=-6):
        d = ' stroke-dasharray="6 4"' if dash else ""
        a(f'<line x1="{x1}" y1="{y1}" x2="{x2}" y2="{y2}" stroke="{col}" stroke-width="2"{d} marker-end="url(#ah{col[1:]})"/>')
        if label:
            a(f'<text x="{(x1+x2)/2}" y="{(y1+y2)/2+ly}" text-anchor="middle" font-size="11" fill="{col}">{escape(label)}</text>')
    cols = {DEVICES[k][0] for k in DEVICES} | {"#475569"}
    a('<defs>' + "".join(
        f'<marker id="ah{c[1:]}" viewBox="0 0 10 10" refX="9" refY="5" markerWidth="7" markerHeight="7" orient="auto-start-reverse">'
        f'<path d="M0,0 L10,5 L0,10 z" fill="{c}"/></marker>' for c in cols) + '</defs>')

    blue = "#2563eb"
    box(ex, by+30, 150, 60, "NUCLEO SPI1", blue, "SCK · MISO · CS")
    box(ex+230, by+30, 170, 60, "encoder1 板", blue, "P2 ← MCU   P1 → 下一顆")
    box(ex+480, by+30, 170, 60, "encoder2 板", blue, "P2 ← encoder1 P1")
    arrow(ex+150, by+60, ex+230, by+60, blue, "P2 (同名)")
    arrow(ex+400, by+60, ex+480, by+60, blue, "P1→P2 反接")
    a(f'<text x="{ex+565}" y="{by+112}" text-anchor="middle" font-size="12" fill="{blue}">P1-4 (PROG) → GND</text>')
    a(f'<text x="{ex}" y="{by+132}" font-size="12" fill="#334155">反接：P1 第 n 腳 ↔ P2 第 6−n 腳 (3.3V↔3.3V、CS↔CS、SCK↔SCK、PROG↔MISO、GND↔GND)</text>')
    a(f'<text x="{ex}" y="{by+152}" font-size="12" fill="#334155">MISO 直接接到的那顆 = encoder1 (右髖 enc1 / 左髖 enc2)</text>')

    # 足底資料流
    fy = by + 190
    pur = "#7c3aed"
    a(f'<text x="{ex}" y="{fy}" font-size="16" font-weight="700" fill="{pur}">足底感測器資料流</text>')
    box(ex, fy+20, 150, 60, "左腳鞋墊", pur, "NB-FF2405103703")
    box(ex, fy+95, 150, 60, "右腳鞋墊", pur, "NB-FF240510831F")
    box(ex+250, fy+55, 170, 64, "ESP32", pur, "final/esp32_foot_bridge")
    box(ex+560, fy+55, 150, 64, "NUCLEO", pur, "PA_10 (CN10-33)")
    arrow(ex+150, fy+50, ex+250, fy+75, pur, "BLE", dash=True)
    arrow(ex+150, fy+125, ex+250, fy+100, pur, "BLE", dash=True, ly=16)
    arrow(ex+420, fy+87, ex+560, fy+87, pur, "GPIO17 TX → RX")
    a(f'<text x="{ex+635}" y="{fy+142}" text-anchor="middle" font-size="11" fill="#475569">115200 · 47-byte 封包 · 共地</text>')

    # 注意事項
    ny = by + 10
    nx = 40
    a(f'<text x="{nx}" y="{ny}" font-size="16" font-weight="700" fill="#0f172a">注意</text>')
    tips = [
        "UART：IMU TX → MCU RX 交叉接",
        "接反時完全收不到資料",
        "UART IMU 兩顆 921600 baud",
        "IMU 的 UART 必須 3.3V TTL",
        "SPI IMU MISO 在 CN10-28，",
        "  旁邊 CN10-27 是 encoder",
        "ESP32 自己用 USB 供電",
        "所有裝置一定要共地",
        "microSD 格式化為 FAT32",
        "SD 不要照舊 foot_sensor_uart 接法",
        "  (舊版在 PA5~7/PB6)",
    ]
    for i, t in enumerate(tips):
        a(f'<text x="{nx}" y="{ny+28+i*21}" font-size="12.5" fill="#334155">• {escape(t)}</text>' if not t.startswith("  ")
          else f'<text x="{nx+12}" y="{ny+28+i*21}" font-size="12.5" fill="#334155">{escape(t.strip())}</text>')

    # 圖例
    ly = H - 40
    lx = 40
    for k in ["enc", "imu", "sd", "imuA", "imuB", "foot", "pwr", "gnd", "board"]:
        col, title, _ = DEVICES[k]
        a(f'<rect x="{lx}" y="{ly-12}" width="14" height="14" rx="3" fill="{col}"/>')
        a(f'<text x="{lx+20}" y="{ly}" font-size="12" fill="#334155">{escape(title)}</text>')
        lx += 22 + 13 * len(title) + 14
    a('</svg>')
    return "\n".join(o)


# ---------------------------------------------------------------------------
# Markdown
# ---------------------------------------------------------------------------
def md():
    L = ["# 最終版本配線表", "",
         "適用：`final/enc_imu_sd_logger` (NUCLEO-F446RE) + `final/esp32_foot_bridge` (ESP32)。",
         "全部接在 NUCLEO **正面的 Morpho 公排針** (CN7 = 左側、CN10 = 右側)。",
         "本檔與 `wiring.svg` 由 `enc_imu_sd_logger/tools/gen_wiring.py` 產生，改接線請改該程式後重新執行。", "",
         "![配線圖](wiring.svg)", "",
         "## 各裝置接線", ""]
    for key, rows in WIRES.items():
        col, title, bus = DEVICES[key]
        L += [f"### {title}" + (f" — {bus}" if bus else ""), "",
              "| 裝置端 | MCU 腳位 | 排針 | 備註 |", "|---|---|---|---|"]
        L += [f"| {s} | `{m}` | **{h}** | {n} |" for s, m, h, n in rows]
        L.append("")
    L += ["## 注意事項", ""] + [f"- {n}" for n in NOTES] + [""]
    L += ["## Morpho 排針總表 (只列有用到的腳)", "",
          "| 排針 | MCU | 用途 |", "|---|---|---|"]
    for name, pins in (("CN7", CN7), ("CN10", CN10)):
        for n, (p, k, d) in pins.items():
            if k:
                L.append(f"| {name}-{n} | `{p}` | {DEVICES[k][1] if k not in ('pwr', 'gnd', 'board') else ''}{' ' if k not in ('pwr','gnd','board') else ''}{d} |".replace("|  ", "| "))
    L += ["", "## 依介面整理", "",
          "| 裝置 | 介面 | 使用腳位 |", "|---|---|---|",
          "| Encoder ×2 | SPI1 | PB_3、PB_4、PC_7 |",
          "| SPI IMU | SPI2 | PB_13、PB_14、PB_15、PB_1、(PC_8) |",
          "| microSD | SPI3 | PC_10、PC_11、PC_12、PD_2 |",
          "| 足底 ESP32 | USART1 | PA_10 (PA_9 保留) |",
          "| UART IMU A | USART3 | PC_5 (RX)、PB_10 (TX) |",
          "| UART IMU B | UART4 | PA_1 (RX)、PA_0 (TX) |",
          "| 板上 | | PA_2/PA_3 USB 序列埠、PA_5 LD2、PC_13 B1、PA_13/PA_14 SWD |", ""]
    return "\n".join(L)


if __name__ == "__main__":
    (OUT_DIR / "wiring.svg").write_text(svg(), encoding="utf-8")
    (OUT_DIR / "WIRING.md").write_text(md(), encoding="utf-8")
    print("wrote", OUT_DIR / "wiring.svg", "and", OUT_DIR / "WIRING.md")
