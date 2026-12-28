# ESP32-S3 Wireless Probe

基于两块 ESP32-S3（8MB Embedded Flash，无 PSRAM）与 **ESP-IDF 6.1.1** 的无线烧录调试工具。

## 功能

- **CMSIS-DAP v2 SWD / JTAG**：兼容 OpenOCD / Keil / pyOCD，支持 `64B / 256B / 1024B` 与 Compat 模式，物理分离引脚，零拷贝 `W=4` 流水线与 `IRAM_ATTR` 快速 Bank-1 GPIO。
- **USB ISP 串口透传**：接收端 USB Host 支持 CDC-ACM / CH34x / CP210x / FTDI / HUB（自动忽略非串口设备并按优先级选口），透传数据、波特率与 DTR/RTS 控制信号。
- **高速抗干扰无线链路**：ESP-NOW v2（`1440B` MTU），5 档自适应速率（最高 **`HT20 MCS7-72.2M`**），CDC `W=4` 滑动窗口 + 动态 RTO/拥塞降窗。
- **本地触控切换**：发射机 ST7789 (320×172) + CST816D + LVGL 9.6.0，大按键一键切换互斥模式：
  - `DAP/JTAG`：`0x0D28:0x0204`（WinUSB）
  - `USB ISP`：`0x303A:0x8301`（CDC-ACM，Windows 原生 `usbser.sys`）

## 目录结构

```text
├── components/
│   ├── board_config/      # 引脚定义与共享类型
│   ├── dap_common/        # CMSIS-DAP v2 常量与包长解析
│   └── wireless_link/     # ESP-NOW v2 多通道协议栈
├── firmware_tx/           # 发射机 (CherryUSB + LCD/Touch + LVGL 9.6)
├── firmware_rx/           # 接收机 (SWD/JTAG 引擎 + USB Host 透传)
├── hardware/              # 原理图 PDF、Layout 与实物照
├── docs/                  # 架构设计与测试基准报告
└── tools/                 # idf61.ps1、CDC 回归脚本、espnow_jammer
```

## 接收机 `H2` 接线

| `H2` 脚位 | 信号 (GPIO) | SWD 接法 | JTAG 接法 (STM32G474) |
| :---: | :--- | :--- | :--- |
| 4 | `TCK` (`IO38`) | — | `PA14` (JTCK) |
| 5 | `TDI` (`IO39`) | — | `PA15` (JTDI) |
| 6 | `TDO` (`IO40`) | — | `PB3` (JTDO) |
| 7 | `TMS` (`IO41`) | — | `PA13` (JTMS) |
| 8 | `TRST` (`IO42`) | — | `PB4` (NJTRST, 可选) |
| 10 / 11 | `SWDIO` / `SWCLK` (`IO33`/`IO34`) | `SWDIO` / `SWCLK` | 不接 |
| 12 | `nRST` (`IO48`) | `NRST` | `NRST` |
| 3 / 9 / 13 | `GND` | `GND` | `GND` |

## 构建与烧录

```powershell
# 编译（tools/idf61.ps1 自动加载 IDF 6.1.1、xtensa 与 riscv32 工具链）
powershell -ExecutionPolicy Bypass -File tools/idf61.ps1 -C firmware_rx build
powershell -ExecutionPolicy Bypass -File tools/idf61.ps1 -C firmware_tx build

# 显式指定串口烧录（请勿混用默认端口）
$py = "C:\Espressif\tools\python\v6.1.1\venv\Scripts\python.exe"
& $py -m esptool --chip esp32s3 -p COM5 -b 460800 --before default-reset --after hard-reset write-flash --flash-mode dio --flash-freq 80m --flash-size 8MB 0x0 firmware_rx\build\bootloader\bootloader.bin 0x8000 firmware_rx\build\partition_table\partition-table.bin 0x10000 firmware_rx\build\wireless_probe_rx.bin --skip-flashed
& $py -m esptool --chip esp32s3 -p COM6 -b 460800 --before default-reset --after hard-reset write-flash --flash-mode dio --flash-freq 80m --flash-size 8MB 0x0 firmware_tx\build\bootloader\bootloader.bin 0x8000 firmware_tx\build\partition_table\partition-table.bin 0x10000 firmware_tx\build\wireless_probe_tx.bin --skip-flashed
```

## 快速使用

```powershell
# OpenOCD SWD / JTAG（STM32G474）
openocd -f interface/cmsis-dap.cfg -c "transport select swd; adapter speed 4000" -f target/stm32g4x.cfg -c "init; halt; shutdown"
openocd -f interface/cmsis-dap.cfg -c "transport select jtag; adapter speed 2000" -f target/stm32g4x.cfg -c "init; scan_chain; shutdown"

# 无线串口烧录（假设发射机 CDC 枚举为 COM8）
python -m esptool -p COM8 -b 1500000 chip-id
```

**UART0 调试命令（`115200`）**：
- TX (`COM6`)：`MODE DAP` | `MODE ISP` | `PKT 64|256|1024` | `FLIP` | `STATUS`
- RX (`COM5`)：`LOOPBACK ON` | `LOOPBACK OFF` | `STATUS`

## 文档

- 架构与队列/缓冲详解：[docs/ARCHITECTURE.md](docs/ARCHITECTURE.md)
- 需求与引脚设计：[docs/REQUIREMENTS_AND_DESIGN.md](docs/REQUIREMENTS_AND_DESIGN.md)
- 测试过程、修复记录与性能基准：[docs/BENCHMARKS_AND_TESTS.md](docs/BENCHMARKS_AND_TESTS.md)
