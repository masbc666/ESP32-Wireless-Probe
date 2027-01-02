# ESP32-S3 Wireless Probe

[![License: MITNC-1.1](https://img.shields.io/badge/License-MITNC--1.1-red.svg)](https://github.com/the-shop/mitnc/blob/v1.1/LICENSE)

基于两块 **ESP32-S3（8MB Embedded Quad Flash，无 PSRAM）** 与 **ESP-IDF 6.1.1** 的高性能无线调试与串口烧录工具。

## 功能特性

- **CMSIS-DAP v2 SWD / JTAG**：兼容 OpenOCD / Keil / pyOCD，SWD 与 JTAG 引脚物理分离，支持零插拔三接口共存与屏幕一键配置：
  - **64B 分片合包模式（`64B / 256B / 1024B`）**：USB Full-Speed 单包上限 `64 B`。大包模式下发射机自动将多个 `64 B` 分片合并为完整的 `256 B / 1024 B` CMSIS-DAP 命令包后再无线转发，大幅降低空口往返次数。
  - **Compat 兼容模式（`256B-C / 1024B-C`）**：兼容部分按整包补零或非紧凑拆包发送的上位机软件，结合短延迟合并与命令边界识别保证报文完整解析。
  - **高 / 低速时钟开关（`SPD: HI / LO`）**：`HI`（默认）在 `≥ 4 MHz` 时启用极致 GPIO Bank-1 翻转速率；`LO` 严格按上位机请求频率限速，适合长杜邦线或边沿敏感目标。
- **USB ISP 无线串口透传**：接收端 USB Host 支持 `CH34x / CH343 / CP210x / FTDI / CDC-ACM / USB HUB`（按优先级自动选口并过滤非串口设备），无损透传串口数据、动态波特率、`DTR / RTS` 自动下载控制与 `BREAK` 信号，支持高达 `1.5 ~ 2.0 Mbps` 的 `esptool` 无线烧录。
- **高速抗干扰无线链路**：基于 ESP-NOW v2（`1440 B` 净载荷 + 硬件 AES-128-CCMP 加密），支持双端 5 档 PHY 速率自适应（最高 **`HT20 MCS7-72.2M`**，弱信号/同频干扰自动降档保通）、独立分通道 ACK 队列、CDC `W=4` Go-Back-N 滑动窗口与断链自动会话重同步。
- **深度内存与执行优化**：双端启用 **QIO 80 MHz + 32 KB I-Cache** 与核心热路径 **IRAM 驻留**（`linker.lf`）；发射机按模式按需分配 DAP 环形缓冲，LVGL 状态快照差分刷新消除 10 Hz 全屏重绘。
- **本地触控切换**：发射机采用 **1.47" IPS `172×320` 触控屏（ST7789 I80 + CST816D）** + **LVGL 9.6.0**，大按键一键切换互斥模式（自动持久化至 NVS）：
  - `DAP/JTAG`：`0x0D28:0x0204`（`ESPWirelessProbe DAP&JTAG`，MS OS 1.0 WinUSB）
  - `USB ISP`：`0x303A:0x8301`（`ESPWirelessProbe ISP`，CDC-ACM，Windows 原生 `usbser.sys`）

## 目录结构

```text
├── components/
│   ├── connection_config.h # 无线配对 MAC、信道与 AES-128-CCMP 加密统一配置
│   ├── board_config/       # TX/RX 引脚定义与共享协议类型
│   ├── dap_common/         # CMSIS-DAP v2 常量、包长解析与 IRAM 链接规则
│   └── wireless_link/      # ESP-NOW v2 多通道协议栈与 IRAM 链接规则
├── firmware_tx/            # 发射机 (CherryUSB 1.6.1 + LCD/Touch + LVGL 9.6.0)
├── firmware_rx/            # 接收机 (Core 1 SWD/JTAG 引擎 + Core 0 USB Host 透传)
├── hardware/               # 原理图 PDF 与 PCB Layout
├── scripts/                # Windows 端口与设备显示名一键设置脚本
└── docs/                   # 架构设计、硬件规格与测试基准报告
```

## 烧录前必做：配置配对 MAC 与加密

本工程通过两块 ESP32-S3 的 **Wi-Fi STA MAC 地址**进行一对一静态配对，默认启用 **ESP-NOW 硬件 AES-128-CCMP 加密**。**复刻或更换开发板时只需修改 [components/connection_config.h](components/connection_config.h) 这一个文件**，发射机与接收机共用该配置。

1. **读取两块开发板的 STA MAC**（任选其一）：
   - 使用 `esptool`：`esptool --chip esp32s3 -p <PORT> read-mac`
   - 或先烧录一次后查看 UART0（`115200`）启动日志中的 `local=XX:XX:XX:XX:XX:XX`
2. **编辑 [components/connection_config.h](components/connection_config.h)**：
   - `RX_MAC_ADDRESS`：接收机（RX）的 Wi-Fi STA MAC
   - `TX_MAC_ADDRESS`：发射机（TX）的 Wi-Fi STA MAC
   - `ESPNOW_CHANNEL`：固定 Wi-Fi 信道（默认 `6`，双端须一致）
   - `ENABLE_ENCRYPTION`：是否启用硬件 AES-128-CCMP 加密（`true` / `false`）
   - `ENCRYPTION_KEY`：16 字节 ASCII AES-128 密钥（复刻时请务必修改默认值）

> 修改完成后分别重新编译并烧录 `firmware_rx` 与 `firmware_tx` 即可。

## 环境依赖与构建

### 1. 基础环境与组件
- **ESP-IDF `6.1.1`**（目标芯片 `esp32s3`，Flash 配置 `8MB` QIO 80 MHz，无 PSRAM）
- **组件依赖**（由 IDF Component Manager 按 `idf_component.yml` **自动拉取**）：
  - 发射机（[firmware_tx/main/idf_component.yml](firmware_tx/main/idf_component.yml)）：`cherry-embedded/cherryusb == 1.6.1`、`lvgl/lvgl == 9.6.0`
  - 接收机（[firmware_rx/main/idf_component.yml](firmware_rx/main/idf_component.yml)）：`espressif/usb ^1.6.1`、`usb_host_cdc_acm ^2.4.1`、`usb_host_ch34x_vcp ^2.2.1`、`usb_host_cp210x_vcp ^2.2.0`、`usb_host_ftdi_vcp ^2.1.1`

### 2. 编译与烧录

激活 ESP-IDF `6.1.1` 环境后，分别编译并烧录接收机与发射机（将 `<RX_PORT>` / `<TX_PORT>` 替换为实际串口）：

```bash
# 接收机 (RX)
cd firmware_rx
idf.py set-target esp32s3
idf.py build
idf.py -p <RX_PORT> flash

# 发射机 (TX)
cd ../firmware_tx
idf.py set-target esp32s3
idf.py build
idf.py -p <TX_PORT> flash
```

> **Flash 模式提示**：默认配置启用了 **QIO 80 MHz**（针对 ESP32-S3 8MB 嵌入式 Quad Flash 验证通过）。如复刻板更换了不支持 QIO 80 MHz 的第三方外置 Flash 颗粒，请在 `sdkconfig.defaults` 中改回 `CONFIG_ESPTOOLPY_FLASHMODE_DIO=y`。

## 接收机 `H2` 接线

| `H2` 脚位 | 信号 (GPIO) | SWD 接法 | JTAG 接法 (STM32G474) | JTAG 接法 (ESP32-S3) |
| :---: | :--- | :--- | :--- | :--- |
| 4 | `TCK` (`IO38`) | — | `PA14` (JTCK) | `GPIO39` (MTCK) |
| 5 | `TDI` (`IO39`) | — | `PA15` (JTDI) | `GPIO41` (MTDI) |
| 6 | `TDO` (`IO40`) | — | `PB3` (JTDO) | `GPIO40` (MTDO) |
| 7 | `TMS` (`IO41`) | — | `PA13` (JTMS) | `GPIO42` (MTMS) |
| 8 | `TRST` (`IO42`) | — | `PB4` (NJTRST, 可选) | 不接 |
| 10 / 11 | `SWDIO` / `SWCLK` (`IO33`/`IO34`) | `SWDIO` / `SWCLK` | 不接 | 不接 |
| 12 | `nRST` (`IO48`) | `NRST` | `NRST` | `EN` / `RST` (可选，勿双板并联) |
| 3 / 9 / 13 | `GND` | `GND` | `GND` | `GND` |

> - **零插拔三口共存**：`SWD` 与 `JTAG` 引脚物理分离，可同时接两块目标板（如 `SWD→STM32`、`JTAG + USB2 ISP→ESP32-S3`）；切至 `USB ISP` 模式时 `H2` 自动释放为高阻态。
> - **ESP32-S3 外部 JTAG 提示**：出厂默认 JTAG 路由至片内 USB-JTAG，需烧写 `STRAP_JTAG_SEL=1` 并上电将 `GPIO3` 拉低（推荐）或烧写 `DIS_USB_JTAG=1`；注意 `TDI→41 / TDO→40 / TMS→42` 切勿按序号直连。

## 快速使用

```bash
# OpenOCD SWD / JTAG（STM32G474 示例）
openocd -f interface/cmsis-dap.cfg -c "transport select swd; adapter speed 4000" -f target/stm32g4x.cfg -c "init; halt; shutdown"
openocd -f interface/cmsis-dap.cfg -c "transport select jtag; adapter speed 2000" -f target/stm32g4x.cfg -c "init; scan_chain; shutdown"

# OpenOCD ESP32-S3 双核无线 JTAG（需使用 openocd-esp32）
openocd -f interface/cmsis-dap.cfg -c "transport select jtag" -f target/esp32s3.cfg -c "adapter speed 4000; init; halt; shutdown"

# 无线串口烧录（将 <CDC_PORT> 替换为发射机枚举出的虚拟串口）
python -m esptool -p <CDC_PORT> -b 1500000 chip-id
```

### Windows 设备显示名一键设置（可选）

在两种模式下各接入电脑一次后，运行 [scripts/win_rename_isp_port.bat](scripts/win_rename_isp_port.bat)（或在管理员 PowerShell 运行 [scripts/win_rename_isp_port.ps1](scripts/win_rename_isp_port.ps1)），即可在设备管理器与串口工具中统一显示为：

- `ESPWirelessProbe ISP (COMx)`（`VID_303A&PID_8301`）
- `ESPWirelessProbe DAP&JTAG`（`VID_0D28&PID_0204`，按 USB 描述符精确匹配，不影响其他 DAPLink）

支持 `-Check`（只读检查）与 `-Restore`（恢复默认名称）。

## 串口控制与自动化调试（UART0, `115200`）

双端在板载 CH343P 调试串口（`UART_NUM_0`，`115200 bps`，`\r\n` 换行）内置轻量命令行任务 `console_cmd_task()`，与屏幕触控共用同一套控制路径，便于自动化脚本测试与状态监控：

| 端 | 命令 | 作用 |
| :---: | :--- | :--- |
| TX | `MODE DAP` / `MODE ISP` | 切换互斥模式（保存 NVS、同步通知接收机并重启重新枚举 USB） |
| TX | `PKT 64` / `PKT 256` / `PKT 1024` | 设置并保存 DAP 包长（空闲时立即生效） |
| TX | `CLK HI` / `CLK LO` | 切换高 / 低速时钟模式（保存 NVS 并实时同步至接收机） |
| TX | `FLIP` | 翻转屏幕显示与触控坐标 180° 并持久化 |
| TX | `STATUS` | 输出模式、时钟、速率档位、链路/RSSI、串口统计及 `heap / min / blk` 内存水位 |
| RX | `LOOPBACK ON` / `LOOPBACK OFF` | 无目标 USB 串口设备时开启 / 关闭软件回环 |
| RX | `STATUS` | 输出模式、时钟、速率档位、目标设备、无线统计及 `heap / min` 内存水位 |

## 文档

- 系统架构、双核拓扑与缓冲/流控设计：[docs/ARCHITECTURE.md](docs/ARCHITECTURE.md)
- 需求分析、硬件引脚与协议规格：[docs/REQUIREMENTS_AND_DESIGN.md](docs/REQUIREMENTS_AND_DESIGN.md)
- 实机测试、问题修复与性能基准：[docs/BENCHMARKS_AND_TESTS.md](docs/BENCHMARKS_AND_TESTS.md)

## 许可证

本项目自研代码与文档采用 **[MIT + No Capture License (MITNC-1.1)](LICENSE)**（`LicenseRef-MITNC-1.1`，详见 [the-shop/mitnc](https://github.com/the-shop/mitnc)）。第三方组件依赖遵循各自上游许可证。
