# ESP32-S3 Wireless Probe

[![License: MITNC-1.1](https://img.shields.io/badge/License-MITNC--1.1-red.svg)](https://github.com/the-shop/mitnc/blob/v1.1/LICENSE)

基于两块 **ESP32-S3（8MB Embedded Flash，无 PSRAM）** 与 **ESP-IDF 6.1.1** 的无线烧录调试工具。

## 功能特性

- **CMSIS-DAP v2 SWD / JTAG**：兼容 OpenOCD / Keil / pyOCD，SWD 与 JTAG 引脚物理分离，支持在屏幕一键切换工作包长与时钟模式：
  - **64B 分片合包模式（`64B / 256B / 1024B`）**：USB Full-Speed 单包上限为 `64 B`。开启大包模式后，发射机会自动将多个 `64 B` 分片合并为完整的 `256 B / 1024 B` CMSIS-DAP 命令包后再无线转发，大幅减少通信往返次数、提升烧录速度。
  - **Compat 兼容模式（`256B-C / 1024B-C`）**：面向部分不按实际命令长度截断、而是把 USB 包补零填充到整包长度或非紧凑拆包发送的上位机软件，通过短延迟合并与边界识别确保命令完整解析。
  - **高 / 低速时钟开关（`SPD: HI / LO`）**：`HI`（默认）在 `≥ 4 MHz` 时启用极致翻转速度；`LO` 严格限制实际输出频率不超过上位机请求值，适合长杜邦线或边沿敏感芯片。
- **USB ISP 串口透传**：接收端 USB Host 支持 `CDC-ACM / CH34x / CP210x / FTDI / USB HUB`（自动忽略非串口设备并按优先级选口），同步透传串口数据、波特率与 `DTR / RTS` 自动下载控制信号。
- **高速抗干扰无线链路**：基于 ESP-NOW v2（`1440 B` MTU），支持发射端与接收端双向 5 档 PHY 速率自适应调整（最高 **`HT20 MCS7-72.2M`**，弱信号/强干扰下自动降档保通），CDC 支持 `W=4` 滑动窗口与动态退避。
- **本地触控切换**：发射机采用 **鱼鹰光电 1.47" IPS `172×320` 触控屏幕（BTB 接口版本，ST7789 + CST816D）** + **LVGL 9.6.0**，大按键一键切换互斥模式（设置自动保存到 NVS）：
  - `DAP/JTAG`：`0x0D28:0x0204`（`ESPWirelessProbe DAP&JTAG`，WinUSB）
  - `USB ISP`：`0x303A:0x8301`（`ESPWirelessProbe ISP`，CDC-ACM，Windows 原生 `usbser.sys`）

## 目录结构

```text
├── components/
│   ├── board_config/      # 引脚定义与共享类型
│   ├── dap_common/        # CMSIS-DAP v2 常量与包长解析
│   └── wireless_link/     # ESP-NOW v2 多通道协议栈与配对 Kconfig
├── firmware_tx/           # 发射机 (CherryUSB + LCD/Touch + LVGL 9.6)
├── firmware_rx/           # 接收机 (SWD/JTAG 引擎 + USB Host 透传)
├── hardware/              # 原理图 PDF 与 Layout
├── scripts/               # Windows 端口与设备显示名一键设置脚本
└── docs/                  # 架构设计与测试基准报告
```

## 烧录前必做：配置配对 MAC 地址

本工程使用两块 ESP32-S3 的 **Wi-Fi STA MAC 地址**进行静态一对一配对，**复刻或更换开发板时必须先修改 MAC 地址再编译烧录**，否则发射机与接收机无法互通。

1. **读取两块开发板的 STA MAC**（任选一种方式）：
   - 使用 `esptool` 读取：`esptool --chip esp32s3 -p <PORT> read-mac`
   - 或先烧录一次后查看 UART0（`115200`）启动日志中的 `local=XX:XX:XX:XX:XX:XX`
2. **填写配对 MAC 与信道**（任选一种方式，详见 [components/wireless_link/Kconfig](components/wireless_link/Kconfig) 顶部大段注释）：
   - **推荐（`menuconfig`）**：分别在 `firmware_tx` 和 `firmware_rx` 目录执行 `idf.py menuconfig`，进入 `Wireless Probe Link Configuration`，填入：
     - `WL_TX_STA_MAC`：发射机（TX）的 Wi-Fi STA MAC
     - `WL_RX_STA_MAC`：接收机（RX）的 Wi-Fi STA MAC
     - `WL_ESPNOW_CHANNEL`：固定 Wi-Fi 信道（默认 `6`，两端必须一致）
   - **直接改默认值**：编辑 [components/wireless_link/Kconfig](components/wireless_link/Kconfig) 中 `WL_TX_STA_MAC` / `WL_RX_STA_MAC` 的 `default` 值（若目录中已存在旧 `sdkconfig`，需删除旧 `sdkconfig` 后重新编译才会生效）。

> 两端固件必须使用**完全相同的一组** TX/RX MAC 与相同的 `WL_ESPNOW_CHANNEL`；相关加载代码位于 [components/wireless_link/wireless_link.c](components/wireless_link/wireless_link.c)（搜 `[IMPORTANT / 烧录前必改]` 即可定位）。

## 环境依赖与构建

### 1. 基础环境
- **ESP-IDF `6.1.1`**（目标芯片 `esp32s3`，Flash 配置 `8MB` Quad，关闭 PSRAM）
- **组件依赖**（由 IDF Component Manager 根据 `idf_component.yml` **自动下载**，无需手动安装）：
  - 发射机 `firmware_tx/main/idf_component.yml`：
    - `cherry-embedded/cherryusb == 1.6.1`
    - `lvgl/lvgl == 9.6.0`
  - 接收机 `firmware_rx/main/idf_component.yml`：
    - `espressif/usb ^1.6.1`
    - `espressif/usb_host_cdc_acm ^2.4.1`
    - `espressif/usb_host_ch34x_vcp ^2.2.1`
    - `espressif/usb_host_cp210x_vcp ^2.2.0`
    - `espressif/usb_host_ftdi_vcp ^2.1.1`

### 2. 编译与烧录

打开已激活 ESP-IDF `6.1.1` 环境的终端后，分别编译并烧录发射机与接收机（将 `<RX_PORT>` / `<TX_PORT>` 替换为你的实际串口，如 `COM5` / `/dev/ttyACM0`）：

```bash
# 接收机 (RX)
cd firmware_rx
idf.py set-target esp32s3
idf.py menuconfig   # 检查并填写 TX/RX 配对 MAC
idf.py build
idf.py -p <RX_PORT> flash

# 发射机 (TX)
cd ../firmware_tx
idf.py set-target esp32s3
idf.py menuconfig   # 填写与接收机相同的 TX/RX 配对 MAC
idf.py build
idf.py -p <TX_PORT> flash
```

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

> - **零插拔三口共存**：`SWD` 与 `JTAG` 引脚物理分离，可同时接两块目标板（如 `SWD→STM32G474`、`JTAG+USB2 ISP→ESP32-S3`）；切至 `USB ISP` 模式时 `H2` 自动释放为高阻，互不干扰。
> - **ESP32-S3 外部 JTAG 提示**：出厂默认 JTAG 路由至片内 USB-JTAG，需烧写 `STRAP_JTAG_SEL=1` 并上电将 `GPIO3` 拉低（推荐，可切回内置 USB-JTAG）或烧写 `DIS_USB_JTAG=1`；注意 `TDI→41 / TDO→40 / TMS→42` 切勿按序号直连。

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

Windows 内置 `usbser.inf` 默认会将所有 CDC-ACM 串口显示为 `USB 串行设备 (COMx)`，且早期缓存的 WinUSB 设备可能保留旧名。在两种模式下各接入电脑一次后，双击运行 [scripts/win_rename_isp_port.bat](scripts/win_rename_isp_port.bat)（或在管理员 PowerShell 中运行 `scripts\win_rename_isp_port.ps1`），即可在设备管理器与串口工具中统一显示为：

- `ESPWirelessProbe ISP (COMx)`（`VID_303A&PID_8301`）
- `ESPWirelessProbe DAP&JTAG`（`VID_0D28&PID_0204`，严格按 USB 描述符匹配本机探针，不影响其他 DAPLink）

脚本支持 `-Check`（只读检查，无需管理员权限）与 `-Restore`（恢复默认显示名）。

## 文档

- 架构与队列/缓冲详解：[docs/ARCHITECTURE.md](docs/ARCHITECTURE.md)
- 需求与引脚设计：[docs/REQUIREMENTS_AND_DESIGN.md](docs/REQUIREMENTS_AND_DESIGN.md)
- 测试过程、修复记录与性能基准：[docs/BENCHMARKS_AND_TESTS.md](docs/BENCHMARKS_AND_TESTS.md)

## 串口控制与自动化调试（UART0, `115200`）

发射机与接收机均在板载 CH343P 调试串口（`UART_NUM_0`，`115200 bps`，`\r\n` 换行）内置了轻量命令行任务 `console_cmd_task()`，与屏幕触控共用同一套控制回调，方便脚本自动化切换模式或查看状态；不发送指令时完全静默，不影响主 USB OTG 透传与 DAP 通信。

| 端 | 命令 | 作用 |
| :---: | :--- | :--- |
| TX | `MODE DAP` / `MODE ISP` | 切换至 `DAP/JTAG` 或 `USB ISP` 模式（保存 NVS、经 `CH_SYS` 通知接收机并重启重新枚举 USB） |
| TX | `PKT 64` / `PKT 256` / `PKT 1024` | 设置并保存 DAP 包长（当前空闲时立即生效） |
| TX | `CLK HI` / `CLK LO` | 切换高 / 低速时钟模式（保存 NVS 并通过 `CH_SYS` 实时同步至接收机） |
| TX | `FLIP` | 翻转屏幕显示与触控坐标 180° |
| TX | `STATUS` | 输出当前模式、时钟档位、`rate`、链路状态、RSSI 及目标串口统计 |
| RX | `LOOPBACK ON` / `LOOPBACK OFF` | 无目标 USB 串口设备时开启 / 关闭软件回环（用于链路测试） |
| RX | `STATUS` | 输出模式、时钟档位、`rate`、目标设备与 ESP-NOW 收发错误统计 |

**实现位置与切换流程**：
- 发射机：[firmware_tx/main/main.c](firmware_tx/main/main.c)（`console_cmd_task()`、`on_mode_switch_requested()`、`sys_task()`）——保存 NVS → `wl_sys_set_mode()` 等待接收机 ACK → 停止当前 USB 栈 → `esp_restart()` 重新枚举。
- 接收机：[firmware_rx/main/main.c](firmware_rx/main/main.c)（`on_sys_mode()`、`heartbeat_task()`、`console_cmd_task()`）——收到模式变更或心跳同步后在调试引擎与 USB Host 透传之间互斥切换并清空缓冲。

## 许可证

本项目自研代码与文档采用 **[MIT + No Capture License (MITNC-1.1)](LICENSE)**（`LicenseRef-MITNC-1.1`，源码可用协议，详见 [the-shop/mitnc](https://github.com/the-shop/mitnc)）。第三方组件依赖遵循各自上游许可证。
