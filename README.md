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
  - `DAP/JTAG`：`0x0D28:0x0204`（WinUSB）
  - `USB ISP`：`0x303A:0x8301`（CDC-ACM，Windows 原生 `usbser.sys`）

## 目录结构

```text
├── components/
│   ├── board_config/      # 引脚定义与共享类型
│   ├── dap_common/        # CMSIS-DAP v2 常量与包长解析
│   └── wireless_link/     # ESP-NOW v2 多通道协议栈与配对 Kconfig
├── firmware_tx/           # 发射机 (CherryUSB + LCD/Touch + LVGL 9.6)
├── firmware_rx/           # 接收机 (SWD/JTAG 引擎 + USB Host 透传)
├── hardware/              # 原理图 PDF 与 Layout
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

## 快速使用

```bash
# OpenOCD SWD / JTAG（STM32G474 示例）
openocd -f interface/cmsis-dap.cfg -c "transport select swd; adapter speed 4000" -f target/stm32g4x.cfg -c "init; halt; shutdown"
openocd -f interface/cmsis-dap.cfg -c "transport select jtag; adapter speed 2000" -f target/stm32g4x.cfg -c "init; scan_chain; shutdown"

# 无线串口烧录（将 <CDC_PORT> 替换为发射机枚举出的虚拟串口）
python -m esptool -p <CDC_PORT> -b 1500000 chip-id
```

**UART0 调试命令（`115200`）**：
- 发射机 (`TX`)：`MODE DAP` | `MODE ISP` | `PKT 64|256|1024` | `CLK HI|LO` | `FLIP` | `STATUS`
- 接收机 (`RX`)：`LOOPBACK ON` | `LOOPBACK OFF` | `STATUS`

## 文档

- 架构与队列/缓冲详解：[docs/ARCHITECTURE.md](docs/ARCHITECTURE.md)
- 需求与引脚设计：[docs/REQUIREMENTS_AND_DESIGN.md](docs/REQUIREMENTS_AND_DESIGN.md)
- 测试过程、修复记录与性能基准：[docs/BENCHMARKS_AND_TESTS.md](docs/BENCHMARKS_AND_TESTS.md)

## 许可证

本项目自研代码与文档采用 **[MIT + No Capture License (MITNC-1.1)](LICENSE)**（`LicenseRef-MITNC-1.1`，源码可用协议，详见 [the-shop/mitnc](https://github.com/the-shop/mitnc)）。第三方组件依赖遵循各自上游许可证。
