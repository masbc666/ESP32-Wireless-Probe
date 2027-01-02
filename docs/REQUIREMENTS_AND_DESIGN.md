# ESP32-S3 Wireless Probe — 需求分析与硬件/协议设计

> 版本：`v3.3`（ESP-IDF 6.1.1）  
> 系统架构与缓冲设计见 [ARCHITECTURE.md](ARCHITECTURE.md)；实机测试与性能基准见 [BENCHMARKS_AND_TESTS.md](BENCHMARKS_AND_TESTS.md)。

---

## 1. 项目目标与模式决策

基于两块自制 ESP32-S3 开发板构建一套稳定、高速、可维护的无线烧录调试工具：

1. **SWD 调试 / 烧录**：CMSIS-DAP v2，兼容 OpenOCD / Keil / pyOCD，支持 `64B / 256B / 1024B` 与 Compat 模式，支持 `HI / LO` 时钟档位。
2. **JTAG 调试 / 烧录**：CMSIS-DAP v2，与 SWD 物理分离引脚，支持多 TAP `IDCODE`、`DAP_JTAG_Sequence` 及 ARM JTAG-DP / ESP32-S3 双核调试。
3. **USB ISP 串口透传**：接收端 USB-A 母座接入目标开发板，支持 `CH34x / CH343 / CP210x / FTDI / CDC-ACM / USB HUB`，无损透传串口数据、动态波特率、`DTR / RTS` 与 `BREAK`。

- 发射机采用 **CherryUSB 1.6.1** Device 协议栈。
- **`DAP/JTAG` 与 `USB ISP` 互斥**（独立 VID/PID，避免 Windows 复合设备驱动冲突）：
  - `DAP/JTAG`：`0x0D28:0x0204`（MS OS 1.0 WinUSB）
  - `USB ISP`：`0x303A:0x8301`（纯 CDC-ACM，Windows 原生 `usbser.sys`）
- 通过屏幕触摸或串口命令切换模式并持久化至 NVS，同步通知接收机后重启重新枚举。

---

## 2. 硬件规格与引脚定义

- **主控芯片**：双端均为 `ESP32-S3 (QFN56)`，**8MB Embedded Quad Flash，无 PSRAM**。
- **构建参数**：`CONFIG_ESPTOOLPY_FLASHMODE_QIO=y`、`CONFIG_ESPTOOLPY_FLASHFREQ_80M=y`、`CONFIG_ESP32S3_INSTRUCTION_CACHE_32KB=y`、`CONFIG_COMPILER_OPTIMIZATION_SIZE=y` (`-Os`)、`CONFIG_FREERTOS_HZ=1000`、`partitions_singleapp_large.csv`，显式关闭 `CONFIG_SPIRAM` 与 `CONFIG_BT_ENABLED`。

### 2.1 发射机引脚表（[发射机原理图](../hardware/发射机SCH_Schematic1_2026-12-28.pdf)）

| 模块 | 信号 | ESP32-S3 GPIO | 说明 |
| :--- | :--- | :--- | :--- |
| USB Device | `D-` / `D+` | `IO19` / `IO20` | 经 CH334F Hub Port 2，CherryUSB 1.6.1 |
| Console UART0 | `TX` / `RX` | `IO43` / `IO44` | 经 CH343P（Hub Port 1）+ 自动下载 |
| LCD (I80 8-bit) | `D0..D7` | `IO35..IO42` | 1.47" ST7789（横屏 `320×172`，gap `(0, 34)`，反色，`20 MHz`） |
| LCD 控制 | `RST` / `WR` / `RS` / `CS` / `TE` | `IO10` / `IO11` / `IO12` / `IO13` / `IO21` | 背光硬件常亮（无 BL GPIO） |
| 触摸 (CST816D) | `INT` / `RST` / `SDA` / `SCL` | `IO14` / `IO15` / `IO16` / `IO17` | I2C `400 kHz`，地址 `0x15`，`INT` 上升沿 |

- **QIO 80 MHz 引脚兼容性**：ESP32-S3 嵌入式 8MB Quad Flash 仅占用封装内部 `GPIO27..32`，不占用 `IO33..37`（仅 Octal Flash/PSRAM 使用），与 LCD `IO35..42` 零冲突。
- **UI 布局**：LVGL 9.6.0（`LV_MEM_SIZE=24576`，`LV_DRAW_LAYER_SIMPLE_BUF_SIZE=8192`），大按键布局（第一行 `MODE 206×62`、`FLIP 90×62`；第二行 DAP 模式 `PKT 120×62`、`SPD 94×62`、`STATE 74×62`，或 `USB ISP` 遥测卡 `304×62`），采用状态快照差分刷新与无离屏缩放高亮按压反馈。

### 2.2 接收机引脚表（[接收机原理图](../hardware/接收机SCH_Schematic2_2026-12-28.pdf)）

| 模块 | 信号 | ESP32-S3 GPIO | 说明 |
| :--- | :--- | :--- | :--- |
| Console UART0 | `TX` / `RX` | `IO43` / `IO44` | Type-C `USB1` → CH343P + 自动下载 |
| USB Host (`USB2`) | `OTG_D-` / `OTG_D+` | `IO19` / `IO20` | USB-A 母座（丝印 `USB ISP`） |
| SWD (`H2` 10/11/12) | `SWDIO` / `SWCLK` / `nRST` | `IO33` / `IO34` / `IO48` | BAV99DW 钳位保护 |
| JTAG (`H2` 4~8) | `TCK` / `TDI` / `TDO` / `TMS` / `TRST` | `IO38` / `IO39` / `IO40` / `IO41` / `IO42` | 与 SWD 物理分离，`nRST` 共用 `IO48` |

> **关键约束**：接收机初始化时显式调用 `gpio_reset_pin()` 解除 `IO39..42` 内部 JTAG 复用，关闭 `CONFIG_ESP_CONSOLE_SECONDARY_USB_SERIAL_JTAG`。全部 8 个调试引脚均位于 GPIO Bank 1（`>= 32`），支持 `GPIO.out1_w1ts/w1tc/in1` 合并寄存器高速翻转，且与 Quad Flash 无引脚冲突。

---

## 3. 无线传输层协议（`components/wireless_link`）

基于 **ESP-NOW v2 长帧**（`ESP_NOW_MAX_DATA_LEN_V2 = 1470 B`，`WL_MAX_PAYLOAD_LEN = 1440 B`，帧开销 `13 B`），默认开启 **硬件 AES-128-CCMP 加密**（配置见 [components/connection_config.h](../components/connection_config.h)）：

```text
Offset  Len  Field
0       2    magic    "WP" (0x57, 0x50)
2       1    ver      0x03
3       1    channel  0x01=SYS, 0x02=DAP, 0x03=CDC_DATA, 0x04=CDC_CTRL, 0x10=ACK
4       1    flags    bit0=ABORT_FAST, bit1=REQ_ACK, bit2=IS_RESP, bit3=DAP_QUEUE, bit4=CDC_SYN
5       1    seq      方向内递增序号
6       1    gen      会话代（DAP USB 会话代 / CDC 随机奇数会话代）
7       2    len      payload 长度（LE，0..1440）
9       N    payload  显式长度二进制数据
9+N     4    crc32    IEEE CRC32（LE）
```

### 3.1 物理层与自适应速率
- 启用 `WIFI_PROTOCOL_11B|11G|11N` 与 `WIFI_BW20`，关闭 AMPDU 与省电模式（`WIFI_PS_NONE`）。
- **5 档滞回自适应速率**：`1M-11b ↔ 6M-11g ↔ MCS2-19.5M ↔ MCS5-52M ↔ MCS7-72.2M (SGI)`，默认 `MCS7-72M`；连续重试/底层发包失败触发降档，连续 32 次成功且 `RSSI > -68 dBm` 升档。

### 3.2 通道设计
1. **`CH_SYS`**：心跳 `PING/PONG`（含 `boot_id`、RSSI、模式、时钟、包长、目标 USB 信息与信用值）、模式切换 `SET_MODE`、时钟同步 `SET_DAP_CLK` 与主动信用更新 `CDC_CREDIT`。`WL_SYS_PING` 不要求 ACK，仅带 `WL_FLAG_REQ_ACK` 的控制命令回发至独立 `s_sys_ack_q`。
2. **`CH_DAP`（2 帧 RPC + 零拷贝流水线）**：
   - 取消常规请求/响应的冗余 `WL_CH_ACK`（每命令 4 帧 → 2 帧）。
   - TX 支持常规 `W=4` 并发与最多 8 槽 `ID_DAP_QueueCommands` 批执行；超时切片 `400 ms × 16 = 6.4 s`，补发已入队槽位时保留 `WL_FLAG_DAP_QUEUE`。
   - RX 8 槽 `s_dap_hist[8]` 按 `(seq, gen, req_len, payload_crc32)` 去重并缓存响应，命中后拷贝至本地缓存并由 `0xFF` 哨兵零延迟补发；`DAP_TransferAbort` 走接收回调 fast-path。
3. **`CH_CDC_DATA` / `CH_CDC_CTRL`（Go-Back-N 滑窗 + 断链自愈）**：
   - 双端 `24 KiB` `StreamBuffer`（17 credits），独立 `s_cdc_ack_q` 与 `s_cdc_ctrl_ack_q`。
   - 自适应 RTO（基础 `60/85/110/140 ms` + 重试步进 `+40 ms`，上限 `380 ms`）与拥塞降窗 `W=4 → 2 → 1`；重传耗尽时自动重置 `s_cdc_tx_gen` 并触发 `WL_FLAG_CDC_SYN` 重同步。
   - `CH_CDC_CTRL` 与 RX `handle_ctrl_evt()` 在所有控制命令前执行数据排空 Barrier。

---

## 4. 调试与透传引擎要点

- **SWD / JTAG (`dap_swd.c`, `dap_jtag.c`, `dap_protocol.c`)**：热路径全部 `FORCE_INLINE_ATTR` 并经 `linker.lf` 驻留 IRAM；Bank-1 合并写寄存器加速翻转；`Transfer` / `TransferBlock` / `SWD_Sequence` / `JTAG_Sequence` 均预先计算精确输入字节数 `total_in`，避免复合命令（`DAP_ExecuteCommands`）提前终止时解析错位；非激活端口的序列命令立即返回 `DAP_ERROR` 不触碰 GPIO。
- **USB Host 透传 (`usb_host_bridge.c`)**：支持 HUB 与配置描述符过滤，按 `CH34x/CP210x/FTDI/CH343 > ESP-USB(303A:1001) > 通用 CDC-ACM` 优先级选口与抢占；`cdc_rx_cb` 恒返回 `true` 避免 IN 缓冲缩死；按生效旧波特率动态计算 `calc_tx_timeout_ms()`。
- **USB Device (`usb_dap_mode.c`, `usb_cdc_mode.c`)**：FS OUT 固定 `64 B` MPS 读取防粘包；`s_configured` 门控与 ZLP / `pending_len` 失败重试保障无损与帧对齐；`app_state` 全部使用 `portENTER_CRITICAL_SAFE`。

---

## 5. 测试与性能基准

完整实测过程、问题修复记录、各目标板速度与抗干扰/穿墙数据见 [BENCHMARKS_AND_TESTS.md](BENCHMARKS_AND_TESTS.md)。
