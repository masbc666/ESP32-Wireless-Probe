# ESP32-S3 Wireless Probe — 需求分析与架构设计报告

> 版本：`v3.3`（ESP-IDF 6.1.1 全量重写）  
> 仓库：`e:\ESP32IDF\esp32wirelessprobe`  
> 架构与队列/缓冲框图见 [ARCHITECTURE.md](ARCHITECTURE.md)；测试过程与性能基准见 [BENCHMARKS_AND_TESTS.md](BENCHMARKS_AND_TESTS.md)。

---

## 1. 项目目标与模式决策

基于两块自制 ESP32-S3 开发板重写一套干净、稳定、可维护的无线烧录调试工具：

1. **SWD 调试/烧录**（CMSIS-DAP v2，兼容 Keil / OpenOCD / pyOCD，支持 `64B / 256B / 1024B` 与 Compat 模式）
2. **JTAG 调试/烧录**（CMSIS-DAP v2，物理分离引脚，支持多 TAP `IDCODE`、`DAP_JTAG_Sequence` 及 ARM JTAG-DP 流水线读写）
3. **USB ISP 串口透传**（接收端 USB-A 母座接入目标开发板，支持 CDC-ACM / CH34x / CP210x / FTDI / HUB，透传数据、波特率与 DTR/RTS 控制信号）

- 发射机采用 **CherryUSB 1.6.1** Device 协议栈。
- **`DAP/JTAG` 与 `USB ISP` 互斥**（独立 VID/PID，避免 Windows 驱动冲突）：
  - `DAP/JTAG`：`0x0D28:0x0204`（MS OS 1.0 WinUSB）
  - `USB ISP`：`0x303A:0x8301`（纯 CDC-ACM，Windows 原生 `usbser.sys`）
- 触摸屏切换模式并保存至 NVS，同步通知接收机后重启重新枚举。

---

## 2. 硬件规格（已实机验证）

| 角色 | 串口 | 芯片 | Flash | PSRAM | Wi-Fi STA MAC |
| :--- | :--- | :--- | :--- | :--- | :--- |
| **发射机 (TX)** | `COM6` | ESP32-S3 (QFN56 v0.2) | **8MB Embedded Quad (GD)** | **无** | `B4:3A:45:34:22:90` |
| **接收机 (RX)** | `COM5` | ESP32-S3 (QFN56 v0.2) | **8MB Embedded Quad (GD)** | **无** | `B4:3A:45:BA:22:C4` |

> 显式禁用 `CONFIG_SPIRAM`，Flash 配置为 `8MB` + `partitions_singleapp_large.csv`，双端启用 `-Os`（`CONFIG_COMPILER_OPTIMIZATION_SIZE=y`）与 `CONFIG_FREERTOS_HZ=1000`。

### 2.1 发射机引脚表（[发射机原理图](file:///e:/ESP32IDF/esp32wirelessprobe/hardware/发射机SCH_Schematic1_2026-12-28.pdf)）

| 模块 | 信号 | ESP32-S3 GPIO | 说明 |
| :--- | :--- | :--- | :--- |
| USB Device | `D-` / `D+` | `IO19` / `IO20` | 经 CH334F Hub Port 2，CherryUSB 1.6.1 |
| Console UART0 | `TX` / `RX` | `IO43` / `IO44` | 经 CH343P（Hub Port 1）+ 自动下载 |
| LCD (I80 8-bit) | `D0..D7` | `IO35..IO42` | 1.47" ST7789 (横屏 320×172, gap `(0,34)`, 反色, 20 MHz) |
| LCD 控制 | `RST` / `WR` / `RS` / `CS` / `TE` | `IO10` / `IO11` / `IO12` / `IO13` / `IO21` | 背光硬件常亮（无 BL GPIO） |
| 触摸 (CST816D) | `INT` / `RST` / `SDA` / `SCL` | `IO14` / `IO15` / `IO16` / `IO17` | I2C 400 kHz, 地址 `0x15`, `INT` 上升沿 |

- **UI 与显示**：LVGL 9.6.0 采用 `flush_wait_cb` 二进制信号量同步（ISR 零日志）；大按键布局（第一行 `MODE 206×62`、`FLIP 90×62`；第二行 DAP 模式 `PKT 120×62`、`SPD 94×62`、`STATE 74×62`，或 `USB ISP` 遥测卡 `304×62`）；CST816D 映射与 ST7789 翻转方向一致。

### 2.2 接收机引脚表（[接收机原理图](file:///e:/ESP32IDF/esp32wirelessprobe/hardware/接收机SCH_Schematic2_2026-12-28.pdf)）

| 模块 | 信号 | ESP32-S3 GPIO | 说明 |
| :--- | :--- | :--- | :--- |
| Console UART0 | `TX` / `RX` | `IO43` / `IO44` | Type-C `USB1` → CH343P + 自动下载 |
| USB Host (`USB2`) | `OTG_D-` / `OTG_D+` | `IO19` / `IO20` | USB-A 母座（丝印 `USB ISP`） |
| SWD (`H2` 10/11/12) | `SWDIO` / `SWCLK` / `nRST` | `IO33` / `IO34` / `IO48` | BAV99DW 钳位保护 |
| JTAG (`H2` 4~8) | `TCK` / `TDI` / `TDO` / `TMS` / `TRST` | `IO38` / `IO39` / `IO40` / `IO41` / `IO42` | 与 SWD 物理分离，`nRST` 共用 `IO48` |

> **关键约束**：接收机启动时显式调用 `gpio_reset_pin()` 解除 `IO39..42` 内部 JTAG 复用，关闭 `CONFIG_ESP_CONSOLE_SECONDARY_USB_SERIAL_JTAG`。全部 8 个调试引脚位于 GPIO Bank 1（`>= 32`），支持 `GPIO.out1_w1ts/w1tc/in1` 合并寄存器高速翻转。

---

## 3. 无线传输层设计（`components/wireless_link`, v3.3）

基于 **ESP-NOW v2 长帧**（`ESP_NOW_MAX_DATA_LEN_V2 = 1470 B`，`WL_MAX_PAYLOAD_LEN = 1440 B`，开销 `13 B`）：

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
9+N     4    crc32    IEEE CRC32（LE，解码时缓存复用，零重复计算）
```

### 3.1 物理层与自适应速率
- 启用 `WIFI_PROTOCOL_11B|11G|11N` 与 `WIFI_BW20`，关闭 AMPDU 与省电模式（`WIFI_PS_NONE`）。
- **5 档滞回自适应速率**：`1M-11b ↔ 6M-11g ↔ MCS2-19.5M ↔ MCS5-52M ↔ MCS7-72.2M (SGI)`，默认 `MCS7-72M`；连续 3 次重试/重传突发降档，连续 32 次成功且 `RSSI > -68 dBm` 升档。

### 3.2 通道机制
1. **`CH_SYS`**：心跳 `PING/PONG`（携带 RSSI、工作模式、目标 USB 信息、信用值）、模式切换 `SET_MODE` 与主动信用更新 `CDC_CREDIT`。
2. **`CH_DAP`（2 帧 RPC + 零拷贝 `W=4` 流水线）**：
   - 请求/响应取消冗余 `WL_CH_ACK`（每命令 4 帧 → 2 帧）。
   - RX 使用 8 槽静态池 + 1B 索引队列（含 `0xFF` 哨兵零延迟补发唤醒）、8 槽 `(seq, gen, len, crc)` 去重守卫与响应缓存；`DAP_TransferAbort` 走接收回调 fast-path。
   - TX 使用 8 槽静态 USB 环缓、`s_rx_acc_needed` 懒解析与 8 槽 `s_inflight[8]` 调度（常规并发上限 `W=4`，支持 `ID_DAP_QueueCommands` 批执行，本地命令与 `Disconnect` 自动 Barrier），任务通知即刻唤醒；`DAP_PACKET_QUEUE_COUNT = 8`。
3. **`CH_CDC_DATA` / `CH_CDC_CTRL`（Go-Back-N 滑动窗口 + 抗干扰退避）**：
   - 双端 `StreamBuffer` 各 `24 KiB`（17 credits），独立 `s_cdc_ack_q` 与随机会话代 `s_cdc_tx_gen`，遇短帧/`0xC0` SLIP 尾字节/偶数 `seq`/窗口≥3/信用紧张时请求累积 ACK。
   - **自适应 RTO 与降窗**：按速率档位取基础 RTO（`60/85/110/140 ms`）并随重试阶梯退避（每步 `+40 ms`，上限 `380 ms`）；重度拥塞时发送窗口自动收敛 `W=4 → 2 → 1`（stop-and-wait），`WL_CDC_RETRY_MAX = 24`。
   - **控制 Barrier**：`CH_CDC_CTRL` 严格先调用 `wl_cdc_flush()` 冲刷在途数据后再应用波特率/DTR/RTS/BREAK；TX ISR 与 RX 控制层双端状态去重。

---

## 4. 调试与透传引擎要点

- **SWD (`dap_swd.c`, `dap_protocol.c`)**：`dap_swd_transfer()` 放入 `IRAM_ATTR`，写 `0` 位合并 `SWDIO | SWCLK` 单次 `out1_w1tc`；`TransferBlock` 及连续普通 AP 读启用流水线（`N+1` 次总线事务替代 `2N`）。
- **JTAG (`dap_jtag.c`, `dap_protocol.c`)**：全部热路径函数放入 `IRAM_ATTR` 并合并 Bank-1 `TMS/TDI/TCK` 写入；`dap_jtag_sequence()` 外提 `TMS` 与 `g_dap_fast_clock` 展开无分支内循环；修复多 TAP `dap_jtag_idcode()` 缺 bypass、`WAIT` 提前 `Exit1-DR` 与 ARM JTAG-DP `DPACC`/`APACC` 双读流水线。
- **USB Host 透传 (`usb_host_bridge.c`)**：支持 HUB 与配置描述符过滤，按 `CH34x/CP210x/FTDI/CH343 > ESP-USB(303A:1001) > 通用 CDC-ACM` 优先级选口与抢占，`s_open_gen` 代号 + 延迟关闭保证热插拔稳定。
- **USB Device (`usb_dap_mode.c`, `usb_cdc_mode.c`)**：FS OUT 端点始终按 `64B` MPS 读取避免 DWC2 粘包；`PKT 64|256|1024` 可经触摸或串口命令持久化至 NVS。

---

## 5. 仓库结构与依赖

- **构建工具**：`tools/idf61.ps1`（自动加载 ESP-IDF 6.1.1 并补全 `xtensa-esp-elf` 与 `riscv32-esp-elf` PATH）。
- **组件依赖**：
  - `firmware_tx`：`cherry-embedded/cherryusb == 1.6.1`、`lvgl/lvgl == 9.6.0`
  - `firmware_rx`：`espressif/usb ^1.6.1`、`usb_host_cdc_acm ^2.4.1`、`usb_host_ch34x_vcp ^2.2.1`、`usb_host_cp210x_vcp ^2.2.0`、`usb_host_ftdi_vcp ^2.1.1`
- **测试工具**：`tools/test_usb_cdc_flow.py`（CDC 数据流/DTR/RTS/波特率回归）、`tools/espnow_jammer`（Channel 6 干扰机，支持 `esp32s3` 与 `esp32s31`）。

---

## 6. 实测与验证结果

完整测试过程、实机问题修复记录、速度对比与穿墙/干扰极限压测数据均已归档至 [BENCHMARKS_AND_TESTS.md](BENCHMARKS_AND_TESTS.md)。
