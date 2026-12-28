# ESP32-S3 Wireless Probe — 需求分析与架构设计报告

> 版本：v3.0（ESP-IDF 6.1.1 全量重写）  
> 日期：2026-12-28  
> 仓库：`e:\ESP32IDF\esp32wirelessprobe`

---

## 1. 项目目标

基于两块自制 ESP32-S3 开发板重写一套干净、稳定、可维护的无线烧录调试工具，完整支持：

1. **SWD 调试/烧录**（CMSIS-DAP v2，兼容 Keil / OpenOCD / pyOCD）
2. **JTAG 调试/烧录**（CMSIS-DAP v2，完整实现 `DAP_JTAG_Sequence` / `Configure` / `IDCODE` 及 ARM JTAG-DP 传输）
3. **USB ISP 串口烧录透传**（接收端 USB-A 母座插入目标 ESP32 或串口开发板，发射端向 PC 枚举标准 CDC-ACM 虚拟串口，透传数据与波特率/DTR/RTS 控制信号）

**核心工作模式决策**：
- 发射机使用 **CherryUSB 1.6.1** USB Device 协议栈。
- **DAP/JTAG 模式与 USB ISP 透传模式互斥**，不以复合设备同时存在：
  - 通过发射机触摸屏按钮切换，保存至 NVS 后同步通知接收机并自动重启重新枚举对应 USB 身份：
    - `DAP/JTAG` 模式：VID `0x0D28` / PID `0x0204`（MS OS 1.0 WinUSB，CMSIS-DAP v2）
    - `USB ISP` 模式：VID `0x303A` / PID `0x8301`（纯 CDC-ACM，Windows 原生 `usbser.sys`）
  - 独立 VID/PID 确保 Windows 驱动绑定永不冲突。

---

## 2. 硬件规格（已实机验证）

通过 `esptool flash-id` 在实机上确认双板参数：

| 角色 | 串口 | 芯片 | Flash | PSRAM | Wi-Fi STA MAC |
| :--- | :--- | :--- | :--- | :--- | :--- |
| **发射机 (TX)** | `COM6` | ESP32-S3 (QFN56 v0.2) | **8MB Embedded Quad (GD)** | **无** | `B4:3A:45:34:22:90` |
| **接收机 (RX)** | `COM5` | ESP32-S3 (QFN56 v0.2) | **8MB Embedded Quad (GD)** | **无** | `B4:3A:45:BA:22:C4` |

> 说明：本封装芯片本身不支持 Octal PSRAM，工程显式禁用 `CONFIG_SPIRAM`，Flash 配置为 `8MB` + `partitions_singleapp_large.csv`。

### 2.1 发射机引脚表（依据 `hardware/发射机SCH_Schematic1_2026-12-28.pdf`）

| 模块 | 信号 | ESP32-S3 GPIO | 说明 |
| :--- | :--- | :--- | :--- |
| USB Device | `D-` / `D+` | `IO19` / `IO20` | 经 CH334F Hub Port 2，运行 CherryUSB 1.6.1 |
| Console UART0 | `TX` / `RX` | `IO43` / `IO44` | 经 CH343P（Hub Port 1）+ 自动下载 |
| LCD (I80 8-bit) | `D0..D7` | `IO35..IO42` | 1.47" ST7789 (172×320, 横屏 320×172, gap `(0,34)`, 反色) |
| LCD 控制 | `RST` / `WR` / `RS(DC)` / `CS` / `TE` | `IO10` / `IO11` / `IO12` / `IO13` / `IO21` | 背光硬件常亮（R7=4.7Ω 直连 3V3），无 BL GPIO |
| 触摸 (CST816D) | `INT` / `RST` / `SDA` / `SCL` | `IO14` / `IO15` / `IO16` / `IO17` | I2C 400kHz, 地址 `0x15`, `INT` 上升沿触发 |

**触摸/显示优化**：
- I80 写时钟 `20 MHz`，使用 `esp_lcd_i80_alloc_draw_buffer` 分配 DMA 对齐内部缓冲；LVGL 9.6.0 通过 `flush_wait_cb` 二进制信号量（由 `on_color_trans_done` ISR 释放，ISR 内零日志）消除忙等。
- CST816D 恢复实机验证的复位时序（`高 200ms → 低 10ms → 高 200ms`），独立触摸任务响应 `INT` 上升沿中断并读取 `0x02` 起 7 字节（I2C 超时 `100 ms`，释放超时 `180 ms`）。
- 校准坐标映射与 ST7789 MADCTL 方向一致：未翻转（`swap_xy=1, mirror_x=0, mirror_y=1`）为 `sx = 319 - ry`、`sy = rx`；180° 翻转（`swap_xy=1, mirror_x=1, mirror_y=0`）时 `ux = 319 - sx`、`uy = 171 - sy`。

### 2.2 接收机引脚表（依据 `hardware/接收机SCH_Schematic2_2026-12-28.pdf`）

| 模块 | 信号 | ESP32-S3 GPIO | 说明 |
| :--- | :--- | :--- | :--- |
| Console UART0 | `TX` / `RX` | `IO43` / `IO44` | Type-C `USB1` → CH343P + 自动下载 |
| USB Host (`USB2`) | `OTG_D-` / `OTG_D+` | `IO19` / `IO20` | USB-A 母座（丝印 `USB ISP`），接入目标开发板 |
| SWD (`H2` 10/11/12) | `SWDIO` / `SWCLK` / `nRST` | `IO33` / `IO34` / `IO48` | 全线 BAV99DW 钳位保护 |
| JTAG (`H2` 4~8) | `TCK` / `TDI` / `TDO` / `TMS` / `TRST` | `IO38` / `IO39` / `IO40` / `IO41` / `IO42` | 与 SWD **物理分离**，`nRST` 共用 `IO48` |

> **关键约束**：ESP32-S3 上电默认将 `IO39..IO42` 复用为内部芯片 JTAG（MTCK/MTDO/MTDI/MTMS）。接收机初始化时**必须**显式调用 `gpio_reset_pin()` 解除内部 JTAG 复用，并关闭 `CONFIG_ESP_CONSOLE_SECONDARY_USB_SERIAL_JTAG`。  
> 此外，上述 8 个调试引脚全部 `>= 32`（同属 GPIO Bank 1），底层可使用 `GPIO.out1_w1ts` / `out1_w1tc` / `enable1_w1ts` / `enable1_w1tc` / `in1` 直接寄存器高速翻转。

---

## 3. 软件环境与组件（ESP-IDF 6.1.1）

- **IDF 路径**：`C:\Users\masbc\.espressif\v6.1.1\esp-idf`
- **构建入口**：`tools/idf61.ps1`（自动加载 v6.1.1 环境并补全 `xtensa-esp-elf\esp-15.2.0_20251204` 与 `xtensa-esp-elf-gdb\17.1_20260402` PATH）
- **组件依赖（本地缓存均已齐备）**：
  - 发射机：`cherry-embedded/cherryusb == 1.6.1`、`lvgl/lvgl == 9.6.0`
  - 接收机：`espressif/usb ^1.6.1`、`espressif/usb_host_cdc_acm ^2.4.1`、`espressif/usb_host_ch34x_vcp ^2.2.1`、`espressif/usb_host_cp210x_vcp ^2.2.0`、`espressif/usb_host_ftdi_vcp ^2.1.1`

---

## 4. 无线协议 v3 设计（`components/wireless_link`）

基于 ESP-NOW v2 长帧（`ESP_NOW_MAX_DATA_LEN_V2 = 1470` 字节），统一帧结构：

```text
Offset  Len  Field
0       2    magic    "WP" (0x57, 0x50)
2       1    ver      0x03
3       1    channel  0x01=SYS, 0x02=DAP, 0x03=CDC_DATA, 0x04=CDC_CTRL, 0x10=ACK
4       1    flags    bit0=ABORT_FASTPATH, bit1=REQ_ACK, bit2=STATUS_ERR
5       1    seq      方向内递增序号（响应/ACK 回显请求 seq）
6       1    gen      会话代（DAP USB 会话代 / CDC 连接代）
7       2    len      payload 长度（LE，0..1024）
9       N    payload  显式长度二进制数据
9+N     4    crc32    IEEE CRC32（LE，覆盖 offset 0..8+N）
```

总开销仅 13 字节，1024B payload 整帧 1037B < 1470B（编译期 `_Static_assert` 校验）。

### 4.1 关键可靠性原则
1. **接收回调零阻塞**：`esp_now_recv_cb` 内绝不调用 `vTaskDelay` 或 `malloc`；单次非阻塞 ACK 使用栈上小缓冲发送。
2. **CH_SYS（系统通道）**：
   - `SYS_PING` / `SYS_PONG`：发射机每秒心跳探测，接收机回复 RSSI、当前模式、目标 USB 接入状态（VID/PID/芯片标签）。
   - `SYS_SET_MODE`：发射机切换模式时发送并确认，接收机切换 DAP 执行/USB Host 转发开关。
3. **CH_DAP（CMSIS-DAP 事务通道）**：
   - 请求-响应严格 `(seq, gen)` 双回显，彻底拦截迟到脏响应。
   - 接收机维护 `(seq, gen, crc)` 去重保护 + 1024B 上次响应静态缓存，重传请求直接补发缓存响应（近似 exactly-once）。
   - `DAP_TransferAbort` 置 `FLAGS_ABORT_FASTPATH`，接收回调直接触发原子中止回调，不入队排队。
4. **CH_CDC_DATA / CH_CDC_CTRL（USB ISP 透传通道）**：
   - **数据面**：短窗合包（≤1024B）+ 序号确认重传 + 接收端按 `seq` 去重 + **ACK 携带接收信用（credits）** 实现端到端反压流控，零丢字节。
   - **控制面**：可靠 ACK 传输 `SET_LINE_CODING`、`SET_CONTROL_LINE_STATE`（DTR/RTS）、`SEND_BREAK`；发控制帧前先冲刷待发数据缓冲，确保切波特率 Barrier 顺序。

---

## 5. 仓库目录结构

```text
esp32wirelessprobe/
├── .gitignore
├── README.md
├── docs/
│   └── REQUIREMENTS_AND_DESIGN.md
├── hardware/                       # 原理图 PDF、Layout、实物照
├── tools/
│   ├── idf61.ps1                   # ESP-IDF 6.1.1 + xtensa 构建助手
│   └── test_usb_cdc_flow.py        # 无线 USB CDC-ACM 端到端数据流/DTR/RTS/波特率测试
├── components/                     # 双端共享组件（零重复拷贝）
│   ├── board_config/               # 引脚真值与共享类型
│   ├── dap_common/                 # CMSIS-DAP v2 常量与包长解析器
│   └── wireless_link/              # ESP-NOW v2 多通道传输层 v3
├── firmware_tx/                    # 发射机 (CherryUSB + I80 LCD + CST816D + LVGL 9.6)
└── firmware_rx/                    # 接收机 (SWD/JTAG 高速引擎 + USB Host CDC/VCP)
```

---

## 6. 验收清单

1. **构建验收**：`firmware_rx` 与 `firmware_tx` 在 ESP-IDF 6.1.1 下均零错误编译通过，Flash=8MB，PSRAM=Disabled。
2. **实机启动验收**：烧录 `COM5`（RX）与 `COM6`（TX）后，串口日志确认无重启/panic，接收机已解绑 `IO39..42` 内部 JTAG，发射机 ST7789 I80 + CST816D + LVGL 9.6 + CherryUSB 1.6.1 正常启动。
3. **无线链路验收**：TX 与 RX 自动完成 ESP-NOW `SYS_PING`/`SYS_PONG` 通信并报告有效 RSSI。
4. **USB 枚举验收**：Windows 主机识别发射机当前模式对应的 USB 设备（默认 `DAP/JTAG` 模式为 `VID_0D28&PID_0204`）。
5. **交互与透传验收**：触摸切换模式后重启枚举 `VID_303A&PID_8301` CDC 串口；接收机插入 ESP32/CH34x/CP210x/FTDI 开发板时自动识别并上报目标信息，支持波特率/DTR/RTS 透传及重枚举恢复。

---

## 7. 实机验证与性能结果（2026-12-28）

### 7.1 构建与启动验证（ESP-IDF v6.1.1）
- **接收机 (`COM5`)**：`wireless_probe_rx.bin` = `0xd1b50`（859 KB，分区剩余 44%），8MB Flash DIO，240MHz，无 PSRAM；启动日志确认 `IO39..42` 内部 JTAG 已显式解绑、ESP-NOW v2 就绪、USB Host 透传桥就绪。
- **发射机 (`COM6`)**：`wireless_probe_tx.bin` = `0x12eca0`（约 1.24 MB，分区剩余 19%），8MB Flash DIO，240MHz，无 PSRAM；启动日志确认 ST7789 I80 (320×172, 20MHz)、CST816D (I2C 400kHz, addr `0x15`, POSEDGE)、LVGL 9.6.0、ESP-NOW v2、CherryUSB 1.6.1 全部就绪。
- **Windows USB 枚举**：`ESP32S3 Wireless DAP`（`USB\VID_0D28&PID_0204\B43A45342290`，状态 `OK`）。

### 7.2 实机问题修复记录
- **Full-Speed USB OUT 流水线粘包**：当 `usbd_ep_start_read(..., 1024)` 开启时，DWC2 会把 OpenOCD 流水线中恰好为 64B 倍数的 OUT 包拼接在一起。已修复为**始终按 `64B`（FS MPS）读取**，并用 `dap_measure_request()` 实时切帧；同时将 `ID_DAP_Disconnect` 会话状态重置移至任务上下文执行。
- **FreeRTOS 100 Hz tick 截断导致忙等与 TWDT**：默认 `CONFIG_FREERTOS_HZ=100`（10 ms tick）会把 `pdMS_TO_TICKS(5)` 截断为 `0`，导致 `dap_tx` 与 `lvgl` 任务 100% 忙转触发任务看门狗。已在双端 `sdkconfig.defaults` 设置 `CONFIG_FREERTOS_HZ=1000`，并为等待调用增加最小 1-tick 保护；发射机启用 5s TWDT（仅监控 CPU0 空闲任务，CPU1 由 `lvgl` 任务主动喂狗）。
- **CherryUSB DTR/RTS 原子性与 Windows `usbser.sys` 行为**：`usbd_cdc_acm_set_dtr()` 仅记录 `s_dtr`，`usbd_cdc_acm_set_rts()` 记录 `s_rts` 并投递单条原子 `CDC_CTRL_EVT_LINE_STATE`，避免拆成两次无线控制帧；临界区改用 `portENTER_CRITICAL_SAFE()`。实测确认 Windows `usbser.sys` 会缓存单独的 `RTS` 更新并在写入 `DTR` 时统一发出 `SET_CONTROL_LINE_STATE`，因此测试脚本与 `esptool` 一致采用“先 `RTS` 后 `DTR`”。
- **模式切换 `DAP -> USB_ISP -> DAP` 后 `CMD_CONNECT` 超时**：`dap_protocol_disable_port()` 在切到 `USB_ISP` 时置 `s_transfer_abort = true`，切回 `DAP/JTAG` 或执行 `cmd_connect()` 时未清除，导致 `wl_dap_send_response()` → `dap_send_reliable()` 误判中止而直接返回 `ESP_ERR_INVALID_STATE`。已新增 `dap_protocol_clear_abort()` 并在切回 `PROBE_MODE_DAP` 及 `cmd_connect()` 各分支清零。
- **CH334F Hub 多设备误选与热插拔竞态**：目标板集成 CH334F Hub + CH343P + ESP32-S3 USB-OTG（`0D28:0204` WinUSB `bInterfaceClass=0xFF`），旧版 `cdc_acm_host_open()` 误将非串口的 `0D28:0204` 先行打开。已在 `firmware_rx/main/usb_host_bridge.c` 中解析配置描述符过滤出真正 `USB_CLASS_COMM (0x02)` 与已知 VCP 芯片，按优先级（`CH34x/CP210x/FTDI/CH343` > `ESP-USB 303A:1001` > 通用 `CDC-ACM`）选口并支持高优先级抢占，增加 `s_open_gen` 代号与延迟关闭避免并发竞态，收发缓冲扩至 `1024B`。
- **CDC 数据序号串用与 Windows `usbser.sys` 重复控制帧风暴**：`wl_cdc_send_data()` 此前误用 `s_cdc_ctrl_tx_seq`，已修复为独立的 `s_cdc_tx_seq`。此外 `esptool` 打开 Windows `COM8` 时会连发大量相同的 `SET_LINE_CODING (115200 8N1)` 与 `SET_CONTROL_LINE_STATE (0,0)`，导致 CH343P UART 出现 `0xE0`/重复字节毛刺；已在 TX ISR 与 RX 控制处理双端加入状态去重（并在 USB `RESET/CONFIGURED` 及设备重开时失效缓存）。

### 7.3 STM32G474 无线 SWD 端到端实测（OpenOCD 0.12.0）
- **识别信息**：SWD DPIDR `0x2ba01477`、Cortex-M4 r0p1、Device IDCODE `0x20036469`（STM32G47/G48xx）、RDP Level 0、512 KiB Dual-Bank Flash。
- **UID (`0x1FFF7590`)**：`002e002d 4e315001 20353641`
- **4000 kHz 无线 SWD 测速（零错误）**：
  - 64 KiB SRAM 写入 (`load_image 0x20004000`)：`1.881 s`（**`34.031 KiB/s`**）
  - 64 KiB SRAM 校验 (`verify_image 0x20004000`)：`0.598 s`（**`106.976 KiB/s`**）
  - 64 KiB Flash 读回 (`dump_image 0x08000000`)：`2.539 s`（**`25.208 KiB/s`**）
  - 2000 kHz 与 4000 kHz 读回 SHA-256 完全一致：`409bc69b26687ed1`

### 7.4 大按键 UI 重构与无线 USB CDC 数据流实测（2026-12-28）
- **UI 重构（`320×172` 横屏，`firmware_tx/main/ui_lvgl.c`）**：
  - 顶栏（`y=0..32`）：纯状态显示（`WirelessProbe` + `LINK -XXdBm`/`OFFLINE`），不再放置小按键。
  - 第一行（`y=36..98`, 高 `62 px`）：`MODE` 大按钮（`206×62`, `ext_click_area=6`）+ 大号 **`FLIP` 按钮（`90×62`, `ext_click_area=8`）**。
  - 第二行（`y=104..166`, 高 `62 px`）：DAP 模式为 `PKT` 按钮（`206×62`）+ `STATE` 状态框（`90×62`）；USB ISP 模式为通栏遥测卡（`304×62`），显示目标设备、波特率、`DTR/RTS` 与 `TX/RX` 字节计数。
  - 居中黄框提示 Toast（自动隐藏）。
  - 串口调试命令：TX 支持 `MODE DAP` / `MODE ISP` / `FLIP` / `STATUS`，RX 支持 `LOOPBACK ON` / `LOOPBACK OFF` / `STATUS`（默认关闭软件回环）。
- **自动化回归测试（`python tools/test_usb_cdc_flow.py` + 紧接 OpenOCD，全程不复位 RX）**：
  - 模式切换：`TX (COM6)` 自动切入 `USB ISP` 并被 Windows 枚举为 **`COM8` (`VID_303A&PID_8301`)**。
  - DTR/RTS 原子序列（先 `RTS` 后 `DTR`）：`[(0, 0), (0, 1), (1, 0), (1, 1), (0, 0)]` → **PASS**。
  - 波特率 Barrier：`115200` / `460800` / `921600` / `1500000` / `115200` 全部在 RX `[CDC_RX_CTRL] LINE_CODING` 收到并回显正确 → **PASS**。
  - 数据完整性与吞吐（RTT）：
    - `1B` ping-pong：`0.018 s`（`0.05 KiB/s`）→ **PASS**
    - ASCII (`43B`)：`0.025 s`（`1.68 KiB/s`）→ **PASS**
    - Binary `0x00..0xFF` (`256B`)：`0.030 s`（`8.39 KiB/s`）→ **PASS**
    - Exact FS MPS `64B` ZLP：`0.016 s`（`3.84 KiB/s`）→ **PASS**
    - Exact ESP-NOW chunk `1024B`：`0.030 s`（`33.89 KiB/s`）→ **PASS**
    - Continuous stream `16 KiB`：`0.411 s`（**`38.97 KiB/s`**）→ **PASS**
  - RX 无线链路统计：`tx_ok=151 retry=0 fail=0 rx_ok=113 crc=0 dup=0`。
  - 切回 `DAP/JTAG`（`USB\VID_0D28&PID_0204\B43A45342290`）后**不复位 RX** 立即执行 OpenOCD `4000 kHz` 冒烟校验：`OCD_EXIT=0`，成功识别 `DPIDR 0x2ba01477`、`IDCODE 0x20036469`、`512 KiB dual-bank Flash`。

### 7.5 复杂目标板（CH334F Hub + CH343 + ESP32-S3 USB-OTG）无线烧录实测（2026-12-28）
- **目标板拓扑**：接收机 `USB2` 接入 CH334F Hub 开发板，Hub 下同时挂接 **CH343P (`1A86:55D3`)** 与 **ESP32-S3 USB-OTG（运行态 `0D28:0204` WinUSB；下载态 `303A:1001` USB-Serial/JTAG）**。
- **枚举与优先级验证**：
  - 自动忽略 `0D28:0204`（`Ignoring non-serial USB device`）并打开 `CH343 (1A86:55D3, intf=0, prio=3)`。
  - 目标复位进入下载模式弹出 `ESP-USB (303A:1001, prio=2)` 时，保持 `CH343 (prio=3)` 不被抢占。
- **`esptool v5.7.0` 无线全流程实测（`COM8` → ESP-NOW → `CH343` → ESP32-S3 `e0:72:a1:f1:c2:1c`, 16MB Flash / 8MB PSRAM）**：
  - `chip-id`（`115200` 自动复位 + stub）：**PASS**（`exit=0`）
  - `flash-id`（`460800` 波特率切换）：**PASS**（`Manufacturer: 46, Device: 4018, 16MB`）
  - `read-flash 64 KiB` @ `460800`：`1.9 s`（**`282.7 kbit/s`**）→ **PASS**
  - `read-flash 64 KiB` @ `921600`：`1.2 s`（**`443.6 kbit/s`**）→ **PASS**（与 `460800` SHA-256 一致：`75F2191A5F760FED3A72BB4B96AEBE086BF402A330BF42900B6B64239EC90E47`）
  - `write-flash 64 KiB --no-compress`（空闲顶部 `0xFF0000`）@ `460800`：`3.5 s`（**`150.2 kbit/s`**，`Hash of data verified`）→ **PASS**
  - `verify-flash 64 KiB`（`0xFF0000`）@ `921600`：`Verification successful (digest matched)` → **PASS**
  - `erase-region 0xFF0000 0x10000`（恢复空白）：`0.1 s` → **PASS**
  - 无线 UART0 实时启动日志（RTS 自动复位后 `115200` 读取）：完整无损收到 UTF-8 框线与 ESP-IDF 启动日志 → **PASS**
- **双端统计（累计 >427 KiB 双向透传）**：
  - RX (`COM5`)：`tx_ok=2230 retry=0 fail=0 rx_ok=2142 crc=0 dup=0`（零重传、零失败、零 CRC 错误、零重复）
  - TX (`COM6`)：`mode=ISP link=1 rssi=-21 tgt=CH343(1A86:55D3) tx=164538 rx=263234`

### 7.6 CP2102 + ESP32-C6 热插拔无线烧录实测（2026-12-28）
- **目标板识别**：热插拔接入后自动切换并上报 `CP210x (10C4:EA60)`（RX/TX 均无需重启）。
- **`esptool v5.7.0` 全流程实测（`COM8` → ESP-NOW → `CP2102` → ESP32-C6 `98:a3:16:7e:63:dc`, 8MB Flash）**：
  - `chip-id`（`115200` 自动复位 + stub）：**PASS**
  - `flash-id`（`460800` 波特率切换）：**PASS**（`Manufacturer: 20, Device: 4017, 8MB`）
  - `read-flash 64 KiB` @ `460800`：`1.8 s`（**`296.8 kbit/s`**）→ **PASS**
  - `read-flash 64 KiB` @ `921600`：`1.2 s`（**`438.7 kbit/s`**）→ **PASS**（与 `460800` SHA-256 一致：`8AE2F73F3C3BE13BB00BF692F0C293EDAD97B07332DDD59FDC8F42B2F9CFC83A`）
  - `write-flash 64 KiB --no-compress`（空闲顶部 `0x7F0000`）@ `460800`：`2.4 s`（**`216.5 kbit/s`**，`Hash of data verified`）→ **PASS**
  - `verify-flash 64 KiB`（`0x7F0000`）@ `921600`：`Verification successful (digest matched)` → **PASS**
  - `erase-region 0x7F0000 0x10000`（恢复空白）：`0.1 s` → **PASS**
  - 无线 UART0 实时启动日志（RTS 自动复位后 `115200`）：完整无损收到 ESP32-C6 启动日志 → **PASS**
- **双端累计统计**：
  - RX (`COM5`)：`tx_ok=6299 retry=0 fail=0 rx_ok=5419 crc=0 dup=0`（累计零重传、零失败、零 CRC 错误、零重复）
  - TX (`COM6`)：`mode=ISP link=1 rssi=-29 tgt=CP210x(10C4:EA60) tx=142044 rx=269681`

### 7.7 Channel 6 同频干扰压测（`tools/espnow_jammer`, 2026-12-28）
- **干扰源**：通过无线 `COM8` @ `460800` 将独立干扰固件 `espnow_jammer.bin`（**`757,744 B`**，压缩 `504.39 KiB`）整包烧录至接收机 `USB2` 旁的 ESP32-S3（实测写入 **`28.2 s` / `214.6 kbit/s`**，含复位/擦除/校验总耗时 `33.06 s`）。干扰源在 **Channel 6、最大发射功率（20 dBm）** 紧贴接收机天线连续广播。
- **Part A — 无线 USB CDC（`COM8`, `16 KiB` 随机二进制回显，受限于 UART0 `115200 bps`）**：

| 工况 | 干扰强度（实测） | 耗时 | RTT 吞吐 | 数据校验 | RX `retry` | `fail` | `crc` | `dup` |
| :--- | :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| **A1 无干扰** | `STOP` | `1.537 s` | `10.41 KiB/s` | PASS | `0` | `0` | `0` | `0` |
| **A2 250B 高频** | `370 pps / 742 kbps` | `1.757 s` | `9.11 KiB/s` (87.5%) | PASS | `0` | `0` | `0` | `0` |
| **A3 1470B 满载** | `75 pps / ~900 kbps` | `1.761 s` | `9.09 KiB/s` (87.3%) | PASS | `1` | `0` | `0` | `0` |

- **Part B — 无线 SWD（OpenOCD `4000 kHz` → STM32G474，`64 KiB` SRAM 写+校验 + `64 KiB` Flash 读回）**：

| 工况 | 干扰强度（实测） | 总耗时 | 读回 SHA-256 | RX `retry` | `fail` | `crc` | `dup` |
| :--- | :--- | :---: | :---: | :---: | :---: | :---: | :---: |
| **B1 无干扰** | `STOP` | `8.74 s` | `409bc69b26687ed1` | `0` | `0` | `0` | `0` |
| **B2 250B 高频** | `347 pps / 696 kbps` | `18.96 s` | `409bc69b26687ed1` | `0` | `0` | `0` | `2` |
| **B3 1470B 满载** | `77 pps / ~905 kbps` | `57.60 s` | `409bc69b26687ed1` | `7` | `0` | `0` | `7` |

- **结论**：在 20 dBm 近场同频满载占用空口时，对端 MAC 过滤 + CRC32 + stop-and-wait 重传/去重机制**全程保持 `fail=0, crc=0` 且数据哈希 100% 一致**；吞吐仅随空口竞争平滑降速（CDC 仍保持 87% 速率，SWD 在极限 1470B 阻塞下平滑拉长耗时但不掉线、不出错）。
- 注：首次 `B3` 测试脚本设置了 `45 s` 超时在 Flash dump `4096B` 处中断，放宽至 `120 s` 后完整跑通（`57.60 s`）；测试结束后已通过 `COM8` 发送 `STOP` 关闭干扰源。

### 7.8 超大镜像无线烧录压测（ESP32-S31 Linux BSP，2026-12-28）
- **目标设备**：`ESP32-S31NRV16 (v0.0)`，`MAC 30:ed:a0:f4:61:be`，`64MB Flash`（Winbond W25Q512JVEIQ `ef:4020`），`16MB PSRAM`，经 `CH343 (1A86:55D3)` 接入 RX `USB2`。
- **烧录命令**：`esptool v5.7.0 --chip esp32s31 -p COM8 -b 460800 --before default-reset --after hard-reset write-flash --flash-mode dio --flash-freq 80m --flash-size 64MB`（`E:\ESP32IDF\esp32s31-linux\out` 全部 6 个分区）。

| 偏移 | 文件 | 原始大小 (B) | 压缩传输 (B) | 耗时 (s) | 速率 (kbit/s) | 校验 |
| :--- | :--- | ---: | ---: | ---: | ---: | :---: |
| `0x00002000` | `spl_app.bin` | 39,968 | 24,791 | 1.6 | 194.6 | Verified |
| `0x0000e000` | `u-boot.itb` | 271,284 | 150,480 | 9.3 | 234.0 | Verified |
| `0x0005e000` | `esp32s31-64mb.dtb` | 29,988 | 7,016 | 0.7 | 331.6 | Verified |
| `0x0006e000` | `radio.bin` | 1,565,104 | 913,922 | 55.6 | 225.4 | Verified |
| `0x00400000` | `xipImage` | 6,028,748 | 3,403,582 | 206.1 | 234.1 | Verified |
| `0x00a00000` | `rootfs.squashfs` | 5,525,504 | 5,523,043 | 336.6 | 131.3 | Verified |

- **汇总**：原始 **`13,460,596 B`（`12.84 MiB`）** / 压缩 **`10,022,834 B`（`9.56 MiB`）**，写入累计 `609.9 s` / 总墙钟 `642.82 s`（`10m 42.82s`），等效原始平均速率 **`167.5 kbit/s`**（压缩线上 **`124.7 kbit/s`**）。
- **无线链路增量统计（全程 10.13 MB 零错误）**：
  - RX (`COM5`)：`tx_ok +12,587`、`rx_ok +11,923`、**`retry +0`、`fail +0`、`crc +0`、`dup +0`**
  - TX (`COM6`)：`tx +10,126,529 B`、`rx +17,202 B`、`rssi=-26→-27 dBm`
- **启动验证**：硬复位后通过无线 `COM8`（`115200`）完整收到 Linux 启动日志至 **`esp32-s31-64mb login:`**（含 `radio` XIP、`wifi` + `bluetooth hci0`、`dma2d/jpeg/ppa/cam` 模块加载及 `udhcpc`）。

### 7.9 Phase 1 无线提速优化与实测对比（分支 `feat/speedup`，2026-12-28）
基于检查点标签 `v3.1-checkpoint-verified` 开出 `feat/speedup`，完成 Phase 1 改造：
- **ESP-NOW 高速 PHY + 自适应滞回**：`esp_wifi_set_protocol(11B|11G|11N)` + `WIFI_BW20` + `esp_now_set_peer_rate_config()` 默认 **`HT20 MCS5-52M`**（4 档 `1M-11b ↔ 6M-11g ↔ MCS2-19.5M ↔ MCS5-52M`，连续 3 次重试降档、连续 32 次成功且 `RSSI > -68 dBm` 升档）。
- **MTU 与缓冲扩容**：`WL_MAX_PAYLOAD_LEN` `1024 → 1440 B`（`1440 + 13 = 1453 ≤ 1470`），双端 `StreamBuffer` `8K → 16K`，`s_in_buf` / `bridge_downlink_task` `buf` → `1440 B`（`static` 防栈溢出），收紧 ACK 超时（`DAP 80 ms` / `CDC 60 ms`）。
- **动态 SLIP 合包**：TX/RX 合包等待缩至 `1 tick (1 ms)`，遇 `≤64 B` 且尾字节为 `0xC0`（SLIP 结束）时 **0 ms 立即冲刷**。

**同口径实测对比（全部零重传、零失败、零 CRC 错误、零重复）：**

| 测试项 | 基准 `v3.1` (`1M-11b`, `1024B`) | Phase 1 (`MCS5-52M`, `1440B`) | 提升 |
| :--- | :--- | :--- | :---: |
| **S31 `read-flash 256 KiB` @ `460800`** | — | `6.9 s` (`306.1 kbit/s`) | — |
| **S31 `read-flash 256 KiB` @ `921600`** | — | `4.0 s` (`526.1 kbit/s`) | — |
| **S31 `read-flash 256 KiB` @ `1500000`** | — | **`2.9 s` (`725.1 kbit/s`)** | — |
| **S31 `radio.bin` (1.56 MB) 写 @ `460800`** | `55.6 s` (`225.4 kbit/s`) | **`25.7 s` (`487.4 kbit/s`)** | **2.16×** |
| **S31 `radio.bin` (1.56 MB) 写 @ `921600`** | — | **`17.1 s` (`732.7 kbit/s`)** | **3.25×** |
| **S31 `radio.bin` (1.56 MB) 写 @ `1500000`** | — | **`15.2 s` (`826.1 kbit/s`)** | **3.66×** |
| **STM32G474 `4 MHz SWD` 整段墙钟** | `8.74 s` | **`6.35 s`** | **+27.3%** |
| **SWD `load/verify/dump 64 KiB`** | `1881 / 598 / 2539 ms` | **`1838 / 553 / 2384 ms`** | 哈希一致 |

*(注：SWD 期间因 `tx` 当前 NVS 保存为 `pkt=256` 且仍受双 ACK 与 CPU bit-bang SWCLK 限制，已在 Phase 2 进一步优化。)*

### 7.10 Phase 2 串口与 SWD 联合提速与实测对比（分支 `feat/speedup`，2026-12-28）
继续在 `feat/speedup` 分支（未合并至 `main`）实施 Phase 2 优化：
- **无线串口 `CH_CDC_DATA` Go-Back-N 滑动窗口（`W = 4`）**：独立 `s_cdc_ack_q`（深度 12），引入随机会话代 `s_cdc_tx_gen` 防重启序号混淆，支持累积 ACK、RTO `45 ms` 整窗重传与 `wl_cdc_flush()` 空闲/控制 Barrier 冲刷（`WL_CDC_CTRL` 严格先 flush 数据再改波特率/DTR/RTS）；遇到短帧（`<1024 B`）、SLIP 结束（尾字节 `0xC0`）、偶数 `seq`、窗口≥3 或信用紧张时请求 ACK。
- **串口缓冲扩容与提前信用更新**：双端 `StreamBuffer` 从 `16 KiB` 扩至 **`24 KiB`**，接收端主动信用上报阈值由 `last<=1 && c>=4` 放宽至 `last<=3 && c>=6`。
- **无线 SWD 2 帧 RPC（消除冗余 `WL_CH_ACK`）**：`CH_DAP` 请求与响应均不再要求独立传输层 ACK（每条命令从 4 帧降至 **2 帧**）；TX 在 `WL_DAP_RESP_RETRY_MS = 220 ms` 无响应时重发原 `(seq, gen)`，RX 靠去重守卫与响应缓存补发，兼顾低延迟与不重复执行。
- **SWD 协议与底层引擎提速**：`dap_protocol.c` 对 `TransferBlock` 与连续普通 AP 读（无 `MATCH_VALUE`/`TIMESTAMP`）启用 **AP 读流水线**（`N+1` 次总线事务替代 `2N`）；`dap_swd.c` 将 `dap_swd_transfer` 放入 **`IRAM_ATTR`**，写 `0` 位时合并 `GPIO.out1_w1tc = DAP_MASK_SWDIO | DAP_MASK_SWCLK` 单次寄存器操作；`firmware_tx` 新增 `PKT 64|256|1024` 控制台命令并持久化到 NVS。

**同口径实测对比（`v3.1` → `Phase 1` → `Phase 2`）：**

| 测试项 | 基准 `v3.1` | Phase 1 (`MCS5`, `1440B`) | Phase 2 (本轮) | 相对 `v3.1` 提升 |
| :--- | :--- | :--- | :--- | :---: |
| **S31 `read-flash 256 KiB` @ `460800`** | — | `6.9 s` (`306.1 kbit/s`) | **`6.8 s` (`306.3 kbit/s`)** | `retry=0 fail=0 crc=0` |
| **S31 `read-flash 256 KiB` @ `921600`** | — | `4.0 s` (`526.1 kbit/s`) | **`4.0 s` (`527.8 kbit/s`)** | `retry=0 fail=0 crc=0` |
| **S31 `read-flash 256 KiB` @ `1500000`** | — | `2.9 s` (`725.1 kbit/s`) | **`2.9 s` (`723.4 kbit/s`)** | `retry=0 fail=0 crc=0` |
| **S31 `read-flash 256 KiB` @ `2000000`** | — | — | **`2.4 s` (`856.9 kbit/s`)** | `sha_ok=True`, 零错 |
| **S31 `radio.bin` 写 @ `460800`** | `55.6 s` (`225.4 kbit/s`) | `25.7 s` (`487.4 kbit/s`) | **`24.4 s` (`512.5 kbit/s`)** | **2.27×**（零错） |
| **S31 `radio.bin` 写 @ `921600`** | — | `17.1 s` (`732.7 kbit/s`) | **`17.1 s` (`730.5 kbit/s`)** | **3.24×**（零错） |
| **S31 `radio.bin` 写 @ `1500000`** | — | `15.2 s` (`826.1 kbit/s`) | **`15.2 s` (`826.1 kbit/s`)** | **3.66×**（`dup=4`, Verified） |
| **S31 `radio.bin` 写 @ `2000000`** | — | — | **`14.9 s` (`837.7 kbit/s`)** | **3.72×**（零错） |
| **SWD `4 MHz` `PKT=256` 整段墙钟** | `8.74 s` | `6.35 s` | **`3.76 s`** | **2.32×**（`tx_ok=770`, 零错） |
| **SWD `4 MHz` `PKT=256` `load/verify/dump`** | `1881/598/2539 ms` | `1838/553/2384 ms` | **`1719/121/1629 ms`** | 哈希一致 |
| **SWD `4 MHz` `PKT=1024` 整段墙钟** | — | — | **`2.47 s`** | **3.54×**（`tx_ok=319`, 零错） |
| **SWD `4 MHz` `PKT=1024` `load/verify/dump`** | — | — | **`899/305/962 ms`** | 哈希 `409bc69b26687ed1` |

*(注：所有 `S31 read-flash 256 KiB` 均校验 SHA-256 `22A6B36DC643F78B6881FC094CFD0F665FA438656C09A83F16AC6AC04A77DE85`；`write-flash radio.bin` 均通过 `Hash of data verified`。1.5M 下 `dup=4` 证明 Go-Back-N 滑动窗口在偶发丢 ACK 时无损恢复；2.0M 已逼近 ESP32-S31 stub Flash 擦写物理瓶颈。测毕已切回 `MODE ISP`，NVS 中 `dap_packet_size=1024` 已保存。)*

### 7.11 v3.2 代码整理、`-Os` 对比、S31 干扰复测与 Linux 全量测速（`main`，2026-12-28）
已将 `feat/speedup` 快进合并至 `main`（`a90ca49`），切换双端为 `-Os`（`CONFIG_COMPILER_OPTIMIZATION_SIZE=y`），修复全部 12 处 LVGL 9.6 弃用警告（改用 `lv_obj_set_hidden` / `lv_obj_set_scrollable`），移除未引用宏 `WL_DAP_ACK_TIMEOUT_MS`，补全核心注释并更新 `tools/idf61.ps1` 支持 `riscv32-esp-elf`（`b37ac16`）。

#### A. `-Os` vs `-O2` 实测对比（工程源码零警告）

| 指标 | `-O2` (`PERF`) | `-Os` (`SIZE`) | 变化 |
| :--- | :---: | :---: | :---: |
| **`wireless_probe_rx.bin`** | `884,608 B` | **`826,752 B`** | **`-57,856 B (-6.5%)`** |
| **`wireless_probe_tx.bin`** | `1,264,800 B` | **`1,133,184 B`** | **`-131,616 B (-10.4%)`** |
| **SWD `4 MHz PKT=1024` 墙钟** | `2.47 s` (`899/305/962 ms`) | **`2.42–2.46 s` (`978/257–275/981–983 ms`)** | 整段略快，零错 |

#### B. `ESP32-S31` Channel 6 同频干扰复测（`tools/espnow_jammer` `build_s31`, `COM8 @ 1500000` 写入仅 `8.0 s / 783.2 kbit/s`）

| 工况 | 干扰强度（实测） | `v3.1` 耗时 | `v3.2` 结果 / 耗时 | RX `retry / fail / crc / dup` |
| :--- | :--- | :---: | :---: | :---: |
| **A1 CDC `16 KiB` 无干扰** | `STOP` | `1.537 s` (`10.41 KiB/s`) | `ok=True`, `3.461 s`* | `0 / 0 / 0 / 0` |
| **A2 CDC `16 KiB` `250B`** | `385 pps / 770 kbps` | `1.757 s` (`9.11 KiB/s`) | `ok=True`, `3.461 s`* (0% 降速) | `0 / 0 / 0 / 0` |
| **A3 CDC `16 KiB` `1470B`** | `79 pps / 929 kbps` | `1.761 s` (`retry=1`) | `ok=False` (`12440/16384`, `30.05 s`) | `265 / 5 / 0 / 126` |
| **B1 SWD `4M` 无干扰** | `STOP` | `8.74 s` | **`3.12 s`** (`1031/296/1570 ms`) | **`0 / 0 / 0 / 0`** |
| **B2 SWD `4M` `250B`** | `382 pps / 763 kbps` | `18.96 s` | **`5.19 s`** (`1658/686/2243 ms`, **3.65×**) | **`0 / 0 / 0 / 0`** |
| **B3 SWD `4M` `1470B`** | `79 pps / 929 kbps` | `57.60 s` | **`11.98 s`** (`3150/2723/3919 ms`, **4.81×**) | **`0 / 0 / 0 / 0`** |

*(注：*本轮 CDC 脚本采用同步 `512B` 分块 + `timeout=0.1s` 读循环，吞吐受脚本阻塞等待限制，重点对比 `A1/A2/A3` 相对抗干扰行为。`A3` 在 Wi-Fi 6 S31 近场 `1470B/929 kbps` 满载阻塞下暴露出 `WL_CDC_RTO_MS=45 ms` 过于激进，导致 CSMA 退避超时触发 Go-Back-N 窗口重传风暴并耗尽 `WL_CDC_RETRY_MAX=16`；而采用 `220 ms` 重试窗口的 SWD 2 帧 RPC 在同等满载干扰下全程零重传、零失败、哈希一致。后续可在降档或重试时动态放宽 `WL_CDC_RTO_MS` 至 `80–120 ms`。)*

#### C. `ESP32-S31 Linux` 12.84 MiB 全量无线烧录测速（`COM8 @ 2000000`）

| 偏移 | 文件 | 原始 / 压缩 (B) | `v3.1 @ 460800` | `v3.2 @ 2000000` | 加速比 |
| :--- | :--- | ---: | ---: | ---: | :---: |
| `0x00002000` | `spl_app.bin` | `39,968 / 24,791` | `1.6 s` (`194.6 kbit/s`) | **`0.8 s` (`384.4 kbit/s`)** | 2.00× |
| `0x0000e000` | `u-boot.itb` | `271,284 / 150,480` | `9.3 s` (`234.0 kbit/s`) | **`2.8 s` (`788.2 kbit/s`)** | 3.32× |
| `0x0005e000` | `esp32s31-64mb.dtb` | `29,988 / 7,016` | `0.7 s` (`331.6 kbit/s`) | **`0.6 s` (`397.8 kbit/s`)** | 1.17× |
| `0x0006e000` | `radio.bin` | `1,565,104 / 913,922` | `55.6 s` (`225.4 kbit/s`) | **`15.1 s` (`830.4 kbit/s`)** | 3.68× |
| `0x00400000` | `xipImage` | `6,028,748 / 3,403,582` | `206.1 s` (`234.1 kbit/s`) | **`54.7 s` (`882.1 kbit/s`)** | 3.77× |
| `0x00a00000` | `rootfs.squashfs` | `5,525,504 / 5,523,043` | `336.6 s` (`131.3 kbit/s`) | **`61.5 s` (`718.7 kbit/s`)** | **5.47×** |
| **汇总** | **6 个分区（12.84 MiB）** | **`13,460,596 / 10,022,834`** | **`609.9 s`（墙钟 `642.82 s`）** | **`135.5 s`（墙钟 `167.63 s`）** | **4.50×（墙钟 3.83×）** |

- **校验与链路统计**：6 个分区全部 `Hash of data verified`；RX 增量 `tx_ok +8161, rx_ok +10480, retry +1, fail 0, crc 0, dup +21`；TX 发送 `10,126,483 B` / 接收 `25,853 B`（零失败、零 CRC 错误）。等效原始平均写入速率 **`794.7 kbit/s`**（压缩线上 **`591.8 kbit/s`**）。
- **启动验证**：硬复位后无线 `COM8`（`115200`）正常启动至 `esp32-s31-64mb login:`。

### 7.12 STM32G474 双 TAP JTAG 实机验证与引擎加固（`main`，2026-12-28）
- **接线（接收机 `H2` ↔ STM32G474）**：`TCK(IO38)→PA14`、`TDI(IO39)→PA15`、`TDO(IO40)→PB3`、`TMS(IO41)→PA13`、`TRST(IO42)→PB4`、`nRST(IO48)→NRST`、共地 `GND`。
- **双 TAP 链识别（`scan_chain`）**：
  - `0 stm32g4x.cpu`：IDCODE **`0x4ba00477`**（ARM Cortex-M4 DAP, `IR=4`）
  - `1 stm32g4x.bs`：IDCODE **`0x16469041`**（STM32G4 Boundary Scan, `IR=5`）
  - UID (`0x1FFF7590`)：`002e002d 4e315001 20353641`（与 SWD 一致）
- **JTAG 引擎 4 项修复与优化**：
  1. `firmware_rx/main/dap_jtag.c`：补齐 `dap_jtag_idcode()` 多器件链 `after_devs` bypass 移位，防止 TAP 卡在 `Shift-DR`。
  2. `firmware_rx/main/dap_protocol.c`：新增 `is_pipelined_read()`，修复 ARM JTAG-DP 下 `DPACC` 与 `APACC` **均需 `DP_RDBUFF` / 流水线读**的问题。
  3. `firmware_rx/main/dap_jtag.c`：`dap_jtag_transfer()` 遇到 `WAIT`/`ERROR` 立刻退出 `Shift-DR → Exit1-DR → Update-DR → Idle`，避免无效移位 32 位数据。
  4. `firmware_rx/main/dap_jtag.c`：`jtag_cycle_fast()`、`dap_jtag_swj_sequence()`、`dap_jtag_sequence()`、`jtag_set_ir()`、`dap_jtag_transfer()` 移入 **`IRAM_ATTR`**，合并 Bank-1 `TMS/TDI/TCK` 寄存器写入（下降沿 1–2 次写替代 3 次），`dap_jtag_sequence()` 外提 `TMS` 并拆分为读写/只写两条无分支内循环。

**OpenOCD `0.12.0` `transport select jtag`（`PKT=1024`, `64 KiB load/verify/dump`, 哈希 `409bc69b26687ed1`）：**

| 版本与时钟 | 墙钟 | `load` | `verify` | `dump` | RX 帧数 (`tx_ok`) | `retry / fail / crc / dup` |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: |
| **基线 `4000 kHz`** | `12.42 s` | `5562 ms` | `533 ms` | `5671 ms` | `2615` | `0 / 0 / 0 / 0` |
| **优化后 `1000 kHz`** | `12.62 s` | `5685 ms` | `540 ms` | `5755 ms` | `2613` | `0 / 0 / 0 / 0` |
| **优化后 `2000 kHz`** | **`12.20 s`** | **`5551 ms`** | **`511 ms`** | **`5478 ms`** | `2613` | `0 / 0 / 0 / 0` |
| **优化后 `4000 kHz`** | `12.64 s` | `5651 ms` | `543 ms` | `5750 ms` | `2613` | `0 / 0 / 0 / 0` |

> **瓶颈分析**：`1 MHz / 2 MHz / 4 MHz` 总耗时几乎恒定在 `~12.2–12.6 s` 且 `tx_ok=2613`（对比 SWD 的 **`319` 帧 / `2.42 s`**），说明 **OpenOCD JTAG 路径 95% 耗时受限于无线往返次数（`2613` 次小包 RPC）而非 GPIO bit-bang 速率**。后续若要大幅提速 JTAG，核心方向是提高 `DAP_PACKET_COUNT` 或在协议层合并多包 `ExecuteCommands` / 批量管线并发，而非继续压榨 TCK 翻转周期。

### 7.13 CDC 满载干扰退避、`MCS7-72M` 与真 `W=4` 流水线 `CH_DAP`（`main`，2026-12-28）

#### A. 改动摘要
1. **CDC 满载干扰自适应退避**：
   - `components/wireless_link/wireless_link.c`：速率表升级至 **5 档**（新增 `MCS7-SGI 72.2M` 为默认最高档：`1M-11b ↔ 6M-11g ↔ MCS2-19.5M ↔ MCS5-52M ↔ MCS7-72M`）；新增 `cdc_current_rto_ticks()`（随速率档位 `60/85/110/140 ms` 起步 + 每重试 `+40 ms`，上限 `380 ms`）与 `cdc_effective_win()`（重度拥塞/降档时自动从 `W=4` 收敛至 `2 → 1` 退回 stop-and-wait，避免 Go-Back-N 重传风暴）；`WL_CDC_RETRY_MAX` 提至 `24`，`wl_cdc_send_ctrl()` 同步改用自适应 RTO。
   - `firmware_tx/main/usb_cdc_mode.c` 与 `firmware_rx/main/usb_host_bridge.c`：发送超时放宽至 `3000 ms`，空闲冲刷放宽至 `300 ms`。
2. **`CH_DAP` 零拷贝与真 `W=4` 并发流水线**：
   - `wl_proto.h` / `wl_frame.c`：`wl_frame_t` 缓存已校验 CRC32，消除 `handle_rx_dap()` 内重复 CRC 计算（3× → 1×）。
   - `dap_defs.h`：`DAP_PACKET_QUEUE_COUNT` `4 → 8`。
   - `wireless_link.h/.c`：RX DAP 改为 8 槽静态池 + 1B 索引队列（零 1.4 KB 拷贝），去重守卫/响应缓存扩为 **4 槽环形历史**，TX 新增 `wl_dap_send_request()` / `wl_dap_resend_request()` / `wl_dap_recv_response()` 及 `wl_dap_set_rx_notify_task()` 即刻唤醒。
   - `usb_dap_mode.c`：USB OUT/IN 改为 8 槽静态环缓（消除 ISR 1 KB `xQueueSendFromISR` 拷贝），新增 `s_rx_acc_needed` 跳过未收齐包头的重复解析，`dap_tx_task` 提优先级至 `18` 并实现 **4 槽 `s_inflight[]` 并发调度**（本地命令与 `Disconnect` 自动 Barrier，其余请求边收 USB OUT 边发无线）。
   - `firmware_rx/main/dap_jtag.c`：`dap_jtag_sequence()` 外提 `g_dap_fast_clock` 消除位循环分支；`firmware_rx/main/main.c` 将 `dap_rx_task` 提优先级至 `18`。

#### B. CDC 无线回环实测对比（`tools/test_usb_cdc_flow.py`，全部 `PASS`、`retry=0 fail=0 crc=0 dup=0`）

| 测试项 | `v3.1` (`1M-11b`, `1024B`) | `v3.3` (`MCS7-72M`, `W=4`, 零拷贝) | 提升 |
| :--- | :---: | :---: | :---: |
| **`1B` ping-pong RTT** | `0.018 s` (`0.05 KiB/s`) | **`0.003 s` (`0.30 KiB/s`)** | **6.0×** |
| **`ASCII (43B)` RTT** | `0.025 s` (`1.68 KiB/s`) | **`0.005 s` (`9.23 KiB/s`)** | **5.5×** |
| **`Binary 256B` RTT** | `0.030 s` (`8.39 KiB/s`) | **`0.004 s` (`68.48 KiB/s`)** | **8.2×** |
| **`64B ZLP` RTT** | `0.016 s` (`3.84 KiB/s`) | **`0.004 s` (`17.07 KiB/s`)** | **4.4×** |
| **`1024B` chunk RTT** | `0.030 s` (`33.89 KiB/s`) | **`0.007 s` (`144.02 KiB/s`)** | **4.2×** |
| **`16 KiB` 连续流 RTT** | `0.411 s` (`38.97 KiB/s`) | **`0.044 s` (`365.86 KiB/s` ≈ `2.99 Mbit/s`)** | **9.4×** |

#### C. OpenOCD `0.12.0` JTAG 实测与根因定位（`PKT=1024`, 哈希 `409bc69b26687ed1`, 零错）
- `1000 kHz`：`wall=12.58 s`（`5672/546/5736 ms`, `tx_ok=2615`）
- `2000 kHz`：`wall=13.13 s`（`5705/564/6157 ms`, `tx_ok=2617`）
- `4000 kHz`：`wall=12.51 s`（`5715/543/5551 ms`, `tx_ok=2615`）
- **根因结论**（`openocd -d4` 抓包确认）：OpenOCD `0.12.0` 的 `cmsis_dap_flush()` 在 JTAG 模式下 **完全同步阻塞**（每次最多发 `255` 条 `DAP_JTAG_Sequence` / `552 B`，必须等回复解码完才发下一包，根本不使用 `DAP_PACKET_COUNT` 并发队列），因此即使 TX/RX 端已具备 `W=4` 流水线与 `MCS7-72M`，主机侧仍严格串行发送 `2,615` 次小包 RPC（`~4.8 ms/包` 含 USB FS 帧与 OpenOCD 调度）。`DAP_PACKET_COUNT=8` 与 `W=4` 管线将主要惠及 **SWD** 与支持异步队列的调试工具。

### 7.14 `v3.3` `ESP32-S3` Channel 6 抗干扰复测（`main`，2026-12-28）
使用独立 `ESP32-S3` 干扰机（`COM8`, Channel 6, 20 dBm）复测 `v3.3`（自适应 RTO `60–380 ms` + 拥塞降窗 `W=4→2→1` + `MCS7-72M` + `W=4` 流水线 `CH_DAP`）。CDC 采用独立读线程满速回显（`115200 bps` 理论上限 `~10.9 KiB/s`）；现场 TX `rssi=-40 dBm`（较无干扰机连接时的 `-22 dBm` 低约 18 dB）。

| 工况 | 干扰强度（实测） | `v3.2`（固定 45ms RTO） | `v3.3`（自适应退避） | RX `retry / fail / crc / dup` |
| :--- | :--- | :---: | :---: | :---: |
| **A1 CDC `16 KiB` 无干扰** | `STOP` | `ok=True` | **`ok=True`, `1.485 s` (`10.77 KiB/s`)** | `0 / 0 / 0 / 9` |
| **A2 CDC `16 KiB` `250B`** | `364 pps / 728 kbps` | `ok=True` | **`ok=True`, `1.487 s` (`10.76 KiB/s`, 99.9%)** | `1 / 0 / 0 / 0` |
| **A3 CDC `16 KiB` `1470B`** | `77 pps / 905 kbps` | `ok=False` (`fail=5`, 丢字节) | **`ok=True`, `4.184 s` (`3.82 KiB/s`)** | **`54 / 0 / 0 / 26`** |
| **B1 JTAG `4M` 无干扰** | `STOP` | — | **`rc=0`, `17.59 s`** (`9372/626/6891 ms`) | **`0 / 0 / 0 / 0`** |
| **B2 JTAG `4M` `250B`** | `365 pps / 732 kbps` | — | **`rc=0`, `38.66 s`** (`18296/1946/16864 ms`) | **`0 / 0 / 0 / 0`** |
| **B3 JTAG `4M` `1470B`** | `78 pps / 917 kbps` | — | **`rc=0`, `136.28 s`** (`63744/7809/60310 ms`) | **`0 / 0 / 0 / 24`** |

- **结论**：
  - `A3 (1470B / 905 kbps)` 从 `v3.2` 的 **`ok=False (12440/16384, fail=5)`** 完全恢复为 **`ok=True (16384/16384, fail=0, crc=0)`**，证明动态 RTO + 拥塞降窗彻底消除了满载干扰下的重传雪崩。
  - `A2 (250B / 728 kbps)` 仍跑满 `115200` 物理线速（`10.76 vs 10.77 KiB/s`）。
  - `B1..B3`（OpenOCD `0.12.0` JTAG 串行 `2615+` 包）全部哈希校验通过（`409bc69b26687ed1`），**全程 `fail=0, crc=0`**（`B3` 的 `dup=24` 为 4 槽去重守卫与响应缓存无损恢复的证明）。测毕已向 `COM8` 发送 `STOP` 关闭干扰机（`on=0`）。

### 7.15 穿墙（`RSSI -50 ~ -61 dBm`）+ Channel 6 干扰极限压测（`v3.3`，2026-12-28）
将接收机（连同 `ESP32-S3` 干扰机与 `STM32G474` JTAG）拉远穿墙，实测信号衰减至 **`-50 ~ -61 dBm`**（较近场 `-22 dBm` 低约 30–39 dB）并叠加近场 20 dBm 同频干扰：

| 工况 | 干扰强度（实测） | TX `RSSI` (dBm) | 结果 / 耗时 | 吞吐 / 校验 | RX `retry / fail / crc / dup` |
| :--- | :--- | :---: | :---: | :---: | :---: |
| **W1 CDC `16 KiB` 无干扰** | `STOP` | `-55 → -57` | **`ok=True`, `1.610 s`** | `9.94 KiB/s` | `16 / 0 / 0 / 0` |
| **W2 CDC `16 KiB` `250B`** | `306 pps / 611 kbps` | `-60 → -53` | **`ok=True`, `1.481 s`** | **`10.80 KiB/s`** (跑满 115200) | `4 / 0 / 0 / 46` |
| **W3 CDC `16 KiB` `1470B`** | `76 pps / 893 kbps` | `-50 → -51` | **`ok=True`, `2.607 s`** | **`6.14 KiB/s`** (57% 线速) | `9 / 0 / 0 / 28` |
| **B1 JTAG `4M` 无干扰** | `STOP` | `-61 → -49` | **`rc=0`, `18.83 s`** (`7711/698/9653 ms`) | SHA-256 ✓ | `0 / 0 / 0 / 0` |
| **B2 JTAG `4M` `250B`** | `348 pps / 697 kbps` | `-50 → -49` | **`rc=0`, `54.39 s`** (`35961/2342/14741 ms`) | SHA-256 ✓ | `0 / 0 / 0 / 739` |
| **B3 JTAG `4M` `1470B`** | `77 pps / 905 kbps` | `-51 → -57` | `CMD_DAP_JTAG_SEQ failed` @ `138.20 s` | 已完成 `2490 / 2615` 包 (~95%) | `0 / 0 / 0 / 392` |

- **结论与极限边界**：
  - **穿墙 + 满载干扰 CDC 透传全部零丢字节**：即使在 `-51 dBm` 穿墙 + `893 kbps` 近场 20 dBm 阻塞下，自适应 RTO + 拥塞降窗依然跑出 **`6.14 KiB/s`**、`ok=True`、`fail=0, crc=0`；`W2` 更是跑满 `115200` 物理线速（`10.80 KiB/s`）。
  - **穿墙 + `250B` 高频干扰 JTAG 完整通过**：`B2` 靠 4 槽去重守卫与响应缓存无损吸收了 **`739` 次重发**，读回哈希 `409bc69b26687ed1` 完全一致。
  - **真实极限点 (`B3`)**：穿墙 `-57 dBm` + `905 kbps` 1470B 满载阻塞叠加下，`B3` 坚持到 `138.2 s`（约 95% 进度、`dup=392`, `fail=0, crc=0`），单次 `CMD_DAP_JTAG_SEQ` 耗尽 TX 固定 `DAP_RETRY_MAX=12 × 220 ms = 2.64 s` 重试上限而退出。后续若需覆盖“穿墙+满载阻塞”极端 JTAG 场景，可将 `CH_DAP` 也改为指数退避/放宽重试上限。
  - 测毕已手动向 `COM8` 发送 `STOP` 确认关闭干扰机（`on=0 pps=0 kbps=0`），RX 累计 `tx_ok=28093 retry=159 fail=0 rx_ok=26622 crc=0 dup=1368`。

### 7.16 待人工实机复测项
- 目标板直连原生 `ESP-USB (303A:1001)`（无桥接芯片）及 CH340/FTDI 开发板的 `esptool` 无线烧录复测。
- RISC-V 目标（如 `ESP32-C6` / `ESP32-S31`）JTAG 联调。

