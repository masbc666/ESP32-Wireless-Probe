# ESP32-S3 Wireless Probe — 测试过程、问题修复与性能基准

> 对应版本：`v3.0` → `v3.3`（ESP-IDF 6.1.1）  
> 系统架构见 [ARCHITECTURE.md](ARCHITECTURE.md)；硬件与协议规格见 [REQUIREMENTS_AND_DESIGN.md](REQUIREMENTS_AND_DESIGN.md)。

---

## 1. 构建与内存基准（QIO 80 MHz + 32 KB I-Cache + IRAM 热路径）

- **编译配置**：`-Os`（`CONFIG_COMPILER_OPTIMIZATION_SIZE=y`）、`QIO 80 MHz`、`32 KB I-Cache`、`240 MHz`、`FreeRTOS 1000 Hz`、无 PSRAM，双端工程源码零警告。
- **固件体积与分区余量**：
  - `wireless_probe_rx.bin`：约 `845 KiB`（单 App 分区 `1500 KiB`，剩余 ~44%）
  - `wireless_probe_tx.bin`：约 `1,116 KiB`（单 App 分区 `1500 KiB`，剩余 ~26%）
- **运行期内部堆水位（实机 `STATUS` 采集）**：
  - **RX**：空闲 `104,972 B`，最低水位 `99,848 B`（连续压测零泄漏）
  - **TX (`DAP/JTAG`)**：空闲 `73,576 B`，最低水位 `61,208 ~ 64,620 B`，最大连续块 `31,744 B`
  - **TX (`USB ISP`)**：空闲 `56,740 B`，最低水位 `47,800 B`，最大连续块 `31,744 B`

---

## 2. 关键实机问题修复记录

1. **USB Full-Speed OUT 粘包**：固定按 `64 B`（FS MPS）读取并由 `dap_measure_request()` 切帧，避免 DWC2 拼接 64 B 整数倍的流水线 OUT 包。
2. **FreeRTOS 100 Hz tick 截断与 TWDT**：双端升级至 `CONFIG_FREERTOS_HZ=1000`，消除 `pdMS_TO_TICKS(5) == 0` 忙等与看门狗复位。
3. **双端 CDC 控制风暴与 DTR/RTS 原子性**：CherryUSB `set_dtr()`/`set_rts()` 合并为单条原子 `LINE_STATE` 事件；TX ISR 与 RX 控制层双端状态去重，屏蔽 Windows `usbser.sys` 打开串口时的重复控制帧。
4. **USB Host 多设备选口与防溢出**：支持 USB HUB，按 `CH34x/CP210x/FTDI/CH343 > ESP-USB(303A:1001) > 通用 CDC-ACM` 优先级选口并忽略非串口设备；修复 `cdc_rx_cb` 返回 `false` 导致的 `IN buffer overflow`；按旧生效波特率动态计算 `calc_tx_timeout_ms()` 并对 `LINE_CODING / LINE_STATE / SEND_BREAK` 统一排空下行缓冲。
5. **IRAM 优化与内存平衡**：
   - 将无线/DAP/USB 核心热路径放入 IRAM（4 份 `linker.lf`），同时将 TX DAP 环缓改为 `usb_dap_mode_start()` 按需分配（+34 KiB ISP 堆余量）、`LV_MEM_SIZE` 裁剪为 `24576`（+40 KiB DRAM），并移除 `style_btn_pressed()` 的软件缩放 `transform_scale` 与设置 `LV_DRAW_LAYER_SIMPLE_BUF_SIZE=8192`，消除按压 `FLIP` 时的 `lv_draw_sw_transform` OOM 崩溃。
   - 保持默认 32 KB D-Cache（实测 ESP-IDF 6.1.1 在无 PSRAM 下单独配置 `DATA_CACHE_16KB` 会触发非法堆区异常）。
6. **并发、协议与死锁修复（全量代码审计闭环）**：
   - **TX UI / Touch**：移除 Core 0 DMA ISR 中的 `lv_display_flush_ready()` 消除双核竞态；`refresh_status_cb()` 改为状态快照差分刷新消除 10 Hz 全屏重绘；保留 CST816D `POSEDGE` + `180 ms` 释放机制与毫秒超时单位。
   - **TX USB**：`cdc_in_pump_task` 增加 `pending_len` 防止发送失败丢数据；`dap_in_cb`/`cdc_in_cb` ZLP 失败保留标志优先补发；`usb_dap_mode` 增加 `s_configured` 门控；`app_state` 全面使用 `portENTER_CRITICAL_SAFE`。
   - **无线协议层**：CDC Go-Back-N 重传耗尽自动递增 `s_cdc_tx_gen` 重置会话避免永久死锁；拆分为 `s_sys/dap/cdc_ctrl/cdc_ack_q` 独立 ACK 队列且 `WL_SYS_PING` 不再回无用 ACK；`s_dap_hist` 改为纯载荷 CRC32 去重并支持 `WL_FLAG_DAP_QUEUE` 补发；`s_last_rx_us` 与 `s_dap_hist` 读路径全面加 `s_guard_mux` 保护。
   - **RX DAP**：`cmd_swd_sequence` / `cmd_jtag_sequence` / `cmd_transfer` / `cmd_transfer_block` 均预先计算精确 `*consumed`；端口未启用时提前返回不触碰 GPIO；端口禁用、时钟与包长变更统一由 Core 1 `dap_rx_task` 串行应用。

---

## 3. 无线 USB CDC 回环与控制面回归

- DTR/RTS 原子序列（先 `RTS` 后 `DTR`）：`[(0, 1), (1, 0), (1, 1), (0, 0)]` → **PASS**
- 波特率 Barrier：`115200 / 460800 / 921600 / 1500000 / 115200` → **PASS**

| 测试项 | `v3.1` (`1M-11b`, `1024B`) | `v3.3` (`MCS7-72M`, `W=4`, 零拷贝) | 提升 |
| :--- | :---: | :---: | :---: |
| `1B` ping-pong RTT | `0.018 s` (`0.05 KiB/s`) | **`0.003 s` (`0.30 KiB/s`)** | **6.0×** |
| `ASCII (43B)` RTT | `0.025 s` (`1.68 KiB/s`) | **`0.005 s` (`9.23 KiB/s`)** | **5.5×** |
| `Binary 256B` RTT | `0.030 s` (`8.39 KiB/s`) | **`0.004 s` (`68.48 KiB/s`)** | **8.2×** |
| `64B ZLP` RTT | `0.016 s` (`3.84 KiB/s`) | **`0.004 s` (`17.07 KiB/s`)** | **4.4×** |
| `1024B` chunk RTT | `0.030 s` (`33.89 KiB/s`) | **`0.007 s` (`144.02 KiB/s`)** | **4.2×** |
| **`16 KiB` 连续流 RTT** | `0.411 s` (`38.97 KiB/s`) | **`0.044 s` (`365.86 KiB/s` ≈ `2.99 Mbit/s`)** | **9.4×** |

---

## 4. 无线 USB ISP 目标板实测（`esptool v5.7.0`）

### 4.1 典型目标芯片实测

| 目标板与桥接芯片 | 测试内容 | 实测速率 / 耗时 | 校验与无线统计 |
| :--- | :--- | :--- | :--- |
| **ESP32-S3** (`CH343`, 经 CH334F Hub) | 连续 5× `256 KiB` `read-flash` @ `1500000`（总计 `1.28 MiB`）+ 在线 `FLIP` | **`920.7 ~ 927.9 kbit/s`**（`2.3 s`/次） | **5/5 PASS**，`retry=0 fail=0 crc=0 dup=0` |
| **ESP32-S3** (`CH343`) | `write-flash` 3 分区 (`757,744 B`) @ `1500000` | **`1320 ~ 1430 kbit/s`**（墙钟 `7.7 ~ 8.6 s`） | Hash ✓，`retry=0 fail=0 crc=0` |
| **ESP32-C6** (`CP2102`, 热插拔免重启) | `read-flash 64 KiB` @ `921600` / `write-flash` @ `460800` | **`438.7 kbit/s`** / **`216.5 kbit/s`** | SHA-256 ✓，`fail=0 crc=0` |
| **ESP32-S31** (`read-flash 256 KiB`) | `460800 / 921600 / 1500000 / 2000000` | `306 / 528 / 723 /` **`856.9 kbit/s`** | SHA-256 ✓，零错 |

### 4.2 ESP32-S31 Linux 全量 `12.84 MiB`（6 分区）无线烧录

| 偏移 | 分区文件 | 原始 / 压缩 (B) | `v3.1 @ 460800` | `v3.2+ @ 2000000` | 加速比 |
| :--- | :--- | ---: | ---: | ---: | :---: |
| `0x00002000` | `spl_app.bin` | `39,968 / 24,791` | `1.6 s` (`194.6 kbit/s`) | **`0.8 s` (`384.4 kbit/s`)** | 2.00× |
| `0x0000e000` | `u-boot.itb` | `271,284 / 150,480` | `9.3 s` (`234.0 kbit/s`) | **`2.8 s` (`788.2 kbit/s`)** | 3.32× |
| `0x0005e000` | `esp32s31-64mb.dtb` | `29,988 / 7,016` | `0.7 s` (`331.6 kbit/s`) | **`0.6 s` (`397.8 kbit/s`)** | 1.17× |
| `0x0006e000` | `radio.bin` | `1,565,104 / 913,922` | `55.6 s` (`225.4 kbit/s`) | **`15.1 s` (`830.4 kbit/s`)** | 3.68× |
| `0x00400000` | `xipImage` | `6,028,748 / 3,403,582` | `206.1 s` (`234.1 kbit/s`) | **`54.7 s` (`882.1 kbit/s`)** | 3.77× |
| `0x00a00000` | `rootfs.squashfs` | `5,525,504 / 5,523,043` | `336.6 s` (`131.3 kbit/s`) | **`61.5 s` (`718.7 kbit/s`)** | **5.47×** |
| **汇总** | **6 分区 (`12.84 MiB`)** | **`13,460,596 / 10,022,834`** | **`609.9 s`**（墙钟 `642.8 s`） | **`135.5 s`**（墙钟 `167.6 s`） | **4.50×（墙钟 3.83×）** |

全分区 Verified，硬复位后经无线串口正常启动至 Linux 登录终端。

---

## 5. 无线 SWD & JTAG 实测（OpenOCD）

### 5.1 STM32G474 SWD `4 MHz` 演进（64 KiB SRAM 写/校验 + 64 KiB Flash 读）

| 版本 | 墙钟 | `load` (64K SRAM) | `verify` | `dump` (64K Flash) | 错误统计 |
| :--- | :---: | :---: | :---: | :---: | :---: |
| `v3.1` (`1M-11b`, `PKT=256`, 4 帧 RPC) | `8.74 s` | `1881 ms` | `598 ms` | `2539 ms` | 零错 |
| `v3.2` (`MCS7-72M`, `PKT=1024`, 2 帧 RPC) | `2.42 s` | `978 ms` | `257 ms` | `981 ms` | 零错 |
| **`v3.3` (全热路径 `FORCE_INLINE` + IRAM)** | **`~1.9 s` (`64K` 完整擦写校验 `6.09 s`)** | **`594 ms`** | **`552 ms`** | **`628 ms`** | **`retry/fail/crc/dup = 0`** |

### 5.2 STM32G474 & ESP32-S3 联合回归（零插拔三接口共存）

| 接口与目标 | 测试项目 | 结果与实测指标 | RX 无线统计 |
| :--- | :--- | :--- | :---: |
| **JTAG → ESP32-S3** | 连续 5× `16 KiB` `dump_image` (`4 MHz`) + 在线 `FLIP` | **5/5 PASS**，单次 **`1.03 ~ 1.07 s`**（首次 `1.46 s`） | `retry=0 fail=0 crc=0 dup=0` |
| **JTAG → ESP32-S3** | `4 MHz` 双核检查 + `program_esp` (`bootloader` + `partition-table`) | **`rc=0`**, `Verify OK`（墙钟 `20.51 s`） | `0 / 0 / 0 / 0` |
| **SWD → STM32** | 探测与读出（`DPIDR 0x1ba01477` / `0x2ba01477`） | **`rc=0`**（快速探测 `249 ms`） | `0 / 0 / 0 / 0` |
| **JTAG → STM32G474** | `4 MHz`, `PKT=1024`, 64K SRAM 写/校验 + 64K Flash 读 | **`rc=0`**, `12.51 s`（OpenOCD 同步 2615 包 RPC 上限） | `0 / 0 / 0 / 0` |
| **控制与模式切换** | 快速 `CLK LO/HI`、`PKT 1024`、`DAP → USB_ISP → DAP` | 全部即时 `ESP_OK`，切回 DAP 零报错 | 全程 0 `W`/`E` 告警 |

---

## 6. 同频干扰与穿墙压测（Channel 6, `20 dBm` 干扰机）

穿墙（`RSSI -48 ~ -62 dBm`）叠加 Channel 6 近场干扰复测结果（启用双端 5 档 PHY 自适应升降档与动态 RTO/降窗）：

| 工况 | 干扰强度 | TX `RSSI` (dBm) | 结果 / 耗时 | 吞吐 / 校验 | RX `retry / fail / crc / dup` |
| :--- | :--- | :---: | :---: | :---: | :---: |
| CDC `16 KiB` 无干扰 | `STOP` | `-49` | **`PASS`, `1.508 s`** | `10.61 KiB/s` | `13 / 0 / 0 / 3` |
| CDC `16 KiB` `250B` 干扰 | `321 pps / 642 kbps` | `-49 ~ -50` | **`PASS`, `1.485 s`** | **`10.77 KiB/s`** | `3 / 0 / 0 / 0` |
| CDC `16 KiB` `1470B` 干扰 | `76 pps / 893 kbps` | `-48 ~ -50` | **`PASS`, `2.226 s`** | **`7.19 KiB/s`** | `39 / 0 / 0 / 31` |
| JTAG `4M` 无干扰 | `STOP` | `-48` | **`PASS`, `13.87 s`** | SHA-256 ✓ | `0 / 0 / 0 / 0` |
| JTAG `4M` `250B` 干扰 | `311 pps / 624 kbps` | `-48` | **`PASS`, `30.17 s`** | SHA-256 ✓ | `0 / 0 / 0 / 0` |
| JTAG `4M` `1470B` 干扰 | `75 pps / 882 kbps` | `-49 ~ -62` | **`PASS`, `177.10 s`** | SHA-256 ✓ | `0 / 0 / 0 / 244` |

在穿墙 `-62 dBm` 叠加近场 `882 kbps` 满帧干扰下，双端 PHY 自动由 `MCS7-72M` 降档至 `6M-11g` 保通，全部零失败通过（`fail=0, crc=0`）。
