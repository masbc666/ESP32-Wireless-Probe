# ESP32-S3 Wireless Probe — 测试过程、问题修复与性能基准记录

> 对应版本：`v3.0` → `v3.3`（ESP-IDF 6.1.1，分支 `main`）  
> 架构与引脚规格见 [REQUIREMENTS_AND_DESIGN.md](REQUIREMENTS_AND_DESIGN.md)。

---

## 1. 构建与启动验证

- **编译选项**：双端采用 `-Os`（`CONFIG_COMPILER_OPTIMIZATION_SIZE=y`），8MB Embedded Quad Flash（DIO, 80 MHz），240 MHz，无 PSRAM，工程源码零警告。
- **分区与固件体积（`-Os`）**：
  - `wireless_probe_rx.bin`（`COM5`）：`826,752 B` → `827,904 B`（较 `-O2` `884,608 B` 缩小 **~6.5%**，分区剩余 ~46%）
  - `wireless_probe_tx.bin`（`COM6`）：`1,133,184 B` → `1,135,184 B`（较 `-O2` `1,264,800 B` 缩小 **~10.4%**，分区剩余 ~26%）
- **Windows USB 枚举**：
  - `DAP/JTAG` 模式：`ESP32S3 Wireless DAP`（`USB\VID_0D28&PID_0204\B43A45342290`，MS OS 1.0 WinUSB）
  - `USB ISP` 模式：`USB 串行设备 (COM8)`（`USB\VID_303A&PID_8301\B43A45342290`，原生 `usbser.sys`）

---

## 2. 实机问题修复记录

1. **Full-Speed USB OUT 流水线粘包**：`usbd_ep_start_read(..., 1024)` 会让 DWC2 拼接恰好为 64B 倍数的流水线 OUT 包。修复为**始终按 `64B`（FS MPS）读取**并由 `dap_measure_request()` 实时切帧，`ID_DAP_Disconnect` 状态重置移至任务上下文。
2. **FreeRTOS 100 Hz tick 截断导致忙等与 TWDT**：`pdMS_TO_TICKS(5)` 在 100 Hz 下截断为 `0`，触发 `dap_tx` / `lvgl` 忙转与看门狗复位。双端改为 `CONFIG_FREERTOS_HZ=1000` 并加最小 1-tick 保护；TX 启用 5s TWDT（监控 CPU0 空闲任务，CPU1 由 `lvgl` 喂狗）。
3. **CST816D 触摸翻转后 Y 轴未翻转**：修复 `touch_cst816d.c` 映射（未翻转 `sx = 319 - ry, sy = rx`；180° 翻转 `ux = 319 - sx, uy = 171 - sy`）。
4. **CherryUSB DTR/RTS 原子性与 Windows `usbser.sys`**：`set_dtr()` 仅缓存 `s_dtr`，`set_rts()` 投递单条原子 `LINE_STATE`；Windows `usbser.sys` 会缓存单独 RTS 更新并在写 DTR 时发出，故脚本与 `esptool` 统一先 `RTS` 后 `DTR`。
5. **模式切换 `DAP → USB_ISP → DAP` 后 `CMD_CONNECT` 超时**：`dap_protocol_disable_port()` 置位的 `s_transfer_abort = true` 未在切回时清除。新增 `dap_protocol_clear_abort()` 在切回 `PROBE_MODE_DAP` 及 `cmd_connect()` 内清零。
6. **CH334F Hub 多设备误选与热插拔竞态**：目标板 Hub 下挂接 `0D28:0204`（WinUSB）与 `CH343`（串口）。修复为解析配置描述符 `USB_CLASS_COMM (0x02)` 与已知 VCP PID，按优先级（`CH34x/CP210x/FTDI/CH343` > `ESP-USB 303A:1001` > 通用 `CDC-ACM`）选口并支持高优先级抢占，增加 `s_open_gen` 代号与延迟关闭。
7. **CDC 数据序号串用与重复控制帧风暴**：修复 `wl_cdc_send_data()` 误用 `s_cdc_ctrl_tx_seq`；针对 Windows `usbser.sys` 打开串口连发重复 `LINE_CODING` / `LINE_STATE` 导致 CH343P 毛刺，在 TX ISR 与 RX 控制层双端加入状态去重。
8. **ESP-IDF 6.1.1 宏与警告**：`WIFI_BW_HT20` 已移除，改用 `WIFI_BW20`；修复 LVGL 9.6 全部 12 处 `lv_obj_add/remove_flag` 弃用警告（改用 `lv_obj_set_hidden` / `lv_obj_set_scrollable`）。
9. **烧录脚本端口陷阱**：曾出现 `tools/idf61.ps1 -p COM6 flash` 误刷 `COM5`，现约定**始终显式使用 `python -m esptool -p COM5|COM6`** 烧录双板。

---

## 3. `-Os` vs `-O2` 对比

| 指标 | `-O2` (`PERF`) | `-Os` (`SIZE`) | 变化 |
| :--- | :---: | :---: | :---: |
| `wireless_probe_rx.bin` | `884,608 B` | **`826,752 B`** | **`-57,856 B (-6.5%)`** |
| `wireless_probe_tx.bin` | `1,264,800 B` | **`1,133,184 B`** | **`-131,616 B (-10.4%)`** |
| SWD `4 MHz PKT=1024` 墙钟 | `2.47 s` (`899/305/962 ms`) | **`2.42–2.46 s` (`978/257–275/981–983 ms`)** | 整段略快，零错 |

外接 Flash 下 `-Os` 更利于 I-cache 命中且省下 ~190 KB Flash，保留纯 `-Os`。

---

## 4. 无线 USB CDC 回环与控制面回归（`tools/test_usb_cdc_flow.py`）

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

RX 累计 `tx_ok=8047 retry=0 fail=0 rx_ok=7974 crc=0 dup=0`。

---

## 5. 无线 USB ISP 目标板实测（`esptool v5.7.0`）

### 5.1 复杂目标板：CH334F Hub + CH343P + ESP32-S3 USB-OTG
- 目标：`ESP32-S3` (`e0:72:a1:f1:c2:1c`, 16MB Flash / 8MB PSRAM)，自动忽略 `0D28:0204` 并锁定 `CH343 (1A86:55D3, prio=3)`（不被下载态 `ESP-USB 303A:1001, prio=2` 抢占）。
- `read-flash 64 KiB`：`460800` **`1.9 s (282.7 kbit/s)`** / `921600` **`1.2 s (443.6 kbit/s)`**（SHA-256 `75F2191A5F760FED...` 一致）。
- `write-flash 64 KiB --no-compress` @ `460800`：`3.5 s (150.2 kbit/s)`，校验/擦除/启动日志均 **PASS**。
- RX 统计：`tx_ok=2230 retry=0 fail=0 rx_ok=2142 crc=0 dup=0`。

### 5.2 CP2102 + ESP32-C6 热插拔
- 目标：`ESP32-C6` (`98:a3:16:7e:63:dc`, 8MB Flash)，热插拔免重启切换为 `CP210x (10C4:EA60)`。
- `read-flash 64 KiB`：`460800` **`1.8 s (296.8 kbit/s)`** / `921600` **`1.2 s (438.7 kbit/s)`**（SHA-256 `8AE2F73F3C3BE13B...` 一致）。
- `write-flash 64 KiB --no-compress` @ `460800`：`2.4 s (216.5 kbit/s)`，校验/擦除/启动日志均 **PASS**。
- RX 统计：`tx_ok=6299 retry=0 fail=0 rx_ok=5419 crc=0 dup=0`。

### 5.3 ESP32-S31NRV16 读写演进（`v3.1` → `Phase 1` → `Phase 2`）

| 测试项 | 基准 `v3.1` (`1M-11b`, `1024B`) | Phase 1 (`MCS5-52M`, `1440B`) | Phase 2 (`W=4` 滑动窗口) | 相对 `v3.1` |
| :--- | :--- | :--- | :--- | :---: |
| `read-flash 256 KiB` @ `460800` | — | `6.9 s` (`306.1 kbit/s`) | **`6.8 s` (`306.3 kbit/s`)** | 零错, SHA-256 ✓ |
| `read-flash 256 KiB` @ `921600` | — | `4.0 s` (`526.1 kbit/s`) | **`4.0 s` (`527.8 kbit/s`)** | 零错, SHA-256 ✓ |
| `read-flash 256 KiB` @ `1500000` | — | `2.9 s` (`725.1 kbit/s`) | **`2.9 s` (`723.4 kbit/s`)** | 零错, SHA-256 ✓ |
| `read-flash 256 KiB` @ `2000000` | — | — | **`2.4 s` (`856.9 kbit/s`)** | 零错, SHA-256 ✓ |
| `radio.bin` 写 @ `460800` | `55.6 s` (`225.4 kbit/s`) | `25.7 s` (`487.4 kbit/s`) | **`24.4 s` (`512.5 kbit/s`)** | **2.27×** |
| `radio.bin` 写 @ `921600` | — | `17.1 s` (`732.7 kbit/s`) | **`17.1 s` (`730.5 kbit/s`)** | **3.24×** |
| `radio.bin` 写 @ `1500000` | — | `15.2 s` (`826.1 kbit/s`) | **`15.2 s` (`826.1 kbit/s`)** | **3.66×** (`dup=4`) |
| `radio.bin` 写 @ `2000000` | — | — | **`14.9 s` (`837.7 kbit/s`)** | **3.72×** |

*(SHA-256: `22A6B36DC643F78B6881FC094CFD0F665FA438656C09A83F16AC6AC04A77DE85`；`2.0M` 已接近 ESP32-S31 stub Flash 擦写物理上限。)*

### 5.4 ESP32-S31 Linux 全量 12.84 MiB（6 分区）无线烧录

| 偏移 | 文件 | 原始 / 压缩 (B) | `v3.1 @ 460800` | `v3.2 @ 2000000` | 加速比 |
| :--- | :--- | ---: | ---: | ---: | :---: |
| `0x00002000` | `spl_app.bin` | `39,968 / 24,791` | `1.6 s` (`194.6 kbit/s`) | **`0.8 s` (`384.4 kbit/s`)** | 2.00× |
| `0x0000e000` | `u-boot.itb` | `271,284 / 150,480` | `9.3 s` (`234.0 kbit/s`) | **`2.8 s` (`788.2 kbit/s`)** | 3.32× |
| `0x0005e000` | `esp32s31-64mb.dtb` | `29,988 / 7,016` | `0.7 s` (`331.6 kbit/s`) | **`0.6 s` (`397.8 kbit/s`)** | 1.17× |
| `0x0006e000` | `radio.bin` | `1,565,104 / 913,922` | `55.6 s` (`225.4 kbit/s`) | **`15.1 s` (`830.4 kbit/s`)** | 3.68× |
| `0x00400000` | `xipImage` | `6,028,748 / 3,403,582` | `206.1 s` (`234.1 kbit/s`) | **`54.7 s` (`882.1 kbit/s`)** | 3.77× |
| `0x00a00000` | `rootfs.squashfs` | `5,525,504 / 5,523,043` | `336.6 s` (`131.3 kbit/s`) | **`61.5 s` (`718.7 kbit/s`)** | **5.47×** |
| **汇总** | **6 个分区（12.84 MiB）** | **`13,460,596 / 10,022,834`** | **`609.9 s`**（墙钟 `642.82 s`） | **`135.5 s`**（墙钟 `167.63 s`） | **4.50×（墙钟 3.83×）** |

- `v3.1`：RX `retry +0 fail +0 crc +0 dup +0`。
- `v3.2`：等效原始平均写入 **`794.7 kbit/s`**（压缩线上 **`591.8 kbit/s`**），RX `tx_ok +8161 rx_ok +10480 retry +1 fail 0 crc 0 dup +21`，TX 发送 `10,126,483 B`；6 分区全部 Verified，硬复位后无线 `COM8` 正常启动至 `esp32-s31-64mb login:`。

---

## 6. STM32G474 无线 SWD & JTAG 实测（OpenOCD `0.12.0`）

- **识别**：SWD DPIDR `0x2ba01477`；JTAG 双 TAP `stm32g4x.cpu` (`0x4ba00477`, IR=4) + `stm32g4x.bs` (`0x16469041`, IR=5)；UID (`0x1FFF7590`) `002e002d 4e315001 20353641`；64 KiB Flash 读回 SHA-256 均为 `409bc69b26687ed1`。

### 6.1 SWD `4000 kHz` 演进

| 版本 | 墙钟 | `load` (64K SRAM) | `verify` | `dump` (64K Flash) | RX `tx_ok` / 错误 |
| :--- | :---: | :---: | :---: | :---: | :---: |
| `v3.1` (`1M-11b`, `PKT=256`, 4 帧 RPC) | `8.74 s` | `1881 ms` | `598 ms` | `2539 ms` | 零错 |
| Phase 1 (`MCS5-52M`, `PKT=256`) | `6.35 s` | `1838 ms` | `553 ms` | `2384 ms` | 零错 |
| Phase 2 (`PKT=256`, 2 帧 RPC + AP 流水线 + IRAM) | `3.76 s` | `1719 ms` | `121 ms` | `1629 ms` | `770` / 零错 |
| Phase 2 (`PKT=1024`, `-O2`) | `2.47 s` | `899 ms` | `305 ms` | `962 ms` | `319` / 零错 |
| **`v3.2` (`PKT=1024`, `-Os`)** | **`2.42–2.46 s`** | `978 ms` | **`257–275 ms`** | `981–983 ms` | `323–325` / 零错 |

### 6.2 JTAG `PKT=1024` 实测与瓶颈定位

| 版本与时钟 | 墙钟 | `load` | `verify` | `dump` | RX `tx_ok` | `retry / fail / crc / dup` |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: |
| 基线 `4000 kHz` | `12.42 s` | `5562 ms` | `533 ms` | `5671 ms` | `2615` | `0 / 0 / 0 / 0` |
| `v3.2` `1000 / 2000 / 4000 kHz` | `12.62 / 12.20 / 12.64 s` | `5685 / 5551 / 5651 ms` | `540 / 511 / 543 ms` | `5755 / 5478 / 5750 ms` | `2613` | `0 / 0 / 0 / 0` |
| `v3.3` `1000 / 2000 / 4000 kHz` | `12.58 / 13.13 / 12.51 s` | `5672 / 5705 / 5715 ms` | `546 / 564 / 543 ms` | `5736 / 6157 / 5551 ms` | `2615–2617` | `0 / 0 / 0 / 0` |

- **根因结论**（`openocd -d4`）：OpenOCD `0.12.0` 的 `cmsis_dap_flush()` 在 JTAG 模式下完全同步阻塞（每次最多发 `255` 条 `DAP_JTAG_Sequence` / `552 B`，必须等回复后才发下一包），因此产生 `2,615` 次串行 RPC（`~4.8 ms/包` 含 USB FS 帧），`1/2/4 MHz` 耗时基本相同。

---

## 7. Channel 6 同频干扰与穿墙极限压测（`tools/espnow_jammer`, 20 dBm）

### 7.1 `v3.1` 近场干扰（ESP32-S3 干扰机，`COM8 @ 460800` 写入 `757,744 B` / `28.2 s`）

| 工况 | 干扰强度 | 结果 / 耗时 | 吞吐 / 校验 | RX `retry / fail / crc / dup` |
| :--- | :--- | :---: | :---: | :---: |
| A1 CDC `16 KiB` 无干扰 | `STOP` | `1.537 s` | `10.41 KiB/s` | `0 / 0 / 0 / 0` |
| A2 CDC `16 KiB` `250B` | `370 pps / 742 kbps` | `1.757 s` | `9.11 KiB/s` (87.5%) | `0 / 0 / 0 / 0` |
| A3 CDC `16 KiB` `1470B` | `75 pps / ~900 kbps` | `1.761 s` | `9.09 KiB/s` (87.3%) | `1 / 0 / 0 / 0` |
| B1 SWD `4M` 无干扰 | `STOP` | `8.74 s` | `409bc69b26687ed1` | `0 / 0 / 0 / 0` |
| B2 SWD `4M` `250B` | `347 pps / 696 kbps` | `18.96 s` | `409bc69b26687ed1` | `0 / 0 / 0 / 2` |
| B3 SWD `4M` `1470B` | `77 pps / ~905 kbps` | `57.60 s` | `409bc69b26687ed1` | `7 / 0 / 0 / 7` |

### 7.2 `v3.2` 近场干扰（ESP32-S31 干扰机，`COM8 @ 1500000` 写入 `778,800 B` / `8.0 s` / `783.2 kbit/s`）

| 工况 | 干扰强度 | 结果 / 耗时 | 备注 | RX `retry / fail / crc / dup` |
| :--- | :--- | :---: | :--- | :---: |
| A1/A2 CDC `16 KiB` `STOP` / `250B` | `0` / `385 pps (770 kbps)` | `ok=True`, `3.461 s`* | 无降速 | `0 / 0 / 0 / 0` |
| A3 CDC `16 KiB` `1470B` | `79 pps / 929 kbps` | **`ok=False`** (`12440/16384`) | 固定 45ms RTO 触发重传风暴 | `265 / 5 / 0 / 126` |
| B1 SWD `4M` 无干扰 | `STOP` | **`3.12 s`** | `1031/296/1570 ms` | `0 / 0 / 0 / 0` |
| B2 SWD `4M` `250B` | `382 pps / 763 kbps` | **`5.19 s`** (**3.65×** vs `v3.1`) | `1658/686/2243 ms` | `0 / 0 / 0 / 0` |
| B3 SWD `4M` `1470B` | `79 pps / 929 kbps` | **`11.98 s`** (**4.81×** vs `v3.1`) | `3150/2723/3919 ms` | `0 / 0 / 0 / 0` |

*(*注：该轮 CDC 脚本使用同步 `512B + timeout=0.1s` 读阻塞，仅作相对对比。)*

### 7.3 `v3.3` 近场干扰（ESP32-S3 干扰机，修复满载退避，多线程满速 CDC，`rssi=-40 dBm`）

| 工况 | 干扰强度 | 结果 / 耗时 | 吞吐 / 校验 | RX `retry / fail / crc / dup` |
| :--- | :--- | :---: | :---: | :---: |
| A1 CDC `16 KiB` 无干扰 | `STOP` | **`ok=True`, `1.485 s`** | `10.77 KiB/s` | `0 / 0 / 0 / 9` |
| A2 CDC `16 KiB` `250B` | `364 pps / 728 kbps` | **`ok=True`, `1.487 s`** | `10.76 KiB/s` (99.9%) | `1 / 0 / 0 / 0` |
| **A3 CDC `16 KiB` `1470B`** | `77 pps / 905 kbps` | **`ok=True`, `4.184 s`** | `3.82 KiB/s`（已修复 `fail=5`） | **`54 / 0 / 0 / 26`** |
| B1 JTAG `4M` 无干扰 | `STOP` | **`rc=0`, `17.59 s`** | SHA-256 ✓ (`9372/626/6891 ms`) | `0 / 0 / 0 / 0` |
| B2 JTAG `4M` `250B` | `365 pps / 732 kbps` | **`rc=0`, `38.66 s`** | SHA-256 ✓ (`18296/1946/16864 ms`) | `0 / 0 / 0 / 0` |
| B3 JTAG `4M` `1470B` | `78 pps / 917 kbps` | **`rc=0`, `136.28 s`** | SHA-256 ✓ (`63744/7809/60310 ms`) | `0 / 0 / 0 / 24` |

### 7.4 `v3.3` 穿墙（`RSSI -50 ~ -61 dBm`）+ Channel 6 干扰极限压测

| 工况 | 干扰强度 | TX `RSSI` (dBm) | 结果 / 耗时 | 吞吐 / 校验 | RX `retry / fail / crc / dup` |
| :--- | :--- | :---: | :---: | :---: | :---: |
| W1 CDC `16 KiB` 无干扰 | `STOP` | `-55 → -57` | **`ok=True`, `1.610 s`** | `9.94 KiB/s` | `16 / 0 / 0 / 0` |
| W2 CDC `16 KiB` `250B` | `306 pps / 611 kbps` | `-60 → -53` | **`ok=True`, `1.481 s`** | **`10.80 KiB/s`** | `4 / 0 / 0 / 46` |
| W3 CDC `16 KiB` `1470B` | `76 pps / 893 kbps` | `-50 → -51` | **`ok=True`, `2.607 s`** | **`6.14 KiB/s`** (57%) | `9 / 0 / 0 / 28` |
| B1 JTAG `4M` 无干扰 | `STOP` | `-61 → -49` | **`rc=0`, `18.83 s`** | SHA-256 ✓ (`7711/698/9653 ms`) | `0 / 0 / 0 / 0` |
| B2 JTAG `4M` `250B` | `348 pps / 697 kbps` | `-50 → -49` | **`rc=0`, `54.39 s`** | SHA-256 ✓ (`35961/2342/14741 ms`) | `0 / 0 / 0 / 739` |
| B3 JTAG `4M` `1470B` | `77 pps / 905 kbps` | `-51 → -57` | `CMD_DAP_JTAG_SEQ failed` @ `138.20 s` | 完成 `2490 / 2615` (~95%) | `0 / 0 / 0 / 392` |

- `B3` 触发极限点原因是 `CH_DAP` 固定 `DAP_RETRY_MAX=12 × 220 ms = 2.64 s` 重试上限，在穿墙 `-57 dBm` + 近场 `905 kbps` 叠加下偶发超时。
- 测试结束关闭干扰机后，RX 累计 `tx_ok=28093 retry=159 fail=0 rx_ok=26622 crc=0 dup=1368`。

### 7.5 审查修复后复测（RX DAP 自适应降档 + `CLK HI/LO` + CDC/队列修复）

修复范围：`#1` CDC 新会话首包强同步、`#2` `CH_CDC_CTRL` 携带 `gen`、`#3` RX 端 DAP PHY 自适应升降档（回调原子计数 + 任务上下文更新）、`#4` Compat 无锁 TOCTOU 与发送返回值检查、`#5` `StreamBuffer` 跨任务安全 drain、`#6a` `0xFF` 哨兵零延迟补发唤醒、`#6b` 面板 `SPD: HI/LO` 时钟模式切换（NVS + `CH_SYS` 实时同步）、`#6c` `cmd_transfer()` 流水线异常 `resp_cnt` 对齐、`#6d` `ID_DAP_QueueCommands (0x7E)` 批队列执行。

#### 近场（`RSSI -18 dBm`）回归验证
- **`CLK HI/LO` 同步 + STM32G474 JTAG `4 MHz`**：TX 切 `CLK LO` / `CLK HI` 均 ~`1 ms` 同步至 RX（NVS `saved=ESP_OK`）；带干扰（`1470B`, `~764 kbps`）下 `CLK LO` **`23.96 s`** (`11400/391/11035 ms`)、`CLK HI` **`25.78 s`** (`11853/1251/11715 ms`)，无干扰 `CLK HI` **`13.37 s`** (`6003/591/6091 ms`)，全部 SHA-256 `409bc69b26687ed1`、`retry/fail/crc/dup = 0`。
- **CDC `CH_CDC_CTRL` 与回环（干扰机 `ECHO ON`）**：`LINE_CODING`（`115200` / `921600`）与 `DTR`/`RTS` 组合全数生效（`dup=0`）；停干扰后 `First-pkt 1440B` **`0.152 s` (`9.23 KiB/s`)**、`Burst 16 KiB` **`1.449 s` (`11.04 KiB/s`)** 均 100% 通过。

#### 穿墙（`RSSI -48 ~ -62 dBm`）+ Channel 6 干扰复测

| 工况 | 干扰强度 | TX `RSSI` (dBm) | `TX/RX rate` 档位 | 结果 / 耗时 | 吞吐 / 校验 | RX `retry / fail / crc / dup` |
| :--- | :--- | :---: | :---: | :---: | :---: | :---: |
| W1 CDC `16 KiB` 无干扰 | `STOP` | `-49 → -49` | `4→3` / `4→3` | **`ok=True`, `1.508 s`** | `10.61 KiB/s` | `13 / 0 / 0 / 3` |
| W2 CDC `16 KiB` `250B` | `321 pps / 642 kbps` | `-49 → -50` | `3→3` / `3→4` | **`ok=True`, `1.485 s`** | **`10.77 KiB/s`** | `3 / 0 / 0 / 0` |
| W3 CDC `16 KiB` `1470B` | `76 pps / 893 kbps` | `-50 → -48` | `3→2` / **`4→1`** | **`ok=True`, `2.226 s`** | **`7.19 KiB/s`** (+17%) | `39 / 0 / 0 / 31` |
| B1 JTAG `4M` 无干扰 | `STOP` | `-48 → -48` | `4→4` / `2→4` | **`rc=0`, `13.87 s`** | SHA-256 ✓ (`6479/229/6339 ms`) | `0 / 0 / 0 / 0` |
| B2 JTAG `4M` `250B` | `311 pps / 624 kbps` | `-48 → -48` | `4→4` / `4→4` | **`rc=0`, `30.17 s`** (1.80×) | SHA-256 ✓ (`13955/1504/13336 ms`) | `0 / 0 / 0 / 0` |
| B3 JTAG `4M` `1470B` | `75 pps / 882 kbps` | `-49 → -62` | `4→3` / **`4→1`** | **`rc=0`, `177.10 s`** | SHA-256 ✓ (`85331/9730/79240 ms`) | `0 / 0 / 0 / 244` |

- 修复 `#3` 后，RX 在穿墙强干扰下主动从 `MCS7-72M` (tier 4) 降档至 `6M-11g` (tier 1)，`B3` 即使 `RSSI` 低至 `-62 dBm` 仍一次通过（`fail=0, crc=0`），`dup` 从 `392` 降至 `244`；`B2` 耗时从 `54.39 s` 降至 `30.17 s`（`dup` 从 `739` 降至 `0`）。

### 7.6 零插拔三接口联合验证（STM32G474 SWD + ESP32-S3 双核 JTAG + USB ISP）

同一台接收机同时挂载：`H2 SWD → STM32G474`、`H2 JTAG → ESP32-S3 (GPIO39/41/40/42)`、`USB2 ISP → ESP32-S3`（近场 `RSSI -21 ~ -28 dBm`，目标 ESP32-S3 已烧写 `STRAP_JTAG_SEL=1` + `GPIO3` 拉低；`openocd-esp32 v0.12.0-esp32-20260831`）。

| 接口与目标 | 工况 / 动作 | 结果 / 关键指标 | 耗时 / 吞吐 | RX `retry / fail / crc / dup` |
| :--- | :--- | :--- | :--- | :---: |
| **USB ISP → ESP32-S3** | `1500000` 烧录 `espnow_jammer` (`757,744 B` 等 3 分区) | **`rc=0`**, Hash ✓ | 墙钟 `7.69 s`（app `4.2 s` / **`1430.2 kbit/s`**） | `0 / 0 / 0 / 0` |
| **USB ISP → ESP32-S3** | `ECHO ON` 二进制回环 `16 KiB` | **`ok=True`** (`16384/16384`) | `1.508 s` (`10.61 KiB/s`) | `4 / 0 / 0 / 1` |
| **JTAG → ESP32-S3** | `4 MHz`, `CLK HI`, 双核 `Examination` + `halt` + `reg pc` | 双核 `cpu0/cpu1` `0x120034e5` 均 ✓ | `0.72 s`（单核 halt） | `0 / 0 / 0 / 0` |
| **JTAG → ESP32-S3** | `4 MHz`, `CLK HI`, `program_esp` (`bootloader` 擦写校验 + `partition-table` 校验) | **`rc=0`**, `Verify OK` (识别 `16384 KB` Flash) | 墙钟 `21.14 s`（传 `24 KiB` `3399 ms` / **`7.06 KB/s`**） | — |
| **JTAG → ESP32-S3** | `1 MHz`, `CLK LO`, 双核检查 + `program_esp verify` | **`rc=0`**, `Existing flash content matches` | 墙钟 **`19.39 s`** | `0 / 0 / 0 / 0` |
| **SWD → STM32G474** | `4 MHz`, `CLK HI`, 64K SRAM 读写 + 64K Flash 擦写校验读回 | **`rc=0`**, SHA-256 ✓ | 墙钟 **`7.73 s`**（`959/715/2318/559/1615/1158 ms`） | `0 / 0 / 0 / 4` |
| **SWD → STM32G474** | `4 MHz`, `CLK LO`, 64K SRAM 读写 + 64K Flash `dump` | **`rc=0`** | 墙钟 **`3.04 s`**（`942/720/1000 ms`） | `0 / 0 / 0 / 0` |
| **SWD → STM32G474** | `1 MHz`, `CLK LO`, 64K SRAM 读写 + 64K Flash `dump` | **`rc=0`**, `DPIDR 0x2ba01477` | 墙钟 **`7.85 s`**（对比 4M 慢 **2.58×**） | — |

- 零插拔连续切换 `ESP32-S3 JTAG (4MHz) → STM32G474 SWD (4MHz)` 全部一次性通过，累计 `fail=0, crc=0`。
- *踩坑备注*：`openocd-esp32` 的 `program_esp` 必须在 `targets esp32s3.cpu0` 为当前目标时执行，否则会报 `Failed to find bank 'esp32s3.cpu1.flash'`。

### 7.7 第二轮代码审查修复后回归（边界保护 / CDC 重同步 / IRAM 强内联 / TX 快速降档）

修复范围：`#1` `dap_protocol.c` 复合命令 (`0x7E`/`0x7F`) `resp_cap` 剩余容量检查（消除 BSS 越界风险）；`#2` `CH_SYS` 携带 `boot_id` + TX 侧检测 RX 上线/重启自动重推 CDC `LINE_CODING` / `DTR/RTS` 与发送失败清除去重缓存；`#3` `WL_FLAG_CDC_SYN` 消除 `1/128` `gen` 碰撞 + 接收满缓冲返回 `WL_ACK_NACK_BUSY` 零丢字节 + 发送超时有界重试；`#4` SWD/JTAG 热路径全部改 `FORCE_INLINE_ATTR`（`-Os` 下 `wireless_probe_rx.elf` 仅剩 `40376b40 T dap_swd_transfer` 与 `40377a18 T dap_jtag_transfer` 两个 IRAM 符号，彻底消除原有 5 个 Flash IROM 外提调用）；`#5` TX 端 `CH_DAP` 接入 `espnow_send_cb` 底层失败快速降档；`#6a/#6c/#6d/#6e` 内嵌 `DAP_Info` 序列号/包长同步、模式切换反初始化 `s_stopping` 排空保护、DAP 模式下延后下发目标 DTR/RTS 及文档同步（按要求保持 `touch_cst816d.c` 不改动）。

| 接口与目标 | 工况 / 动作 | 结果 / 关键指标 | 耗时 / 吞吐 | RX `retry / fail / crc / dup` |
| :--- | :--- | :--- | :--- | :---: |
| **CDC 重同步 + 延后 DTR/RTS** | 保持 `COM8 @ 1500000` 打开并硬复位 RX `COM5` | TX 捕获 `boot 4 -> 15` 自动重推 `baud=1500000, dtr=0, rts=0`，RX 枚举 `CH343` 后无误触发复位，重启前后 `esptool -b 1500000 chip-id` 均 `rc=0` | — | — |
| **USB ISP → ESP32-S3** | `1500000` 烧录 `espnow_jammer` 3 分区 | **`rc=0`**, Hash ✓ | 墙钟 `8.56 s`（app `1320.9 kbit/s`） | `0 / 0 / 0 / 0` |
| **USB ISP → ESP32-S3** | `ECHO ON` 二进制回环 `16 KiB` | **`ok=True`** | `1.515 s` (`10.56 KiB/s`) | `fail=0, crc=0` |
| **JTAG → ESP32-S3** | `4 MHz`, `CLK HI`, 双核 `cpu0/cpu1` `Examination succeed` + `program_esp` (`bootloader` + `partition-table` `verify`) | **`rc=0`**, `Verify OK` | 墙钟 `20.51 s`（对比修复前 `21.14 s`） | `0 / 0 / 0 / 0` |
| **SWD → STM32G474** | `4 MHz`, `CLK HI`, 64K SRAM 读写 + 64K Flash 擦写校验读回擦除 | **`rc=0`**, SHA-256 ✓ | 墙钟 **`6.09 s`**（修复前 `7.73 s`，`-21.2%`；`594/717/2059/552/628/1103 ms`，`fl_dump` `1615 → 628 ms` 提速 **2.57×**） | `0 / 0 / 0 / 0` |
| **SWD → STM32G474** | `4 MHz`, `CLK LO`, 64K SRAM 读写 + 64K Flash 读回 | **`rc=0`** | 墙钟 **`2.69 s`**（修复前 `3.04 s`；`828/706/828 ms`） | `0 / 0 / 0 / 0` |
| **SWD → STM32G474** | `1 MHz`, `CLK LO`, 64K SRAM 读写 + 64K Flash 读回 | **`rc=0`** | 墙钟 **`3.81 s`**（修复前 `7.85 s`，**2.06×**；`1390/729/1412 ms`） | `0 / 0 / 0 / 0` |
| **免插拔切回** | `ESP32-S3 JTAG (4 MHz) → STM32G474 SWD (4 MHz)` | 均 **`rc=0`**（`0x120034e5` / `DPIDR 0x2ba01477`） | — | `0 / 0 / 0 / 0` |

---

## 8. 待人工实机复测项

- 目标板直连原生 `ESP-USB (303A:1001)`（无桥接芯片）及 CH340/FTDI 开发板的 `esptool` 无线烧录复测。
- RISC-V 目标（如 `ESP32-C6` / `ESP32-S31`）JTAG 联调。
- 专项注入测试：`ID_DAP_QueueCommands (0x7E)` 跨包攒批与 `-compat` 边界条件（需 `pyusb` 环境）。
