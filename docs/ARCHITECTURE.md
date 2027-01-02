# ESP32-S3 Wireless Probe (`v3.3`) 系统架构与队列/缓冲设计

本文对应当前版本（`v3.3` 优化版：ESP-IDF 6.1.1、8MB Embedded Quad Flash、QIO 80 MHz、32 KB I-Cache、无 PSRAM），从**双核任务拓扑**出发，按**生产者–消费者模型**说明各条数据通路的缓冲、同步、流控与内存布局设计。

---

## 1. 全局系统架构与双核任务拓扑

双板均为 ESP32-S3，通过 **ESP-NOW v2（`1440 B` 净载荷 + 硬件 AES-128-CCMP 加密，5 档 PHY 速率自适应最高 `HT20 MCS7-72.2M`）** 通信；发射机按 NVS 配置互斥运行在 `DAP/JTAG` 或 `USB ISP` 模式。

```mermaid
flowchart LR
    subgraph PC["上位机 PC"]
        IDE["OpenOCD / Keil / pyOCD (WinUSB 0D28:0204)"]
        ESPTOOL["esptool / 串口终端 (CDC-ACM 303A:8301)"]
    end

    subgraph TX["发射机 TX (ESP32-S3)"]
        direction TB
        subgraph TX_C0["Core 0: 实时通信核"]
            USB_ISR["CherryUSB DWC2 ISR (IRAM, 64B MPS OUT / IN)"]
            DAP_TX["dap_tx_task (Prio 18, W=4 并发/8槽批调度)"]
            CDC_TX["cdc_tx_task (Prio 10) / cdc_in_pump_task (Prio 9)"]
            WIFI_TX["Wi-Fi / ESP-NOW 任务 (Prio 23, 回调零阻塞)"]
            TX_SYS["tx_sys (Prio 3) / tx_cmd (Prio 2)"]
        end
        subgraph TX_C1["Core 1: 人机交互核"]
            LVGL["lvgl_task (Prio 4, ST7789 I80 20MHz + 双DMA缓冲)"]
            TOUCH["tp_task (Prio 3, CST816D INT 上升沿中断)"]
        end
    end

    subgraph AIR["ESP-NOW v2 无线通道 (1440B MTU, CRC32, AES-128-CCMP)"]
        CH_DAP["CH_DAP: 2帧 RPC (无冗余ACK)"]
        CH_CDC["CH_CDC_DATA: Go-Back-N W=4 / CH_CDC_CTRL: Barrier"]
        CH_SYS["CH_SYS: 心跳/模式/时钟/信用 / CH_ACK: 独立分通道确认"]
    end

    subgraph RX["接收机 RX (ESP32-S3)"]
        direction TB
        subgraph RX_C0["Core 0: 无线与 USB Host 核"]
            WIFI_RX["Wi-Fi / ESP-NOW 任务 (Prio 23, 回调零阻塞)"]
            USB_LIB["usb_lib_task (Prio 15) / cdc_acm_host (Prio 13)"]
            CDC_DL["bridge_downlink (Prio 12) / bridge_uplink (Prio 11)"]
            RX_HB["rx_hb (Prio 3) / rx_cmd (Prio 2)"]
        end
        subgraph RX_C1["Core 1: 独占时序核"]
            DAP_RX["dap_rx_task (Prio 18, IRAM SWD/JTAG Bank-1 GPIO)"]
        end
    end

    subgraph TGT["被测目标板"]
        MCU["STM32 / ARM / ESP32 (SWD IO33/34/48 或 JTAG IO38-42/48)"]
        UART_TGT["CH34x / CH343 / CP210x / FTDI / CDC-ACM / HUB (USB2 IO19/20)"]
    end

    IDE <--> USB_ISR
    ESPTOOL <--> USB_ISR
    USB_ISR <--> DAP_TX
    USB_ISR <--> CDC_TX
    DAP_TX <--> WIFI_TX
    CDC_TX <--> WIFI_TX
    WIFI_TX <--> CH_DAP
    WIFI_TX <--> CH_CDC
    WIFI_TX <--> CH_SYS
    CH_DAP <--> WIFI_RX
    CH_CDC <--> WIFI_RX
    CH_SYS <--> WIFI_RX
    WIFI_RX <--> DAP_RX
    WIFI_RX <--> CDC_DL
    CDC_DL <--> USB_LIB
    DAP_RX <--> MCU
    USB_LIB <--> UART_TGT
```

**核绑定与串行化原则**：
- **TX**：实时通信（USB ISR、Wi-Fi、`dap_tx` / `cdc_tx` / `cdc_in_pump`）集中在 Core 0；LVGL 渲染与 CST816D 触摸隔离在 Core 1（`tp_task` 优先级 `3 < lvgl_task 4`，避免噪声中断饿死 UI TWDT）。
- **RX**：Wi-Fi 与 USB Host 协议栈运行在 Core 0；**Core 1 独占给 `dap_rx_task`（Prio 18）**。所有 DAP 端口开关、时钟档位与包长更新均通过脏标志交由 Core 1 `dap_apply_pending_cfg()` 串行生效，避免 Core 0 与 Core 1 并发修改 GPIO 或协议状态（切往 `USB_ISP` 时 `on_sys_mode()` 额外置位 abort 标志加速唤醒长耗时事务）。

---

## 2. 四条生产者–消费者管线详解

### 2.1 `DAP/JTAG` 零拷贝 `W=4` 并发 RPC 管线

相关源码：[usb_dap_mode.c](../firmware_tx/main/usb_dap_mode.c)、[wireless_link.c](../components/wireless_link/wireless_link.c)、[firmware_rx/main/main.c](../firmware_rx/main/main.c)

```mermaid
flowchart LR
    subgraph TX_P["TX 侧 (usb_dap_mode.c)"]
        P1["生产者: dap_out_cb ISR (64B MPS -> s_rx_acc + 懒解析)"]
        B1["缓冲: s_req_ring[8] (按需分配 8x1028B, s_usb_mux)"]
        C1["调度者: dap_tx_task (s_inflight[8], W=4 并发/8槽 QueueCommands/400ms RTO)"]
        B4["缓冲: s_resp_ring[8] (按需分配 8x1028B)"]
        C4["消费者: dap_in_cb ISR (-> s_in_buf 1024B + ZLP 失败保留重试)"]
    end

    subgraph RX_P["RX 侧 (wireless_link.c + dap_rx_task)"]
        P2["生产者: espnow_recv_cb (纯载荷 CRC32 查 8 槽去重表 s_dap_hist[8])"]
        B2["缓冲: s_dap_rx_pool[8] (静态池 8x1444B, 队列仅传 1B 索引)"]
        C2["消费者: dap_rx_task (Core 1 执行 SWD/JTAG, 写缓存并回包)"]
    end

    P1 --> B1 --> C1
    C1 -->|"CH_DAP Req (无冗余ACK)"| P2
    P2 --> B2 --> C2
    C2 -->|"CH_DAP Resp -> TX pool + NotifyGive"| C1
    C1 --> B4 --> C4
```

**关键设计点**：
1. **USB OUT 固定 `64 B`（FS MPS）读取**：防止 DWC2 拼接恰好为 64 B 倍数的流水线 OUT 包；使用 `s_rx_acc` 与 `s_rx_acc_needed` 懒解析拼帧。`s_configured` 门控收发与自愈重装，ZLP 发送失败时保留 `s_in_zlp_pending` 优先补发，防止主机读失步。
2. **按需分配与对象池**：
   - **TX `s_req_ring[8]` / `s_resp_ring[8]` / `s_inflight[8]`（~34 KiB）**：仅在 `usb_dap_mode_start()` 启动时分配（与 `USB_ISP` 互斥），将 `USB_ISP` 模式下的内部堆余量提升至 ~56 KiB。
   - **无线层 `s_dap_rx_pool[8]`**：通过 `s_dap_rx_free_q` / `s_dap_rx_q`（`8 × 1B` 索引队列）零阻塞流转，杜绝 1.4 KB 级队列拷贝。
3. **重传与 `s_dap_hist[8]` 载荷 CRC 去重**：
   - TX 对在途槽位采用 `400 ms × 16 = 6.4 s` 超时重发；已入队的 `ID_DAP_QueueCommands` 槽位重发时保留 `WL_FLAG_DAP_QUEUE`。
   - RX `s_dap_hist[8]` 按 `(seq, gen, req_len, payload_crc32)`（独立于 `WL_FLAG_REQ_ACK` 标志位）去重并缓存响应；命中已就绪缓存时在 `s_guard_mux` 内拷贝元数据与载荷并通过 `0xFF` 哨兵唤醒立即补发。

---

### 2.2 `USB ISP` 双向串口透传 + 三级闭环反压

相关源码：[usb_cdc_mode.c](../firmware_tx/main/usb_cdc_mode.c)、[wireless_link.c](../components/wireless_link/wireless_link.c)、[usb_host_bridge.c](../firmware_rx/main/usb_host_bridge.c)

```mermaid
flowchart LR
    D1["生产者: cdc_out_cb ISR (64B, 剩余<2KB 停挂 OUT)"]
    D2["TX s_tx_sb (StreamBuffer 24 KiB)"]
    D3["消费者: cdc_tx_task (1ms 合包至 1440B, SLIP 尾 0xC0 0ms 直发)"]
    D4["Go-Back-N s_cdc_win[4] (窗口 4->2->1, RTO 60..380ms, 耗尽重置会话)"]
    D5["RX espnow_recv_cb (gen+expect_seq 验收, 回累积 ACK+Credits)"]
    D6["RX s_downlink_sb (StreamBuffer 24 KiB)"]
    D7["消费者: bridge_downlink (动态波特率超时, 水位恢复推 Credit)"]

    D1 --> D2 --> D3 --> D4 -->|"CH_CDC_DATA"| D5 --> D6 --> D7
    D5 -.->|"CH_ACK (credits = free/1440)"| D4
    D7 -.->|"CH_SYS_CREDIT (<=3 -> >=6 锁存推送)"| D4
```

**关键可靠性保障**：
- **无损上行泵送**：TX `cdc_in_pump_task` 使用 `pending_len` 持有已出队的 `s_in_buf` 数据，USB IN 提交瞬态失败或未配置时不丢数据；ZLP 失败保留 `s_in_zlp` 优先重试。
- **RX Host 零缩死回调**：`usb_host_bridge.c` 中 `cdc_rx_cb` 始终返回 `true`，保持 `cdc_acm_host` 满缓冲尺寸，避免返回 `false` 导致接收缓冲区级联溢出。
- **Go-Back-N 断链自愈**：当 `s_cdc_win[0]` 重传达到 `WL_CDC_RETRY_MAX` 清空窗口时，自动递增非零奇数 `s_cdc_tx_gen` 并清除 `s_cdc_tx_session_synced`，下一帧自动带 `WL_FLAG_CDC_SYN` 与接收端重同步，杜绝重启前永久失步。
- **三级闭环反压**：信用流控（`peer_credits`）→ USB 硬件 NAK 滞回反压（`<2 KB` 暂停 / `≥4 KB` 恢复）→ 空口自适应降速/降窗/动态 RTO；低信用锁存 `s_low_credit_latched` 受 spinlock 保护，发送失败或水位回落自动重新锁存。

---

### 2.3 CDC 控制面 Barrier 与独立 ACK 队列

为保证 `esptool` 自动复位（DTR/RTS）与高速切波特率（如 `115200 → 1500000 / 2000000`）严格有序：
1. **独立分通道 ACK 队列**：无线层将 `WL_CH_SYS`、`WL_CH_DAP`、`WL_CH_CDC_CTRL` 拆分为 `s_sys_ack_q`、`s_dap_ack_q`、`s_cdc_ctrl_ack_q`，且 `WL_SYS_PING` 不再发送无人消费的 ACK，彻底避免队列占满与跨通道互抢。
2. **原子 DTR/RTS + 双端去重**：CherryUSB 的 `set_dtr()` 与 `set_rts()` 合并为单条 `LINE_STATE` 事件（ISR 读写均受 `s_cdc_mux` 保护），双端过滤重复状态。
3. **全控制事件 Barrier 与旧波特率超时**：TX 在发送 `LINE_CODING / LINE_STATE / SEND_BREAK` 前先 `cdc_flush_locked()` 冲刷在途数据；RX 对上述三类控制事件均先执行 `drain_downlink_barrier()`，并按当前硬件生效的旧波特率动态计算 `calc_tx_timeout_ms()`（`250 ~ 4000 ms`），防止低波特率超时丢包或控制抢跑。

---

### 2.4 TX 显示与触摸管线（Core 1 隔离）

相关源码：[ui_lvgl.c](../firmware_tx/main/ui_lvgl.c)、[touch_cst816d.c](../firmware_tx/main/touch_cst816d.c)

- **双 DMA 局部缓冲**：`2 × 320 × 40 × 2B = 51.2 KiB`（内部 DMA RAM）。
- **无竞态 DMA 同步**：`lv_flush_cb()` 排空残留信号量后发起 I80 DMA，`flush_wait_cb()` 等待二值信号量 `s_flush_sem`，Core 0 DMA 完成中断 `on_color_trans_done()` 仅释放 `s_flush_sem`（由 LVGL 9.6 `wait_for_flushing()` 自行清 `disp->flushing = 0`，避免双核竞态误清下一轮 DMA 状态）。
- **快照差分刷新 + 低内存 UI**：`refresh_status_cb()` 仅在状态快照字段变化时更新对应控件，消除 10 Hz 全屏重绘；`CONFIG_LV_MEM_SIZE=24576`、`CONFIG_LV_DRAW_LAYER_SIMPLE_BUF_SIZE=8192`，按钮按压反馈采用纯边框/背景高亮（无软件 ARGB8888 缩放离屏图层）。
- **CST816D 触摸**：I2C 400 kHz，`GPIO_INTR_POSEDGE` 中断触发，配合 `TX_TOUCH_RELEASE_TIMEOUT_MS (180 ms)` 处理抬手释放，坐标映射与 ST7789 180° 翻转保持一致。

---

## 3. 内存与 IRAM 热点布局

- **Flash 与 Cache**：双端配置 `QIO 80 MHz` + `CONFIG_ESP32S3_INSTRUCTION_CACHE_32KB=y` + `-Os`。
- **IRAM 驻留（`linker.lf` `noflash_text`）**：
  - 共享：`wl_frame`（CRC32 与帧编解码）、`dap_measure`（DAP 包长测量）
  - RX：`dap_protocol`、`dap_swd`、`dap_jtag`、`usb_host_bridge`、`wireless_link`
  - TX：`usb_dap_mode`、`usb_cdc_mode`、`usb_dc_dwc2`
- **实测内部堆水位**：
  - RX：`heap ≈ 105 KiB`（`min ≈ 100 KiB`）
  - TX `DAP/JTAG`：`heap ≈ 73.6 KiB`（`min ≈ 61~64 KiB`，最大连续块 `31.7 KiB`）
  - TX `USB ISP`：`heap ≈ 56.7 KiB`（`min ≈ 47.8 KiB`，最大连续块 `31.7 KiB`）

---

## 4. 全系统队列、缓冲区与锁总览

| 所属模块 | 对象名 | 结构与容量 | RAM | 生产者 → 消费者 | 锁 / 同步原语 |
| :--- | :--- | :--- | ---: | :--- | :--- |
| **无线层** | `s_dap_rx_pool[8]` | 静态池 `8 × 1444B` | ~11.6 KB | `espnow_recv_cb` → `dap_rx`/`dap_tx` | `s_dap_rx_free_q` / `s_dap_rx_q` (`8 × 1B`) |
| **无线层** | `s_dap_hist[8]` | 环形表 `8 × 1040B` | ~8.3 KB | `espnow_recv_cb` ↔ `send_resp` | `s_guard_mux` 自旋锁 + 载荷 CRC32 + `0xFF` 哨兵 |
| **无线层** | `s_cdc_win[4]` | 滑窗 `4 × 1456B` | ~5.8 KB | `wl_cdc_send_data` → `cdc_drain_acks` | `s_cdc_tx_mux` 互斥锁 |
| **无线层** | `s_cdc/sys/dap/cdc_ctrl_ack_q` | 4 条独立 ACK 队列 | <0.6 KB | `espnow_recv_cb` → 各发送任务 | 分通道隔离，互不阻塞 |
| **无线层** | `s_*_tx_frame` (×3) | 静态帧 `3 × 1453B` | ~4.4 KB | 各发送 API → `esp_now_send` | `s_dap/cdc/sys_tx_mux` 独立互斥锁 |
| **TX DAP** | `s_req_ring` / `s_resp_ring` / `s_inflight` | 按需分配 `8+8+8` 槽 | ~34.0 KB | USB ISR ↔ `dap_tx_task` | `s_usb_mux` 自旋锁 + `TaskNotify`（仅 DAP 模式分配） |
| **TX ISP** | `s_tx_sb` / `s_rx_sb` | StreamBuffer `2 × 24 KiB` | 48.0 KB | USB ISR / Wi-Fi ↔ `cdc_tx`/`cdc_in` | SPSC 无锁 + `<2 KB` NAK 反压 + `pending_len` |
| **TX ISP** | `s_ctrl_q` | Queue `16 × 20B` | ~0.4 KB | CherryUSB 控制 ISR → `cdc_tx_task` | `s_cdc_mux` 保护 + 严格数据 Barrier |
| **TX UI** | `buf1` / `buf2` | DMA `2 × 25.6 KiB` | 51.2 KB | LVGL 渲染 → I80 DMA | `s_flush_sem` 二值信号量 |
| **RX ISP** | `s_downlink_sb` / `s_uplink_sb` | StreamBuffer `2 × 24 KiB` | 48.0 KB | Wi-Fi / USB Host ↔ `cdc_dl`/`cdc_ul` | 17 credits + `s_info_mux` 信用锁存 |
| **RX ISP** | `s_ctrl_q` / `s_new_dev_q` | Queue `16×20B` / `8×28B` | ~0.6 KB | Wi-Fi / USB Host 回调 → `cdc_dl` | 全控制 Barrier / `s_open_gen` 防竞态 |
