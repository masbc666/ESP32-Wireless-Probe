# ESP32-S3 Wireless Probe (`v3.3`) 系统架构与队列/缓冲设计

本文基于当前 `main` 分支（`v3.3`，无 PSRAM，8MB Embedded Flash，ESP-IDF 6.1.1），从**双核任务拓扑**出发，按**生产者–消费者模型**完整拆解各条数据通路的**队列、环形缓冲、对象池、锁与反压流控**设计。

---

## 1. 全局系统架构与双核任务拓扑

双板均为 ESP32-S3，通过 **ESP-NOW v2（`1440 B` 载荷，5 档自适应速率最高 `HT20 MCS7-72.2M`）** 通信；发射机按 NVS 配置互斥工作在 `DAP/JTAG` 或 `USB ISP` 模式。

```mermaid
flowchart LR
    subgraph PC["上位机 PC"]
        IDE["OpenOCD / Keil / pyOCD (WinUSB 0D28:0204)"]
        ESPTOOL["esptool / 串口终端 (CDC-ACM 303A:8301)"]
    end

    subgraph TX["发射机 TX (ESP32-S3, MAC B4:3A:45:34:22:90)"]
        direction TB
        subgraph TX_C0["Core 0: 实时通信核"]
            USB_ISR["CherryUSB DWC2 ISR (64B MPS OUT / IN)"]
            DAP_TX["dap_tx_task (Prio 18, W=4 并发调度)"]
            CDC_TX["cdc_tx_task (Prio 10) / cdc_in_pump_task (Prio 9)"]
            WIFI_TX["Wi-Fi / ESP-NOW 任务 (Prio 23, 回调零阻塞)"]
            TX_SYS["tx_sys (Prio 3) / tx_cmd (Prio 2)"]
        end
        subgraph TX_C1["Core 1: 人机交互核"]
            LVGL["lvgl_task (Prio 4, ST7789 I80 20MHz + 双DMA缓冲)"]
            TOUCH["CST816D 触摸任务 (INT 上升沿中断)"]
        end
    end

    subgraph AIR["ESP-NOW v2 无线通道 (Ch6, 1440B MTU, CRC32)"]
        CH_DAP["CH_DAP: 2帧 RPC (无冗余ACK)"]
        CH_CDC["CH_CDC_DATA: Go-Back-N W=4 / CH_CDC_CTRL: Barrier"]
        CH_SYS["CH_SYS: 心跳/模式/信用 / CH_ACK: 累积确认+Credits"]
    end

    subgraph RX["接收机 RX (ESP32-S3, MAC B4:3A:45:BA:22:C4)"]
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
        MCU["STM32 / ARM / RISC-V (SWD IO33/34/48 或 JTAG IO38-42/48)"]
        UART_TGT["ESP32 / CH34x / CP210x / FTDI / HUB (USB2 IO19/20)"]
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

**核绑定原则**：
- **TX**：实时通信（USB ISR、Wi-Fi、`dap_tx` / `cdc_tx`）集中在 Core 0；LVGL 渲染隔离在 Core 1，避免刷屏拖慢通信。
- **RX**：Wi-Fi 与 USB Host 协议栈运行在 Core 0；**Core 1 独占给 `dap_rx_task`（Prio 18）**，确保 SWD/JTAG bit-bang 时序确定、无抢占抖动。

---

## 2. 四条生产者–消费者管线详解

### 2.1 `DAP/JTAG` 零拷贝 `W=4` 并发 RPC 管线

相关源码：[usb_dap_mode.c](../firmware_tx/main/usb_dap_mode.c)、[wireless_link.c](../components/wireless_link/wireless_link.c)、[firmware_rx/main/main.c](../firmware_rx/main/main.c)

```mermaid
flowchart LR
    subgraph TX_P["TX 侧 (usb_dap_mode.c)"]
        P1["生产者: dap_out_cb ISR (读 64B -> s_out_buf, 拼帧 s_rx_acc + 懒解析)"]
        B1["缓冲: s_req_ring[8] (静态环缓 8x1028B, s_usb_mux 保护)"]
        C1["调度者: dap_tx_task (8 槽 s_inflight[8], W=4 并发/8槽 QueueCommands/RTO重传)"]
        B4["缓冲: s_resp_ring[8] (静态环缓 8x1028B)"]
        C4["消费者: dap_in_cb ISR (-> s_in_buf 1024B + ZLP)"]
    end

    subgraph RX_P["RX 侧 (wireless_link.c + dap_rx_task)"]
        P2["生产者: espnow_recv_cb (复用 CRC32, 查 8 槽去重表 s_dap_hist[8])"]
        B2["缓冲: s_dap_rx_pool[8] (静态池 8x1444B, 队列仅传 1B 索引)"]
        C2["消费者: dap_rx_task (Core1 执行 SWD/JTAG, 写缓存并回包)"]
    end

    P1 --> B1 --> C1
    C1 -->|"CH_DAP Req (无ACK)"| P2
    P2 --> B2 --> C2
    C2 -->|"CH_DAP Resp -> TX pool + NotifyGive"| C1
    C1 --> B4 --> C4
```

**关键设计点**：
1. **USB OUT 固定 `64B`（FS MPS）读取**：避免 DWC2 拼接恰好为 64B 倍数的流水线 OUT 包；用 `s_rx_acc` 拼帧并缓存 `s_rx_acc_needed`，收齐前跳过重复 `dap_measure_request()`。
2. **静态环缓与对象池替代大块队列拷贝**：
   - **TX `s_req_ring[8]` / `s_resp_ring[8]`**：替代 `xQueueSendFromISR(1028B)`，仅拷贝有效 `len` 字节；消费者取包后立刻调用 `start_out_if_ready()` 重挂下一轮 USB OUT。
   - **无线层 `s_dap_rx_pool[8]`**：配合 `s_dap_rx_free_q` 与 `s_dap_rx_q` 两条 **`8 × 1B` 索引队列**，`espnow_recv_cb` 取索引 → 拷载荷 → 推索引，任务处理完归还索引；零 `malloc`、零阻塞、零 1.4 KB 级队列拷贝。
3. **单通知双事件唤醒 + 按序提交**：
   - `dap_tx_task` 通过 `wl_dap_set_rx_notify_task()` 将 **USB OUT 来新包** 与 **Wi-Fi 来新回复** 统一路由至 `ulTaskNotifyTake()`，零轮询。
   - `s_inflight[8]` 支持常规最多 `4` 条请求并发（`DAP_INFLIGHT_MAX = 4`）以及最多 `8` 条 `ID_DAP_QueueCommands` 批执行；响应按 `(seq, gen)` 填入对应槽位，严格从 `s_inflight[0]` 连续就绪项按 FIFO 刷入 USB IN。本地命令（`DAP_Info` / `DAP_HostStatus`）与 `DAP_Disconnect` 作为 Barrier 等待 `s_inflight_cnt == 0`。
   - RX 侧 `s_dap_hist[8]` 维护最近 `8` 条请求的 `(seq, gen, req_len, req_crc)` 去重守卫与响应缓存（直接复用解码阶段 `f->crc`，全流程仅算 1 次 CRC32），配合 `0xFF` 哨兵零延迟唤醒重发。

---

### 2.2 `USB ISP` 双向串口透传 + 三级闭环反压

相关源码：[usb_cdc_mode.c](../firmware_tx/main/usb_cdc_mode.c)、[wireless_link.c](../components/wireless_link/wireless_link.c)、[usb_host_bridge.c](../firmware_rx/main/usb_host_bridge.c)

```mermaid
flowchart LR
    D1["生产者: cdc_out_cb ISR (64B, 剩余<2KB 停挂 OUT)"]
    D2["TX s_tx_sb (StreamBuffer 24 KiB)"]
    D3["消费者: cdc_tx_task (1ms 合包至 1440B, SLIP 尾 0xC0 0ms 直发)"]
    D4["Go-Back-N s_cdc_win[4] (窗口 4->2->1, RTO 60..380ms)"]
    D5["RX espnow_recv_cb (gen+expect_seq 验收, 回累积 ACK+Credits)"]
    D6["RX s_downlink_sb (StreamBuffer 24 KiB)"]
    D7["消费者: bridge_downlink (USB Host 1536B IO, 水位恢复推 Credit)"]

    D1 --> D2 --> D3 --> D4 -->|"CH_CDC_DATA"| D5 --> D6 --> D7
    D5 -.->|"CH_ACK (credits = free/1440)"| D4
    D7 -.->|"CH_SYS_CREDIT (last<=3 & c>=6)"| D4
```

上行链路（目标芯片 → RX `cdc_rx_cb` → `s_uplink_sb (24 KiB)` → `bridge_uplink_task` → 无线滑窗 → TX `s_rx_sb (24 KiB)` → `cdc_in_pump_task` → USB IN `s_in_buf (1440B)` → PC）完全对称。

- **为什么串口用 `StreamBuffer` 而 DAP 用 Ring/Pool？**
  - 串口是**无边界字节流**，USB 每次 `64B`、无线希望凑成 `1440B` 满帧，SPSC 无锁环形字节数组 `StreamBuffer` 天然适配弹性合包。
  - DAP 是**有边界事务报文**，每笔长度与回复须 1:1 对应，因此使用帧级 Ring/Pool。

**三级闭环反压时序**：

```mermaid
sequenceDiagram
    participant PC as "PC (esptool)"
    participant TX as "TX (24KB + s_cdc_win)"
    participant RX as "RX (24KB + USB Host)"
    participant TGT as "目标芯片 UART"

    Note over TX,RX: 第 1 级: 接收信用流控 (Credit)
    TX->>RX: CH_CDC_DATA (最多 W=4 帧 x 1440B)
    RX-->>TX: CH_ACK (累积 seq + credits = free/1440)
    Note over TX: peer_credits <= 在途帧数时 TX 停止压帧

    Note over PC,TX: 第 2 级: USB 硬件 NAK 滞回反压
    PC->>TX: Bulk OUT 64B
    Note over TX: s_tx_sb 剩余 < 2048B -> 停调 usbd_ep_start_read()
    Note over TX: DWC2 硬件回 NAK; 恢复 >= 4096B 后重挂 OUT

    Note over TX,RX: 第 3 级: 空口拥塞自适应退避
    Note over TX: 重传触发 -> 降 PHY (MCS7->MCS5->MCS2->6M->1M)
    Note over TX: 窗口收敛 W=4->2->1, RTO 60ms->380ms
    RX->>TGT: USB Host 排空 s_downlink_sb
    RX-->>TX: 水位 <=3 恢复至 >=6 时主动推 WL_SYS_CDC_CREDIT
```

---

### 2.3 CDC 控制面 Barrier 与双端去重

为确保 `esptool` 自动复位（DTR/RTS）与切波特率（`115200 → 2000000`）严格有序：
1. **原子合并**：CherryUSB 在一次 `SET_CONTROL_LINE_STATE` 内连续调用 `set_dtr()` 与 `set_rts()`；固件在 `set_dtr()` 仅记录电平，在 `set_rts()` 投递**单条原子事件**入 `s_ctrl_q[16]`。
2. **双端去重**：TX ISR（`s_queued_lc/ls`）与 RX `handle_ctrl_evt()`（`s_applied_lc/ls`）均过滤重复状态，屏蔽 Windows `usbser.sys` 打开串口时的控制帧风暴。
3. **双端数据 Barrier**：
   - **TX**：执行 `s_ctrl_q` 前先 `flush_tx_sb_now()`，进入 `wl_cdc_send_ctrl()` 后先 `cdc_flush_locked()` 等**所有在途滑窗数据被 RX 确认**再发控制帧。
   - **RX**：执行 `LINE_CODING` 前先排空 `s_downlink_sb` 残留旧波特率字节再改目标 UART 波特率。

---

### 2.4 TX 显示与触摸管线（Core 1 隔离）

相关源码：[ui_lvgl.c](../firmware_tx/main/ui_lvgl.c)、[touch_cst816d.c](../firmware_tx/main/touch_cst816d.c)

- **双 DMA 局部缓冲**：`2 × 320 × 40 × 2B = 51.2 KiB`（内部 DMA RAM）。
- **无忙等同步**：`lv_flush_cb()` 发起 I80 DMA，`flush_wait_cb()` 阻塞在二值信号量 `s_flush_sem`，DMA 完成中断 `on_color_trans_done()` 释放信号量并调用 `lv_display_flush_ready()`（ISR 零日志）。
- **跨核快照解耦**：Core 0 写 `app_state`，Core 1 LVGL 每 `100 ms` 读取一次快照刷新界面。

---

## 3. 全系统队列、缓冲区与锁总览表

| 所属模块 | 对象名 | 结构与容量 | RAM | 生产者 → 消费者 | 锁 / 同步原语 |
| :--- | :--- | :--- | ---: | :--- | :--- |
| **无线层** | `s_dap_rx_pool[8]` | 静态池 `8 × 1444B` | ~11.6 KB | `espnow_recv_cb` → `dap_rx`/`dap_tx` | `s_dap_rx_free_q` / `s_dap_rx_q` (`8 × 1B`) |
| **无线层** | `s_dap_hist[8]` | 环形表 `8 × 1040B` | ~8.3 KB | `espnow_recv_cb` ↔ `send_resp` | `s_guard_mux` 自旋锁 + `s_dap_resend_mask` + `0xFF` 哨兵 |
| **无线层** | `s_cdc_win[4]` | 滑窗 `4 × 1456B` | ~5.8 KB | `wl_cdc_send_data` → `cdc_drain_acks` | `s_cdc_tx_mux` 互斥锁 |
| **无线层** | `s_cdc_ack_q` / `s_ack_q` | Queue `12×5B` / `8×5B` | <0.4 KB | `espnow_recv_cb` → 发送任务 | 隔离 CDC 与 SYS/CTRL ACK |
| **无线层** | `s_*_tx_frame` (×3) | 静态帧 `3 × 1453B` | ~4.4 KB | 各发送 API → `esp_now_send` | `s_dap/cdc/sys_tx_mux` 各自独立互斥锁 |
| **TX DAP** | `s_req_ring` / `s_resp_ring` | 静态环缓 `2 × 8 × 1028B` | ~16.4 KB | USB ISR ↔ `dap_tx_task` | `s_usb_mux` 自旋锁 + `TaskNotify` |
| **TX DAP** | `s_inflight[8]` | 管线槽 `8 × 2060B` | ~16.5 KB | `dap_tx_task` 内部管理（常规 `W=4` / 队列批 8） | 单任务拥有，无锁 |
| **TX DAP** | `s_out_buf` / `s_in_buf` | DMA `64B` / `1024B` | ~1.1 KB | DWC2 ↔ `s_rx_acc(1KB)` / `s_resp_ring` | `s_out_idle` / `s_in_idle` + `s_usb_mux` |
| **TX ISP** | `s_tx_sb` / `s_rx_sb` | StreamBuffer `2 × 24 KiB` | 48.0 KB | USB ISR / Wi-Fi ↔ `cdc_tx`/`cdc_in` | SPSC 无锁 + `<2KB` 硬件 NAK 反压 |
| **TX ISP** | `s_ctrl_q` | Queue `16 × 20B` | ~0.4 KB | CherryUSB 控制 ISR → `cdc_tx_task` | `s_cdc_mux` 去重 + 严格数据 Barrier |
| **TX UI** | `buf1` / `buf2` | DMA `2 × 25.6 KiB` | 51.2 KB | LVGL 渲染 → I80 DMA | `s_flush_sem` 二值信号量 |
| **RX ISP** | `s_downlink_sb` / `s_uplink_sb` | StreamBuffer `2 × 24 KiB` | 48.0 KB | Wi-Fi / USB Host ↔ `cdc_dl`/`cdc_ul` | 17 credits + `<=3→>=6` 主动信用推送 |
| **RX ISP** | `s_ctrl_q` / `s_new_dev_q` | Queue `16×20B` / `8×28B` | ~0.6 KB | Wi-Fi / USB Host 回调 → `cdc_dl` | 控制排空 Barrier / `s_open_gen` 防竞态 |

---

## 4. 四条核心设计底线

1. **运行期热路径零 `malloc`**：核心缓冲全部为静态 BSS 或初始化期一次性创建的 `StreamBuffer`，无 PSRAM 的 ESP32-S3 永不发生堆碎片。
2. **ISR 与 `espnow_recv_cb` 零阻塞**：回调内仅执行短拷贝、写索引/流缓冲与 `NotifyGive`，杜绝死锁与看门狗超时。
3. **按数据语义选容器**：无边界字节流（CDC）用 `StreamBuffer` 弹性合包；有边界事务帧（DAP）用静态 Ring/Pool 保边界减拷贝；控制事件用小队列 + Barrier 保顺序。
4. **端到端闭环反压**：目标芯片慢 → RX 信用归零 → TX 停发无线 → TX 缓冲触 `2 KB` 线 → USB 硬件 NAK 压慢 PC；叠加空口自适应降速/降窗/动态 RTO，实现高吞吐与强抗干扰兼得。
