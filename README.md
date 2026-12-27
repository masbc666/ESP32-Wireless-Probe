# ESP32-S3 Wireless Probe v3.0 (ESP-IDF 6.1.1)

基于两块 ESP32-S3（8MB Embedded Flash, 无 PSRAM）的无线烧录与调试工具，完全基于 **ESP-IDF 6.1.1** 重写：

- **CMSIS-DAP v2 SWD**（兼容 Keil / OpenOCD / pyOCD，支持 64B / 256B / 1024B 及 Compat 拼接模式）
- **CMSIS-DAP v2 JTAG**（物理分离引脚，支持 `DAP_JTAG_Sequence` / `Configure` / `IDCODE` 及 ARM JTAG-DP 传输）
- **USB ISP 串口烧录透传**（接收端 USB Host 支持 CDC-ACM / CH34x / CP210x / FTDI / HUB，透传数据、波特率与 DTR/RTS 控制线）
- **触摸屏模式切换**：发射机搭载 I80 并口 ST7789 (320×172) + CST816D + LVGL 9.6.0，点击切换 `DAP/JTAG`（`0x0D28:0x0204` WinUSB）与 `USB ISP`（`0x303A:0x8301` CDC-ACM）

详细设计与引脚规范见 [docs/REQUIREMENTS_AND_DESIGN.md](docs/REQUIREMENTS_AND_DESIGN.md)。

## 目录结构

```text
esp32wirelessprobe/
├── components/
│   ├── board_config/      # 双板引脚真值与共享类型
│   ├── dap_common/        # CMSIS-DAP v2 协议常量与包长测量
│   └── wireless_link/     # ESP-NOW v2 多通道传输层 (v3)
├── firmware_tx/           # 发射机 (CherryUSB 1.6.1 + I80 LCD + CST816D + LVGL 9.6)
├── firmware_rx/           # 接收机 (SWD/JTAG 高速寄存器引擎 + USB Host CDC/VCP)
├── hardware/              # 原理图 PDF、Layout 与实物图
├── docs/                  # 需求与设计报告
└── tools/idf61.ps1        # ESP-IDF 6.1.1 + xtensa 构建辅助脚本
```

## 快速构建与烧录

```powershell
# 1. 编译接收机 (COM5, B4:3A:45:BA:22:C4)
cd firmware_rx
..\tools\idf61.ps1 set-target esp32s3
..\tools\idf61.ps1 build
..\tools\idf61.ps1 -p COM5 flash

# 2. 编译发射机 (COM6, B4:3A:45:34:22:90)
cd ..\firmware_tx
..\tools\idf61.ps1 set-target esp32s3
..\tools\idf61.ps1 build
..\tools\idf61.ps1 -p COM6 flash
```

## OpenOCD 测试示例（STM32G474 SWD）

```powershell
D:\DevEnv\openocd-v0.12.0-i686-w64-mingw32\bin\openocd.exe `
  -s D:\DevEnv\openocd-v0.12.0-i686-w64-mingw32\share\openocd\scripts `
  -f interface/cmsis-dap.cfg -c "transport select swd" `
  -f target/stm32g4x.cfg -c "adapter speed 2000" `
  -c "init; reset halt; flash probe 0; mdw 0x1FFF7590 3; shutdown"
```
