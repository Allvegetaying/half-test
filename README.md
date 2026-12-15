| Supported Targets | ESP32 | ESP32-C2 | ESP32-C3 | ESP32-C5 | ESP32-C6 | ESP32-C61 | ESP32-H2 | ESP32-H21 | ESP32-H4 | ESP32-P4 | ESP32-S2 | ESP32-S3 | Linux |
| ----------------- | ----- | -------- | -------- | -------- | -------- | --------- | -------- | --------- | -------- | -------- | -------- | -------- | ----- |

# 传感器数据对比测试 (Sensor Data Comparison Test)

基于 ESP32 的传感器数据对比测试项目，用于验证 UART1 串口传感器数据与 433MHz RF 无线数据的一致性。

## 功能概述

- **双串口通信**：UART0 用于上位机通信，UART1 用于传感器数据接收
- **433MHz RF 接收**：使用 A7169 模块接收无线数据
- **数据对比**：自动对比 UART1 和 RF 接收的数据，并输出 PASS/FAIL 结果
- **状态控制**：通过 GPIO8 检测引脚控制激活/待机状态
- **按键重置**：支持通过 GPIO3/GPIO4 按键重置对比状态

## 硬件连接（产线工装 V1 三合一板 — 433 半成品模式）

| 功能 | 引脚 | 说明 |
|------|------|------|
| 唤醒/传感器 TX 共线 (`PP1`) | GPIO8 | 开漏拉低 50ms 唤醒，释放后作为 UART1 RX 接收 (`P1.2`) |
| 433 传感器供电开关 (`SP49T_VBAT`) | GPIO18 | P-MOS `Q62` 控制：带电池半成品测试模式全程保持高电平断电 (`P1.1`)，避免外部 3.3V 影响电池测压 |
| 电池电压采样 (`ADC_SP49T`) | GPIO4 | `ADC1_CH3` 采样，分压比 `1001/1000` (`P1.3`，测压时短接 `J3`) |
| 行程开关 1 (`Key1` / `SW2`) | GPIO12 | 低电平按下，与 GPIO11 同时为低时启动采集 |
| 行程开关 2 (`Key2` / `SW3`) | GPIO11 | 低电平按下，与 GPIO12 同时为高时补报（若未出结果）并复位等待下一轮 |
| 上位机 RS485 TX (`485_TX`) | GPIO3 | `UART2 TX` → `SP3485EEN DI` (`CN1`) |
| 上位机 RS485 RX (`485_RX`) | GPIO10 | `UART2 RX` → `SP3485EEN RO` (`CN1`) |
| 上位机 RS485 方向 (`DIO`) | GPIO9 | `UART2 RTS` → `SP3485EEN DE/~RE`（硬件 RS485 半双工） |
| USB 调试/烧录串口 (`UART0`) | GPIO43 / GPIO44 | 保留给板载 `CH343P` USB-TypeC 调试日志输出 |
| A7169 433 SPI SCS / SCK / SDIO | GPIO38 / GPIO16 / GPIO48 | 433MHz 无线模块 (`U3`) 软件 3 线 SPI |
| A7169 433 中断 (`433_DIO`) | GPIO39 | 下降沿中断，外置 `R7` 10K 上拉至 `+3.3V_433` |
| 125K 低频驱动 (`125K`) | GPIO40 | 半成品检测模式下强制输出低电平关闭 `U6` |
| 蓝牙传感器供电 (`CC2340_vbat`) | GPIO7 | 433 模式下保持高电平关断 `Q63` |

## 通信参数

- **上位机 RS485 (`UART2`)**：波特率 115200，8N1，半双工（`DE=GPIO9`）
- **传感器串口 (`UART1`)**：波特率 19200，8N1，单线 `RX=GPIO8`
- **USB 调试口 (`UART0`)**：波特率 115200，8N1（`CH343P` 默认引脚）

## 数据格式

传感器数据帧格式（至少5字节）：

| 字节 | 含义 |
|------|------|
| Byte 0 | 设备 ID |
| Byte 1 | 压力值 |
| Byte 2 | 温度值 |
| Byte 3 | 加速度值 |
| Byte 4 | 电池电压 |

## 工作流程

1. 系统启动后，初始化 GPIO、UART0、UART1 和 433 RF 模块
2. GPIO8 检测到高电平时进入激活状态，使能 UART1 和 RF 数据接收
3. UART1 和 RF 同时接收数据，数据就绪后自动进行对比
4. 对比结果通过 UART0 输出：
   - `PASS: 数据一致` - 两种方式接收的数据完全相同
   - `FAIL: 数据不一致` - 数据存在差异，并打印详细对比信息
5. 按下 GPIO3 或 GPIO4 按键可重置对比状态

## 构建与烧录

```bash
# 配置项目
idf.py menuconfig

# 编译
idf.py build

# 烧录
idf.py -p /dev/ttyUSB0 flash

# 查看串口输出
idf.py -p /dev/ttyUSB0 monitor
```

## 项目结构

```
├── CMakeLists.txt
├── main
│   ├── CMakeLists.txt
│   └── test.c                  # 主程序
├── components
│   └── A7169                   # 433 RF 模块驱动
└── README.md
```

## Troubleshooting

* 程序上传失败

    * 检查硬件连接是否正确：运行 `idf.py -p PORT monitor`，重启开发板查看是否有输出日志
    * 下载波特率过高：在 `menuconfig` 菜单中降低波特率后重试

## 技术支持

如有技术问题，请访问 [esp32.com](https://esp32.com/) 论坛。
