# 硬件与资料索引

| 组件 | 比赛工程中的用途 |
| --- | --- |
| Orange Pi 5（RK3588S） | Linux 上位机，运行 OpenCV、赛事状态机和可选的 ONNX Runtime CPU 推理 |
| USB 摄像头 | V4L2 采集，支持自动选择或显式指定设备 |
| PCB4 与 CH340N | Orange Pi USB 至 TC264 UART0 的通信链路 |
| TC264DA、PCB3/DRV8701E、舵机与编码器 | 底盘执行与反馈，详见[固件集成说明](../LowerComputer_TC264/README.md) |

## TC264 引脚

| 信号 | 引脚与配置 |
| --- | --- |
| UART0 | TX `P14.0`、RX `P14.1`，115200 8N1 |
| 电机 PWM / DIR | `P02.8`（ATOM0 通道 0，1 kHz） / `P11.3` |
| 舵机 PWM | `P33.9`（TOM1 通道 1，50 Hz） |
| 编码器 A/B | `P33.7` / `P33.6`，共地 |

## 归档资料

- [Orange Pi 5 用户手册](OrangePi_5_RK3588S_用户手册_v2.2.pdf)
- [PCB3 图纸](PCB_PCB3_1.pdf)与 [PCB4 图纸](PCB_PCB4_1.pdf)
- [2026 年比赛规则](智能车竞赛规则_2026.pdf)
- [附加资料](Additional_References/)中的 TC264 核心板图纸、DRV8701 数据手册和 I 车模资料
