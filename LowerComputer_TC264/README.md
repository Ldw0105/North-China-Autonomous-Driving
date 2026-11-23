# AURIX TC264 下位机

比赛工程的 CPU0 入口 `core0_main()` 调用 `tc264_usb_bench_main()`。固件接收 Orange Pi 的 UART0 命令，使用 1 ms 定时中断更新电机、舵机和编码器状态。引脚映射见[硬件资料索引](../Hardware_References/README.md)。

| 源文件 | 用途 |
| --- | --- |
| [`car_link.c`](src/User/car_link.c) | 帧解析、反馈、超时保护、电机启动与换向逻辑 |
| [`car_odometry.c`](src/User/car_odometry.c) | 编码器计数、速度与距离换算、里程回传 |
| [`tc264_usb_bench.c`](src/User/tc264_usb_bench.c) | iLLD 和龙邱驱动集成，含串口中断、定时器、电机 PWM 及舵机 PWM |
| [`car_hardware_config.h`](src/User/car_hardware_config.h) | 编码器引脚和启用配置 |

## ADS 集成与烧录

本目录包含比赛使用的 TC264DA 底层模板、iLLD 和 ADS 工程配置。安装 ADS 和 TASKING 工具链后可直接导入本目录。

1. 在无空格的短英文路径中存放完整 ADS 工程，并通过 **Existing Projects into Workspace** 导入包含 `.project` 的目录。本地工程的项目名为 `LQ_TC264DA_LIB`。
2. 检查板级配置与实车接线。归档工程的 `Cpu0_Main.c` 已调用 `tc264_usb_bench_main()`，`src/Driver/LQ_UART.c` 的 UART0 RX 中断也已接入 `tc264_usb_bench_rx_irq()`。
3. 刷新工程，执行 **Clean** 和 **Build**，通过 DAS 使用本次生成的 HEX 烧录并校验。先断开执行器动力，确认零输出命令与串口反馈，再架空车轮检查方向和舵机中位。

## 串口协议

UART0 使用 115200 8N1。帧以 `0x42` 开头，多字节字段采用小端序，末尾为前序字节累加和的低 8 位。双方实现分别见 [car_link.c](src/User/car_link.c) 与 [serial_protocol.hpp](../UpperComputer_OrangePi/include/serial_protocol.hpp)。

| 地址 | 字节数 | 用途 |
| --- | --- | --- |
| `0x01` | 10 | 零速诊断与停车 |
| `0x02` | 10 | 限幅、限时的执行器联调 |
| `0x03` | 10 | 连续控制，带符号 PWM 百分比与舵机命令 |
| `0x04` | 10 | 编码器每米计数和方向配置 |
| `0x08` | 16 | 控制反馈、状态和帧序号 |
| `0x09` | 32 | 编码器计数、里程、速度、已施加占空比和状态 |

持续控制命令的固件超时为 300 ms。PWM 百分比与实际车速的关系依赖电池、载荷和路面，米制里程和速度依赖编码器标定。
