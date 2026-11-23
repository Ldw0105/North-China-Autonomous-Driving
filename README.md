# 2026 华北五省大学生机器人大赛 · 智能机器人无人驾驶赛

Orange Pi 5 负责摄像头采集、赛道循迹和赛事任务决策，Infineon AURIX TC264 通过 USB 串口接收控制命令，驱动电机和舵机，并返回编码器数据。工程保留独立的纯循迹模式和基于 YOLO11n 的赛事模式。

| 目录                                                         | 内容                               |
| ---------------------------------------------------------- | -------------------------------- |
| [UpperComputer_OrangePi](UpperComputer_OrangePi/readme.md) | C++17 上位机、比赛配置、YOLO 权重、调参工具和回归测试 |
| [LowerComputer_TC264](LowerComputer_TC264/README.md)       | 完整 ADS 工程、UART 协议、执行逻辑和里程反馈      |
| [Hardware_References](Hardware_References/README.md)       | 硬件接线、引脚映射、图纸、手册和比赛规则             |
| [官方开源工程](官方开源工程/)                                          | 比赛参考工程、模型和样例素材                   |

## 软件工作方式

1. **视觉循迹**。OpenCV 对图像进行二值化、边线跟踪与逆透视变换，使用预瞄和 PD 控制计算转向。
2. **赛事任务**。赛事模式使用 ONNX Runtime CPU 推理 YOLO11n，结合道路几何处理标志牌、分支选择、障碍与泊车。当前赛事配置禁用了道闸和基于距离的泊车控制。停车动作时长、速度和车体净空需按实车标定。
3. **底盘执行**。上位机经 CH340N 串口发送控制帧，TC264 负责 PWM、换向保护和通信超时。使用 `--drive` 才会启用完整运动输出，离线回放可完全禁用串口。

## 快速验证

在 Linux 或 WSL 中，从仓库根目录执行。此模式仅需 CMake、C/C++ 工具链，Python 3 可用于额外测试。

```bash
cmake -S UpperComputer_OrangePi -B UpperComputer_OrangePi/build-serial -DICAR_SERIAL_ONLY=ON
cmake --build UpperComputer_OrangePi/build-serial -j2
ctest --test-dir UpperComputer_OrangePi/build-serial --output-on-failure
./UpperComputer_OrangePi/build-serial/serial_probe --dry-run
```

视觉构建、配置检查和比赛模型回放见[上位机使用说明](UpperComputer_OrangePi/readme.md)。实车复现需要对应车体，以及完成固件烧录和车体标定。赛规文件中的 PaddlePaddle/EdgeBoard 要求以赛事方发布版本为准，本归档记录的是 Orange Pi 5 的工程实现。
