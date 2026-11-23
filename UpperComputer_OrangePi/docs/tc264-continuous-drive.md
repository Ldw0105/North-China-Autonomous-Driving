# TC264 连续控制（2026-10-04）

## 当前版本

下位机工程：`D:\zhinengche\zhinengche\LowerComputer_TC264`。
香橙派工程：`/home/orangepi/tc264-bench-20261003-ZzoCxq`。
本机上位机工程：`D:\zhinengche\zhinengche\UpperComputer_OrangePi`。

本版固件已编译，0 错误、0 警告，烧录和 Flash 校验通过。
实板通信和断联检查结果见下位机 `USB_DRIVE.md`。
完整视觉程序仍需完成 RK3588 推理依赖与摄像头适配；独立工具通过不等于可以直接跑赛道。

## 参数含义

- 舵机机械中位：830，50 Hz 下为 1660 微秒。
- 速度采用有符号 PWM 百分比：8 表示 8%，不是 m/s；0 关闭电机 PWM。
- 固件范围：电机 -70% 至 +70%，舵机 710 至 910。
- 正值令 P11.3 为高，负值为低；实际前后方向仍需架空观察。
- 电机 PWM 为 P02.8、1 kHz；舵机 P33.9、50 Hz。
- 舵机已恢复到曾实际成功的 TOM1 通道 1，按当前 FXCLK2 计算周期；未改变电机时钟。
- 上电和复位不输出 PWM。连续命令 300 ms 未刷新，电机与舵机 PWM 都关闭。
- 正常使用每 50 ms 发一次命令。电机启动时先用 30% PWM 保持 300 ms，再回到目标值；换向先关闭 PWM，等待 20 ms。
- 暂未读取编码器；反馈中的速度测量字段为 0，不是实际测速结果。

## 香橙派本地编译和测试

```bash
cd ~/tc264-bench-20261003-ZzoCxq
g++ -std=c++17 -O2 -Wall -Wextra -Werror -pthread tools/drive_probe.cpp -o drive_probe
./drive_probe --device auto --stop
```

仅动力关闭时验证逻辑（会发送非零 PWM 请求）：

```bash
./drive_probe --device auto --verify
```

动力开启后的测试必须车轮架空、有人观察并能断电。以下指令结束会关闭两路输出：

```bash
# 电机关闭，舵机中位保持 1 秒
./drive_probe --device auto --percent 0 --servo 830 --duration-ms 1000
# 电机 8%，舵机中位，保持 1 秒；8% 能否起转需观察
./drive_probe --device auto --percent 8 --servo 830 --duration-ms 1000
# 立即关闭两路输出
./drive_probe --device auto --stop
```

`--dry-run` 只打印帧，不打开串口。单次测试最长 5000 ms。
旧 `actuator_probe` 的单次测试仍保留，其电机方向为 P11.3 低，与新的正值可能相反。
禁止同时运行多个串口程序。

## 调参而不用烧录

编辑实际运行配置 `param/config_choose.json`；若选择另一个配置，修改对应文件。
`serial.servo_mid=830`、`servo_min=750`、`servo_max=910` 是当前映射。
`serial.motor_reverse` 和 `serial.servo_reverse` 可反转控制方向。
`serial.speed_units` 必须是 `pwm_percent`，`speed_scale=1`，`speed_limit_percent=70`。
当前普通循迹速度已设为 70，`motion_enabled=false`，`enAI=false`。

配置修改后重启程序即可；修改 C++ 后在香橙派重新编译，不需烧 TC264。
先确认视觉输出、帧率和转向方向，再启用 `motion_enabled`。当前不启用。
独立工具支持直接传 `--servo`；配置中的中位不影响工具显式传入的值。
超出固件限幅、改引脚或增加编码器速度闭环，需要修改并重新烧录下位机。

## 通信约定

USB-A → Type-C CH340 → UART0（P14.0 TX / P14.1 RX），115200 8N1。
新连续帧为 10 字节：`42 03 0A [float32 LE 百分比] [uint16 LE 舵机] [前9字节和低8位]`。
百分比 0、舵机 0 是关闭两路输出；百分比 0、舵机 830 会持续输出舵机中位。
旧地址 01 只接受零速度诊断，始终不驱动执行器；地址 02 保留限时单次测试。
反馈 16 字节、地址 08；状态 bit6 表示百分比协议，bit7 表示编码器不可用。
旧诊断版曾复用这两个位，工具会额外用地址 03 零输出指令确认应答。

本机修改前的上位机文件保存为相邻的 `.before-drive` 文件。
