# 香橙派 Ubuntu 与 TC264 通信联调

> 本文记录早期 USB 联调。当前控制帧、引脚和固件构建方式见 [TC264 下位机](../../LowerComputer_TC264/README.md)。

## 当前版本

该轮联调使用 `LowerComputer_TC264/` 中的固件。
上位机发送 10 字节控制帧，下位机返回 16 字节反馈。
原项目的 12 字节控制帧及 3000/3840/4700 舵机值不能直接用于本次联调。
下位机新版本已于 2026-10-03 烧录并校验通过，随后香橙派实板测试收到
25 帧有效反馈，确认测试时固件已运行。旧版本没有反馈，`--verify` 会超时。

通信不需要摄像头，也不需要 OpenCV、PPNC、ONNX、模型或完整 `icar` 程序。
完整视觉程序仍使用 EdgeBoard PPNC 推理接口，未完成 RK3588S 推理迁移，不能据此声称
完整车辆算法已经在香橙派运行。

## 两台电脑的分工

1. 烧录电脑：使用 ADS 编译的新 HEX，通过 DAS 写入 TC264 并校验。
2. 队友电脑：操作香橙派，把本项目源码放到香橙派 Ubuntu 上编译。
3. 香橙派 USB-A 主机口通过数据线连接下位机 Type-C，CH340N 完成 USB/UART 转换。
4. 下位机运行测试固件后，香橙派执行独立 `serial_probe` 检查双向通信。

TC264 固件当前按 20 MHz 晶振配置。实际晶振要核实；不符时修改并重新编译。
测试版 `Application/car_link.h` 中 `CAR_LINK_ENABLE_ACTUATORS=0`，普通速度命令
不驱动电机和舵机。新执行器测试版另启用限幅单次测试，见下文。
接收普通速度、舵机值用于反馈，不代表执行器已经动作。
初次测试继续保持动力电源断开。

## 香橙派编译

进入包含 `CMakeLists.txt` 的项目根目录：

```bash
sudo apt-get install g++ cmake make
cmake -S . -B build-serial -DICAR_SERIAL_ONLY=ON
cmake --build build-serial -j2
ctest --test-dir build-serial --output-on-failure
./build-serial/serial_probe --dry-run
```

最后一行应输出：

```text
42 01 0a 00 00 00 00 ee 02 3d
```

也可直接编译独立工具：

```bash
g++ -std=c++17 -O2 -Wall -Wextra -pthread tools/serial_probe.cpp -o serial_probe
./serial_probe --dry-run
```

这只生成二进制报文，不打开 USB 设备。需在香橙派本机编译 ARM64 程序，
本次本地 Linux 编译生成的 x86_64 程序不能直接复制过去运行。

## 实板通信测试

先确认 Linux 已识别 CH340：

```bash
lsusb
sudo dmesg | tail -n 40
./build-serial/serial_probe --list
```

一般使用 `ch341` 驱动，生成 `/dev/ttyUSB0` 等节点。
`--device auto` 只选择唯一 CH340；多个转换器时必须指定设备或稳定的
`/dev/serial/by-path/...` 路径。打开权限不足时，检查串口所属组；通常将用户加入
`dialout` 后重新登录。Type-C 供电口和数据口不可混用，USB 线必须支持传输数据。

烧录工具若使用 `-start off`，芯片会保持停止。确认晶振后，通过 ADS 启动程序，
或按板上实际 RESET 键重新启动，再执行：

```bash
./build-serial/serial_probe --device auto --verify --count 25
# 多个 CH340 时，改用实际节点：
# ./build-serial/serial_probe --device /dev/ttyUSB0 --verify --count 25
```

工具发送零速度、舵机值 750，逐帧检查反馈中的命令值和接收序号。
成功时会显示 `ACK 1/25 ... outputs_disabled=1`，最后为：

```text
PASS: TC264 accepted and echoed 25 zero-speed frames.
```

这证明下位机解析了控制帧并返回反馈，不代表电机 PID、编码器比例或舵机方向已校准。
没有反馈时检查：新固件是否烧入且运行、晶振配置、CH340 TXD 到 P14.1、
CH340 RXD 到 P14.0、H11 跳线、电平和共地。PCB 层图/BOM 无法替代原理图确认每条网络。

单独发送或监听：

```bash
./build-serial/serial_probe --device auto --send-stop
./build-serial/serial_probe --device auto --listen 3
```

`--listen` 不发送命令，只监听新反馈。下位机在收到有效控制帧时回传，
以及有效控制报文中断约 300 ms 后回传一次超时状态。

## 旧算法控制值的转换

用户确认速度值仍是旧下位机控制值，单位未知。因此所有已配置的档位默认：

```json
"serial": {
    "device": "auto",
    "baudrate": 115200,
    "receive_pitch": false,
    "motion_enabled": false,
    "speed_scale": 0.0,
    "servo_min": 600,
    "servo_mid": 750,
    "servo_max": 920
}
```

`motion_enabled=false` 时，主循环固定发零速度、舵机中值。
只有确认速度换算后才填写 `speed_scale`，定义为“旧值乘此比例得到 m/s”，
并启用 `motion_enabled`。本次不默认采用 0.01。转换后的速度必须有限且处于
-10..10 m/s；这是协议软件边界，不是允许的实车速度。

旧舵机输出 3000/3840/4700 分段线性映射到可配置的 600/750/920。
这些暂定点对应 50 Hz 的 1.2/1.5/1.84 ms 脉宽，是基于源代码注释的初始设置，
仍需机械校准、确认方向。合法协议范围为 250..1250。
旧蜂鸣器/标志字段没有对应的下位机功能，未发送、未伪装成已实现功能。
`receive_pitch=false` 必须保留，当前固件没有 IMU 俯仰角回传。

本次 `thread/thread.cpp` 已在发送前调用 `mapControl`，使用现有 `Uart` 打开
和发送链路，没有要求主循环使用另一个独立工程。独立 `serial_probe` 使用
TC264 原生单位，只用于不依赖视觉的联调。

## 协议

控制帧 10 字节：

| 偏移 | 字段 |
| --- | --- |
| 0..2 | `42 01 0A` |
| 3..6 | 目标速度，float32，小端，m/s |
| 7..8 | 舵机 PWM 值，uint16，小端，占空比除以 10000 |
| 9 | 字节 0..8 累加，取低 8 位 |

反馈帧 16 字节：

| 偏移 | 字段 |
| --- | --- |
| 0..2 | `42 08 10` |
| 3..6 | 已接受的目标速度，float32，小端 |
| 7..10 | 编码器测得速度，float32，小端；比例尚需标定 |
| 11..12 | 已接受的舵机值，uint16，小端 |
| 13 | 状态位：bit0 有效控制；bit1 超时；bit2 输出禁用；bit3 支持限幅测试；bit4 电机测试中；bit5 舵机测试中 |
| 14 | 接收序号，uint8，每个有效控制帧递增，255 后回绕 |
| 15 | 字节 0..14 累加，取低 8 位 |

## 单次电机和舵机测试

此节需要 `TC264_actuator_test.hex`，原通信固件不支持动作测试。
普通速度命令仍关闭输出，完整视觉程序仍不启用运动。

```bash
g++ -std=c++17 -O2 -Wall -Wextra -pthread tools/actuator_probe.cpp -o actuator_probe
./actuator_probe --servo 750 --pulse-ms 150 --dry-run
./actuator_probe --device auto --stop
# 仅在现场已架空车轮、有人观察且动力已就绪后执行，每次观察后再继续：
./actuator_probe --device auto --servo 750 --pulse-ms 150
./actuator_probe --device auto --motor-percent 1 --pulse-ms 150
```

先测试舵机中位，观察后再测试电机。用户实车共用动力开关，无法分别供电；
舵机测试时电机 PWM 为零，电机测试时舵机 PWM 为零。
共同上电前架空驱动轮，上电后若自行转动或转向顶住立即断电。
不要同时运行其他串口程序。
工具先发普通零命令，检查反馈 bit3 的测试固件标识，再发一条动作命令，
检查接收序号、动作状态和到期输出关闭状态。旧固件会被拒绝。

测试帧：`42 02 0A motor_u16_LE duration_ms_u16_LE servo_u16_LE checksum`。
校验为前 9 字节和的低 8 位。三个数全部为零表示停止。
电机允许 1..500（除以 10000 得到占空比），持续 1..200 ms，舵机必须为零。
新版舵机允许 700..800（50 Hz 时 1400..1600 us），持续 1..250 ms，电机必须为零。
初版仅允许 740..760；扩展范围需要烧录 `TC264_actuator_test_v2.hex`。
同一命令不能同时驱动两者，进行中的测试不能通过重发延长。
10 ms 定时中断到期关闭输出，普通控制帧也会取消测试。

反馈状态：普通零命令为 13，电机测试为 25，舵机测试为 41，正常结束为 12。
bit2 表示固件输出关闭状态，不是对外部电压或转动的实测。
测试结束会关闭舵机信号，不保证方向物理回中。750 仍需机械中位校准。
实板观察：750 有动作但车轮右偏；740、760 未见明显变化，尚未确定方向及中位。
`estimated_speed_mps` 使用现有编码器公式，尚未标定。工具 PASS 不代替现场观察。
本地源码和 PTY 已通过限幅、到期关闭、停止及旧固件兼容检查。

## 验证结果和边界

- Ubuntu/GCC 编译了独立工具及项目串口测试，均通过。
- 使用下位机同一份 `car_link.c` 验证校验、范围检查、分包、错误报文恢复、
  300 ms 有效帧超时、计时器回绕及反馈编码。
- 上位机真实 `serial_probe` 经 Linux PTY 连接这份 C 解析代码，25 帧反馈检查通过。
- 新 TC264 固件 ADS 编译通过，0 错误、0 警告；2026-10-03 烧录和 Flash
  内容校验通过，烧录日志 0 错误、0 警告、0 中止。
- 2026-10-03 通过 SSH 在香橙派 ARM64 Ubuntu 上使用 g++ 编译独立工具，
  CH340 `/dev/ttyUSB0`（115200 8N1）实板测试 25 帧零速度命令全部反馈通过，
  目标速度为 0、舵机值为 750、`outputs_disabled=1`。
- 停止发包后观察到状态从 5（有效控制、输出禁用）变为 6（超时、输出禁用），
  本次未测量精确超时时间，也未验证实际执行器动作、摄像头和完整视觉算法。

断线时上位机无法投递停车命令。新固件的有效控制帧超时由 10 ms 定时中断检查，
不会被垃圾字节延长，并在超时时把电机 PWM 设为零。电机控制更新改为按该定时器
采样处理，代替原先无限主循环的 PID 更新；实际控制参数仍需在后续实车阶段标定。
