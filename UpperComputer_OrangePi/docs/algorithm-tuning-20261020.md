# 当前算法修改与调参说明

这次修改直接基于自用 `UpperComputer_OrangePi` 和 `LowerComputer_TC264`，没有替换成官方 demo。尚未连接、部署、烧录或启动车辆。道闸只预留默认关闭的接口，设备准备好后再实现算法。

## 当前硬件映射

以下均来自用户对当前实车的明确确认：

| 功能 | TC264 引脚 | 设置 |
| --- | --- | --- |
| 第一路编码器 A／脉冲 | P33.7 | ENC2，10ms 读取计数 |
| 第一路编码器 B／方向 | P33.6 | 计数方向另行标定 |
| 电机 PWM／使能 | P02.8 | 1kHz，保留当前 ATOM 路由 |
| 电机方向 | P11.3 | 保留当前高低电平映射 |
| 舵机信号 | P33.9 | 50Hz，保留当前 TOM 路由 |
| 信号地 | GND | 编码器、电机驱动、舵机与 TC264 共地 |

编码器绑定集中在 `LowerComputer_TC264/src/User/car_hardware_config.h`；没有改回旧 PID/双电机 demo 的输出引脚。电机、舵机与串口仍由当前 `tc264_usb_bench_main` 管理。

## 已修改的行为

- 裁剪行、车位/出口/分支视觉门槛、入口对正与接管、避障触发/增益、弯道减速保持均可以配置，包含范围和相互约束校验。
- 分流新增真正生效的 `competition.branch.steering_gain/max_servo_offset`；旧 `branch_servo_offset` 仅兼容读取并提示失效，新比赛配置已移除它。
- 当前赛道只有一处斑马线，沿用单一起终点计圈。可选最小圈行程抑制同一位置重复识别，不增加未知的赛程定位算法。
- 红灯等待期间不重新识别经过斑马线；绿灯恢复后先确认离开当前线，再重新布防。停车保持会持续检查实测速度，避障等待期间发生移动也会重置静止计时。
- 换向先归零、等待，再受限爬升；不会把低 PWM 指令自动提升成 30%／300ms。前进、倒车动力可能需要重新实测，倒车有独立 `reverse_pwm_percent`。
- 新下位机以 10ms 周期采样、回传原始计数与带状态的速度/距离、实际输出 duty。地址 3 仍是 PWM；新增地址 4 仅在停车时配置编码器，地址 9 为扩展遥测。
- 可选择有反馈速度控制；反馈无效/过期会锁定停车，同次运行恢复反馈也不会自动重新行驶。
- 可选择按有符号距离结束泊车阶段，等待实际静止后才累计停车保持时间；离场还需连续确认回到主路。行程未达到、方向反了或反馈失效都不会当作完成。
- 可选择对普通循迹及独立分支前向路径检查标定后的车身轮廓；不把中心线在路内当作全车在路内。
- 净空检查包含标定车辆原点、当前朝向及连接到首段路径的车身扫掠；分流岛的最小宽度、高度、面积会约束最终分叉判定。
- 配置检查与生效配置导出不打开相机、串口或模型。运行异常先停止输出，再分别保存轨迹、检测、录像和错误报告。

分流岛检测最小值默认宽 1px、高 1px、面积 80px，来自旧算法实际最终判定门槛；原来的 20/12/250 只用于候选排名，作为算法常量保留。这样默认识别不因参数化而额外收紧，增大新最小值才会抑制小岛体。

`completed_parking` 兼容保留，其含义是动作序列完成。新报告另写 `parking_maneuvers_completed`、`parking_control_mode` 和 `parking_rule_verified=false`；四轮同位与实际驶出仍需全车录像验收。

## 配置入口与当前默认状态

主要修改 `param/config_competition_2026.json`。认可的 `config_track_baseline_approved_20261016.json` 保留不变。新配置 `schema_version=1`，旧配置不写版本也按 1 读取，其他版本会被拒绝。

现有主要工作参数保留：直道 19%、条件速度档 16%、弯道预判上限 13%、停车场入口 12%、停车动作 16%；P=1.1、基础 D=3、条件 D=0.85、近前视 0.30m。新增功能的默认值没有冒充实测值：

| 配置 | 默认状态 | 何时启用 |
| --- | --- | --- |
| `motion.mode` | `pwm_percent` | 编码器计数/方向标定后可改为 `speed_mps` |
| `motion.encoder_counts_per_meter` | 0，只有原始计数 | 实测 counts/m 后填写 |
| `motion.calibrated` | false | 完成方向、尺度和轮速核对后填写 true |
| `competition.parking.distance_control.enabled` | false，明确标记定时调试 | 填完各阶段实测距离且有有效轮速后启用 |
| `competition.vehicle_clearance.enabled` | false | 车长/宽、路径参考位置与地面透视标定后启用 |
| `competition.course.crosswalk_layout` | `single_start_finish` | 当前单斑马线布局；不接受未经支持的其他布局 |
| `competition.course.min_lap_distance_m` | 0，不使用里程计约束 | 有可信行程后填略小于最短实际一圈的值 |
| `competition.gate.enabled` | false | 尚无算法，改成 true 会明确报错 |

速度/距离/净空模式尚未获得实际标定，因此默认不启用。现有 PWM 模式可继续用于标定；默认运行仍须显式传 `--drive` 才会运动。

## 编译与只检查配置

香橙派继续使用对应 aarch64 的 ONNX Runtime；本机 WSL 编译的 x64 程序不能复制上车。

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DICAR_ENABLE_YOLO=ON \
  -DONNXRUNTIME_ROOT=/absolute/path/to/onnxruntime-aarch64
cmake --build build -j2
ctest --test-dir build --output-on-failure

./build/icar --config ./param/config_competition_2026.json --check-config
./build/icar --config ./param/config_competition_2026.json \
  --dump-effective-config /tmp/icar-effective.json
```

`--check-config` 只证明配置可解析且一致，不证明模型可加载、设备正常或实车任务已通过。`inactive_keys` 会指出旧入口遗留但当前不用的字段；拼写错误及未知键会失败，避免调错字段却没有效果。

旧 `competition.branch_servo_offset` 仍可读取，会提示弃用；生效配置导出排除它。入口交接超时和获取/保持门槛的报告值随实际参数变化。

下位机新增 `car_odometry.c`，`bench_sources.mk` 已接入。需要用 ADS 集成环境重新构建后才会产生包含此次算法的固件；原 `Debug` HEX 没有被本轮源码修改自动更新或烧录。当前安装的 TASKING 不允许独立命令行编译，正常无界面 IDE 构建也因其 builder 依赖 Workbench 而未完成；本轮不宣称 TC264 HEX 已成功生成。

## 按顺序标定

1. **编码器原始计数与方向。** 新固件就绪后，用只发停车帧的 `encoder_probe` 读取原始计数，向前移动已知距离，计算 `abs(计数差)/距离`。填写 counts/m；`encoder_sign` 要让编码器的电机方向与当前 `serial.motor_reverse` 一致。主报告会再转换为车辆前进为正的米和 m/s。方向未核对时不要把 `calibrated` 设为 true。
2. **舵机与普通循迹。** 先核对现有 750/830/910 中位/限位及转向方向，再依次调速度、P/D、前视、弯道预判。相机姿态改变后重新做地面标定。
3. **速度反馈。** 填好尺度和方向后启用 `motion.mode=speed_mps`，再调 `algorithm_unit_to_mps`、`feedforward/kp/ki`。这时原算法速度数值作为需求量，乘 `algorithm_unit_to_mps` 得到目标 m/s；串口发出的仍是反馈控制器计算的 PWM。`max_pwm_percent` 不得超过 `serial.speed_limit_percent`，`max_speed_mps` 是目标限幅，不能替代实际测速验收。
4. **停车入口与交接。** 固定起点测试，只调整入口速度、转向增益/幅度、支路触发与对正获取/保持门槛。丢路或无法对正仍停车，不能把无限延长时限当作修复。
5. **车位与进退距离。** 先确认车位/出口几何，再分别填写 `align_m/bay_turn_m/bay_straight_m/reverse_straight_m/reverse_turn_m/exit_turn_m`。这些默认 0 表示未测，启用距离模式会拒绝。入位、倒出距离独立，不假设相同时间能抵消。
6. **车辆净空。** 填 `width_m/length_m/margin_m/reference_from_rear_m`，并用 `tools/calibrate_track.py` 生成带实测地面点的配置。`reference_from_rear_m` 是路径参考点到车尾的纵向距离，不能默认当车身中心。启用前先对真实冻结帧回放；未见区域会被保守拒绝，当前检查范围不包含所有倒车、定时停车或任意避障动作。
7. **单项与整圈。** 分别验证红/绿牌、左右岔路、施工/行人/锥桶、限速、泊车，然后在无道闸的当前场地验证完整圈数。不能把 `finished` 或 `completed_parking` 一项计数替代所有任务得分验收。

零 PWM 编码器采样工具（仅在新固件部署后由用户运行）：

```bash
./build/encoder_probe --config ./param/config_competition_2026.json \
  --duration-ms 15000 --distance-m 1 --report /tmp/encoder-measure.json
```

采样期间人工向前移动指定距离；工具没有 `--drive` 开关，不自动改参数。建议值依赖“确实向前移动该距离、现有电机方向设置正确”的条件。

## 回放与实际验收边界

```bash
./build/icar --config ./param/config_competition_2026.json \
  --video /absolute/path/to/test.mp4 --no-serial --report /tmp/replay.json
```

无串口历史视频没有真实轮速/行程，不能验证反馈距离泊车。评估视觉/定时回放时使用明确的定时调试配置；反馈模式的状态迁移由离线观测测试和 PTY 端到端测试验证，再由真实车辆验证轨迹。前视看不到的倒车阶段仍只适用于已经验收且净空已确认的固定区域；动态盲区需要额外观测。

可选净空检查保守拒绝超出已知地面栅格的车身和路径末端。较长车尾、靠图像边缘的出口可能因此一直无有效路线；当前人工尺寸正例不代表实车尺寸可用。必须结合真实车身尺寸和标定回放确认，不能把未知区域补成道路。它使用的是处理后的道路掩膜，会保留原有白色标线填补语义，不能代替物体占用分割或证明全车动态无碰撞。

产品源码修改前快照在 `Debug_Records/Before_Algorithm_Update_20261020`。`Validation_Tools` 未纳入该快照，选定测试文件已另记入审查包和哈希清单。本轮构建、测试、独立审查及其限制保存在 `D:/zhinengche/.planning/baseline-rule-audit-20261020/`。

## 本轮最终验证（2026-10-20）

- WSL x64 的 YOLO 开启、普通循迹两种构建均成功；两种构建各 24/24 个 CTest 项通过，无失败或跳过。其中 CLI 项包含 9 个配置、异常与虚拟串口用例。
- 比赛配置、普通循迹配置检查通过；生效导出不含弃用的分流偏移字段，未测量功能保持关闭。
- 现有模型成功加载，历史路面视频回放 150/150 帧有效，无串口、无新增圈数或停车完成。它不是新实车轨迹证据。
- 视觉与整体验证分别经独立代码复审通过，重要发现均已修复并验证。
- 原认可循迹配置 SHA256 核对未变；未生成或烧录新 TC264 HEX，未在实车上验收。

完整命令、退出码与日志索引：`D:/zhinengche/.planning/baseline-rule-audit-20261020/artifacts/final-verification.json`。改动代码/配置及选定测试的哈希清单：同目录 `source-manifest.json`。
