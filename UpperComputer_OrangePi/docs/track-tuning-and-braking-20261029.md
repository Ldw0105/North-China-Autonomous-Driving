# 自己调高速循迹与制动（2026-10-29）

以下针对香橙派 + TC264 + DECXIN 黑白相机 + PCB3/DRV8701E。本次记录对应配置生成和日志摘要工具的更新。参数示例是待实测的候选值。

香橙派关机时，可以阅读源码和准备配置。实际测试或同步文件时才需要开机。本文的车上命令由操作者执行；每次只有一个程序使用串口。

**先理解目前谁负责什么。**

```mermaid
flowchart LR
    C[相机灰度画面] --> V[二值化、边线与透视变换]
    V --> P[前视目标与转向 PD]
    P --> O[香橙派 50 Hz 指令输出]
    O --> T[TC264 串口解析与 1 ms 执行]
    T --> M[电机 PWM / DIR]
    T --> S[舵机 50 Hz PWM]
    E[轮速编码器] --> T
    T --> L[香橙派测速、距离日志]
```

目前 `motion.mode=pwm_percent`，编码器已读取、已用 6801 counts/m 标定，但未用于普通循迹的速度闭环。转向来自图像；换电池、地面、弯道负载后，同一个 PWM 百分比的实际速度会变。`motion.max_speed_mps=0.45` 在此模式下不限制车速。

| 代码位置（工程内） | 实际作用 | 调试时重点看什么 |
| --- | --- | --- |
| `UpperComputer_OrangePi/track_main.cpp` | 取图、调用循迹、可选比赛决策、提交输出、记录日志 | 相机延迟、模式、丢线原因 |
| `UpperComputer_OrangePi/track/standard/standard.cpp` | Otsu 二值化、边线、透视、中线、前视、场景速度和转向增益选择 | 边线是否跟对、何时判断弯道、前视位置 |
| `UpperComputer_OrangePi/track/standard/general.h` 的 `pid_realize_a` | 转向 P + 带滤波的 D | P 决定偏差响应；D 对偏差变化作响应，同时会放大抖动 |
| `UpperComputer_OrangePi/include/serial_config.hpp` | 算法舵机值映射到 750/830/910，PWM 限幅和电机方向转换 | 极限和方向，不把软件上限当机械实测上限 |
| `UpperComputer_OrangePi/include/track_output.hpp` | 独立输出线程、画面过期保护、发送停车命令 | 请求/实测发送频率、停止原因 |
| `UpperComputer_OrangePi/include/motion_control.hpp` | PWM 直通；可选速度 PI | 当前速度环关闭，正向需求不会自动输出反向制动 |
| `LowerComputer_TC264/src/User/tc264_usb_bench.c` | 真正运行的串口、定时器、PWM、编码器硬件接入 | P02.8 电机、P11.3 方向、P33.9 舵机；编码器每 10 ms 采样 |
| `LowerComputer_TC264/src/User/car_link.c` | 命令有效性、300 ms 通信失联保护、加速斜坡、换向等待 | `car_motor_step` 和 `car_link_outputs` |
| `LowerComputer_TC264/src/User/car_odometry.c` | 计数换算速度、累计距离及遥测 | 比例、符号、采样有效性 |

注意：`Cpu0_Main.c` 先 `return tc264_usb_bench_main()`，后面的老例程没有运行。改老 `LQ_PID.c` 或 `LQ_MotorServo.c` 里的电机参数，不会改变当前串口驾驶路径。

**循迹只盯这些有效参数。**

| 参数 | 当前普通循迹含义 | 建议单次调整量 |
| --- | --- | --- |
| `speedHigh` | 被判为直道时的需求；PWM 模式乘 `serial.speed_scale` 后使用 | 提速每档 1–2 个百分点，观察实际 m/s |
| `speed_order[0]` | 普通场景判断弯道，或任意一侧“不直”时的需求 | 先固定，直道稳定后再提高 |
| `serial.speed_limit_percent` | 最终 PWM 上限 | 应与本轮直/弯最大 PWM 一致 |
| `steering_p` / `steering_d` | 直道判断下的转向 P/D | P 或 D 每次改 10%–15% |
| `aim_angle_p_order[0]` / `aim_angle_d_order[0]` | 弯道及边线不直时的转向 P/D | P 或 D 每次改 10%–15% |
| `aim_dis_n_order[0]` | 普通循迹实际采用的近前视距离 | 每次改 0.05；先观察目标点，再判方向变化 |
| `serial.servo_min/mid/max` | 已确认的转向映射，当前 750/830/910 | 本轮保持，830 居中、数值增大向左 |
| `control.output_hz` | 指令发送频率，当前 50 Hz | 调 P/D 时固定 |
| `control.steering_reference_fps` | D 系数的时间尺度，当前 15 | 保持 15；不是将画面限制在 15 fps |

这些数组与 `elem_order` 长度必须一致；本文只使用一个普通循迹段 `elem_order=[-1]`。实际弯道判断也会由缺线、单侧边线形态触发，不等于肉眼看到的“只有大弯才用弯道 P/D”。

容易调错的地方：`curve_p/curve_d` 在当前普通循迹代码里的赋值已被注释；普通场景的 `aim_distance_near` 会被 `aim_dis_n_order` 覆盖；`competition.enabled=false` 时，`competition.curve_preview.*` 全部不参与控制。提高 `speedHigh` 而不提高串口上限，也不会加速。

换相机后的视场、俯仰和透视映射需要核对。若 `track_geometry` 仍是空对象，沿用的是旧默认几何，`0.45` 不能当作新相机已实测的 45 cm。`tools/calibrate_track.py` 可按四个实测地面点生成独立标定配置；采点方法见该工具的说明。边线/透视有明显错误时，P/D 只能暂时补偿。

**准备一个自己的配置，不覆盖原来的比赛参数。**

新增 `tools/tune_track.py`，只读写配置/报告，不开串口、不启动小车，Python 3.8+，无需额外库。初次把这个文件放到香橙派工程的 `tools` 目录；不需要重新编译或烧录。

在香橙派终端执行：

```bash
# 从仓库根目录进入上位机工程
cd UpperComputer_OrangePi

python3 tools/tune_track.py make \
  --base param/config_competition_2026.json \
  --out param/track_s22_c18.json \
  --straight 22 --curve 18 --p 1.5 --d 0.9 --lookahead 0.45

./build/icar --config param/track_s22_c18.json --check-config
```

22/18 是承接之前 18% 实测的一档候选，**不代表已经测定的高速或比赛速度**。你可以指定自己选定的目标档，但不能由 PWM 直接推定 m/s。P=1.5 来自之前减少摆动的实测；前视 0.45 之前只有录像回放依据，换相机后还需实测。若你已有更好的参数，就以自己的配置作为 `--base`，不传 P/D/前视选项即可保留。

工具继承输入文件的相机、舵机、方向、编码器标定和控制频率，仅关掉 AI/比赛状态机并修改指定参数及相应 PWM 上限。输出必须是新文件。普通循迹调通后要以完整比赛负载再验证；关闭比赛功能时不执行标志停车、避障或泊车。

每次运行写入独立报告。下面是**会发车**的命令，由你在已准备好的赛道上执行：

```bash
run_id=/tmp/track-$(date +%Y%m%d-%H%M%S)
./build/icar --config param/track_s22_c18.json --drive --duration-ms 3000 \
  --trace "${run_id}.csv" --report "${run_id}.json"
python3 tools/tune_track.py report "${run_id}.json"
```

先用短时段覆盖要调的弯，停稳后再重跑。保留足够停车距离，`Ctrl+C` 是请求零 PWM，不是瞬间静止。若需看线且有显示器，可在静止预览使用 `--no-serial --show`；测试性能时避免每帧截图、显示和录像混杂影响。调参只保存 CSV/JSON 就可以，不必每次下载视频。

例：只把弯道 P 从 1.5 降到 1.35，其余不动：

```bash
python3 tools/tune_track.py make --base param/track_s22_c18.json \
  --out param/track_s22_c18_p135.json --p 1.35
```

例：上一档已跑稳，只加直道 PWM：

```bash
python3 tools/tune_track.py make --base param/track_s22_c18_p135.json \
  --out param/track_s24_c18_p135.json --straight 24
```

每次修改后执行 `--check-config`，再把发车命令中的配置名换成新文件。工具会自动同步 PWM 上限，原配置仍可随时复测。

**用现象决定下一次只改什么。**

| 现象 | 先确认 | 下一步 |
| --- | --- | --- |
| 直道持续左右蛇形 | 边线是否正确、舵机指令是否到限；普通循迹中真实直道也可能启用非直道 P/D | 先结合运行记录确定正在使用的增益，再单独调整一项；目标点跳动、增益切换也可能造成摆动 |
| 出弯后冲过中线再反向摆 | 对应的弯道/非直道增益生效，车速未突然上升 | 先降 `aim_angle_p_order[0]`；若只是回正拖延再测小幅增 D |
| 舵机高频细抖、动作碎 | 图像和目标点是否抖动 | 对应 D 降 10%–20%；先处理光照/边线跳变 |
| 弯前反应太晚，入弯才猛打 | 远处边线可见、画面未积压 | 前视加 0.05；同一弯比较，过大可能切弯/漏掉近处修正 |
| 提前切内弯、压内线 | 转向发生过早，几何没有偏 | 前视减 0.05；若是转得过猛则另一次再减 P |
| 弯中舵机长期 750 或 910，仍冲外侧 | 已经用满转向、目标边线没有选错 | 降弯道需求或提前减速；继续增 P 无法提供更多转向幅度 |
| 整段一直偏一侧 | 车轮机械中位、相机中心和透视 | 先处理居中，不能靠左右不对称 P 长期补偿 |
| 加了速度但实际不变 | 上限、弯道需求、`speed_scale`、是否被比赛限速 | 看有效配置和编码器实速，不只看改过的数字 |
| 直道快、入弯收 PWM 后仍冲出去 | 降速发生时的位置、实际轮速下降过程 | 提前触发减速，并检验制动；加 D 不能提供电机制动力 |

一次只改变一个调参因素，使用同一起点、方向、路线。可以围绕目标高速调，不必把低速磨到完美；直道与弯道分档是为了看清问题来自转向还是入弯速度。相机约 112–115 fps、输出约 49.8 Hz 是之前静止普通循迹测量，完整比赛约 27–31 fps、YOLO 约 5 Hz，不能据此保证高速实车也有相同延迟。

摘要重点看 `failure`、有效帧、实测输出频率、画面年龄、舵机到限位比例和编码器速度。高帧率下同一条遥测会重复出现，工具统计速度时按编码器样本去重。`distance_m` 是累计量；工具给出的末减初只表示记录窗口的净位移。

**怎样让车制动更快。**

你确认仍是 PCB3/DRV8701E。TI 数据手册表 1 明确：`nSLEEP=1, EN=0` 时，两侧低桥臂导通，电机处于电气制动；`nSLEEP=0` 才是高阻态。按当前 PWM 接 EN、DIR 接 PH 的接法，**PWM=0 已经请求电气制动**，不能笼统称为“放任滑行”。芯片需保持正常供电/使能，故障关断也会改变输出状态。[TI DRV8701 数据手册，表 1](https://www.ti.com/lit/ds/symlink/drv8701.pdf)

当前代码已经做到：收零指令后下位机直接令 duty=0；同方向降 PWM 也直接降低，没有减速斜坡。`CAR_LINK_MOTOR_RAMP_PER_MS=10` 限制加速，调大它不能增强零 PWM 制动。`CAR_LINK_MOTOR_REVERSE_WAIT_MS=20` 是换向保护，不是正常停车延迟。300 ms 是收不到指令的后备超时，正常停车不等待 300 ms。

按效果优先处理下面三件事：

1. **让制动更早开始。** 已识别弯道时才减速，可能已来不及。图像提前量、算法判断、串口发送各有延迟；用实速与实测停车距离决定提前量。简化估算是 `所需距离 ≈ v × 总延迟 + (v² - 目标速度²)/(2 × 实测平均减速度) + 余量`，只适用于相近工况的近似。例：2 m/s 时多延迟 100 ms 就多走 20 cm；不含随后的减速距离。当前纯循迹配置不会启用 `competition.curve_preview`，调那个字段不会让这个测试提前减速。
2. **核对零 PWM 是否实际生效。** 先在短直线复核当前制动。程序输出的 `stop_confirmed=true` 仅证明协议确认，不证明轮速为零；普通 `icar` CSV 也在控制循环结束时结束，没有采完整停车尾段。需要看停车过程，不能从最后一帧速度或 ACK 推断刹车距离。若 EN 已拉低却几乎无制动，先查 nSLEEP、nFAULT、驱动供电、实际 PWM 电平与机械传动。
3. **零 PWM 仍不够时，再增加受控反向转矩。** 这需要改下位机，当前没有对应 JSON 参数。建议基于 10 ms 本地编码器样本做“驱动 → 制动到目标速度 → 零 PWM/恢复驱动”的状态机，设制动强度上限、最长时间、低速退出及反馈故障处理，并保留换向保护。停车到阈值就撤掉反向输出，避免停下后倒走；弯前减速则在达到弯道目标速度时退出。

第三项需要先核对 PCB3 的采样电阻、VREF、电机和驱动允许电流，不能只凭 DRV8701E 型号填一个“反打百分比”。TI 同样说明低桥臂制动时电流不经过采样电阻，SO 此时不能代表绕组电流。因此电流限制/保护的效果也需按工作模式验证。[TI 数据手册，7.3.3](https://www.ti.com/lit/ds/symlink/drv8701.pdf)

当前方向确认是原始 `-PWM` 前进、`+PWM` 后退，但**不要把单独运行一条 +PWM 倒车命令当成高速刹车程序**。它没有“轮速到零立即退出”的逻辑，还可能在换向等待和加速斜坡后继续倒车。提高电机 PWM 频率、把舵机改到 120 Hz、放宽失联超时，也不是制动力增强的方法。

用于核对“零 PWM 能否刹住”的短直线命令（会驱动车辆，由你执行）：

```bash
./build/drive_probe --device auto --percent -18 --servo 830 --duration-ms 1000
```

工具到时发送零输出；它不读取测试 JSON，也不进行速度闭环。这个短测不是恒定高速制动距离标定。保留驱动供电观察减速，不以断电滑行代替零 PWM 制动。若要精确比较后续制动改动，需要增加一个同一进程内记录“制动触发—轮速降为零—保持”的采样工具；不要同时开第二个串口程序采集。

**给处理数据的队友。** 数据集不是 `.onnx` 或 `.rknn`，这两者是导出的模型。数据集应交付下面的图片、同名 YOLO 检测标注和 `data.yaml`：

```text
dataset/
  images/train/0001.jpg
  images/val/0002.jpg
  labels/train/0001.txt
  labels/val/0002.txt
  data.yaml
```

每个标注 TXT 中，每个目标一行：`class_id center_x center_y width height`，坐标和宽高按图像尺寸归一化到 0～1，类别从 0 开始。保持现有类别编号、标签语义及训练/验证划分。当前工程用 ONNX Runtime 加载 `.onnx`；尚未接入 `.rknn` 运行时，后续若改用 RKNN 加速需要另行适配和验证。如果队友也负责训练，请同时保留可继续训练的 `best.pt`，并按当前接口导出 `best.onnx`。

黑白相机的灰度图有 0–255 亮度层次，二值图只有两种值。现有 YOLO 路径吃灰度复制成三通道，并没有把输入二值化；普通循迹内部已经做 Otsu 二值化。请保留原始图和标签，将二值图另存为实验版本。若用二值图训练 YOLO，需要同步确定部署时完全一致的阈值/预处理，再用实拍标志检验，不能直接替换当前灰度模型的数据域。
