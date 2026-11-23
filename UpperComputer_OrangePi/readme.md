# Orange Pi 5 上位机

比赛入口 `icar` 由 [track_main.cpp](track_main.cpp) 构建。默认读取 `param/config_track.json` 运行纯循迹，可用 `--config param/config_competition_2026.json` 选择赛事模式。`main.cpp` 对应独立的历史入口 `icar_edgeboard`，需显式启用 `ICAR_ENABLE_EDGEBOARD` 并安装 EdgeBoard 的 PPNC 与 ONNX 包。

## 编译与离线检查

在 Ubuntu、Orange Pi 的 Linux 系统或 WSL 中执行。以下命令从仓库根目录开始。

```bash
sudo apt-get install build-essential cmake libopencv-dev python3
cd UpperComputer_OrangePi
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j2
ctest --test-dir build --output-on-failure

./build/icar --config param/config_track.json --check-config
./build/icar --config param/config_competition_2026.json --check-config
```

`--check-config` 校验 JSON 和视觉几何，无需打开相机、串口或加载模型。将 `--dump-effective-config -` 与 `--config` 配合使用可查看展开后的配置。`-DICAR_SERIAL_ONLY=ON` 可在不安装 OpenCV 的环境中构建串口工具和对应测试。

归档包含上位机 CTest 和回归样本。构建还会编译 TC264 的便携协议与里程 C 源码。存在 `Validation_Tools` 的对应文件时，CMake 会注册额外的固件主机测试。

## 运行赛事模式

归档包含[比赛模型权重及接口](model/yolo11n/README.md)。解压与目标系统架构一致的 ONNX Runtime C/C++ 包，香橙派使用 aarch64 的包。在其他架构上完成的验证可用于离线检查，部署时在目标机上构建。 [ONNX Runtime 安装文档](https://onnxruntime.ai/docs/install/)

```bash
cmake -S . -B build-yolo -DCMAKE_BUILD_TYPE=Release -DICAR_ENABLE_YOLO=ON \
  -DONNXRUNTIME_ROOT=/absolute/path/to/onnxruntime
cmake --build build-yolo -j2

./build-yolo/yolo_inspect model/yolo11n/best.onnx /absolute/path/to/frame.jpg
```

用录像回放调试赛事逻辑，报告和跟踪记录会在退出时写入 `outputs/`。

```bash
mkdir -p outputs
./build-yolo/icar --config param/config_competition_2026.json \
  --video /absolute/path/to/track.mp4 --no-serial \
  --report outputs/replay.json --trace outputs/replay.csv
```

实时相机调试可将 `--video` 换成 `--camera auto`，也可提供 `/dev/v4l/by-id/…` 设备路径。`--no-serial` 关闭串口，`--show` 在有图形桌面时显示画面。连接实车前先核对相机方向、串口、舵机中位、电机方向和编码器比例。`--drive` 启用实际运动，`--steering-only` 将电机保持在零输出。录像回放与两种执行模式互斥。

## 源码与配置索引

| 文件或目录 | 内容 |
| --- | --- |
| [`track/`](track/) | 二值化、边线跟踪、逆透视、中线与转向控制 |
| [`competition_controller.hpp`](include/competition_controller.hpp) | 标志触发、分支任务、障碍及泊车状态机 |
| [`yolo_detector.hpp`](include/yolo_detector.hpp) | 异步推理、预处理和检测结果交接 |
| [`serial_protocol.hpp`](include/serial_protocol.hpp) | 数据帧编码、反馈和编码器报文解码 |
| [`config_track.json`](param/config_track.json) | 纯循迹默认配置 |
| [`config_competition_2026.json`](param/config_competition_2026.json) | 赛事配置，采用 CPU 推理和 PWM 控制，保留编码器标定入口 |
| [`tools/`](tools/) / [`tests/`](tests/) | 串口探针、视觉诊断、调参脚本与回归测试 |

工程记录可从[赛事算法适配](docs/competition-2026.md)、[分支规划](docs/branch-route-separation-20261020.md)和[循迹调参与制动](docs/track-tuning-and-braking-20261029.md)开始阅读。带日期的文档反映当时的实现和验证，运行参数以当前 JSON 与源码为准。底盘通信参见 [TC264 文档](../LowerComputer_TC264/README.md)。
