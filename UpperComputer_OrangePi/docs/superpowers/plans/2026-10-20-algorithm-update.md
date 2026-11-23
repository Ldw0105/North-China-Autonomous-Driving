# 智能车算法完善 Implementation Plan

> For agentic workers: use subagent-driven-development or executing-plans, with regression tests and independent review. User has explicitly authorized direct implementation; do not ask for another plan approval.

**Goal:** 在当前香橙派/TC264基线上补齐可观测控制、有效参数与可靠任务完成条件，道闸仅留默认关闭接口。

**Architecture:** 保留原循迹与地址3 PWM协议；扩展编码器遥测，上位机按显式配置选择PWM或有反馈速度控制。视觉参数与车身净空封装独立；控制器仍负责任务状态，主入口负责设备/记录和统一退出。

**Tech Stack:** C99/TC264、C++17、OpenCV、ONNX Runtime、JSON、Linux PTY tests。

**Spec:** D:/zhinengche/智能车/智能车/UpperComputer_OrangePi/docs/baseline-rule-plan-20261020.md

## Global Constraints

- 用户现已授权直接改算法，不连接车辆、不烧录、不发车；保留认可循迹快照与模型。
- 道闸设备未就绪：仅预留观察/决策接口，默认关闭；启用未实现算法必须报错。
- 用户确认实际只有一处斑马线：采用single_start_finish布局，不添加未知赛程定位算法。
- 用户最新明确确认当前实车第一路编码器：A相/脉冲P33.7、B相/方向P33.6、与TC264共地。以这次实物确认绑定ENC2，不套用官方demo其他引脚；保留当前motor/servo/UART映射。counts/m和方向仍需标定。
- 当前不是Git仓库；源码备份在Debug_Records/Before_Algorithm_Update_20261020，按文件备份审查，不创建仓库、不虚构提交。
- 缺失的counts/m、车辆尺寸、转向/距离标定通过配置显式给出；未标定时不得声称速度、停车或净空已实车验收。
- 地址3始终是PWM百分比，不重新解释为m/s；新遥测/编码器配置有独立消息类型。

## Review Focus

- 旧固件、丢帧、过期或未标定轮速：禁止在反馈速度模式中继续动作。
- 障碍暂停或车停住时：泊车距离不得靠计时完成，错误方向不能被绝对距离掩盖。
- 未知参数/伪参数/默认值：实际生效配置必须明确，已有配置保持兼容。
- 推理/录像/写盘异常：先停车，尽量保存其余诊断与failure报告。
- 道闸关闭、单斑马线和历史录像：不误接管、不误计完成、不把旧轨迹当新动作结果。

## Task 1 Firmware and transport

**Files:** LowerComputer_TC264/src/User/car_link.{c,h}, tc264_usb_bench.c, bench_sources.mk; new car_odometry.{c,h}; UpperComputer_OrangePi/include/{serial_protocol,uart,drive_session,track_output}.hpp; new motion_control.hpp; lower host tests and upper serial/transport tests.

**Interfaces:**
- Encoder config frame: 10 bytes, head0x42/type4/len10, float32 counts_per_meter at3..6, options uint16 at7..8 (bit0 enable, bit1 invert), checksum9. Only while stopped. Zero counts/m means raw counts only/un-calibrated.
- Odometry frame: 32 bytes, head0x42/type9/len32; sampleSequence u32 at3; uptimeMs u32 at7; totalCounts i32 at11; speedMps f32 at15; distanceM f32 at19; appliedDuty i16 at23; status byte25 (bit0 raw available, bit1 calibrated, bit2 stale, bit3 overflow, bit4 config supported, bit5 inverted); command sequence26; countsPerMeter f32 at27; checksum31. Little endian.
- `icar_serial::Odometry` uses exact camelCase names above. `icar_serial::OdometrySnapshot { Odometry value; bool received; int64_t ageMs; }`.
- `DriveSession::configureEncoder(float countsPerMeter,int sign)`; `DriveSession::telemetry() const -> OdometrySnapshot`; `OutputController::telemetry() const` thread-safe.
- `MotionControlSettings::read(json motion)` fields: mode pwm_percent(default)/speed_mps; encoderCountsPerMeter=0; encoderSign=1; calibrated=false; feedbackTimeoutMs=150; algorithmUnitToMps=.02; maxSpeedMps=.45; kp=20; ki=10; feedforward=40; maxPwmPercent=20. JSON snake_case. Speed mode requires calibrated=true and counts/m>0. Algorithm demand is explicitly converted to m/s only in this mode; address3 still receives regulated duty.
- OutputController existing constructor gains optional final MotionControlSettings parameter, preserving old callers; publish() remains unchanged. Expose effective settings to main via read()/toJson(). Firmware boost must never exceed abs requested PWM; retain reversal zero wait and bounded slew.

- [x] Write and run failing host tests for low-demand reversal overshoot, odometry sign/zero/un-calibrated/stale/overflow, config rejection while moving, mixed feedback/odometry stream, and speed-mode stale feedback stop.
- [x] Implement pure C odometry core, hardware configuration for user-confirmed ENC2 P33.7/P33.6, 10ms sampling and telemetry. Preserve current working motor/servo/UART and watchdog/ACK. Default counts/m=0 raw-only until calibrated. Implement matching host parser and mutex-protected snapshot, optional bounded PI output.
- [x] Run C host tests and upper serial/transport tests; document exact build commands and remaining TC264 compiler limitations in task report.

## Task 2 Vision/config tuning

**Files:** param/param.hpp, track/standard/standard.{cpp,h}, include/competition_vision.hpp, competition_branch_routes.hpp; new competition_vision_settings.hpp and footprint helper if needed; tests/vision_tuning_tests.cpp, tests/entry_path_tests.cpp. Do not edit competition_controller.hpp, track_main.cpp, CMakeLists.txt or shared config JSON.

**Interfaces:** `Config.rowCutUp=20,rowCutBottom=170`, parsed and validated, actually used by Standard. `Config.competitionVision` type `competition::VisionSettings` reads competition.vision; `toJson()` exposes defaults. `Config.vehicleClearance` reads competition.vehicle_clearance; enabled=false until measured; enabled requires explicit positive dimensions and valid track_geometry. No changes to existing public observeGeometry/planTaskBranchRoutes signatures.

- [x] Write/run failing tests proving crop changes affect tracker, bay/exit tuning affects observations, and calibrated clearance rejects a centerline that fits but a configured vehicle does not.
- [x] Parameterize camera-dependent bay/exit/branch visual thresholds with current values as defaults, validate unknown nested keys/ranges; retain algorithm constants.
- [x] Add optional calibrated ground-plane vehicle footprint/clearance validation. Preserve legacy behavior while disabled; do not claim it checks clearance in that mode.
- [x] Run relevant OpenCV tests and report cases/commands. Root registers new target and edits shared JSON.

## Task 3 Runtime configuration and diagnostics

**Files:** track_main.cpp; new runtime_config.hpp/run_diagnostics.hpp if useful; tests/runtime_config_tests.cpp; test fixture/script for CLI failure finalization. Do not edit CMakeLists.txt, competition_controller.hpp, Config/geometry files, or transport files.

**Interfaces:** Task1 MotionControlSettings and OutputController::telemetry(); task2 Config fields. Root controller Observation adds `motionValid`, `motionAgeMs`, `distanceM`, `measuredSpeedMps`. Main fills vehicle-forward signed units (undo serial.motor_reverse from motor-oriented telemetry) only when received/calibrated/not-stale and age <= motion.feedbackTimeoutMs. `Settings::gate` / root GateSettings provides disabled interface.

- [x] Write/run failing behavior tests for --check-config/--dump-effective-config requiring no camera/serial/model runtime and runtime exception still writing buffered trace/summary.
- [x] Add config-only CLI paths before device/model construction, actual default expansion, inactive/unknown-key diagnostics. Construct/validate Standard geometry without opening camera if needed. Do not delete required legacy keys.
- [x] Catch runtime loop exceptions and finalize all available outputs after stopping; independent write failures must not suppress report/other artifacts. Startup errors with --report should produce a failure report when possible.
- [x] Read motion config, pass it to output, fill motion observations and trace/report metadata, report not-calibrated/readiness honestly. Root can finish integration if task1/2 interfaces land later.
- [x] Run CLI/replay/PTY checks without hardware; report evidence.

## Task 4 Task controller and gate placeholder (root)

**Files:** competition_controller.hpp; new competition_gate.hpp; competition_controller_tests.cpp; competition_gate_tests.cpp; config_competition_2026.json; CMakeLists.txt; tuning guide.

- [x] RED: gate enabled rejects; disabled unknown observation never requests motion or completes. Implement GateObservation/Decision/Settings as approved minimal placeholder.
- [x] RED: same crosswalk cannot double count, signal resume does not count again; explicit single_start_finish layout rejects unsupported ambiguity. Keep current one-line race semantics confirmed by user.
- [x] RED: configurable alignment acquire/retain/grace and branch gain/offset affect actual output; ineffective branch_servo_offset deprecated with actionable warning.
- [x] RED: distance-enabled parking remains until measured signed phase distance, faults on stale/invalid feedback or reverse movement, no progress from elapsed time alone; obstacle wait pauses timers but not physical odometry truth. Keep timed calibration fallback explicit and mark completion as maneuver sequence only.
- [x] GREEN: apply types/config, implement signed phase-distance transitions and bounded timeouts; separate maneuver-complete from verified-score report. Root owns exact controller fields and Settings::toJson().
- [x] Integrate shared config/CMake, execute fresh full YOLO-enabled and track-only builds, lower host tests, CLI/replay and independent whole-change review.

## Execution and review

- Back up files before mutation. Tasks1–3 have disjoint edit ownership; parallel execution is allowed by developer instruction and reduces latency. Root Task4 avoids their files until reports/integration.
- Each implementer writes RED/GREEN commands/results to an assigned report, no Git commits. Root builds file diffs against backup for independent spec/quality review.
- Missing physical calibration remains explicit; do not upload/deploy/flash or claim real-world success. Deliver modified source, passing offline evidence and one concise calibration guide.
