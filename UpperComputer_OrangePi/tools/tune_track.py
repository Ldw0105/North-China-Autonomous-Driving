#!/usr/bin/env python3
"""Create separate PWM tracking configs and summarize saved runs; never drives.

Standard library only. Does not open a camera/serial port or launch icar.
"""
import argparse
import csv
import json
import math
import statistics
from pathlib import Path


def read_json(path):
    return json.loads(Path(path).read_text(encoding="utf-8-sig"))


def bounded(value, name, low, high):
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError(f"{name} must be a number")
    if not math.isfinite(value) or not low <= value <= high:
        raise ValueError(f"{name} must be in [{low}, {high}]")
    return value


def make_config(args):
    source, destination = Path(args.base), Path(args.out)
    if source.resolve() == destination.resolve() or destination.exists():
        raise ValueError("Output must be a NEW file, separate from the base config")
    config = read_json(source)
    if config.get("motion", {}).get("mode", "pwm_percent") != "pwm_percent":
        raise ValueError("Use a pwm_percent base; this tool does not convert speed-loop settings")
    if config.get("elem_order") != [-1]:
        raise ValueError("This helper requires elem_order=[-1] (one ordinary tracking segment)")
    for key in ("speed_order", "aim_angle_p_order", "aim_angle_d_order", "aim_dis_n_order"):
        if not isinstance(config.get(key), list) or len(config[key]) != 1:
            raise ValueError(f"{key} must have exactly one entry")
    changes = (
        ("speedHigh", args.straight), ("steering_p", args.straight_p),
        ("steering_d", args.straight_d),
    )
    for key, value in changes:
        if value is not None:
            config[key] = value
    for key, value in (("speed_order", args.curve), ("aim_angle_p_order", args.p),
                       ("aim_angle_d_order", args.d), ("aim_dis_n_order", args.lookahead)):
        if value is not None:
            config[key] = [value]
    straight = bounded(config["speedHigh"], "speedHigh", 0, 70)
    curve = bounded(config["speed_order"][0], "speed_order[0]", 0, 70)
    if int(curve) != curve:
        raise ValueError("speed_order[0] must be an integer")
    config["speed_order"] = [int(curve)]
    for key in ("steering_p", "steering_d"):
        bounded(config[key], key, 0, 10)
    for key in ("aim_angle_p_order", "aim_angle_d_order"):
        bounded(config[key][0], key, 0, 10)
    bounded(config["aim_dis_n_order"][0], "aim_dis_n_order[0]", .05, 2)
    scale = bounded(config["serial"]["speed_scale"], "serial.speed_scale", .000001, 70)
    cap = bounded(max(straight, curve) * scale, "resulting PWM cap", .000001, 70)
    config["enAI"] = False
    config.setdefault("competition", {})["enabled"] = False
    config["serial"]["motion_enabled"] = False  # icar still requires explicit --drive
    config["serial"]["speed_limit_percent"] = cap
    # Encoder, camera, control rate, steering geometry and directions are inherited.
    # Exclusive creation also protects against a file appearing after the check.
    with destination.open("x", encoding="utf-8", newline="\n") as stream:
        json.dump(config, stream, ensure_ascii=False, indent=2, allow_nan=False)
        stream.write("\n")
    print(f"Created: {destination}")
    print(f"Straight / curve PWM after speed_scale: {straight * scale:g}% / {curve * scale:g}%")
    print(f"Cap: {cap:g}%; P/D straight: {config['steering_p']:g}/{config['steering_d']:g}; "
          f"curve: {config['aim_angle_p_order'][0]:g}/{config['aim_angle_d_order'][0]:g}")
    print(f"Lookahead: {config['aim_dis_n_order'][0]:g} (physical metres require camera calibration)")
    print("AI/competition disabled for this track-only config. No camera, serial or motor was opened.")
    print("Run icar --check-config first. Values are test candidates, not validated race settings.")


def number(row, key):
    try:
        value = float(row.get(key, ""))
        return value if math.isfinite(value) else None
    except (ValueError, TypeError):
        return None


def true(row, key):
    return str(row.get(key, "")).lower() in ("1", "true")


def report_run(args):
    path = Path(args.report)
    report = read_json(path)
    camera = report.get("camera_capture", {})
    control = report.get("control", {})
    print(f"Mode: {report.get('mode', '?')}; motion: {report.get('motion_mode', '?')}")
    print(f"Failure: {report.get('failure') or '(none reported)'}")
    print(f"Frames valid/total: {report.get('valid_frames', '?')}/{report.get('frames', '?')}")
    print(f"Processed FPS: {camera.get('processed_fps', report.get('fps', '?'))}; "
          f"output Hz: {control.get('output_hz_measured', '?')}")
    print(f"Max frame age ms: {camera.get('max_image_age_ms', '?')}; "
          f"max processing ms: {report.get('max_processing_ms', '?')}")
    print(f"Stop command acknowledged: {report.get('stop_confirmed', False)} "
          "(NOT a measurement of wheel standstill)")
    config = report.get("configuration", {}).get("effective_config", report.get("raw_input_config", {}))
    print("Gains/lookahead: " + json.dumps({key: config.get(key) for key in
          ("steering_p", "steering_d", "aim_angle_p_order", "aim_angle_d_order", "aim_dis_n_order")},
          ensure_ascii=False))
    trace = Path(args.trace) if args.trace else path.with_suffix(".csv")
    if not trace.is_file() and not args.trace and report.get("trace_file"):
        trace = Path(report["trace_file"])
    if not trace.is_file():
        if args.trace:
            raise ValueError(f"Trace not found: {trace}")
        print("No CSV found; pass --trace PATH for speed and steering statistics.")
        return
    with trace.open(encoding="utf-8-sig", newline="") as stream:
        rows = list(csv.DictReader(stream))
    valid = [row for row in rows if true(row, "valid")]
    limited = sum(true(row, "servo_at_limit") for row in valid)
    if valid:
        print(f"Steering at limit: {limited}/{len(valid)} valid frames ({100 * limited / len(valid):.1f}%)")
    gaps = [v for row in rows if (v := number(row, "capture_gap_ms")) is not None and v > 0]
    if gaps:
        print(f"Capture gap median/max: {statistics.median(gaps):.1f}/{max(gaps):.1f} ms")
    # The camera often reads the same encoder report repeatedly; count it once.
    samples, seen = [], set()
    for row in rows:
        if not true(row, "motion_valid"):
            continue
        speed, distance = number(row, "measured_speed_mps"), number(row, "distance_m")
        sequence, uptime = number(row, "encoder_sample_sequence"), number(row, "encoder_uptime_ms")
        if speed is None or sequence is None or uptime is None:
            continue
        key = (sequence, uptime)
        if key not in seen:
            seen.add(key)
            samples.append((speed, distance))
    if samples:
        speeds = [s[0] for s in samples]
        print(f"Vehicle-forward speed min/median/max: {min(speeds):.3f}/"
              f"{statistics.median(speeds):.3f}/{max(speeds):.3f} m/s ({len(samples)} unique encoder samples)")
        if samples[0][1] is not None and samples[-1][1] is not None:
            print(f"Recorded-window net displacement: {samples[-1][1] - samples[0][1]:.3f} m "
                  "(not braking distance, excludes motion after recording ends)")
    else:
        print("No valid sampled encoder speed in CSV; PWM percentage cannot establish road speed.")
    print("This trace ends with the perception loop; post-stop deceleration/standstill is not verified.")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest="command", required=True)
    make = commands.add_parser("make", help="Create a separate ordinary-track PWM config")
    make.add_argument("--base", required=True)
    make.add_argument("--out", required=True)
    make.add_argument("--straight", type=int, help="speedHigh demand; effective PWM includes speed_scale")
    make.add_argument("--curve", type=int, help="speed_order[0] demand")
    make.add_argument("--p", type=float, help="curve / non-straight proportional gain")
    make.add_argument("--d", type=float, help="curve / non-straight derivative gain")
    make.add_argument("--straight-p", type=float)
    make.add_argument("--straight-d", type=float)
    make.add_argument("--lookahead", type=float, help="ordinary aim_dis_n_order[0]")
    make.set_defaults(function=make_config)
    report = commands.add_parser("report", help="Read saved JSON/CSV only")
    report.add_argument("report")
    report.add_argument("--trace")
    report.set_defaults(function=report_run)
    args = parser.parse_args()
    try:
        args.function(args)
    except (OSError, ValueError, KeyError, TypeError) as error:
        parser.exit(2, f"[tune_track] {error}\n")


if __name__ == "__main__":
    main()
