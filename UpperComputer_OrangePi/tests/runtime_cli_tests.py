"""No devices: real entry point, generated image replay, temporary artifacts only."""
import json
import os
from pathlib import Path
import pty
import select
import struct
import subprocess
import sys
import tempfile
import threading
import unittest

BINARY = str(Path(sys.argv.pop(1)).resolve())
CONFIG = Path(sys.argv.pop(1)).resolve()


class RuntimeCliTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory(prefix="icar-runtime-cli-")
        self.directory = Path(self.temp.name)
        self.config = self.directory / "config.json"
        self.settings = json.loads(CONFIG.read_text())
        self.settings["competition"] = {"enabled": True}
        self.settings["enAI"] = True
        self.settings["model"] = "/nonexistent/model.onnx"
        self.config.write_text(json.dumps(self.settings))

    def tearDown(self):
        self.temp.cleanup()

    def run_cli(self, *options):
        return subprocess.run([BINARY, "--config", str(self.config), *options],
                              text=True, capture_output=True, timeout=20)

    # Opening a detector, camera, or serial before either flag makes this fail.
    def test_config_check_needs_no_model_camera_or_serial(self):
        result = self.run_cli("--check-config", "--camera", "/nonexistent/camera")
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)

    def test_high_fps_camera_and_control_settings_are_effective(self):
        self.settings["camera"].update(fps=120, buffers=2)
        self.settings["control"] = {"output_hz": 50, "steering_reference_fps": 15}
        self.config.write_text(json.dumps(self.settings))
        dump = self.directory / "effective.json"
        result = self.run_cli("--dump-effective-config", str(dump))
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
        effective = json.loads(dump.read_text())
        self.assertEqual(effective["camera"]["buffers"], 2)
        self.assertEqual(effective["control"]["output_hz"], 50)
        self.assertEqual(effective["control"]["steering_reference_fps"], 15)

    def test_control_rate_and_capture_buffers_are_bounded(self):
        for control, camera in [({"output_hz": 0}, {}), ({"output_hz": 101}, {}),
                                ({"steering_reference_fps": -1}, {}), ({}, {"buffers": 0}),
                                ({}, {"buffers": 8})]:
            with self.subTest(control=control, camera=camera):
                self.settings["control"] = control
                self.settings["camera"].update(buffers=2)
                self.settings["camera"].update(camera)
                self.config.write_text(json.dumps(self.settings))
                result = self.run_cli("--check-config")
                self.assertNotEqual(result.returncode, 0)

    def test_dump_expands_defaults_and_rejects_unknown_nested_keys(self):
        dump = self.directory / "effective.json"
        result = self.run_cli("--dump-effective-config", str(dump))
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
        effective = json.loads(dump.read_text())
        self.assertEqual(effective["motion"]["feedback_timeout_ms"], 150)
        self.assertEqual(effective["camera"]["width"], 640)
        self.settings["camera"]["fpps"] = 12
        self.config.write_text(json.dumps(self.settings))
        result = self.run_cli("--check-config")
        self.assertNotEqual(result.returncode, 0)
        self.assertIn("camera.fpps", result.stdout + result.stderr)

    def test_startup_failure_still_writes_report(self):
        report = self.directory / "report.json"
        result = self.run_cli("--no-serial", "--video", "/nonexistent/video.avi", "--report", str(report))
        self.assertNotEqual(result.returncode, 0)
        self.assertTrue(report.exists(), result.stdout + result.stderr)
        summary = json.loads(report.read_text())
        self.assertTrue(summary["failure"])
        self.assertFalse(summary["stop_confirmed"])

    def test_speed_pi_cannot_exceed_serial_pwm_cap(self):
        self.settings["motion"] = {"mode": "speed_mps", "calibrated": True,
                                   "encoder_counts_per_meter": 1000, "max_pwm_percent": 20}
        self.settings["serial"]["speed_limit_percent"] = 10
        self.config.write_text(json.dumps(self.settings))
        report = self.directory / "invalid-motion-report.json"
        result = self.run_cli("--check-config", "--report", str(report))
        self.assertNotEqual(result.returncode, 0)
        summary = json.loads(report.read_text())
        self.assertIn("motion.max_pwm_percent", summary["failure"])
        self.assertIn("serial.speed_limit_percent", summary["failure"])

    def test_report_uses_effective_nondefault_alignment_settings(self):
        self.settings["competition"] = {
            "enabled": True,
            "alignment": {"handover_grace_ms": 275, "acquire_servo_delta": 110,
                          "retain_servo_delta": 210},
            "parking": {"entrance_handover_ms": 450}}
        self.config.write_text(json.dumps(self.settings))
        report = self.directory / "alignment-report.json"
        result = self.run_cli("--check-config", "--report", str(report))
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
        summary = json.loads(report.read_text())
        self.assertTrue("competition" in summary, "competition report metadata absent")
        self.assertEqual(summary["competition"]["entry_handover_timeout_ms"], 725)
        self.assertEqual(summary["competition"]["entry_servo_agreement_acquire_retain"], [110, 210])

    def test_legacy_branch_servo_offset_is_accepted_but_not_effective(self):
        self.settings["competition"]["branch_servo_offset"] = 350
        self.config.write_text(json.dumps(self.settings))
        dump, report = self.directory / "effective.json", self.directory / "report.json"
        result = self.run_cli("--check-config", "--dump-effective-config", str(dump), "--report", str(report))
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
        effective = json.loads(dump.read_text())
        self.assertFalse("branch_servo_offset" in effective["competition"],
                         "deprecated branch_servo_offset must not appear as effective control")
        checked = json.loads(report.read_text())["configuration"]
        self.assertTrue(any(item.startswith("competition.branch_servo_offset ") and "deprecated" in item
                            for item in checked["inactive_keys"]))

    # A late frame error used to lose traceRows and all detailed summary fields.
    def test_frame_exception_preserves_trace_and_recording_despite_other_write_failure(self):
        self.settings["enAI"] = False
        self.settings["competition"] = {"enabled": False}
        self.config.write_text(json.dumps(self.settings))
        # Portable OpenCV CAP_IMAGES fixture; no codecs or Python cv2 dependency.
        for index in range(2):
            image = self.directory / f"frame_{index:02}.ppm"
            image.write_bytes(b"P6\n320 240\n255\n" + bytes([30, 30, 30]) * 320 * 240)
        trace, report = self.directory / "trace.csv", self.directory / "report.json"
        result = self.run_cli("--no-serial", "--video", str(self.directory / "frame_%02d.ppm"),
                              "--trace", str(trace), "--report", str(report),
                              "--snapshot", str(self.directory / "missing" / "snapshot.jpg"),
                              "--detections-trace", str(self.directory / "missing" / "detections.jsonl"),
                              "--record-camera", str(self.directory / "recording"))
        self.assertNotEqual(result.returncode, 0)
        self.assertTrue(report.exists(), result.stdout + result.stderr)
        summary = json.loads(report.read_text())
        self.assertIn("Snapshot", summary["failure"])
        self.assertEqual(summary["frames"], 1)
        self.assertEqual(len(trace.read_text().splitlines()), 2)
        self.assertEqual(summary["camera_recording"]["status"], "empty")
        self.assertEqual(summary["diagnostic_errors"][0]["artifact"], "detections_trace")

    def test_frame_exception_acknowledges_stop_on_virtual_serial_before_report(self):
        self.run_frame_exception_on_virtual_serial()

    def test_raw_uncalibrated_encoder_counts_survive_frame_exception(self):
        self.run_frame_exception_on_virtual_serial(raw_only=True)

    def run_frame_exception_on_virtual_serial(self, raw_only=False):
        self.settings["enAI"] = False
        self.settings["competition"] = {"enabled": False}
        master, slave = pty.openpty()
        self.settings["serial"]["device"] = os.ttyname(slave)
        self.config.write_text(json.dumps(self.settings))
        (self.directory / "frame_00.ppm").write_bytes(
            b"P6\n320 240\n255\n" + bytes([30, 30, 30]) * 320 * 240)
        done, commands, errors = threading.Event(), [], []

        def virtual_firmware():
            buffer, sequence = bytearray(), 0
            try:
                while not done.is_set():
                    if not select.select([master], [], [], .05)[0]:
                        continue
                    buffer.extend(os.read(master, 4096))
                    while len(buffer) >= 10:
                        if buffer[0] != 0x42 or buffer[2] != 10:
                            del buffer[0]
                            continue
                        frame, buffer = buffer[:10], buffer[10:]
                        if sum(frame[:9]) & 255 != frame[9]:
                            continue
                        demand, servo = struct.unpack_from("<fH", frame, 3)
                        commands.append((frame[1], demand, servo))
                        sequence = (sequence + 1) & 255
                        status = 0x45 if frame[1] == 1 else 0x41 if servo else 0x44
                        feedback = bytearray([0x42, 8, 16])
                        feedback.extend(struct.pack("<ffHBB", demand, 0, servo or 830, status, sequence))
                        feedback.append(sum(feedback) & 255)
                        if raw_only:
                            # Independent wire fixture: raw count + config supported,
                            # no counts/m calibration and therefore no valid m/s.
                            odometry = bytearray([0x42, 9, 32])
                            odometry.extend(struct.pack("<IIiffhBBf", 77, 1234, 12345,
                                                        0., 0., -125, 0x11, sequence, 0.))
                            odometry.append(sum(odometry) & 255)
                            os.write(master, odometry)
                        os.write(master, feedback)
            except OSError as error:
                if not done.is_set():
                    errors.append(str(error))

        worker = threading.Thread(target=virtual_firmware)
        worker.start()
        report, trace = self.directory / "pty-report.json", self.directory / "pty-trace.csv"
        try:
            result = self.run_cli("--video", str(self.directory / "frame_%02d.ppm"),
                                  "--report", str(report), "--trace", str(trace),
                                  "--snapshot", str(self.directory / "missing" / "snapshot.jpg"))
        finally:
            done.set()
            worker.join(2)
            os.close(slave)
            os.close(master)
        self.assertFalse(errors)
        self.assertNotEqual(result.returncode, 0)
        self.assertTrue(report.exists(), result.stdout + result.stderr)
        summary = json.loads(report.read_text())
        self.assertIn("Snapshot", summary["failure"])
        self.assertTrue(summary["stop_confirmed"])
        self.assertGreaterEqual(summary["acks"], 2)
        self.assertEqual(summary["frames"], 1)
        self.assertEqual(len(trace.read_text().splitlines()), 2)
        self.assertTrue(any(kind == 3 and servo == 0 for kind, _, servo in commands))
        self.assertTrue(all(demand == 0 for _, demand, _ in commands))
        if raw_only:
            motion = summary["motion"]
            self.assertIn("raw_available", motion)
            self.assertTrue(motion["raw_available"])
            self.assertEqual(motion["encoder_total_counts"], 12345)
            self.assertEqual(motion["encoder_sample_sequence"], 77)
            self.assertEqual(motion["encoder_uptime_ms"], 1234)
            # Reported sample -125 means -1.25 motor-oriented percent. Every
            # command sent by the real app is independently verified zero.
            self.assertEqual(motion["applied_pwm_percent_motor"], -1.25)
            self.assertFalse(motion["settings"]["calibrated"])
            self.assertFalse(motion["feedback_ready"])
            self.assertIsNone(motion["measured_speed_mps"])
            self.assertIsNone(motion["distance_m"])


unittest.main()
