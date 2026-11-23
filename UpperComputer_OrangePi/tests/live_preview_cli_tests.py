"""Real runtime replay only: no camera, serial, models, or movement."""
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

BINARY = str(Path(sys.argv.pop(1)).resolve())
CONFIG = Path(sys.argv.pop(1)).resolve()


class LivePreviewCliTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory(prefix="icar-live-preview-")
        self.directory = Path(self.temp.name)
        self.config = self.directory / "config.json"
        settings = json.loads(CONFIG.read_text())
        settings["enAI"] = False
        settings["competition"] = {"enabled": False}
        self.config.write_text(json.dumps(settings))
        for number in range(16):
            (self.directory / f"frame_{number:02}.ppm").write_bytes(
                b"P6\n640 480\n255\n" + bytes([30 + number, 30, 30]) * 640 * 480)

    def tearDown(self):
        self.temp.cleanup()

    def run_cli(self, *options):
        return subprocess.run([BINARY, "--config", str(self.config), *options],
                              capture_output=True, text=True, timeout=20)

    def replay(self, *options):
        report = self.directory / "report.json"
        result = self.run_cli("--no-serial", "--video", str(self.directory / "frame_%02d.ppm"),
                              "--report", str(report), *options)
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
        summary = json.loads(report.read_text())
        self.assertEqual(summary["failure"], "")
        self.assertFalse(summary["serial_enabled"])
        self.assertEqual(summary["frames"], 16)
        return summary

    def test_help_exposes_live_preview_and_recording(self):
        result = self.run_cli("--help")
        self.assertEqual(result.returncode, 0)
        self.assertIn("--preview-jpeg", result.stdout)
        self.assertIn("--preview-record", result.stdout)

    def test_replay_publishes_complete_jpeg_and_bounded_recording(self):
        jpeg, recording = self.directory / "latest.jpg", self.directory / "recording"
        summary = self.replay("--preview-jpeg", str(jpeg), "--preview-record", str(recording))
        self.assertTrue(jpeg.exists(), "no live preview image published")
        self.assertEqual(jpeg.read_bytes()[:2], b"\xff\xd8")
        self.assertEqual(jpeg.read_bytes()[-2:], b"\xff\xd9")
        live = summary["live_preview"]
        self.assertEqual(live["jpeg_error"], "")
        self.assertGreater(live["published_frames"], 0)
        self.assertLessEqual(live["published_frames"], int(summary["elapsed_s"] * 5) + 1)
        metadata = json.loads((recording / "recording.json").read_text())
        self.assertEqual(metadata["status"], "saved")
        self.assertEqual(metadata["error"], "")
        self.assertGreater(metadata["frame_count"], 1)
        self.assertLess(metadata["frame_count"], summary["frames"])
        self.assertEqual(metadata["video_fps"], 10)
        self.assertAlmostEqual(metadata["playback_duration_s"], metadata["frame_count"] / 10)
        index = [json.loads(line) for line in (recording / "index.jsonl").read_text().splitlines()]
        self.assertEqual(len(index), metadata["frame_count"])
        self.assertEqual(index[0]["frame"], 1)
        self.assertAlmostEqual(metadata["duration_s"], index[-1]["time_s"] - index[0]["time_s"])
        for previous, current in zip(index, index[1:]):
            self.assertGreater(current["frame"], previous["frame"])
            self.assertGreaterEqual(current["time_s"] - previous["time_s"], .099)
        for name in ("camera_raw.avi", "camera_overlay.avi"):
            self.assertGreater((recording / name).stat().st_size, 100)
        self.assertEqual(list(self.directory.glob("latest.jpg.tmp-*")), [])

    def test_output_errors_disable_only_diagnostics_and_preserve_existing_directory(self):
        recording = self.directory / "existing"
        recording.mkdir()
        sentinel = recording / "recording.json"
        sentinel.write_text("keep existing evidence")
        summary = self.replay("--preview-jpeg", str(self.directory / "missing" / "latest.jpg"),
                              "--preview-record", str(recording))
        self.assertTrue(summary["live_preview"]["jpeg_error"])
        self.assertTrue(summary["live_preview"]["recording"]["error"])
        self.assertEqual(summary["live_preview"]["recording"]["status"], "error")
        self.assertEqual(sentinel.read_text(), "keep existing evidence")
        self.assertEqual(len(list(recording.iterdir())), 1)

    def test_config_check_creates_no_preview_or_recording_artifacts(self):
        jpeg, recording = self.directory / "latest.jpg", self.directory / "recording"
        result = self.run_cli("--check-config", "--preview-jpeg", str(jpeg),
                              "--preview-record", str(recording))
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
        self.assertFalse(jpeg.exists())
        self.assertFalse(recording.exists())


unittest.main()
