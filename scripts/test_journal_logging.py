"""Synthetic fixtures only; not experimental hardware evidence."""
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch
from types import SimpleNamespace

from scripts import capture_hardware_log as capture
from scripts.journal_report import compare_truth, generate, error_stats


class JournalLoggingTests(unittest.TestCase):
    def test_invalid_json_numbers(self):
        for raw in (b'{"x":NaN}', b'{"x":1e999}', b'bad\xff'):
            self.assertIsNone(capture.decode_line(raw)[1])

    def test_metrics_and_missing_truth(self):
        self.assertEqual(error_stats([0, 5])["rmse_m"], 5 / 2 ** 0.5)
        with tempfile.TemporaryDirectory() as folder:
            root = Path(folder)
            source = root / "packets.jsonl"
            packet = {"type": "telemetry", "timestamp_ms": 100,
                      "pose": {"x_m": 3, "y_m": 4}, "position_valid": True,
                      "position_fresh": True, "navigation": {"state": "<script>"}}
            source.write_text(json.dumps({"packet": packet}) + '\n{"bad":NaN}\n', encoding="utf-8")
            result = generate(source, root / "without")
            self.assertIsNone(result["ground_truth_comparison"])
            self.assertEqual(result["rejected_or_non_packet_lines"], 1)
            truth = root / "truth.csv"
            truth.write_text("timestamp_ms,x_m,y_m\n100,0,0\n200,0,0\n", encoding="utf-8")
            result = generate(source, root / "with", truth)
            self.assertEqual(result["ground_truth_comparison"]["metrics"]["rmse_m"], 5)
            self.assertEqual(result["ground_truth_comparison"]["unmatched_reference_rows"], 1)
            self.assertIn("&lt;script&gt;", (root / "with/preview.html").read_text(encoding="utf-8"))
            with self.assertRaises(FileExistsError):
                generate(source, root / "with")
            with self.assertRaises(ValueError):
                compare_truth([{"timestamp_ms": 2}, {"timestamp_ms": 1}], truth)
            result = compare_truth([{"timestamp_ms": 100, "position_valid": False}], truth)
            self.assertEqual(result["invalid_pose_pairs"], 1)
            self.assertIsNone(result["metrics"])

    def test_capture_keeps_split_lines_and_raw_bytes(self):
        class Device:
            def __enter__(self):
                self.chunks = iter([b'{"type":', b'"telemetry"}\n', b'bad\xff\n', b'partial'])
                return self
            def __exit__(self, *args):
                pass
            def flush(self):
                pass
            def readline(self):
                try:
                    return next(self.chunks)
                except StopIteration:
                    raise KeyboardInterrupt
        with tempfile.TemporaryDirectory() as folder:
            with patch.object(capture, "HARDWARE_LOGS", Path(folder)), patch("sys.argv", ["capture", "--port", "TEST"]), patch.dict("sys.modules", {"serial": SimpleNamespace(Serial=lambda *a, **kw: Device())}):
                self.assertEqual(capture.main(), 0)
            session = next(Path(folder).iterdir())
            self.assertEqual((session / "raw_serial.log").read_bytes(), b'{"type":"telemetry"}\nbad\xff\npartial')
            entries = [json.loads(line) for line in (session / "packets.jsonl").read_text().splitlines()]
            self.assertEqual(entries[0]["packet"]["type"], "telemetry")
            self.assertEqual(len(entries), 2)
            manifest = json.loads((session / "manifest.json").read_text())
            self.assertEqual(manifest["data_origin"], "unverified_serial")
            self.assertIn("packets.jsonl", manifest["sha256"])


if __name__ == "__main__":
    unittest.main()
