import json
import math
import unittest
from pathlib import Path
from unittest.mock import patch
from dashboard.calibration import ROOT, calculate, simulate, summarize, validate_command


class CalibrationTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.config = json.loads((ROOT / "config/navigation.json").read_text())

    def test_reference_and_triangle(self):
        result = calculate(self.config, {"angle_deg": 90, "speed_mps": .15})
        self.assertEqual(result["right_pulses"], 2646)
        self.assertAlmostEqual(result["duration_s"], 2.699115, places=5)
        self.assertEqual(calculate(self.config, {"angle_deg": 360})["right_pulses"], 10583)
        self.assertEqual(calculate(self.config, {"angle_deg": 1})["cruise_s"], 0)

    def test_complete_shared_controller_simulation(self):
        for left, right in [(-.329867229, .329867229), (0, .4), (.25, .25), (-1.319469, 1.319469)]:
            result = simulate({"left_m": left, "right_m": right, "speed_mps": .05})
            self.assertEqual(result["mode"], "simulation")
            self.assertEqual(result["state"], 4)
            self.assertAlmostEqual(result["samples"][-1][1], left, delta=.0011)
            self.assertAlmostEqual(result["samples"][-1][2], right, delta=.0011)

    def test_invalid_boundary(self):
        for value in [math.nan, math.inf, True, "0.1", 10]:
            with self.assertRaises(ValueError):
                validate_command({"type": "calibration.move", "left_m": value, "right_m": 0, "speed_mps": .05})
        with self.assertRaises(ValueError):
            validate_command({"type": "calibration.arm", "confirmed": "true"})
        with self.assertRaises(ValueError):
            calculate(self.config, {"angle_deg": "bad"})

    def test_independent_measurements(self):
        result = calculate(self.config, {"external_angle_deg": 87, "measured_left_m": -.329867229,
                                         "measured_right_m": .329867229, "external_distance_m": .98,
                                         "wheel_revolutions": 1/(math.pi*.127)})
        self.assertTrue(result["track_valid"])
        self.assertAlmostEqual(result["recommended_track_m"], .434482759, places=6)
        self.assertAlmostEqual(result["recommended_diameter_m"], .12446, places=6)
        self.assertFalse(calculate(self.config, {"external_angle_deg": 0})["track_valid"])

    def test_batch_statistics_do_not_use_simulation_as_external_evidence(self):
        records = [{"mode": "hardware", "state": "COMPLETE", "external_angle_deg": angle,
                    "request": {"angle_deg": 90}, "config": self.config,
                    "measured_left_m": -.329867229, "measured_right_m": .329867229,
                    "payload_kg": 0, "surface": "tile"} for angle in [89, 90, 91]]
        result = summarize(records + [{"mode": "simulation"}])
        self.assertEqual(result["valid_external_hardware_runs"], 3)
        self.assertEqual(result["mean_signed_error_deg"], 0)
        self.assertAlmostEqual(result["robust_track_m"], .42, places=6)
        records[0]["payload_kg"] = 10
        self.assertIsNone(summarize(records)["robust_track_m"])

    def test_full_geometry_validation_is_atomic(self):
        command = validate_command({"type": "geometry.replace", "geometry": self.config["geometry"]})
        self.assertEqual(command["geometry"]["drive_track_width_m"], .42)
        invalid = {**self.config["geometry"], "left_effective_diameter_m": -1}
        with self.assertRaises(ValueError):
            validate_command({"type": "geometry.replace", "geometry": invalid})

    def test_calibration_is_a_separate_page_and_hardware_is_gated(self):
        from dashboard import main
        from fastapi import HTTPException
        response = main.calibration_page()
        self.assertEqual(Path(response.path).name, "calibration.html")
        self.assertNotIn('href="/calibration"', (ROOT / "dashboard/static/index.html").read_text())
        with patch.object(main.station, "mode", "simulation"), patch.object(main.station.bridge, "send") as send:
            with self.assertRaises(HTTPException):
                main.control({"type": "calibration.arm", "confirmed": True})
            send.assert_not_called()


if __name__ == "__main__":
    unittest.main()
