import unittest
from pathlib import Path
from tools.summarize_telemetry import summarize

ROOT = Path(__file__).resolve().parents[1]


class TelemetryTests(unittest.TestCase):
    def test_recorded_loiter_regression(self):
        before = summarize(ROOT / "logs/telemetry_20261009_041704.csv")
        after = summarize(ROOT / "logs/verify_loiter.csv")
        self.assertGreater(before["loiter_samples"], 0)
        self.assertGreater(after["loiter_samples"], 0)
        self.assertLess(before["loiter_min_alt_m"], 1)
        self.assertGreater(after["loiter_min_alt_m"], 4.5)
        self.assertLess(after["loiter_max_alt_m"], 5.5)
