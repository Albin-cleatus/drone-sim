import unittest
from pathlib import Path
from tempfile import TemporaryDirectory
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

    def test_invalid_loiter_altitude(self):
        with TemporaryDirectory() as directory:
            path = Path(directory) / "trace.csv"
            for value in ("", "nan", "inf", "-inf", "invalid"):
                with self.subTest(value=value):
                    path.write_text(
                        f"mode,alt_rel_m,t_rel_s\nLOITER,{value},0\n",
                        encoding="utf-8",
                    )
                    with self.assertRaisesRegex(ValueError, "CSV record 2"):
                        summarize(path)

    def test_invalid_elapsed_time(self):
        with TemporaryDirectory() as directory:
            path = Path(directory) / "trace.csv"
            for mode in ("LOITER", "GUIDED"):
                for value in ("", "nan", "inf", "-inf", "invalid", "-0.1"):
                    with self.subTest(mode=mode, value=value):
                        path.write_text(
                            f"mode,alt_rel_m,t_rel_s\n{mode},5,{value}\n",
                            encoding="utf-8",
                        )
                        with self.assertRaisesRegex(ValueError, "Invalid elapsed time on CSV record 2"):
                            summarize(path)

    def test_no_loiter_samples(self):
        with TemporaryDirectory() as directory:
            path = Path(directory) / "trace.csv"
            path.write_text("mode,alt_rel_m,t_rel_s\nGUIDED,5,0\n", encoding="utf-8")
            result = summarize(path)
            self.assertEqual(result["samples"], 1)
            self.assertEqual(result["loiter_samples"], 0)
            for key in ("loiter_min_alt_m", "loiter_mean_alt_m", "loiter_max_alt_m"):
                self.assertIsNone(result[key])

    def test_elapsed_time_must_not_go_backwards(self):
        with TemporaryDirectory() as directory:
            path = Path(directory) / "trace.csv"
            header = "mode,alt_rel_m,t_rel_s\n"
            path.write_text(header + "GUIDED,3,1.250\nLOITER,3,1.250\nLOITER,3,1.251\n", encoding="utf-8")
            self.assertEqual(summarize(path)["samples"], 3)
            path.write_text(header + "GUIDED,3,1.250\nLOITER,3,1.249\n", encoding="utf-8")
            with self.assertRaisesRegex(ValueError, "Elapsed time went backwards on CSV record 3"):
                summarize(path)

    def test_malformed_rows_and_headers(self):
        invalid = ("mode,alt_rel_m,t_rel_s\n",
                   "mode,alt_rel_m,t_rel_s\nLOITER,5\n",
                   "mode,alt_rel_m,t_rel_s\nGUIDED,5,0,extra\n",
                   "mode,alt_rel_m,t_rel_s,mode\nGUIDED,5,0,LOITER\n")
        with TemporaryDirectory() as directory:
            path = Path(directory) / "trace.csv"
            for content in invalid:
                with self.subTest(content=content):
                    path.write_text(content, encoding="utf-8")
                    with self.assertRaises(ValueError):
                        summarize(path)
