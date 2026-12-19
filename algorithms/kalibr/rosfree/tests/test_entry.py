import importlib
import json
import sys
import tempfile
import unittest
from pathlib import Path


PYTHON_ROOT = Path(__file__).resolve().parents[1] / "python"
sys.path.insert(0, str(PYTHON_ROOT))

from test_dataset import make_dataset


entry = importlib.import_module("kalibr_rosfree.entry")


class FakeRuntime:
    def __init__(self):
        self.calls = []

    def calibrate(self, dataset, image_readers, imu_reader, options):
        self.calls.append((dataset, image_readers, imu_reader, options))
        camchain = options.output_root / "camchain-imucam.yaml"
        report = options.output_root / "results-imucam.txt"
        camchain.write_text("cam0: {}\n", encoding="utf-8")
        report.write_text("ok\n", encoding="utf-8")
        return {"camchain": camchain, "report": report}


class EntryPointTest(unittest.TestCase):
    def setUp(self):
        self.temporary = tempfile.TemporaryDirectory()
        self.root = Path(self.temporary.name)
        self.dataset_root = self.root / "dataset"
        self.dataset_root.mkdir()
        make_dataset(self.dataset_root)
        self.config_root = self.root / "config"
        self.config_root.mkdir()
        for name in ("camchain.yaml", "imu.yaml", "target.yaml"):
            (self.config_root / name).write_text("fixture: true\n", encoding="utf-8")

    def tearDown(self):
        self.temporary.cleanup()

    def test_parser_accepts_directory_dataset_without_bag_or_topic(self):
        self.assertTrue(hasattr(entry, "parse_args"))
        options = entry.parse_args(
            [
                "--dataset",
                str(self.dataset_root),
                "--cams",
                str(self.config_root / "camchain.yaml"),
                "--imu",
                str(self.config_root / "imu.yaml"),
                "--target",
                str(self.config_root / "target.yaml"),
                "--output",
                str(self.root / "result"),
                "--max-iter",
                "12",
                "--fixed-time-offset",
                "0.04",
            ]
        )

        self.assertEqual(self.dataset_root, options.dataset_root)
        self.assertEqual(12, options.max_iterations)
        self.assertEqual(0.04, options.fixed_time_offset_sec)
        self.assertFalse(hasattr(options, "bag"))
        self.assertFalse(hasattr(options, "topic"))

    def test_run_injects_eight_image_readers_and_one_imu_reader(self):
        self.assertTrue(hasattr(entry, "run_calibration"))
        options = entry.CalibrationRunOptions(
            dataset_root=self.dataset_root,
            camchain_path=self.config_root / "camchain.yaml",
            imu_path=self.config_root / "imu.yaml",
            target_path=self.config_root / "target.yaml",
            output_root=self.root / "result",
        )
        runtime = FakeRuntime()

        result = entry.run_calibration(options, runtime=runtime)

        self.assertEqual(1, len(runtime.calls))
        dataset, image_readers, imu_reader, passed_options = runtime.calls[0]
        self.assertEqual(8, len(image_readers))
        self.assertEqual("imu_stream", imu_reader.stream_id)
        self.assertIs(options, passed_options)
        self.assertEqual("completed", result.state)
        self.assertTrue(result.run_report_path.is_file())
        report = json.loads(result.run_report_path.read_text(encoding="utf-8"))
        self.assertEqual("completed", report["state"])
        self.assertFalse(report["installed"])

    def test_output_cannot_overlap_immutable_source_dataset(self):
        self.assertTrue(hasattr(entry, "run_calibration"))
        options = entry.CalibrationRunOptions(
            dataset_root=self.dataset_root,
            camchain_path=self.config_root / "camchain.yaml",
            imu_path=self.config_root / "imu.yaml",
            target_path=self.config_root / "target.yaml",
            output_root=self.dataset_root / "result",
        )

        with self.assertRaisesRegex(entry.CalibrationRunError, "output_overlaps_dataset"):
            entry.run_calibration(options, runtime=FakeRuntime())


if __name__ == "__main__":
    unittest.main()
