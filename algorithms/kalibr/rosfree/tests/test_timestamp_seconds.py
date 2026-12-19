"""Frame selection (--bag-from-to, --bag-freq) uses seconds computed as the original Kalibr does.

The original readers compute ``stamp.secs + stamp.nsecs / 1.0e9``. ``ns / 1e9`` differs from it in
the last bit for about a quarter of all timestamps, which can move a frame across a selection
boundary (seen on a field recording: frame 1830 chosen instead of 1829).
"""
import importlib.util
import json
import sys
import tempfile
import types
import unittest
from pathlib import Path

COMMON = Path(__file__).resolve().parents[2] / "aslam_offline_calibration/kalibr/python/kalibr_common"
NS = 1_000_000_000


def load_readers():
    """kalibr_common's readers with the native modules (aslam_cv, sm) replaced by stubs."""
    sm = types.ModuleType("sm")
    sm.logWarn = lambda *args, **kwargs: None
    sm.DoubleTimestampCorrector = object
    acv = types.ModuleType("aslam_cv")
    acv.Time = lambda *args: args
    package = types.ModuleType("kalibr_common_under_test")
    package.__path__ = [str(COMMON)]
    saved = {name: sys.modules.get(name) for name in ("sm", "aslam_cv")}
    sys.modules.update(sm=sm, aslam_cv=acv, kalibr_common_under_test=package)
    try:
        modules = {}
        for name in ("DatasetSource", "ImageDatasetReader", "ImuDatasetReader"):
            spec = importlib.util.spec_from_file_location(f"kalibr_common_under_test.{name}", COMMON / f"{name}.py")
            module = importlib.util.module_from_spec(spec)
            sys.modules[spec.name] = module
            spec.loader.exec_module(module)
            modules[name] = module
        return modules
    finally:
        for name, module in saved.items():
            if module is None:
                sys.modules.pop(name, None)
            else:
                sys.modules[name] = module


def original_seconds(ns):
    secs, nsecs = divmod(ns, NS)
    return secs + nsecs / 1.0e9


class TimestampSecondsTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.modules = load_readers()
        cls.source = cls.modules["DatasetSource"]

    def test_seconds_equals_original_kalibr(self):
        stamp = 1730257678620673558  # ns / 1e9 = ...6734, secs + nsecs / 1e9 = ...6737
        self.assertNotEqual(stamp / 1e9, original_seconds(stamp))
        self.assertEqual(original_seconds(stamp), self.source.seconds(stamp))
        for ns in range(1730257678000000000, 1730257678000000000 + 5000 * 66_666_667, 66_666_667):
            self.assertEqual(original_seconds(ns), self.source.seconds(ns))

    def write_images(self, root, stamps):
        rows = [{"side": "left", "timestamp_ns": ns, "path": f"{i}.png"} for i, ns in enumerate(stamps)]
        (root / "timed-images.jsonl").write_text("".join(json.dumps(row) + "\n" for row in rows))

    def test_frame_selection_matches_original_at_a_boundary(self):
        # The window starts exactly at a frame in the original arithmetic (the subtraction of two
        # nearby doubles is exact, so bagstart + start of window gives that frame's time back).
        # With ns / 1e9 the frame lies just before the window and would be dropped.
        start = 1730257678000000000
        stamp = 1730257678620673558
        begin = original_seconds(stamp) - original_seconds(start)
        self.assertLess(stamp / 1e9 - start / 1e9, begin)
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            self.write_images(root, [start, start + 300_000_000, stamp, stamp + 300_000_000])
            reader = self.modules["ImageDatasetReader"].BagImageDatasetReader(
                str(root), "/stereo/left", bag_from_to=[begin, begin + 0.5])
            self.assertEqual([2, 3], list(reader.indices))

    def test_frequency_selection_matches_original(self):
        start = 1730257678000000000
        stamps = [start + k * 33_333_333 + (k * 7919) % 1000 for k in range(3000)]
        expected, last = [], -1.0
        for index, ns in enumerate(stamps):
            seconds = original_seconds(ns)
            if last < 0.0 or seconds - last >= 1.0 / 15:
                last = seconds
                expected.append(index)
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            self.write_images(root, stamps)
            reader = self.modules["ImageDatasetReader"].BagImageDatasetReader(
                str(root), "/stereo/left", bag_freq=15)
            self.assertEqual(expected, list(reader.indices))

    def test_imu_window_matches_original(self):
        start = 1730257678000000000
        stamp = 1730257678620673558
        begin = original_seconds(stamp) - original_seconds(start)
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            rows = [{"timestamp_ns": ns, "angular_velocity": [0, 0, 0], "linear_acceleration": [0, 0, 9.8]}
                    for ns in (start, stamp, stamp + 5_000_000)]
            (root / "imu.jsonl").write_text("".join(json.dumps(row) + "\n" for row in rows))
            reader = self.modules["ImuDatasetReader"].BagImuDatasetReader(
                str(root), "/imu", bag_from_to=[begin, begin + 0.5])
            self.assertEqual([1, 2], list(reader.indices))


if __name__ == "__main__":
    unittest.main()
