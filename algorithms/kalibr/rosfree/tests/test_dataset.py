import csv
import json
import math
import sys
import tempfile
import unittest
from pathlib import Path


PYTHON_ROOT = Path(__file__).resolve().parents[1] / "python"
sys.path.insert(0, str(PYTHON_ROOT))

from kalibr_rosfree.dataset import DatasetContractError, PreparedDataset


CAMERAS = (
    ("front_right_left", "front", 3, "front-right", "left"),
    ("front_right_right", "right", 2, "front-right", "right"),
    ("right_rear_left", "right", 2, "right-rear", "left"),
    ("right_rear_right", "rear", 4, "right-rear", "right"),
    ("rear_left_left", "rear", 4, "rear-left", "left"),
    ("rear_left_right", "left", 5, "rear-left", "right"),
    ("left_front_left", "left", 5, "left-front", "left"),
    ("left_front_right", "front", 3, "left-front", "right"),
)


def _write_pgm(path: Path) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_bytes(b"P5\n2 2\n255\n\x00\x01\x02\x03")


def make_dataset(root: Path, cameras=CAMERAS) -> None:
    camera_entries = []
    for name, role, hardware_id, pair, side in cameras:
        frame_dir = Path("frames") / name
        camera_entries.append(
            {
                "name": name,
                "physical_role": role,
                "hardware_id": hardware_id,
                "pair": pair,
                "side": side,
                "resolution": [2, 2],
                "frame_dir": frame_dir.as_posix(),
            }
        )
        _write_pgm(root / frame_dir / "1000000000.pgm")
        _write_pgm(root / frame_dir / "1050000000.pgm")

    manifest = {
        "schema_version": "orbvi-kalibr-rosfree-dataset-v1",
        "dataset_id": "fixture",
        "state": "completed",
        "timestamp_unit": "nanosecond",
        "timestamp_domain": "realtime",
        "frame_groups": 2,
        "camera_streams": camera_entries,
        "imu_stream": {
            "stream_id": "imu_stream",
            "payload_layout": "orbvi.protocol.v1.TimedImuSample:v1",
            "path": "imu.csv",
        },
    }
    (root / "manifest.json").write_text(json.dumps(manifest), encoding="utf-8")
    with (root / "imu.csv").open("w", encoding="utf-8", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(
            [
                "timestamp_ns",
                "sequence",
                "angular_velocity_x",
                "angular_velocity_y",
                "angular_velocity_z",
                "linear_acceleration_x",
                "linear_acceleration_y",
                "linear_acceleration_z",
            ]
        )
        writer.writerow([995000000, 1, 0.1, 0.2, 0.3, 1.0, 2.0, 3.0])
        writer.writerow([1000000000, 2, 0.4, 0.5, 0.6, 4.0, 5.0, 6.0])


class PreparedDatasetTest(unittest.TestCase):
    def setUp(self):
        self.temporary = tempfile.TemporaryDirectory()
        self.root = Path(self.temporary.name)
        make_dataset(self.root)

    def tearDown(self):
        self.temporary.cleanup()

    def test_loads_complete_eight_camera_and_imu_dataset(self):
        dataset = PreparedDataset.open(self.root)

        self.assertEqual("fixture", dataset.dataset_id)
        self.assertEqual(8, len(dataset.cameras))
        self.assertEqual((3, 2, 4, 5), dataset.hardware_ids)
        self.assertEqual(2, dataset.frame_group_count)
        self.assertEqual(2, dataset.imu_sample_count)
        self.assertEqual("imu_stream", dataset.imu_stream_id)

        images = tuple(dataset.image_samples("front_right_left"))
        self.assertEqual([1000000000, 1050000000], [item.timestamp_ns for item in images])
        self.assertTrue(all(item.path.is_file() for item in images))

        imu = tuple(dataset.imu_samples())
        self.assertEqual([1, 2], [item.sequence for item in imu])
        self.assertEqual((0.4, 0.5, 0.6), imu[1].angular_velocity_rad_s)
        self.assertEqual((4.0, 5.0, 6.0), imu[1].linear_acceleration_m_s2)

    def test_loads_one_complete_virtual_stereo_pair(self):
        pair_root = self.root / "front-right"
        pair_root.mkdir()
        make_dataset(pair_root, CAMERAS[:2])

        dataset = PreparedDataset.open(pair_root)

        self.assertEqual(2, len(dataset.cameras))
        self.assertEqual(
            ("left", "right"), tuple(camera.side for camera in dataset.cameras)
        )
        self.assertEqual(
            ("front-right", "front-right"),
            tuple(camera.pair for camera in dataset.cameras),
        )
        self.assertEqual(2, dataset.frame_group_count)

    def test_rejects_ros_topic_fields_recursively(self):
        manifest_path = self.root / "manifest.json"
        manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
        manifest["imu_stream"]["source_topic"] = "/timesync/imu/data"
        manifest_path.write_text(json.dumps(manifest), encoding="utf-8")

        with self.assertRaisesRegex(DatasetContractError, "ros_field_forbidden"):
            PreparedDataset.open(self.root)

    def test_rejects_incomplete_virtual_camera_groups(self):
        (self.root / "frames" / CAMERAS[-1][0] / "1050000000.pgm").unlink()

        with self.assertRaisesRegex(DatasetContractError, "camera_frame_groups_incomplete"):
            PreparedDataset.open(self.root)

    def test_rejects_non_monotonic_imu_timestamps(self):
        with (self.root / "imu.csv").open(encoding="utf-8") as stream:
            rows = list(csv.reader(stream))
        rows[2][0] = rows[1][0]
        with (self.root / "imu.csv").open("w", encoding="utf-8", newline="") as stream:
            csv.writer(stream).writerows(rows)

        with self.assertRaisesRegex(DatasetContractError, "imu_timestamp_not_monotonic"):
            PreparedDataset.open(self.root)

    def test_rejects_non_finite_imu_values(self):
        with (self.root / "imu.csv").open(encoding="utf-8") as stream:
            rows = list(csv.reader(stream))
        rows[2][4] = str(math.nan)
        with (self.root / "imu.csv").open("w", encoding="utf-8", newline="") as stream:
            csv.writer(stream).writerows(rows)

        with self.assertRaisesRegex(DatasetContractError, "imu_value_not_finite"):
            PreparedDataset.open(self.root)

    def test_rejects_paths_that_escape_dataset_root(self):
        manifest_path = self.root / "manifest.json"
        manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
        manifest["imu_stream"]["path"] = "../imu.csv"
        manifest_path.write_text(json.dumps(manifest), encoding="utf-8")

        with self.assertRaisesRegex(DatasetContractError, "dataset_path_unsafe"):
            PreparedDataset.open(self.root)


if __name__ == "__main__":
    unittest.main()
