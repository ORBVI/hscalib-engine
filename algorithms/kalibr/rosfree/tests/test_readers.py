import importlib
import sys
import tempfile
import unittest
from pathlib import Path


PYTHON_ROOT = Path(__file__).resolve().parents[1] / "python"
sys.path.insert(0, str(PYTHON_ROOT))

from kalibr_rosfree.dataset import PreparedDataset
from test_dataset import make_dataset


readers = importlib.import_module("kalibr_rosfree.readers")


class ReaderAdapterTest(unittest.TestCase):
    def setUp(self):
        self.temporary = tempfile.TemporaryDirectory()
        self.root = Path(self.temporary.name)
        make_dataset(self.root)
        self.dataset = PreparedDataset.open(self.root)

    def tearDown(self):
        self.temporary.cleanup()

    def test_image_reader_preserves_nanosecond_order(self):
        self.assertTrue(hasattr(readers, "DirectoryImageDatasetReader"))
        reader = readers.DirectoryImageDatasetReader(
            self.dataset,
            "front_right_left",
            time_factory=lambda timestamp_ns: ("time", timestamp_ns),
            image_loader=lambda path: path.read_bytes(),
        )

        samples = tuple(reader.readDataset())

        self.assertEqual("front_right_left", reader.stream_id)
        self.assertFalse(hasattr(reader, "topic"))
        self.assertEqual(2, reader.numImages())
        self.assertEqual(("time", 1000000000), samples[0][0])
        self.assertTrue(samples[0][1].startswith(b"P5\n"))

    def test_imu_reader_returns_kalibr_ordered_vectors(self):
        self.assertTrue(hasattr(readers, "CsvImuDatasetReader"))
        reader = readers.CsvImuDatasetReader(
            self.dataset,
            time_factory=lambda timestamp_ns: ("time", timestamp_ns),
            vector_factory=tuple,
        )

        samples = tuple(reader)

        self.assertEqual("imu_stream", reader.stream_id)
        self.assertFalse(hasattr(reader, "topic"))
        self.assertEqual(2, reader.numMessages())
        self.assertEqual(("time", 995000000), samples[0][0])
        self.assertEqual((0.1, 0.2, 0.3), samples[0][1])
        self.assertEqual((1.0, 2.0, 3.0), samples[0][2])

    def test_default_time_point_keeps_exact_nanoseconds(self):
        self.assertTrue(hasattr(readers, "TimePoint"))
        point = readers.TimePoint.from_nanoseconds(1719292945287544958)

        self.assertEqual(1719292945287544958, point.nanoseconds)
        self.assertEqual(1719292945, point.seconds)
        self.assertEqual(287544958, point.subsecond_nanoseconds)


if __name__ == "__main__":
    unittest.main()
