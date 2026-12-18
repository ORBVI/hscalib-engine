import importlib.util
import importlib
import sys
import unittest
from pathlib import Path

try:
    import tomllib
except ModuleNotFoundError:  # Python 3.8-3.10
    tomllib = None


PYTHON_ROOT = Path(__file__).resolve().parents[1] / "python"
sys.path.insert(0, str(PYTHON_ROOT))


class PackageContractTest(unittest.TestCase):
    def test_rosfree_package_is_importable(self):
        self.assertIsNotNone(importlib.util.find_spec("kalibr_rosfree"))

    def test_dataset_module_is_importable(self):
        self.assertIsNotNone(importlib.util.find_spec("kalibr_rosfree.dataset"))

    def test_readers_module_is_importable(self):
        self.assertIsNotNone(importlib.util.find_spec("kalibr_rosfree.readers"))

    def test_entry_module_is_importable(self):
        self.assertIsNotNone(importlib.util.find_spec("kalibr_rosfree.entry"))

    def test_public_dataset_api_is_exported(self):
        package = importlib.import_module("kalibr_rosfree")
        self.assertTrue(hasattr(package, "PreparedDataset"))
        self.assertTrue(hasattr(package, "DatasetContractError"))
        self.assertTrue(hasattr(package, "DirectoryImageDatasetReader"))
        self.assertTrue(hasattr(package, "CsvImuDatasetReader"))

    def test_wheel_exposes_rosfree_calibration_command(self):
        pyproject = Path(__file__).resolve().parents[1] / "pyproject.toml"
        source = pyproject.read_text(encoding="utf-8")
        if tomllib is None:
            self.assertIn(
                'kalibr_calibrate_imu_camera_rosfree = "kalibr_rosfree.entry:main"',
                source,
            )
        else:
            metadata = tomllib.loads(source)
            self.assertEqual(
                "kalibr_rosfree.entry:main",
                metadata["project"]["scripts"][
                    "kalibr_calibrate_imu_camera_rosfree"
                ],
            )

    def test_wheel_supports_native_builder_python_version(self):
        pyproject = Path(__file__).resolve().parents[1] / "pyproject.toml"
        self.assertIn('requires-python = ">=3.8"', pyproject.read_text(encoding="utf-8"))


if __name__ == "__main__":
    unittest.main()
