import ast
import unittest
from pathlib import Path


REPO_ROOT = Path(__file__).resolve().parents[2]
ICC_SENSORS = REPO_ROOT / "aslam_offline_calibration/kalibr/python/kalibr_imu_camera_calibration/IccSensors.py"
COMMON_INIT = REPO_ROOT / "aslam_offline_calibration/kalibr/python/kalibr_common/__init__.py"
CONFIG_READER = REPO_ROOT / "aslam_offline_calibration/kalibr/python/kalibr_common/ConfigReader.py"
CV_BACKEND_INIT = REPO_ROOT / "aslam_cv/aslam_cv_backend_python/python/aslam_cv_backend/__init__.py"
INCREMENTAL_INIT = REPO_ROOT / "aslam_incremental_calibration/incremental_calibration_python/src/incremental_calibration/__init__.py"


def class_method_arguments(path: Path, class_name: str, method_name: str):
    tree = ast.parse(path.read_text(encoding="utf-8"))
    for node in tree.body:
        if isinstance(node, ast.ClassDef) and node.name == class_name:
            for item in node.body:
                if isinstance(item, ast.FunctionDef) and item.name == method_name:
                    return [argument.arg for argument in item.args.args]
    return []


class NumericalCoreSeamTest(unittest.TestCase):
    def test_camera_chain_accepts_injected_stream_readers(self):
        arguments = class_method_arguments(ICC_SENSORS, "IccCameraChain", "__init__")
        self.assertIn("datasets", arguments)

    def test_imu_accepts_injected_stream_reader(self):
        arguments = class_method_arguments(ICC_SENSORS, "IccImu", "__init__")
        self.assertIn("dataset", arguments)

    def test_numerical_sensor_code_uses_stream_ids_not_topics(self):
        source = ICC_SENSORS.read_text(encoding="utf-8")
        self.assertNotIn("self.dataset.topic", source)
        self.assertNotIn("getRosTopic", source)
        self.assertIn("getStreamId", source)

    def test_camera_and_imu_configs_expose_middleware_neutral_stream_ids(self):
        for class_name in ("CameraParameters", "ImuParameters"):
            self.assertEqual(
                ["self"],
                class_method_arguments(CONFIG_READER, class_name, "getStreamId"),
            )
            self.assertEqual(
                ["self", "stream_id"],
                class_method_arguments(CONFIG_READER, class_name, "setStreamId"),
            )

    def test_common_package_does_not_eagerly_import_bag_readers(self):
        source = COMMON_INIT.read_text(encoding="utf-8")
        tree = ast.parse(source)
        eager_modules = {
            node.module
            for node in tree.body
            if isinstance(node, ast.ImportFrom)
        }
        self.assertNotIn("ImageDatasetReader", eager_modules)
        self.assertNotIn("ImuDatasetReader", eager_modules)

    def test_runtime_binding_initializers_do_not_load_manifests(self):
        for path in (CV_BACKEND_INIT, INCREMENTAL_INIT):
            self.assertNotIn("load_manifest", path.read_text(encoding="utf-8"), str(path))


if __name__ == "__main__":
    unittest.main()
