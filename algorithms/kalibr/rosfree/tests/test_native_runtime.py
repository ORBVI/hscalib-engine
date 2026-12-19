import importlib
import sys
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace


PYTHON_ROOT = Path(__file__).resolve().parents[1] / "python"
sys.path.insert(0, str(PYTHON_ROOT))


native_runtime = importlib.import_module("kalibr_rosfree.native_runtime")


class FakeConfig:
    def __init__(self, path):
        self.path = Path(path)

    def printDetails(self):
        pass


class FakeKalibrCommon:
    ImuParameters = FakeConfig
    CalibrationTargetParameters = FakeConfig
    CameraChainParameters = FakeConfig


class FakeImu:
    def __init__(self, config, parsed, **kwargs):
        self.config = config
        self.parsed = parsed
        self.kwargs = kwargs


class FakeCameraChain:
    def __init__(self, config, target, parsed, **kwargs):
        self.config = config
        self.target = target
        self.parsed = parsed
        self.kwargs = kwargs
        self.camList = [
            SimpleNamespace(timeshiftCamToImuPrior=None)
            for _ in range(len(kwargs["datasets"]))
        ]


class FakeSensors:
    IccImu = FakeImu
    IccCameraChain = FakeCameraChain


class FakeCalibrator:
    last_instance = None

    def __init__(self):
        self.calls = []
        FakeCalibrator.last_instance = self

    def registerCamChain(self, chain):
        self.calls.append(("register_camchain", chain))

    def registerImu(self, imu):
        self.calls.append(("register_imu", imu))

    def buildProblem(self, **kwargs):
        self.calls.append(("build_problem", kwargs))

    def optimize(self, **kwargs):
        self.calls.append(("optimize", kwargs))

    def saveCamChainParametersYaml(self, path):
        Path(path).write_text("cam0: {}\n", encoding="utf-8")
        self.calls.append(("save_camchain", Path(path)))

    def saveImuSetParametersYaml(self, path):
        Path(path).write_text("imu0: {}\n", encoding="utf-8")
        self.calls.append(("save_imu", Path(path)))


class FakeUtil:
    @staticmethod
    def saveResultTxt(calibrator, filename):
        Path(filename).write_text("result\n", encoding="utf-8")
        calibrator.calls.append(("save_report", Path(filename)))


class NativeRuntimeTest(unittest.TestCase):
    def setUp(self):
        self.temporary = tempfile.TemporaryDirectory()
        self.root = Path(self.temporary.name)
        self.options = SimpleNamespace(
            camchain_path=self.root / "camchain.yaml",
            imu_path=self.root / "imu.yaml",
            target_path=self.root / "target.yaml",
            output_root=self.root / "output",
            max_iterations=17,
            time_offset_padding_sec=0.04,
            calibrate_time_offset=True,
            fix_camera_chain_extrinsics=True,
            fixed_time_offset_sec=0.04,
        )
        for path in (
            self.options.camchain_path,
            self.options.imu_path,
            self.options.target_path,
        ):
            path.write_text("fixture: true\n", encoding="utf-8")
        self.image_readers = tuple(
            SimpleNamespace(stream_id=f"camera_{index}") for index in range(8)
        )
        self.imu_reader = SimpleNamespace(stream_id="imu_stream")
        self.bindings = native_runtime.KalibrBindings(
            common=FakeKalibrCommon,
            sensors=FakeSensors,
            calibrator_type=FakeCalibrator,
            util=FakeUtil,
        )

    def tearDown(self):
        self.temporary.cleanup()

    def test_injects_directory_readers_into_original_numerical_pipeline(self):
        runtime = native_runtime.NativeKalibrRuntime(bindings=self.bindings)

        outputs = runtime.calibrate(
            SimpleNamespace(dataset_id="fixture"),
            self.image_readers,
            self.imu_reader,
            self.options,
        )

        calibrator = FakeCalibrator.last_instance
        chain = calibrator.calls[0][1]
        imu = calibrator.calls[1][1]
        self.assertEqual(
            {reader.stream_id for reader in self.image_readers},
            set(chain.kwargs["datasets"]),
        )
        self.assertIs(self.imu_reader, imu.kwargs["dataset"])
        build_options = calibrator.calls[2][1]
        self.assertEqual(17, build_options["maxIterations"])
        self.assertEqual(0.04, build_options["timeOffsetPadding"])
        self.assertFalse(build_options["noTimeCalibration"])
        self.assertTrue(build_options["noChainExtrinsics"])
        self.assertEqual({"camchain", "imu", "report"}, set(outputs))
        self.assertTrue(outputs["camchain"].is_file())
        self.assertTrue(outputs["report"].is_file())

    def test_injects_one_virtual_stereo_pair_into_numerical_pipeline(self):
        runtime = native_runtime.NativeKalibrRuntime(bindings=self.bindings)
        pair_readers = self.image_readers[:2]

        runtime.calibrate(
            SimpleNamespace(dataset_id="pair-fixture"),
            pair_readers,
            self.imu_reader,
            self.options,
        )

        chain = FakeCalibrator.last_instance.calls[0][1]
        self.assertEqual(
            {reader.stream_id for reader in pair_readers},
            set(chain.kwargs["datasets"]),
        )

    def test_rejects_duplicate_stream_ids_before_starting_optimizer(self):
        runtime = native_runtime.NativeKalibrRuntime(bindings=self.bindings)
        duplicate_readers = self.image_readers + (
            SimpleNamespace(stream_id=self.image_readers[0].stream_id),
        )

        with self.assertRaisesRegex(
            native_runtime.NativeRuntimeError,
            "camera_stream_id_duplicate",
        ):
            runtime.calibrate(
                SimpleNamespace(dataset_id="fixture"),
                duplicate_readers,
                self.imu_reader,
                self.options,
            )

    def test_fixed_capture_clock_sets_one_prior_for_every_virtual_camera(self):
        self.options.calibrate_time_offset = False
        runtime = native_runtime.NativeKalibrRuntime(bindings=self.bindings)

        runtime.calibrate(
            SimpleNamespace(dataset_id="fixture"),
            self.image_readers,
            self.imu_reader,
            self.options,
        )

        chain = FakeCalibrator.last_instance.calls[0][1]
        self.assertEqual(
            [0.04] * 8,
            [camera.timeshiftCamToImuPrior for camera in chain.camList],
        )


if __name__ == "__main__":
    unittest.main()
