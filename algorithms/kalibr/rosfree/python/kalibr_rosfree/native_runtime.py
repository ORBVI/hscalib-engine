"""Adapter from the ROS-free dataset contract to Kalibr's numerical core."""

from __future__ import annotations

import importlib
from dataclasses import dataclass
from pathlib import Path
from types import SimpleNamespace
from typing import Any, Mapping, Optional, Sequence


class NativeRuntimeError(RuntimeError):
    """Raised before or during a native Kalibr optimization run."""


@dataclass(frozen=True)
class KalibrBindings:
    """Small injectable surface around the original Kalibr Python bindings."""

    common: Any
    sensors: Any
    calibrator_type: Any
    util: Any

    @classmethod
    def load(cls) -> "KalibrBindings":
        common = importlib.import_module("kalibr_common")
        sensors = importlib.import_module(
            "kalibr_imu_camera_calibration.IccSensors"
        )
        calibrator_module = importlib.import_module(
            "kalibr_imu_camera_calibration.IccCalibrator"
        )
        util = importlib.import_module("kalibr_imu_camera_calibration.IccUtil")
        return cls(
            common=common,
            sensors=sensors,
            calibrator_type=calibrator_module.IccCalibrator,
            util=util,
        )


def _camera_reader_map(image_readers: Sequence[Any]) -> Mapping[str, Any]:
    readers = {}
    for reader in image_readers:
        stream_id = getattr(reader, "stream_id", None)
        if not isinstance(stream_id, str) or not stream_id:
            raise NativeRuntimeError("camera_stream_id_invalid")
        if stream_id in readers:
            raise NativeRuntimeError("camera_stream_id_duplicate")
        readers[stream_id] = reader
    if len(readers) not in (2, 8):
        raise NativeRuntimeError("camera_stream_count_invalid")
    return readers


def _sensor_options() -> SimpleNamespace:
    """Only the extraction options still consumed by injected sensor classes."""

    return SimpleNamespace(
        reprojection_sigma=1.0,
        showextraction=False,
        extractionstepping=False,
    )


class NativeKalibrRuntime:
    """Run the upstream optimizer without bag files, ROS names, or board writes."""

    def __init__(self, *, bindings: Optional[KalibrBindings] = None) -> None:
        self._bindings = bindings

    @property
    def bindings(self) -> KalibrBindings:
        if self._bindings is None:
            self._bindings = KalibrBindings.load()
        return self._bindings

    def calibrate(
        self,
        dataset: Any,
        image_readers: Sequence[Any],
        imu_reader: Any,
        options: Any,
    ) -> Mapping[str, Path]:
        del dataset  # The prepared readers are the complete numerical input.
        camera_readers = _camera_reader_map(image_readers)
        if getattr(imu_reader, "stream_id", None) != "imu_stream":
            raise NativeRuntimeError("imu_stream_id_invalid")

        bindings = self.bindings
        sensor_options = _sensor_options()
        imu_config = bindings.common.ImuParameters(str(options.imu_path))
        target_config = bindings.common.CalibrationTargetParameters(
            str(options.target_path)
        )
        chain_config = bindings.common.CameraChainParameters(
            str(options.camchain_path)
        )

        camera_chain = bindings.sensors.IccCameraChain(
            chain_config,
            target_config,
            sensor_options,
            datasets=camera_readers,
        )
        if not options.calibrate_time_offset:
            for camera in camera_chain.camList:
                camera.timeshiftCamToImuPrior = float(
                    options.fixed_time_offset_sec
                )
        imu = bindings.sensors.IccImu(
            imu_config,
            sensor_options,
            isReferenceImu=True,
            estimateTimedelay=False,
            imuNr=0,
            dataset=imu_reader,
        )

        calibrator = bindings.calibrator_type()
        calibrator.registerCamChain(camera_chain)
        calibrator.registerImu(imu)
        calibrator.buildProblem(
            splineOrder=6,
            poseKnotsPerSecond=100,
            biasKnotsPerSecond=50,
            doPoseMotionError=False,
            doBiasMotionError=True,
            blakeZisserCam=-1,
            huberAccel=-1,
            huberGyro=-1,
            noTimeCalibration=not options.calibrate_time_offset,
            noChainExtrinsics=options.fix_camera_chain_extrinsics,
            maxIterations=options.max_iterations,
            timeOffsetPadding=options.time_offset_padding_sec,
            verbose=False,
        )
        calibrator.optimize(
            maxIterations=options.max_iterations,
            recoverCov=False,
        )

        output_root = Path(options.output_root).expanduser().resolve()
        output_root.mkdir(parents=True, exist_ok=True)
        camchain_path = output_root / "camchain-imucam.yaml"
        imu_path = output_root / "imu.yaml"
        report_path = output_root / "results-imucam.txt"
        calibrator.saveCamChainParametersYaml(str(camchain_path))
        calibrator.saveImuSetParametersYaml(str(imu_path))
        bindings.util.saveResultTxt(calibrator, filename=str(report_path))
        return {
            "camchain": camchain_path,
            "imu": imu_path,
            "report": report_path,
        }
