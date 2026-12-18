"""Command and orchestration boundary for ROS-free camera-IMU calibration."""

from __future__ import annotations

import argparse
import hashlib
import json
import math
from dataclasses import dataclass
from pathlib import Path
from typing import Mapping, Optional, Sequence

from .dataset import PreparedDataset
from .readers import CsvImuDatasetReader, DirectoryImageDatasetReader


class CalibrationRunError(RuntimeError):
    """Raised when the numerical run cannot start or violates its output contract."""


@dataclass(frozen=True)
class CalibrationRunOptions:
    dataset_root: Path
    camchain_path: Path
    imu_path: Path
    target_path: Path
    output_root: Path
    max_iterations: int = 30
    time_offset_padding_sec: float = 0.03
    calibrate_time_offset: bool = True
    fix_camera_chain_extrinsics: bool = True
    fixed_time_offset_sec: float = 0.0


@dataclass(frozen=True)
class CalibrationRunResult:
    state: str
    camchain_path: Path
    report_path: Path
    run_report_path: Path


def _parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog="kalibr_calibrate_imu_camera_rosfree",
        description="Calibrate a fixed virtual camera chain against one IMU stream.",
    )
    parser.add_argument("--dataset", dest="dataset_root", type=Path, required=True)
    parser.add_argument("--cams", dest="camchain_path", type=Path, required=True)
    parser.add_argument("--imu", dest="imu_path", type=Path, required=True)
    parser.add_argument("--target", dest="target_path", type=Path, required=True)
    parser.add_argument("--output", dest="output_root", type=Path, required=True)
    parser.add_argument("--max-iter", dest="max_iterations", type=int, default=30)
    parser.add_argument(
        "--timeoffset-padding",
        dest="time_offset_padding_sec",
        type=float,
        default=0.03,
    )
    parser.add_argument(
        "--no-time-calibration",
        dest="calibrate_time_offset",
        action="store_false",
    )
    parser.add_argument(
        "--fixed-time-offset",
        dest="fixed_time_offset_sec",
        type=float,
        default=0.0,
        help="shared t_imu - t_cam prior used when time calibration is disabled",
    )
    return parser


def parse_args(argv: Optional[Sequence[str]] = None) -> CalibrationRunOptions:
    parsed = _parser().parse_args(argv)
    if parsed.max_iterations <= 0:
        raise CalibrationRunError("max_iterations_invalid")
    if parsed.time_offset_padding_sec < 0.0:
        raise CalibrationRunError("time_offset_padding_invalid")
    if not math.isfinite(parsed.fixed_time_offset_sec):
        raise CalibrationRunError("fixed_time_offset_invalid")
    return CalibrationRunOptions(**vars(parsed))


def _is_within(path: Path, root: Path) -> bool:
    try:
        path.relative_to(root)
        return True
    except ValueError:
        return False


def _sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def _write_json(path: Path, payload: Mapping[str, object]) -> None:
    temporary = path.with_suffix(path.suffix + ".tmp")
    temporary.write_text(
        json.dumps(dict(payload), ensure_ascii=False, indent=2) + "\n",
        encoding="utf-8",
    )
    temporary.replace(path)


def run_calibration(
    options: CalibrationRunOptions,
    *,
    runtime=None,
) -> CalibrationRunResult:
    dataset_root = options.dataset_root.expanduser().resolve()
    output_root = options.output_root.expanduser().resolve()
    if _is_within(output_root, dataset_root):
        raise CalibrationRunError("output_overlaps_dataset")
    for name, path in (
        ("camchain", options.camchain_path),
        ("imu", options.imu_path),
        ("target", options.target_path),
    ):
        resolved = path.expanduser().resolve()
        if not resolved.is_file() or resolved.stat().st_size <= 0:
            raise CalibrationRunError(f"{name}_config_missing")

    dataset = PreparedDataset.open(dataset_root)
    output_root.mkdir(parents=True, exist_ok=True)
    run_report_path = output_root / "kalibr-rosfree-run-report.json"
    _write_json(
        run_report_path,
        {
            "schema_version": "kalibr-rosfree-run-report-v1",
            "state": "running",
            "dataset_id": dataset.dataset_id,
            "timestamp_domain": dataset.timestamp_domain,
            "camera_streams": [camera.name for camera in dataset.cameras],
            "imu_stream": dataset.imu_stream_id,
            "installed": False,
        },
    )
    image_readers = tuple(
        DirectoryImageDatasetReader(dataset, camera.name)
        for camera in dataset.cameras
    )
    imu_reader = CsvImuDatasetReader(dataset)
    if runtime is None:
        from .native_runtime import NativeKalibrRuntime

        runtime = NativeKalibrRuntime()
    try:
        outputs = runtime.calibrate(dataset, image_readers, imu_reader, options)
    except Exception as exc:
        _write_json(
            run_report_path,
            {
                "schema_version": "kalibr-rosfree-run-report-v1",
                "state": "failed",
                "dataset_id": dataset.dataset_id,
                "reason": str(exc),
                "installed": False,
            },
        )
        raise
    try:
        camchain_path = Path(outputs["camchain"]).resolve()
        report_path = Path(outputs["report"]).resolve()
    except (KeyError, TypeError) as exc:
        raise CalibrationRunError("native_output_contract_invalid") from exc
    for path in (camchain_path, report_path):
        if (
            not _is_within(path, output_root)
            or not path.is_file()
            or path.stat().st_size <= 0
        ):
            raise CalibrationRunError("native_output_contract_invalid")
    _write_json(
        run_report_path,
        {
            "schema_version": "kalibr-rosfree-run-report-v1",
            "state": "completed",
            "dataset_id": dataset.dataset_id,
            "timestamp_domain": dataset.timestamp_domain,
            "camera_streams": [camera.name for camera in dataset.cameras],
            "imu_stream": dataset.imu_stream_id,
            "camchain": str(camchain_path),
            "camchain_sha256": _sha256(camchain_path),
            "report": str(report_path),
            "report_sha256": _sha256(report_path),
            "installed": False,
        },
    )
    return CalibrationRunResult(
        state="completed",
        camchain_path=camchain_path,
        report_path=report_path,
        run_report_path=run_report_path,
    )


def main(argv: Optional[Sequence[str]] = None) -> int:
    options = parse_args(argv)
    run_calibration(options)
    return 0
