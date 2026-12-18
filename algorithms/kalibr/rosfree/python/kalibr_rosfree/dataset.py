"""Portable camera/IMU dataset contract used by the ROS-free companion."""

from __future__ import annotations

import csv
import json
import math
import os
from dataclasses import dataclass
from pathlib import Path
from typing import Dict, Iterable, Iterator, Mapping, Sequence, Tuple


SCHEMA_VERSION = "orbvi-kalibr-rosfree-dataset-v1"
RING_ROLES = ("front", "right", "rear", "left")
IMU_COLUMNS = (
    "timestamp_ns",
    "sequence",
    "angular_velocity_x",
    "angular_velocity_y",
    "angular_velocity_z",
    "linear_acceleration_x",
    "linear_acceleration_y",
    "linear_acceleration_z",
)


class DatasetContractError(RuntimeError):
    """Raised when a prepared calibration dataset violates the contract."""


@dataclass(frozen=True)
class CameraStream:
    name: str
    physical_role: str
    hardware_id: int
    pair: str
    side: str
    resolution: Tuple[int, int]
    frame_dir: Path


@dataclass(frozen=True)
class ImageSample:
    timestamp_ns: int
    path: Path


@dataclass(frozen=True)
class ImuSample:
    timestamp_ns: int
    sequence: int
    angular_velocity_rad_s: Tuple[float, float, float]
    linear_acceleration_m_s2: Tuple[float, float, float]


def _expect_mapping(value: object, reason: str) -> Mapping[str, object]:
    if not isinstance(value, Mapping):
        raise DatasetContractError(reason)
    return value


def _expect_string(value: object, reason: str) -> str:
    if not isinstance(value, str) or not value:
        raise DatasetContractError(reason)
    return value


def _reject_ros_fields(value: object, path: str = "manifest") -> None:
    if isinstance(value, Mapping):
        for raw_key, child in value.items():
            key = str(raw_key)
            if "topic" in key.casefold():
                raise DatasetContractError(f"ros_field_forbidden:{path}.{key}")
            _reject_ros_fields(child, f"{path}.{key}")
    elif isinstance(value, Sequence) and not isinstance(value, (str, bytes)):
        for index, child in enumerate(value):
            _reject_ros_fields(child, f"{path}[{index}]")


def _safe_path(root: Path, value: object) -> Path:
    relative = Path(_expect_string(value, "dataset_path_missing"))
    if relative.is_absolute():
        raise DatasetContractError("dataset_path_unsafe")
    candidate = (root / relative).resolve()
    try:
        common = Path(os.path.commonpath((str(root), str(candidate))))
    except ValueError as exc:
        raise DatasetContractError("dataset_path_unsafe") from exc
    if common != root:
        raise DatasetContractError("dataset_path_unsafe")
    return candidate


def _camera_stream(root: Path, payload: object) -> CameraStream:
    raw = _expect_mapping(payload, "camera_stream_invalid")
    resolution = raw.get("resolution")
    if (
        not isinstance(resolution, Sequence)
        or isinstance(resolution, (str, bytes))
        or len(resolution) != 2
    ):
        raise DatasetContractError("camera_resolution_invalid")
    try:
        width, height = (int(resolution[0]), int(resolution[1]))
        hardware_id = int(raw["hardware_id"])
    except (KeyError, TypeError, ValueError) as exc:
        raise DatasetContractError("camera_stream_invalid") from exc
    if width <= 0 or height <= 0 or hardware_id < 0:
        raise DatasetContractError("camera_stream_invalid")
    role = _expect_string(raw.get("physical_role"), "camera_role_invalid")
    if role not in RING_ROLES:
        raise DatasetContractError("camera_role_invalid")
    side = _expect_string(raw.get("side"), "camera_side_invalid")
    if side not in ("left", "right"):
        raise DatasetContractError("camera_side_invalid")
    return CameraStream(
        name=_expect_string(raw.get("name"), "camera_name_invalid"),
        physical_role=role,
        hardware_id=hardware_id,
        pair=_expect_string(raw.get("pair"), "camera_pair_invalid"),
        side=side,
        resolution=(width, height),
        frame_dir=_safe_path(root, raw.get("frame_dir")),
    )


def _discover_images(camera: CameraStream) -> Tuple[ImageSample, ...]:
    if not camera.frame_dir.is_dir():
        raise DatasetContractError("camera_frame_dir_missing")
    samples = []
    for path in sorted(camera.frame_dir.iterdir()):
        if not path.is_file() or path.suffix.casefold() != ".pgm":
            continue
        try:
            timestamp_ns = int(path.stem)
        except ValueError as exc:
            raise DatasetContractError("camera_frame_name_not_timestamp") from exc
        if timestamp_ns <= 0 or path.stat().st_size <= 0:
            raise DatasetContractError("camera_frame_invalid")
        samples.append(ImageSample(timestamp_ns=timestamp_ns, path=path))
    if not samples:
        raise DatasetContractError("camera_stream_empty")
    if any(
        current.timestamp_ns <= previous.timestamp_ns
        for previous, current in zip(samples, samples[1:])
    ):
        raise DatasetContractError("camera_timestamp_not_monotonic")
    return tuple(samples)


def _number(row: Mapping[str, str], key: str) -> float:
    try:
        value = float(row[key])
    except (KeyError, TypeError, ValueError) as exc:
        raise DatasetContractError("imu_value_invalid") from exc
    if not math.isfinite(value):
        raise DatasetContractError("imu_value_not_finite")
    return value


def _read_imu(path: Path) -> Tuple[ImuSample, ...]:
    if not path.is_file():
        raise DatasetContractError("imu_csv_missing")
    samples = []
    with path.open("r", encoding="utf-8", newline="") as stream:
        reader = csv.DictReader(stream)
        if reader.fieldnames is None or not set(IMU_COLUMNS).issubset(reader.fieldnames):
            raise DatasetContractError("imu_csv_header_invalid")
        previous_timestamp = -1
        for row in reader:
            try:
                timestamp_ns = int(row["timestamp_ns"])
                sequence = int(row["sequence"])
            except (KeyError, TypeError, ValueError) as exc:
                raise DatasetContractError("imu_identity_invalid") from exc
            if timestamp_ns <= previous_timestamp:
                raise DatasetContractError("imu_timestamp_not_monotonic")
            previous_timestamp = timestamp_ns
            angular_velocity = tuple(
                _number(row, f"angular_velocity_{axis}") for axis in "xyz"
            )
            linear_acceleration = tuple(
                _number(row, f"linear_acceleration_{axis}") for axis in "xyz"
            )
            samples.append(
                ImuSample(
                    timestamp_ns=timestamp_ns,
                    sequence=sequence,
                    angular_velocity_rad_s=angular_velocity,
                    linear_acceleration_m_s2=linear_acceleration,
                )
            )
    if not samples:
        raise DatasetContractError("imu_stream_empty")
    return tuple(samples)


class PreparedDataset:
    """Validated immutable view of one prepared camera-chain plus IMU dataset."""

    def __init__(
        self,
        *,
        root: Path,
        dataset_id: str,
        timestamp_domain: str,
        cameras: Tuple[CameraStream, ...],
        images: Mapping[str, Tuple[ImageSample, ...]],
        imu_stream_id: str,
        imu_payload_layout: str,
        imu: Tuple[ImuSample, ...],
    ) -> None:
        self.root = root
        self.dataset_id = dataset_id
        self.timestamp_domain = timestamp_domain
        self.cameras = cameras
        self._images = dict(images)
        self.imu_stream_id = imu_stream_id
        self.imu_payload_layout = imu_payload_layout
        self._imu = imu

    @classmethod
    def open(cls, root: Path) -> "PreparedDataset":
        root = root.expanduser().resolve()
        manifest_path = root / "manifest.json"
        try:
            raw_manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
        except (OSError, UnicodeDecodeError, json.JSONDecodeError) as exc:
            raise DatasetContractError("manifest_invalid") from exc
        manifest = _expect_mapping(raw_manifest, "manifest_invalid")
        _reject_ros_fields(manifest)
        if manifest.get("schema_version") != SCHEMA_VERSION:
            raise DatasetContractError("dataset_schema_unsupported")
        if manifest.get("state") != "completed":
            raise DatasetContractError("dataset_not_completed")
        if manifest.get("timestamp_unit") != "nanosecond":
            raise DatasetContractError("timestamp_unit_unsupported")
        dataset_id = _expect_string(manifest.get("dataset_id"), "dataset_id_missing")
        timestamp_domain = _expect_string(
            manifest.get("timestamp_domain"), "timestamp_domain_missing"
        )

        raw_cameras = manifest.get("camera_streams")
        if (
            not isinstance(raw_cameras, Sequence)
            or isinstance(raw_cameras, (str, bytes))
            or len(raw_cameras) not in (2, 8)
        ):
            raise DatasetContractError("camera_stream_count_mismatch")
        cameras = tuple(_camera_stream(root, entry) for entry in raw_cameras)
        if len({camera.name for camera in cameras}) != len(cameras):
            raise DatasetContractError("camera_name_duplicate")
        if len(cameras) == 2:
            left, right = cameras
            if (left.side, right.side) != ("left", "right"):
                raise DatasetContractError("camera_stereo_side_order_invalid")
            if left.pair != right.pair:
                raise DatasetContractError("camera_stereo_pair_mismatch")
            if left.physical_role == right.physical_role:
                raise DatasetContractError("camera_stereo_role_duplicate")
            if left.hardware_id == right.hardware_id:
                raise DatasetContractError("camera_hardware_id_duplicate")
        else:
            role_ids: Dict[str, set[int]] = {role: set() for role in RING_ROLES}
            role_counts: Dict[str, int] = {role: 0 for role in RING_ROLES}
            for camera in cameras:
                role_ids[camera.physical_role].add(camera.hardware_id)
                role_counts[camera.physical_role] += 1
            if any(role_counts[role] != 2 for role in RING_ROLES):
                raise DatasetContractError("camera_role_count_mismatch")
            if any(len(role_ids[role]) != 1 for role in RING_ROLES):
                raise DatasetContractError("camera_role_hardware_id_mismatch")
            if len({next(iter(role_ids[role])) for role in RING_ROLES}) != 4:
                raise DatasetContractError("camera_hardware_id_duplicate")

        images = {camera.name: _discover_images(camera) for camera in cameras}
        timestamp_sets = [
            tuple(sample.timestamp_ns for sample in images[camera.name])
            for camera in cameras
        ]
        if any(timestamps != timestamp_sets[0] for timestamps in timestamp_sets[1:]):
            raise DatasetContractError("camera_frame_groups_incomplete")
        try:
            declared_groups = int(manifest["frame_groups"])
        except (KeyError, TypeError, ValueError) as exc:
            raise DatasetContractError("frame_group_count_invalid") from exc
        if declared_groups != len(timestamp_sets[0]):
            raise DatasetContractError("frame_group_count_mismatch")

        imu_manifest = _expect_mapping(manifest.get("imu_stream"), "imu_stream_invalid")
        imu_stream_id = _expect_string(
            imu_manifest.get("stream_id"), "imu_stream_id_missing"
        )
        if imu_stream_id != "imu_stream":
            raise DatasetContractError("imu_stream_id_unsupported")
        imu_payload_layout = _expect_string(
            imu_manifest.get("payload_layout"), "imu_payload_layout_missing"
        )
        imu = _read_imu(_safe_path(root, imu_manifest.get("path")))
        return cls(
            root=root,
            dataset_id=dataset_id,
            timestamp_domain=timestamp_domain,
            cameras=cameras,
            images=images,
            imu_stream_id=imu_stream_id,
            imu_payload_layout=imu_payload_layout,
            imu=imu,
        )

    @property
    def hardware_ids(self) -> Tuple[int, ...]:
        by_role = {camera.physical_role: camera.hardware_id for camera in self.cameras}
        if len(self.cameras) == 8:
            return tuple(by_role[role] for role in RING_ROLES)
        return tuple(camera.hardware_id for camera in self.cameras)

    @property
    def frame_group_count(self) -> int:
        return len(next(iter(self._images.values())))

    @property
    def imu_sample_count(self) -> int:
        return len(self._imu)

    def image_samples(self, camera_name: str) -> Iterator[ImageSample]:
        try:
            return iter(self._images[camera_name])
        except KeyError as exc:
            raise DatasetContractError("camera_stream_unknown") from exc

    def imu_samples(self) -> Iterator[ImuSample]:
        return iter(self._imu)
