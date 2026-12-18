"""Middleware-neutral reader adapters for the Kalibr numerical core."""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path
from typing import Any, Callable, Iterator, Optional, Sequence, Tuple

from .dataset import DatasetContractError, PreparedDataset


TimeFactory = Callable[[int], Any]
ImageLoader = Callable[[Path], Any]
VectorFactory = Callable[[Sequence[float]], Any]


@dataclass(frozen=True)
class TimePoint:
    """Exact integer timestamp with the small API used by Kalibr."""

    nanoseconds: int

    @classmethod
    def from_nanoseconds(cls, value: int) -> "TimePoint":
        if value < 0:
            raise DatasetContractError("timestamp_negative")
        return cls(nanoseconds=value)

    @property
    def seconds(self) -> int:
        return self.nanoseconds // 1_000_000_000

    @property
    def subsecond_nanoseconds(self) -> int:
        return self.nanoseconds % 1_000_000_000

    def toSec(self) -> float:
        return self.seconds + self.subsecond_nanoseconds * 1.0e-9

    def to_sec(self) -> float:
        return self.toSec()


def _aslam_time(timestamp_ns: int) -> Any:
    import aslam_cv

    return aslam_cv.Time(
        timestamp_ns // 1_000_000_000,
        timestamp_ns % 1_000_000_000,
    )


def _numpy_vector(values: Sequence[float]) -> Any:
    import numpy

    return numpy.asarray(values, dtype=float)


def _load_mono8(path: Path) -> Any:
    import cv2

    image = cv2.imread(str(path), cv2.IMREAD_GRAYSCALE)
    if image is None:
        raise DatasetContractError("camera_frame_decode_failed")
    return image


class DirectoryImageDatasetReader:
    """Kalibr-compatible image reader backed by timestamp-named PGM files."""

    def __init__(
        self,
        dataset: PreparedDataset,
        stream_id: str,
        *,
        time_factory: Optional[TimeFactory] = None,
        image_loader: Optional[ImageLoader] = None,
    ) -> None:
        try:
            camera = next(item for item in dataset.cameras if item.name == stream_id)
        except StopIteration as exc:
            raise DatasetContractError("camera_stream_unknown") from exc
        self.stream_id = stream_id
        self.resolution = camera.resolution
        self._samples = tuple(dataset.image_samples(stream_id))
        self.index = tuple(range(len(self._samples)))
        self.indices = self.index
        self._time_factory = time_factory or _aslam_time
        self._image_loader = image_loader or _load_mono8

    def __iter__(self) -> Iterator[Tuple[Any, Any]]:
        return self.readDataset()

    def numImages(self) -> int:
        return len(self._samples)

    def getImage(self, index: int) -> Tuple[Any, Any]:
        sample = self._samples[index]
        image = self._image_loader(sample.path)
        shape = getattr(image, "shape", None)
        if shape is not None and tuple(reversed(shape[:2])) != self.resolution:
            raise DatasetContractError("camera_frame_resolution_mismatch")
        return self._time_factory(sample.timestamp_ns), image

    def readDataset(self) -> Iterator[Tuple[Any, Any]]:
        return (self.getImage(index) for index in self.indices)


class CsvImuDatasetReader:
    """Kalibr-compatible inertial reader backed by the canonical CSV stream."""

    def __init__(
        self,
        dataset: PreparedDataset,
        *,
        time_factory: Optional[TimeFactory] = None,
        vector_factory: Optional[VectorFactory] = None,
    ) -> None:
        self.stream_id = dataset.imu_stream_id
        self._samples = tuple(dataset.imu_samples())
        self.index = tuple(range(len(self._samples)))
        self.indices = self.index
        self._time_factory = time_factory or _aslam_time
        self._vector_factory = vector_factory or _numpy_vector

    def __iter__(self) -> Iterator[Tuple[Any, Any, Any]]:
        return self.readDataset()

    def numMessages(self) -> int:
        return len(self._samples)

    def getMessage(self, index: int) -> Tuple[Any, Any, Any]:
        sample = self._samples[index]
        return (
            self._time_factory(sample.timestamp_ns),
            self._vector_factory(sample.angular_velocity_rad_s),
            self._vector_factory(sample.linear_acceleration_m_s2),
        )

    def readDataset(self) -> Iterator[Tuple[Any, Any, Any]]:
        return (self.getMessage(index) for index in self.indices)
