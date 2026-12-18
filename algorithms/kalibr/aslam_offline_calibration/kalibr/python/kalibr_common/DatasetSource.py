"""Read image and IMU streams for the Kalibr CLIs without a ROS installation.

``bagfile`` (the CLI's ``--bag`` argument) is either

* a dataset directory: ``timed-images.jsonl`` rows ``{"side", "timestamp_ns",
  "path"}`` with image files below the directory, and ``imu.jsonl`` rows
  ``{"timestamp_ns", "angular_velocity", "linear_acceleration"}``.  An image
  stream is addressed by the last component of its stream name
  (``/stereo/left`` -> ``side == "left"``); any stream name addresses
  ``imu.jsonl`` for IMU data; or
* a ROS1 ``.bag`` file, read with the pure-Python ``rosbags`` package
  (Apache-2.0).  Messages are decoded from the bag's own definitions.

Rows are returned sorted by sensor (header) timestamp, like the original
readers.
"""

import json
from pathlib import Path

import numpy as np

NS = 1_000_000_000


def seconds(ns):
    """Seconds of a nanosecond timestamp, computed as ROS ``Time.to_sec()`` and Kalibr's
    ``stamp.secs + stamp.nsecs / 1.0e9`` do.

    ``ns / 1e9`` rounds differently in the last bit for about a quarter of all timestamps;
    with ``--bag-from-to`` or ``--bag-freq`` a frame at a selection boundary is then chosen
    differently from the original Kalibr.
    """
    return ns // NS + (ns % NS) / 1.0e9


def _jsonl(path):
    with open(path) as stream:
        for line in stream:
            if line.strip():
                yield json.loads(line)


def is_bag(source):
    return Path(source).is_file()


def bag_messages(bagfile, stream):
    """``(header_ns, record_ns, message)`` rows of one stream of a ROS1 bag."""
    from rosbags.rosbag1 import Reader
    from rosbags.typesys import Stores, get_typestore

    store = get_typestore(Stores.ROS1_NOETIC)
    rows = []
    with Reader(Path(bagfile)) as reader:
        connections = [c for c in reader.connections if c.topic == stream]
        if not connections:
            raise RuntimeError("Could not find stream {0} in {1}.".format(stream, bagfile))
        for connection in connections:
            if connection.msgdef and connection.msgtype not in store.types:
                from rosbags.typesys import get_types_from_msg
                store.register(get_types_from_msg(connection.msgdef.data, connection.msgtype))
        for connection, record_ns, raw in reader.messages(connections=connections):
            message = store.deserialize_ros1(raw, connection.msgtype)
            stamp = message.header.stamp
            rows.append((stamp.sec * NS + stamp.nanosec, record_ns, connection.msgtype, message))
    rows.sort(key=lambda row: row[0])
    return rows


class BagImageIndex(object):
    """Header timestamps of one image stream of a ROS1 bag; messages are read on demand.

    Only the header timestamp is kept per image, so memory does not grow with
    the recording.  Each process opens its own reader (Kalibr forks workers).
    """

    def __init__(self, bagfile, stream):
        import struct
        from rosbags.rosbag1 import Reader

        self.bagfile = Path(bagfile)
        self.stream = stream
        self._reader, self._pid, self._store = None, None, None
        rows, seen = [], {}
        with Reader(self.bagfile) as reader:
            connections = [c for c in reader.connections if c.topic == stream]
            if not connections:
                raise RuntimeError("Could not find stream {0} in {1}.".format(stream, bagfile))
            for connection, record_ns, raw in reader.messages(connections=connections):
                if not connection.msgtype.endswith(("/Image", "/CompressedImage")):
                    raise RuntimeError("Unsupported image message type '{0}'".format(connection.msgtype))
                # Both image types start with the ROS1 header record: uint32 seq, sec, nsec.
                sec, nsec = struct.unpack_from("<II", raw, 4)
                occurrence = seen.get(record_ns, 0)
                seen[record_ns] = occurrence + 1
                rows.append((sec * NS + nsec, record_ns, occurrence))
        rows.sort(key=lambda row: row[0])
        self.rows = rows

    def _open(self):
        import os
        from rosbags.rosbag1 import Reader
        from rosbags.typesys import Stores, get_typestore

        if self._reader is None or self._pid != os.getpid():
            self._reader = Reader(self.bagfile)
            self._reader.open()
            self._pid = os.getpid()
            self._store = get_typestore(Stores.ROS1_NOETIC)
            self._connections = [c for c in self._reader.connections if c.topic == self.stream]
            for connection in self._connections:
                if connection.msgdef and connection.msgtype not in self._store.types:
                    from rosbags.typesys import get_types_from_msg
                    self._store.register(get_types_from_msg(connection.msgdef.data, connection.msgtype))
        return self._reader

    def message(self, index):
        """``(msgtype, message)`` of the image at sorted position ``index``."""
        _, record_ns, occurrence = self.rows[index]
        reader = self._open()
        found = 0
        for connection, _, raw in reader.messages(connections=self._connections, start=record_ns, stop=record_ns + 1):
            if found == occurrence:
                return connection.msgtype, self._store.deserialize_ros1(raw, connection.msgtype)
            found += 1
        raise RuntimeError("image record at {0} ns is missing from {1}".format(record_ns, self.bagfile))

    def __getstate__(self):
        state = dict(self.__dict__)
        state.update(_reader=None, _pid=None, _store=None)
        state.pop("_connections", None)
        return state


def directory_images(root, stream):
    root = Path(root).resolve()
    side = stream.rstrip("/").rsplit("/", 1)[-1]
    rows = sorted(((int(r["timestamp_ns"]), r["path"]) for r in _jsonl(root / "timed-images.jsonl")
                   if r["side"] == side), key=lambda row: row[0])
    if not rows:
        raise RuntimeError("Could not find stream {0} in {1}.".format(stream, root))
    return rows


def directory_imu(root):
    rows = sorted(((int(r["timestamp_ns"]), r["angular_velocity"], r["linear_acceleration"])
                   for r in _jsonl(Path(root) / "imu.jsonl")), key=lambda row: row[0])
    if not rows:
        raise RuntimeError("Could not find IMU data in {0}.".format(root))
    return rows


def read_image_file(root, relative):
    import cv2

    root = Path(root).resolve()
    path = (root / relative).resolve()
    if root not in path.parents:
        raise RuntimeError("image path escapes the dataset directory: {0}".format(relative))
    image = cv2.imread(str(path), cv2.IMREAD_UNCHANGED)
    if image is None:
        raise RuntimeError("failed to decode {0}".format(path))
    if image.dtype == np.uint16:
        image = (image / 256).astype("uint8")
    if image.ndim == 3:
        code = cv2.COLOR_BGRA2GRAY if image.shape[2] == 4 else cv2.COLOR_BGR2GRAY
        image = cv2.cvtColor(image, code)
    return image


_BAYER = {
    "bayer_rggb8": "COLOR_BAYER_BG2GRAY",
    "bayer_bggr8": "COLOR_BAYER_RG2GRAY",
    "bayer_gbrg8": "COLOR_BAYER_GR2GRAY",
    "bayer_grbg8": "COLOR_BAYER_GB2GRAY",
}


def decode_image_message(msgtype, msg):
    """Grayscale ``uint8`` image of a ROS1 ``Image`` or ``CompressedImage`` bag record."""
    import cv2

    if msgtype.endswith("CompressedImage"):
        image = cv2.imdecode(np.frombuffer(bytes(msg.data), np.uint8), cv2.IMREAD_UNCHANGED)
        if image is None:
            raise RuntimeError("failed to decode a compressed image")
        if image.ndim == 3:
            image = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
        return image
    if not msgtype.endswith("/Image"):
        raise RuntimeError("Unsupported image message type '{0}'".format(msgtype))
    encoding = msg.encoding
    raw = np.frombuffer(bytes(msg.data), np.uint8).reshape(msg.height, msg.step)
    if encoding in ("16UC1", "mono16"):
        dtype = np.dtype(">u2" if msg.is_bigendian else "<u2")
        image = raw[:, :msg.width * 2].copy().view(dtype).reshape(msg.height, msg.width)
        return (image / 256).astype("uint8")
    channels = {"8UC1": 1, "mono8": 1, "8UC3": 3, "bgr8": 3, "rgb8": 3, "8UC4": 4, "bgra8": 4}
    channels.update({name: 1 for name in _BAYER})
    if encoding not in channels:
        raise RuntimeError(
            "Unsupported Image Encoding: '{}'\nSupported are: "
            "16UC1 / mono16, 8UC1 / mono8, 8UC3 / rgb8 / bgr8, 8UC4 / bgra8, "
            "bayer_rggb8, bayer_bggr8, bayer_gbrg8, bayer_grbg8".format(encoding))
    count = channels[encoding]
    image = raw[:, :msg.width * count].reshape(msg.height, msg.width, count) if count > 1 else \
        raw[:, :msg.width].copy()
    if encoding in ("8UC3", "bgr8"):
        return cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
    if encoding == "rgb8":
        return cv2.cvtColor(image, cv2.COLOR_RGB2GRAY)
    if encoding in ("8UC4", "bgra8"):
        return cv2.cvtColor(image, cv2.COLOR_BGRA2GRAY)
    if encoding in _BAYER:
        return cv2.cvtColor(image, getattr(cv2, _BAYER[encoding]))
    return image
