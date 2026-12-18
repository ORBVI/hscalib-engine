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
