# SPDX-License-Identifier: MPL-2.0
"""Write a stereo + IMU dataset directory as a ROS1 bag for Kalibr, without a ROS installation.

Needs OpenCV, NumPy and the pure-Python ``rosbags`` package (Apache-2.0), i.e. the Kalibr
Python environment. The dataset directory holds ``timed-images.jsonl`` (one row per image:
``side`` ``left``/``right``, ``path`` relative to the directory, ``timestamp_ns``), the images
(8-bit grayscale) and ``imu.jsonl`` (``timestamp_ns``, ``angular_velocity`` [rad/s],
``linear_acceleration`` [m/s^2]). Topics, frame ids and the expected image size are passed in.
The bag is written next to its final name, read back and checked, then moved into place.
"""

import hashlib
import heapq
import json
from pathlib import Path


def records(dataset, side):
    path = dataset / ('timed-images.jsonl' if side else 'imu.jsonl')
    with path.open() as stream:
        for line in stream:
            item = json.loads(line)
            if not side or item['side'] == side:
                yield int(item['timestamp_ns']), item


class BagIndex:
    """Readback may reorder equal-time messages across topics."""

    def __init__(self, topics):
        self.topics = set(topics)
        self.counts = {}
        self.spans = {}
        self.hashes = {topic: hashlib.sha256() for topic in self.topics}
        self.digest = hashlib.sha256()

    def add(self, topic, ns):
        if topic not in self.topics or ns <= int(self.spans.get(topic, {}).get('last_ns', 0)):
            raise ValueError('invalid bag topic or non-monotonic timestamp')
        entry = f'{topic}:{ns}\n'.encode()
        self.digest.update(entry)
        self.hashes[topic].update(entry)
        self.counts[topic] = self.counts.get(topic, 0) + 1
        self.spans.setdefault(topic, {'first_ns': str(ns)})['last_ns'] = str(ns)

    def verify(self, actual):
        if set(self.counts) != self.topics or self.counts != actual.counts:
            raise ValueError('bag incomplete')
        for topic in self.topics:
            if self.hashes[topic].digest() != actual.hashes[topic].digest():
                raise ValueError(f'bag timestamp mismatch: {topic}')


def write_bag(dataset, bag, topics, frame_ids, image_size=None):
    """Write ``dataset`` to ``bag``; returns the report (counts, readback counts, timestamp SHA-256).

    ``topics`` and ``frame_ids`` map ``left``, ``right`` and ``imu`` to the bag topic and header
    frame id. ``image_size`` (width, height), if given, is required of every image.
    """
    import cv2
    import numpy as np
    from rosbags.rosbag1 import Reader, Writer
    from rosbags.typesys import Stores, get_typestore

    if set(topics) != {'left', 'right', 'imu'} or len(set(topics.values())) != 3 or set(frame_ids) != set(topics):
        raise ValueError('topics and frame_ids need distinct left, right and imu entries')
    store = get_typestore(Stores.ROS1_NOETIC)
    types = store.types
    Image, Imu = types['sensor_msgs/msg/Image'], types['sensor_msgs/msg/Imu']
    Header, Time = types['std_msgs/msg/Header'], types['builtin_interfaces/msg/Time']
    Vector3, Quaternion = types['geometry_msgs/msg/Vector3'], types['geometry_msgs/msg/Quaternion']

    dataset = Path(dataset).resolve()
    bag = Path(bag)
    temporary = bag.with_suffix('.bag.partial')
    temporary.unlink(missing_ok=True)
    expected, actual = BagIndex(topics.values()), BagIndex(topics.values())
    streams = [records(dataset, side) for side in ('left', 'right', None)]
    zeros = np.zeros(9)
    orientation_covariance = zeros.copy()
    orientation_covariance[0] = -1
    with Writer(temporary) as writer:
        connections = {
            topic: writer.add_connection(topic, (Imu if name == 'imu' else Image).__msgtype__, typestore=store)
            for name, topic in (('left', topics['left']), ('right', topics['right']), ('imu', topics['imu']))
        }
        for seq, (ns, item) in enumerate(heapq.merge(*streams, key=lambda row: row[0])):
            stamp = Time(sec=ns // 1_000_000_000, nanosec=ns % 1_000_000_000)
            if 'side' in item:
                path = (dataset / item['path']).resolve()
                if dataset not in path.parents:
                    raise ValueError('image path escapes dataset')
                image = cv2.imread(str(path), cv2.IMREAD_GRAYSCALE)
                if image is None or (image_size and image.shape != (image_size[1], image_size[0])):
                    raise ValueError(f'invalid image {item["path"]}')
                height, width = image.shape
                msg = Image(header=Header(seq=seq, stamp=stamp, frame_id=frame_ids[item['side']]),
                            height=height, width=width, encoding='mono8', is_bigendian=0, step=width,
                            data=np.frombuffer(image.tobytes(), np.uint8))
                topic = topics[item['side']]
            else:
                msg = Imu(header=Header(seq=seq, stamp=stamp, frame_id=frame_ids['imu']),
                          orientation=Quaternion(x=0.0, y=0.0, z=0.0, w=0.0),
                          orientation_covariance=orientation_covariance,
                          angular_velocity=Vector3(*map(float, item['angular_velocity'])),
                          angular_velocity_covariance=zeros,
                          linear_acceleration=Vector3(*map(float, item['linear_acceleration'])),
                          linear_acceleration_covariance=zeros)
                topic = topics['imu']
            writer.write(connections[topic], ns, store.serialize_ros1(msg, msg.__msgtype__))
            expected.add(topic, ns)

    with Reader(temporary) as reader:
        for connection, record_ns, raw in reader.messages():
            header = store.deserialize_ros1(raw, connection.msgtype).header.stamp
            ns = header.sec * 1_000_000_000 + header.nanosec
            if ns != record_ns:
                raise ValueError('bag timestamp roundtrip mismatch')
            actual.add(connection.topic, ns)
    expected.verify(actual)
    temporary.replace(bag)
    return dict(complete=True, counts=expected.counts, readback_counts=actual.counts,
                timestamp_sha256=actual.digest.hexdigest(), streams=expected.spans)
