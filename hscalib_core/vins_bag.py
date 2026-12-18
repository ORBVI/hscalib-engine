# SPDX-License-Identifier: MPL-2.0
"""Write the per-direction ROS1 bag for Kalibr without a ROS installation (export mode).

Runs in the Kalibr Python environment (``scripts/kalibr_native.py --mode export``):
needs OpenCV, NumPy and the pure-Python ``rosbags`` package (Apache-2.0).  The bag
has the same topics, frame ids, mono8 320x256 images and header/record
timestamps as the former ROS1 container export, and is read back and checked
before it replaces ``output/{pair}.bag``.
"""

import argparse
import hashlib
import heapq
import json
from pathlib import Path


IMU = '/timesync/imu/data'
TOPICS = {'/stereo/left', '/stereo/right', IMU}


def records(dataset, side):
    path = dataset / ('timed-images.jsonl' if side else 'imu.jsonl')
    with path.open() as stream:
        for line in stream:
            item = json.loads(line)
            if not side or item['side'] == side:
                yield int(item['timestamp_ns']), item


class BagIndex:
    """Readback may reorder equal-time messages across topics."""

    def __init__(self):
        self.counts = {}
        self.spans = {}
        self.hashes = {topic: hashlib.sha256() for topic in TOPICS}
        self.digest = hashlib.sha256()

    def add(self, topic, ns):
        if topic not in TOPICS or ns <= int(self.spans.get(topic, {}).get('last_ns', 0)):
            raise ValueError('invalid bag topic or non-monotonic timestamp')
        entry = f'{topic}:{ns}\n'.encode()
        self.digest.update(entry)
        self.hashes[topic].update(entry)
        self.counts[topic] = self.counts.get(topic, 0) + 1
        self.spans.setdefault(topic, {'first_ns': str(ns)})['last_ns'] = str(ns)

    def verify(self, actual):
        if set(self.counts) != TOPICS or self.counts != actual.counts:
            raise ValueError('bag incomplete')
        for topic in TOPICS:
            if self.hashes[topic].digest() != actual.hashes[topic].digest():
                raise ValueError(f'bag timestamp mismatch: {topic}')


def export(root, pair):
    import cv2
    import numpy as np
    from rosbags.rosbag1 import Reader, Writer
    from rosbags.typesys import Stores, get_typestore

    store = get_typestore(Stores.ROS1_NOETIC)
    types = store.types
    Image, Imu = types['sensor_msgs/msg/Image'], types['sensor_msgs/msg/Imu']
    Header, Time = types['std_msgs/msg/Header'], types['builtin_interfaces/msg/Time']
    Vector3, Quaternion = types['geometry_msgs/msg/Vector3'], types['geometry_msgs/msg/Quaternion']

    out = root / 'output'
    dataset = (out / 'dataset').resolve()
    bag = out / f'{pair}.bag'
    temporary = bag.with_suffix('.bag.partial')
    temporary.unlink(missing_ok=True)
    expected, actual = BagIndex(), BagIndex()
    streams = [records(dataset, side) for side in ('left', 'right', None)]
    zeros = np.zeros(9)
    orientation_covariance = zeros.copy()
    orientation_covariance[0] = -1
    with Writer(temporary) as writer:
        connections = {
            topic: writer.add_connection(topic, (Imu if topic == IMU else Image).__msgtype__, typestore=store)
            for topic in ('/stereo/left', '/stereo/right', IMU)
        }
        for seq, (ns, item) in enumerate(heapq.merge(*streams, key=lambda row: row[0])):
            stamp = Time(sec=ns // 1_000_000_000, nanosec=ns % 1_000_000_000)
            if 'side' in item:
                path = (dataset / item['path']).resolve()
                if dataset not in path.parents:
                    raise ValueError('image path escapes dataset')
                image = cv2.imread(str(path), cv2.IMREAD_GRAYSCALE)
                if image is None or image.shape != (256, 320):
                    raise ValueError('invalid rectified image')
                msg = Image(header=Header(seq=seq, stamp=stamp, frame_id=f"pair{pair}_{item['side']}"),
                            height=256, width=320, encoding='mono8', is_bigendian=0, step=320,
                            data=np.frombuffer(image.tobytes(), np.uint8))
                topic = '/stereo/' + item['side']
            else:
                msg = Imu(header=Header(seq=seq, stamp=stamp, frame_id='imu'),
                          orientation=Quaternion(x=0.0, y=0.0, z=0.0, w=0.0),
                          orientation_covariance=orientation_covariance,
                          angular_velocity=Vector3(*map(float, item['angular_velocity'])),
                          angular_velocity_covariance=zeros,
                          linear_acceleration=Vector3(*map(float, item['linear_acceleration'])),
                          linear_acceleration_covariance=zeros)
                topic = IMU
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
    report = dict(complete=True, counts=expected.counts, readback_counts=actual.counts,
                  timestamp_sha256=actual.digest.hexdigest(), streams=expected.spans,
                  camera_time='exposure_midpoint')
    (out / 'bag-report.json').write_text(json.dumps(report, indent=2) + '\n')


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--mode', choices=['export'], required=True)
    parser.add_argument('--job-input', type=Path, required=True)
    source = parser.parse_args().job_input
    export(source.parent, json.loads(source.read_text())['parameters']['pair_id'])
