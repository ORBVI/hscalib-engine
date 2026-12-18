import sm
import numpy as np
import aslam_cv as acv

from . import DatasetSource as source


class BagImuDatasetReaderIterator(object):
    def __init__(self,dataset,indices=None):
        self.dataset = dataset
        if indices is None:
            self.indices = np.arange(dataset.numMessages())
        else:
            self.indices = indices
        self.iter = self.indices.__iter__()
    def __iter__(self):
        return self
    def next(self):
        # required for python 2.x compatibility
        idx = next(self.iter)
        return self.dataset.getMessage(idx)
    def __next__(self):
        idx = next(self.iter)
        return self.dataset.getMessage(idx)

class BagImuDatasetReader(object):
    """IMU stream of a dataset directory or a ROS1 bag (see ``DatasetSource``)."""

    def __init__(self, bagfile, imutopic, bag_from_to=None, perform_synchronization=False):
        self.bagfile = bagfile
        self.topic = imutopic
        self.stream_id = imutopic
        self.perform_synchronization = perform_synchronization
        if imutopic is None:
            raise RuntimeError("Please pass in the name of the imu stream in {0}".format(bagfile))

        self.timestamp_corrector = sm.DoubleTimestampCorrector()
        if source.is_bag(bagfile):
            rows = source.bag_messages(bagfile, imutopic)
            if perform_synchronization:
                for header_ns, record_ns, _, _ in sorted(rows, key=lambda row: row[1]):  # record order, as before
                    self.timestamp_corrector.correctTimestamp(source.seconds(header_ns), source.seconds(record_ns))
            self._rows = []
            for header_ns, record_ns, _, m in rows:
                self._rows.append((header_ns,
                                   [m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z],
                                   [m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z]))
        else:
            if perform_synchronization:
                raise RuntimeError("perform_synchronization needs record timestamps; a dataset directory has none")
            self._rows = source.directory_imu(bagfile)

        # Rows are sorted by header time, as the original reader sorted the bag index.
        self.index = list(range(len(self._rows)))
        self.indices = np.arange(len(self._rows))

        if bag_from_to:
            self.indices = self.truncateIndicesFromTime(self.indices, bag_from_to)

    def truncateIndicesFromTime(self, indices, bag_from_to):
        timestamps = [source.seconds(self._rows[idx][0]) for idx in self.indices]

        bagstart = min(timestamps)
        baglength = max(timestamps)-bagstart
        print("bagstart", bagstart)
        print("baglength", baglength)
        #some value checking
        if bag_from_to[0]>=bag_from_to[1]:
            raise RuntimeError("Bag start time must be bigger than end time.".format(bag_from_to[0]))
        if bag_from_to[0]<0.0:
            sm.logWarn("Bag start time of {0} s is smaller 0".format(bag_from_to[0]) )
        if bag_from_to[1]>baglength:
            sm.logWarn("Bag end time of {0} s is bigger than the total length of {1} s".format(bag_from_to[1], baglength) )

        #find the valid timestamps
        valid_indices = []
        for idx, timestamp in enumerate(timestamps):
             if timestamp>=(bagstart+bag_from_to[0]) and timestamp<=(bagstart+bag_from_to[1]):
                 valid_indices.append(idx)
        sm.logWarn("BagImuDatasetReader: truncated {0} / {1} messages.".format(len(indices)-len(valid_indices), len(indices)))

        return valid_indices

    def __iter__(self):
        return self.readDataset()

    def readDataset(self):
        return BagImuDatasetReaderIterator(self, self.indices)

    def readDatasetShuffle(self):
        indices = self.indices
        np.random.shuffle(indices)
        return BagImuDatasetReaderIterator(self,indices)

    def numMessages(self):
        return len(self.indices)

    def getMessage(self,idx):
        ns, gyro, acc = self._rows[idx]
        if self.perform_synchronization:
            timestamp = acv.Time(self.timestamp_corrector.getLocalTime(source.seconds(ns)))
        else:
            timestamp = acv.Time(ns // source.NS, ns % source.NS)
        omega = np.array(gyro, dtype=float)
        alpha = np.array(acc, dtype=float)

        return (timestamp, omega, alpha)
