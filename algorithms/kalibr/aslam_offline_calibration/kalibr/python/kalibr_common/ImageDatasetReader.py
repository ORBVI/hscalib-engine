import os
import numpy as np
import aslam_cv as acv
import sm

from . import DatasetSource as source


class BagImageDatasetReaderIterator(object):
  def __init__(self, dataset, indices=None):
    self.dataset = dataset
    if indices is None:
      self.indices = np.arange(dataset.numImages())
    else:
      self.indices = indices
    self.iter = self.indices.__iter__()

  def __iter__(self):
    return self

  def next(self):
    # required for python 2.x compatibility
    idx = next(self.iter)
    return self.dataset.getImage(idx)

  def __next__(self):
    idx = next(self.iter)
    return self.dataset.getImage(idx)


class BagImageDatasetReader(object):
  """Image stream of a dataset directory or a ROS1 bag (see ``DatasetSource``)."""

  def __init__(self, bagfile, imagetopic, bag_from_to=None, perform_synchronization=False, bag_freq=None):
    self.bagfile = bagfile
    self.topic = imagetopic
    self.stream_id = imagetopic
    self.perform_synchronization = perform_synchronization
    if imagetopic is None:
      raise RuntimeError("Please pass in the name of the image stream in {0}".format(bagfile))

    self.timestamp_corrector = sm.DoubleTimestampCorrector()
    if source.is_bag(bagfile):
      self.root = None
      self._bag = source.BagImageIndex(bagfile, imagetopic)
      if perform_synchronization:
        for header_ns, record_ns, _ in sorted(self._bag.rows, key=lambda row: row[1]):  # record order, as before
          self.timestamp_corrector.correctTimestamp(source.seconds(header_ns), source.seconds(record_ns))
      self._rows = [(header_ns, position) for position, (header_ns, _, _) in enumerate(self._bag.rows)]
    else:
      if perform_synchronization:
        raise RuntimeError("perform_synchronization needs record timestamps; a dataset directory has none")
      self.root = os.path.abspath(bagfile)
      self._rows = source.directory_images(self.root, imagetopic)

    # Rows are sorted by header time, as the original reader sorted the bag index.
    self.index = list(range(len(self._rows)))
    self.indices = np.arange(len(self._rows))

    if bag_from_to:
      self.indices = self.truncateIndicesFromTime(self.indices, bag_from_to)

    if bag_freq:
      self.indices = self.truncateIndicesFromFreq(self.indices, bag_freq)

  def _seconds(self, idx):
    return source.seconds(self._rows[idx][0])

  def truncateIndicesFromTime(self, indices, bag_from_to):
    timestamps = [self._seconds(idx) for idx in self.indices]
    bagstart = min(timestamps)
    baglength = max(timestamps) - bagstart

    # some value checking
    if bag_from_to[0] >= bag_from_to[1]:
      raise RuntimeError("Bag start time must be bigger than end time.".format(bag_from_to[0]))
    if bag_from_to[0] < 0.0:
      sm.logWarn("Bag start time of {0} s is smaller 0".format(bag_from_to[0]))
    if bag_from_to[1] > baglength:
      sm.logWarn("Bag end time of {0} s is bigger than the total length of {1} s".format(
          bag_from_to[1], baglength))

    # find the valid timestamps
    valid_indices = []
    for idx, timestamp in enumerate(timestamps):
      if timestamp >= (bagstart + bag_from_to[0]) and timestamp <= (bagstart + bag_from_to[1]):
        valid_indices.append(idx)
    sm.logWarn(
        "BagImageDatasetReader: truncated {0} / {1} images (from-to).".format(len(indices) - len(valid_indices), len(indices)))
    return valid_indices

  def truncateIndicesFromFreq(self, indices, freq):
    # some value checking
    if freq < 0.0:
      raise RuntimeError("Frequency {0} Hz is smaller 0".format(freq))

    # find the valid timestamps
    timestamp_last = -1
    valid_indices = []
    for idx in self.indices:
      timestamp = self._seconds(idx)
      if timestamp_last < 0.0:
        timestamp_last = timestamp
        valid_indices.append(idx)
        continue
      if (timestamp - timestamp_last) >= 1.0 / freq:
        timestamp_last = timestamp
        valid_indices.append(idx)
    sm.logWarn(
      "BagImageDatasetReader: truncated {0} / {1} images (frequency)".format(len(indices) - len(valid_indices), len(indices)))
    return valid_indices

  def __iter__(self):
    return self.readDataset()

  def readDataset(self):
    return BagImageDatasetReaderIterator(self, self.indices)

  def readDatasetShuffle(self):
    indices = self.indices
    np.random.shuffle(indices)
    return BagImageDatasetReaderIterator(self, indices)

  def numImages(self):
    return len(self.indices)

  def getImage(self, idx):
    ns, payload = self._rows[idx]
    if self.perform_synchronization:
      timestamp = acv.Time(self.timestamp_corrector.getLocalTime(source.seconds(ns)))
    else:
      timestamp = acv.Time(ns // source.NS, ns % source.NS)
    if self.root is None:
      img_data = source.decode_image_message(*self._bag.message(payload))
    else:
      img_data = source.read_image_file(self.root, payload)
    return (timestamp, img_data)
