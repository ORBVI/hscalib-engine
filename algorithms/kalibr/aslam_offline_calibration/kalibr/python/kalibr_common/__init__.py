# Import the numpy to Eigen type conversion.
import numpy_eigen
from .ConfigReader import *
from .TargetExtractor import *


def __getattr__(name):
    """Load the dataset readers (OpenCV, optional rosbags) only when a CLI asks for them."""
    if name == "BagImageDatasetReader":
        from .ImageDatasetReader import BagImageDatasetReader
        return BagImageDatasetReader
    if name == "BagImuDatasetReader":
        from .ImuDatasetReader import BagImuDatasetReader
        return BagImuDatasetReader
    raise AttributeError("module {0!r} has no attribute {1!r}".format(__name__, name))
