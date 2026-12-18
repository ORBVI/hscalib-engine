"""ROS-free guarantees: the no-ROS check and the native VINS runner."""
import json
import subprocess
import sys
from pathlib import Path

import pytest


ROOT = Path(__file__).resolve().parent.parent
CHECK = ROOT / 'tools' / 'check_no_ros.py'
RUNNER = ROOT / 'scripts' / 'kalibr_native.py'


def run(*args):
    return subprocess.run([sys.executable, *map(str, args)], capture_output=True, text=True, cwd=ROOT)


def test_tracked_files_have_no_ros_reference():
    result = run(CHECK)
    assert result.returncode == 0, result.stdout + result.stderr


@pytest.mark.parametrize('line', [
    'find_package(' + 'catkin REQUIRED)',
    '#include <' + 'ros/ros.h>',
    'import ' + 'ros' + 'bag',
    'from sensor' + '_msgs.msg import Image',
    'FROM ros:' + 'noetic-ros-base',
    'ros' + '::NodeHandle nh;',
    # catkin
    '  <buildtool' + '_depend>catkin</buildtool' + '_depend>',
    'apt-get install -y python3-cat' + 'kin-tools',
    # ROS install packages and environment
    'apt-get install -y ros-' + 'noetic-cv-bridge',
    'sudo apt install ros-' + 'humble-desktop',
    'apt-get install ro' + 's-${ROS_DIS' + 'TRO}-tf2',
    'source /opt/' + 'ros/noetic/setup.bash',
    '. /opt/' + 'ros/humble/setup.sh',
    # ROS 2
    'import rcl' + 'py',
    'find_package(ament' + '_cmake REQUIRED)',
    'col' + 'con build --symlink-install',
    # ROS commands
    'ros' + 'core &',
    'ros' + 'dep install --from-paths src',
    'ros' + 'topic echo /imu',
    # ROS headers
    '#include <' + 'tf/transform_listener.h>',
    '#include <livox_ros' + '_driver/CustomMsg.h>',
    '#include <image' + '_transport/publisher.h>',
    # ROS Python packages
    'import tf2' + '_ros',
    'from message' + '_filters import Subscriber',
    # Docker
    'docker' + ' build -t image .',
    'docker' + ' run --rm image',
    'see the Docker' + 'file in this directory',
])
def test_check_rejects_ros(tmp_path, line):
    sample = tmp_path / 'sample.txt'
    sample.write_text(line + '\n')
    assert run(CHECK, sample).returncode == 1, line


@pytest.mark.parametrize('name', ['Docker' + 'file', 'Docker' + 'file.dev', 'native-build.Docker' + 'file'])
def test_check_rejects_container_recipe_files(tmp_path, name):
    sample = tmp_path / name
    sample.write_text('# empty\n')
    assert run(CHECK, sample).returncode == 1


def test_check_accepts_pure_python_bag_io(tmp_path):
    sample = tmp_path / 'sample.py'
    sample.write_text("from rosbags.rosbag1 import Writer\nImage = types['sensor_msgs/msg/Image']\n"
                      "Imu = types['sensor_msgs/msg/Imu']\n")
    assert run(CHECK, sample).returncode == 0


def test_check_accepts_the_kalibr_stream_name_key(tmp_path):
    sample = tmp_path / 'imu.yaml'
    sample.write_text('rostopic: /timesync/imu/data\n' 'cam0:\n' '  rostopic: /stereo/left\n')
    code = tmp_path / 'reader.py'
    code.write_text("topic = camera['rostopic']\nnoise.get('rostopic')\n")
    assert run(CHECK, sample, code).returncode == 0


def test_native_runner_requires_the_kalibr_install(tmp_path):
    result = run(RUNNER, '--mode', 'solve', '--job-input', tmp_path / 'job-input.json')
    assert result.returncode == 2 and '--kalibr-prefix' in result.stderr
    result = run(RUNNER, '--kalibr-prefix', tmp_path, '--run', 'kalibr_bagcreater')
    assert result.returncode != 0 and 'unsupported Kalibr CLI' in result.stderr


def test_python_seed_is_taken_by_the_runner_and_not_passed_to_kalibr(tmp_path, monkeypatch):
    import importlib.util

    spec = importlib.util.spec_from_file_location('kalibr_native_under_test', RUNNER)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    calls = []
    monkeypatch.setattr(module, 'run_cli', lambda *args: calls.append(args))
    argv = ['--kalibr-prefix', str(tmp_path), '--run', 'kalibr_calibrate_cameras', '--bag', 'x.bag',
            '--no-shuffle', '--python-seed', '7']
    assert module.main(argv) == 0
    assert calls == [(str(tmp_path), 'kalibr_calibrate_cameras', ['--bag', 'x.bag', '--no-shuffle'], 7)]
    calls.clear()
    assert module.main(argv[:-2]) == 0
    assert calls[0][3] is None


def test_pinhole_focal_initialisation_pairs_rows_only():
    # One circle is fitted per board row; pairing up to cols() read past the end (see algorithms/UPSTREAM.md).
    source = (ROOT / 'algorithms/kalibr/aslam_cv/aslam_cameras/include/aslam/cameras/implementation/'
              'PinholeProjection.hpp').read_text()
    assert 'for (size_t k=j+1; k<target.rows(); ++k)' in source
    assert 'k<target.cols()' not in source
