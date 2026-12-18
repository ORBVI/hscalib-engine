"""ROS-free guarantees: the no-ROS check, the native VINS runner and its Kalibr commands."""
import json
import subprocess
import sys
from pathlib import Path

import pytest

from hscalib_core import vins_solve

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


def test_solve_runs_the_production_kalibr_flags_through_the_given_prefix(tmp_path):
    bag = tmp_path / '2.bag'
    stages = dict(vins_solve.commands(['py', 'kalibr_native.py', '--run'], bag, tmp_path / 'imu.yaml', 30))
    camera, imucam = stages['camera'], stages['imucam']
    assert camera[:4] == ['py', 'kalibr_native.py', '--run', 'kalibr_calibrate_cameras']
    assert camera[camera.index('--models') + 1:][:2] == ['pinhole-radtan', 'pinhole-radtan']
    assert camera[camera.index('--topics') + 1:][:2] == ['/stereo/left', '/stereo/right']
    assert imucam[3] == 'kalibr_calibrate_imu_camera'
    assert imucam[imucam.index('--cams') + 1] == str(tmp_path / '2-camchain.yaml')
    assert imucam[imucam.index('--max-iter') + 1] == '30'
    assert imucam[imucam.index('--timeoffset-padding') + 1] == '0.08'
    assert '--dont-show-report' in camera and '--dont-show-report' in imucam


def test_solve_rejects_profiles_without_a_native_solver(tmp_path):
    source = tmp_path / 'job-input.json'
    source.write_text(json.dumps(dict(parameters=dict(solve_profile='lite_front_right'))))
    pytest.importorskip('yaml')
    with pytest.raises(ValueError, match='没有原生实现'):
        vins_solve.solve(source, ['kalibr'])


def test_native_runner_requires_the_kalibr_install(tmp_path):
    result = run(RUNNER, '--mode', 'solve', '--job-input', tmp_path / 'job-input.json')
    assert result.returncode == 2 and '--kalibr-prefix' in result.stderr
    result = run(RUNNER, '--kalibr-prefix', tmp_path, '--run', 'kalibr_bagcreater')
    assert result.returncode != 0 and 'unsupported Kalibr CLI' in result.stderr


def test_default_imu_noise_model_is_shipped():
    text = (ROOT / 'config' / 'vins' / 'icm42688.yaml').read_text()
    assert 'rostopic: /timesync/imu/data' in text and 'update_rate: 200.0' in text
