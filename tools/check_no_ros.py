#!/usr/bin/env python3
"""Fail if any tracked file builds against, imports, installs or runs ROS, or needs Docker.

hscalib-engine and its algorithms build and run natively, without ROS (no catkin,
ament or colcon, no roscpp/rospy/rclpy/rosbag, no ROS message, tf or transport
packages, no ROS apt packages or /opt/ros environment, no ROS command line tools)
and without containers (no Docker images, Dockerfiles or docker commands).  ROS1
*bag files* are still read and written by the pure-Python ``rosbags`` package,
which is not ROS and is not matched here; neither are quoted ROS message *type
names* such as 'sensor_msgs/msg/Imu' that ``rosbags`` uses to encode records.

    python3 tools/check_no_ros.py            # all tracked files
    python3 tools/check_no_ros.py PATH...    # specific files or directories
"""
from __future__ import annotations

import re
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
ROS_DISTROS = (
    "boxturtle|cturtle|diamondback|electric|fuerte|groovy|hydro|indigo|jade|kinetic|lunar|melodic|noetic"
    "|ardent|bouncy|crystal|dashing|eloquent|foxy|galactic|humble|iron|jazzy|kilted|lyrical|rolling"
)
PATTERNS = {
    "catkin build": re.compile(
        r"find_package\s*\(\s*catkin|\bcatkin_[a-z_]+\b|\bcatkin_pkg\b|\bcatkin-tools\b|\bbuildtool_depend\b"
        r"|\bcatkin\s+(?:build|make|init|config|test)\b|\bcatkin_make\b"),
    "ROS 2 build": re.compile(r"\bament_[a-z_]+\b|\bcolcon\b|\brclpy\b|\brclcpp\b|\brosidl_[a-z_]+\b"),
    "ROS C++ header": re.compile(
        r"#\s*include\s*[<\"](?:ros|tf|tf2_ros|tf_conversions|image_transport|message_filters|livox_ros_driver2?"
        r"|nodelet|pluginlib|dynamic_reconfigure|eigen_conversions|rosbag)/"),
    "ROS C++ API": re.compile(r"\bros::[A-Za-z]|\brclcpp::[A-Za-z]"),
    "ROS package": re.compile(
        r"\b(?:rosbag|rospy|roscpp|roslib|rospkg|rostest|rosrun|roslaunch|rosparam|rosdep|roscore|rostopic"
        r"|rosnode|rosservice|rosmsg|rossrv|rosbuild|rosmake|rosdistro|rosinstall|roswtf)\b"),
    "ROS message package": re.compile(
        r"\b(?:sensor_msgs|geometry_msgs|std_msgs|nav_msgs|visualization_msgs|livox_ros_driver2?|cv_bridge"
        r"|pcl_conversions|pcl_ros|image_transport|message_filters|tf2_ros|tf2_msgs|tf_conversions)\b"),
    "ROS Python tf": re.compile(r"^\s*(?:import\s+tf2?(?:\s|$|,|\.)|from\s+tf2?(?:\.|\s+import\b))"),
    "ROS install": re.compile(rf"\bros-(?:{ROS_DISTROS}|\$\{{?ROS_DISTRO\}}?)-|/opt/ros\b|\bROS_DISTRO\b|\bROS_PACKAGE_PATH\b"),
    "ROS image": re.compile(rf"\bros:(?:{ROS_DISTROS})\b|\bosrf/ros\b"),
    "Docker": re.compile(r"\bdocker(?:-compose|\s+(?:build|run|compose|pull|push|exec|create|image))\b|\bDockerfile\b",
                         re.IGNORECASE),
}
# Files that are themselves container recipes.
CONTAINER_FILE = re.compile(r"(?i)^(?:Dockerfile.*|.+\.Dockerfile|docker-compose.*\.ya?ml|compose\.ya?ml|\.dockerignore)$")
# rosbags (pure Python) addresses ROS message *type names* such as
# 'sensor_msgs/msg/Image' to encode bag records; that is data, not a ROS dependency.
ALLOWED = re.compile(r"['\"](?:sensor_msgs|geometry_msgs|std_msgs|builtin_interfaces)/msg/[A-Za-z0-9]+['\"]")
# Kalibr's sensor configuration files keep the upstream key name `rostopic`
# (the stream name of a camera or IMU in a dataset); it is a YAML key, not the ROS tool.
ALLOWED_KEY = re.compile(r"^\s*-?\s*rostopic:|\[\s*['\"]rostopic['\"]\s*\]|\.get\(\s*['\"]rostopic['\"]|['\"]\s*-?\s*rostopic['\"]?\s*:")
SKIP = {"tools/check_no_ros.py"}


def files(arguments):
    if arguments:
        for argument in arguments:
            path = Path(argument)
            yield from (p for p in path.rglob("*") if p.is_file()) if path.is_dir() else [path]
        return
    listed = subprocess.run(["git", "ls-files", "-z"], cwd=ROOT, check=True, capture_output=True).stdout
    for name in listed.decode().split("\0"):
        if name and name not in SKIP:
            yield ROOT / name


def display(path):
    try:
        return path.resolve().relative_to(ROOT).as_posix()
    except ValueError:
        return str(path)


def scan(paths):
    problems = []
    for path in paths:
        if CONTAINER_FILE.match(path.name):
            problems.append(f"{display(path)}: container recipe file")
        try:
            text = path.read_text(encoding="utf-8")
        except (UnicodeDecodeError, IsADirectoryError, FileNotFoundError):
            continue
        for number, line in enumerate(text.splitlines(), 1):
            scrubbed = ALLOWED_KEY.sub("", ALLOWED.sub("", line))
            for label, pattern in PATTERNS.items():
                if pattern.search(scrubbed):
                    problems.append(f"{display(path)}:{number}: {label}: {line.strip()[:120]}")
    return problems


def main(arguments):
    problems = scan(files(arguments))
    for problem in problems:
        print(problem)
    if problems:
        print(f"\n{len(problems)} ROS or container reference(s); the engine must build and run natively without ROS.",
              file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main(sys.argv[1:]))
