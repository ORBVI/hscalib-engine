#!/usr/bin/env python3
"""Fail if any tracked file builds against, imports or runs ROS.

hscalib-engine and its algorithms build and run without ROS (no catkin, no
roscpp/rospy/rosbag, no ROS message packages, no ROS container images).  ROS1
*bag files* are still read and written by the pure-Python ``rosbags`` package,
which is not ROS and is not matched here.

    python3 tools/check_no_ros.py            # all tracked files
    python3 tools/check_no_ros.py PATH...    # specific files or directories
"""
from __future__ import annotations

import re
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
PATTERNS = {
    "catkin build": re.compile(r"find_package\s*\(\s*catkin|\bcatkin_[a-z_]+\b|\bcatkin_pkg\b"),
    "ROS C++ header": re.compile(r"#\s*include\s*[<\"]ros/"),
    "ROS C++ API": re.compile(r"\bros::[A-Za-z]"),
    "ROS package": re.compile(r"\b(?:rosbag|rospy|roscpp|roslib|rospkg|rostest|rosrun|roslaunch|rosparam)\b"),
    "ROS message package": re.compile(r"\b(?:sensor_msgs|geometry_msgs|std_msgs|cv_bridge|pcl_conversions|pcl_ros)\b"),
    "ROS image": re.compile(r"\bros:(?:noetic|melodic|kinetic|humble|jazzy)\b|\bros-(?:noetic|melodic|kinetic)-"),
}
# rosbags (pure Python) addresses ROS message *type names* such as
# 'sensor_msgs/msg/Image' to encode bag records; that is data, not a ROS dependency.
ALLOWED_LINE = re.compile(r"['\"](?:sensor_msgs|geometry_msgs|std_msgs|builtin_interfaces)/msg/[A-Za-z0-9]+['\"]")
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


def main(arguments):
    problems = []
    for path in files(arguments):
        try:
            text = path.read_text(encoding="utf-8")
        except (UnicodeDecodeError, IsADirectoryError, FileNotFoundError):
            continue
        for number, line in enumerate(text.splitlines(), 1):
            scrubbed = ALLOWED_LINE.sub("", line)
            for label, pattern in PATTERNS.items():
                if pattern.search(scrubbed):
                    problems.append(f"{path.relative_to(ROOT) if path.is_absolute() else path}:{number}: {label}: {line.strip()[:120]}")
    for problem in problems:
        print(problem)
    if problems:
        print(f"\n{len(problems)} ROS reference(s); the engine must build and run without ROS.", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main(sys.argv[1:]))
