import re
import unittest
from pathlib import Path


ROSFREE_ROOT = Path(__file__).resolve().parents[1]
PRODUCTION_ROOTS = (ROSFREE_ROOT / "python", ROSFREE_ROOT / "cmake")
FORBIDDEN = (
    re.compile(r"\bimport\s+(rosbag|rospy|roslib|rospkg)\b"),
    re.compile(r"\bfrom\s+(rosbag|rospy|roslib|rospkg|sensor_msgs|geometry_msgs)\b"),
    re.compile(r"\bcv_bridge\b"),
    re.compile(r"find_package\s*\(\s*catkin\b", re.IGNORECASE),
    re.compile(r"\bcatkin_(package|install|python_setup)\b"),
)


class RosfreeDependencyGuardTest(unittest.TestCase):
    def test_production_sources_have_no_ros_or_catkin_dependencies(self):
        violations = []
        for root in PRODUCTION_ROOTS:
            if not root.exists():
                continue
            for path in sorted(item for item in root.rglob("*") if item.is_file()):
                if "__pycache__" in path.parts:
                    continue
                text = path.read_text(encoding="utf-8")
                for pattern in FORBIDDEN:
                    if pattern.search(text):
                        violations.append(f"{path.relative_to(ROSFREE_ROOT)}:{pattern.pattern}")
        self.assertEqual([], violations)


if __name__ == "__main__":
    unittest.main()
