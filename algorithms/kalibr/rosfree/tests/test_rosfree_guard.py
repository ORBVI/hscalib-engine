"""The standalone build and the runtime of the ROS-free Kalibr use no catkin, ROS Python
packages, ROS bag/message libraries, ROS headers or containers.

The forbidden names are assembled from fragments so that this file itself passes the
repository-wide ``tools/check_no_ros.py`` scan.
"""
import re
import unittest
from pathlib import Path


ROSFREE_ROOT = Path(__file__).resolve().parents[1]
KALIBR_ROOT = ROSFREE_ROOT.parent
TESTS = ROSFREE_ROOT / "tests"
BUILD_FILES = (
    ROSFREE_ROOT / "cmake" / "CMakeLists.txt",
    ROSFREE_ROOT / "scripts" / "build_native.sh",
    KALIBR_ROOT / "build_macos.sh",
    ROSFREE_ROOT / "deps" / "apt-ubuntu-22.04.txt",
    ROSFREE_ROOT / "deps" / "requirements.txt",
    ROSFREE_ROOT / "deps" / "environment.yml",
)

ROS_PYTHON = ["ros" + name for name in ("bag", "py", "lib", "pkg", "cpp", "launch", "param")]
ROS_MESSAGES = [name + "_msgs" for name in ("sensor", "geometry", "std", "nav")] + ["cv" + "_bridge", "tf2" + "_ros",
                                                                                     "message" + "_filters"]
ROS_HEADER_DIRS = ["ro" + "s", "t" + "f", "tf2" + "_ros", "image" + "_transport", "message" + "_filters",
                   "livox" + "_ros_driver", "livox" + "_ros_driver2"]
CATKIN = "cat" + "kin"
FORBIDDEN = (
    re.compile(r"^\s*import\s+(?:%s)\b" % "|".join(ROS_PYTHON + ROS_MESSAGES), re.MULTILINE),
    re.compile(r"^\s*from\s+(?:%s)\b" % "|".join(ROS_PYTHON + ROS_MESSAGES), re.MULTILINE),
    re.compile(r"#\s*include\s*[<\"](?:%s)/" % "|".join(ROS_HEADER_DIRS)),
    re.compile(r"find_package\s*\(\s*%s\b" % CATKIN, re.IGNORECASE),
    re.compile(r"\b%s_(?:package|install_python|python_setup|simple)\b" % CATKIN),
    re.compile(r"\bro" + r"s::|\bros-(?:no" + r"etic|mel" + r"odic|hum" + r"ble|jaz" + r"zy)-|/opt/ro" + r"s\b"),
)


def text_files(root):
    for path in sorted(item for item in root.rglob("*") if item.is_file()):
        if "__pycache__" in path.parts or TESTS in path.parents or path.name.startswith("."):
            continue
        try:
            yield path, path.read_text(encoding="utf-8")
        except UnicodeDecodeError:
            continue


class RosfreeDependencyGuardTest(unittest.TestCase):
    def test_build_files_name_no_catkin_ros_or_container(self):
        words = re.compile(r"\b(?:%s|%s|%s)\b" % (CATKIN, "|".join(ROS_PYTHON), "dock" + "er"), re.IGNORECASE)
        for path in BUILD_FILES:
            with self.subTest(path=path.name):
                self.assertTrue(path.is_file())
                source = path.read_text(encoding="utf-8")
                # Comments may say what the build does without; code lines may not use it.
                code = "\n".join(line.split("#", 1)[0] for line in source.splitlines()
                                 if not line.lstrip().startswith("#include"))
                self.assertNotRegex(code, words)
                for pattern in FORBIDDEN:
                    self.assertNotRegex(source, pattern)

    def test_runtime_and_compiled_sources_have_no_ros_or_catkin_dependencies(self):
        violations = []
        for path, text in text_files(KALIBR_ROOT):
            for pattern in FORBIDDEN:
                match = pattern.search(text)
                if match:
                    violations.append("{0}: {1}".format(path.relative_to(KALIBR_ROOT), match.group(0).strip()))
        self.assertEqual([], violations)

    def test_no_container_recipe_ships_with_the_build(self):
        recipes = [path.relative_to(KALIBR_ROOT) for path in KALIBR_ROOT.rglob("*")
                   if path.is_file() and re.match(r"(?i)^(?:dock" + r"erfile.*|.+\.dock" + r"erfile)$", path.name)]
        self.assertEqual([], recipes)


if __name__ == "__main__":
    unittest.main()
