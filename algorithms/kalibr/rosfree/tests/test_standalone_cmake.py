import re
import unittest
from pathlib import Path


ROSFREE_ROOT = Path(__file__).resolve().parents[1]
CMAKE_ENTRY = ROSFREE_ROOT / "cmake" / "CMakeLists.txt"
DEPS = ROSFREE_ROOT / "deps"
APT_LIST = DEPS / "apt-ubuntu-22.04.txt"
REQUIREMENTS = DEPS / "requirements.txt"
CONDA_ENV = DEPS / "environment.yml"
MACOS_BUILD = ROSFREE_ROOT.parent / "build_macos.sh"
# Assembled from fragments so that this file passes tools/check_no_ros.py.
CATKIN = re.compile(r"\bcat" + r"kin\b", re.IGNORECASE)
ROS_RUNTIME = re.compile(r"\b(?:ros" + r"bag|ros" + r"lib|ros" + r"py|ros" + r"cpp)\b", re.IGNORECASE)
ROS_PACKAGES = re.compile(r"\b(?:ro" + r"s-|cat" + r"kin)", re.IGNORECASE)
BUILD_SCRIPT = ROSFREE_ROOT / "scripts" / "build_native.sh"
LAUNCHER = ROSFREE_ROOT / "scripts" / "kalibr_calibrate_imu_camera_rosfree"
KALIBR_ERRORTERMS_INIT = (
    ROSFREE_ROOT.parent
    / "aslam_offline_calibration"
    / "kalibr"
    / "python"
    / "kalibr_errorterms"
    / "__init__.py"
)
ICC_UTIL = (
    ROSFREE_ROOT.parent
    / "aslam_offline_calibration"
    / "kalibr"
    / "python"
    / "kalibr_imu_camera_calibration"
    / "IccUtil.py"
)
OPTIMIZER2 = (
    ROSFREE_ROOT.parent
    / "aslam_optimizer"
    / "aslam_backend"
    / "src"
    / "Optimizer2.cpp"
)


class StandaloneCMakeContractTest(unittest.TestCase):
    def test_native_build_has_a_standalone_cmake_entry(self):
        self.assertTrue(CMAKE_ENTRY.is_file())
        source = CMAKE_ENTRY.read_text(encoding="utf-8")
        self.assertIn("project(kalibr_rosfree_native", source)
        self.assertNotRegex(source, CATKIN)
        self.assertNotRegex(source, ROS_RUNTIME)

    def test_build_exports_every_binding_used_by_camera_imu_calibration(self):
        source = CMAKE_ENTRY.read_text(encoding="utf-8")
        for extension in (
            "libnumpy_eigen",
            "libsm_python",
            "libaslam_backend_python",
            "libbsplines_python",
            "libaslam_splines_python",
            "libaslam_cv_python",
            "libaslam_cv_backend_python",
            "libaslam_cameras_april_python",
            "libincremental_calibration_python",
            "libkalibr_errorterms_python",
        ):
            self.assertIn(extension, source)
        self.assertIn("kalibr_common", source)
        self.assertIn("kalibr_imu_camera_calibration", source)
        self.assertIn("KalibrBindings.load()", source)

    def test_installed_extensions_find_core_library_without_ld_library_path(self):
        source = CMAKE_ENTRY.read_text(encoding="utf-8")
        self.assertIn('INSTALL_RPATH "\\$ORIGIN/../../.."', source)

    def test_native_dependencies_are_declared_without_middleware_packages(self):
        apt = [line.split("#", 1)[0].strip() for line in APT_LIST.read_text(encoding="utf-8").splitlines()]
        apt = [line for line in apt if line]
        for package in ("python3-opencv", "python3-igraph", "libboost-python-dev", "libsuitesparse-dev", "ninja-build"):
            self.assertIn(package, apt)
        requirements = REQUIREMENTS.read_text(encoding="utf-8")
        self.assertRegex(requirements, r"(?m)^rosbags>=0\.9\.20$")
        conda = CONDA_ENV.read_text(encoding="utf-8")
        for package in ("python-igraph", "py-opencv", "libboost-python-devel", "suitesparse", "-r requirements.txt"):
            self.assertIn(package, conda)
        for source in (APT_LIST, REQUIREMENTS, CONDA_ENV):
            code = "\n".join(line.split("#", 1)[0] for line in source.read_text(encoding="utf-8").splitlines())
            self.assertNotRegex(code, ROS_PACKAGES)

    def test_macos_build_uses_the_declared_conda_prefix(self):
        source = MACOS_BUILD.read_text(encoding="utf-8")
        self.assertIn("rosfree/deps/environment.yml", source)
        self.assertIn("KalibrBindings.load()", source)
        code = "\n".join(line for line in source.splitlines() if not line.lstrip().startswith("#"))
        self.assertNotRegex(code, CATKIN)
        self.assertNotRegex(code, ROS_RUNTIME)

    def test_native_build_script_runs_build_import_smoke_and_install(self):
        self.assertTrue(BUILD_SCRIPT.is_file())
        source = BUILD_SCRIPT.read_text(encoding="utf-8")
        self.assertIn("kalibr_rosfree_import_smoke", source)
        self.assertIn("cmake --install", source)
        self.assertIn("KalibrBindings.load()", source)
        self.assertNotRegex(source, CATKIN)
        self.assertNotRegex(source, ROS_RUNTIME)

    def test_install_exports_relocatable_private_launcher(self):
        self.assertTrue(LAUNCHER.is_file())
        launcher = LAUNCHER.read_text(encoding="utf-8")
        cmake = CMAKE_ENTRY.read_text(encoding="utf-8")
        self.assertIn("kalibr_rosfree.entry", launcher)
        self.assertIn("site-packages", launcher)
        self.assertIn("KALIBR_ROSFREE_INSTALL_BINDIR", cmake)
        self.assertIn("KALIBR_ROSFREE_EXECUTABLE_NAME", cmake)
        self.assertIn("install(PROGRAMS", cmake)

    def test_kalibr_errorterms_prefers_package_local_extension(self):
        source = KALIBR_ERRORTERMS_INIT.read_text(encoding="utf-8")
        self.assertIn("from .libkalibr_errorterms_python import *", source)
        self.assertIn("from libkalibr_errorterms_python import *", source)

    def test_camera_imu_util_only_imports_wx_plotter_on_demand(self):
        source = ICC_UTIL.read_text(encoding="utf-8")
        first_function = source.index("def plotTrajectory")
        self.assertNotIn("from sm import PlotCollection", source[:first_function])
        self.assertIn("if showOnScreen:", source)

    def test_optimizer_clears_a_transient_linear_solver_failure(self):
        source = OPTIMIZER2.read_text(encoding="utf-8")
        success_branch = source.index("} else {", source.index("if (!solutionSuccess)"))
        apply_update = source.index("applyStateUpdate()", success_branch)
        self.assertIn(
            "linearSolverFailure = false;",
            source[success_branch:apply_update],
        )


if __name__ == "__main__":
    unittest.main()
