import re
import unittest
from pathlib import Path


ROSFREE_ROOT = Path(__file__).resolve().parents[1]
CMAKE_ENTRY = ROSFREE_ROOT / "cmake" / "CMakeLists.txt"
BUILD_IMAGE = ROSFREE_ROOT / "docker" / "native-build.Dockerfile"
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
    def test_native_build_has_a_catkin_free_cmake_entry(self):
        self.assertTrue(CMAKE_ENTRY.is_file())
        source = CMAKE_ENTRY.read_text(encoding="utf-8")
        self.assertIn("project(kalibr_rosfree_native", source)
        self.assertNotRegex(source, re.compile(r"\bcatkin\b", re.IGNORECASE))
        self.assertNotRegex(
            source,
            re.compile(r"\b(rosbag|roslib|rospy|roscpp)\b", re.IGNORECASE),
        )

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

    def test_native_builder_base_image_is_a_build_argument_without_middleware_packages(self):
        self.assertTrue(BUILD_IMAGE.is_file())
        source = BUILD_IMAGE.read_text(encoding="utf-8")
        self.assertIn("ARG BASE_IMAGE=ubuntu:20.04", source)
        self.assertIn("FROM ${BASE_IMAGE}", source)
        self.assertIn("python3-opencv", source)
        self.assertNotRegex(source, re.compile(r"\b(ros-|catkin)", re.IGNORECASE))

    def test_native_build_script_runs_build_import_smoke_and_install(self):
        self.assertTrue(BUILD_SCRIPT.is_file())
        source = BUILD_SCRIPT.read_text(encoding="utf-8")
        self.assertIn("kalibr_rosfree_import_smoke", source)
        self.assertIn("cmake --install", source)
        self.assertIn("KalibrBindings.load()", source)
        self.assertNotRegex(
            source,
            re.compile(r"\b(rosbag|roslib|rospy|roscpp|catkin)\b", re.IGNORECASE),
        )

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
