# Superbuild for the native calibration tools in algorithms/.
# Each tool keeps its own CMake project, C++ standard and flags, so they are built as
# separate ExternalProjects instead of add_subdirectory():
#   cmake -S . -B build -DCMAKE_INSTALL_PREFIX=$PWD/stage -DHSCALIB_WITH_KALIBR=ON
#   cmake --build build            # builds, runs each tool's tests if enabled, installs to the prefix
cmake_minimum_required(VERSION 3.16)
project(hscalib_engine_native NONE)
include(ExternalProject)

option(HSCALIB_WITH_TSCM "Build TSCM (Triple Sphere multi-camera calibration)" ON)
option(HSCALIB_WITH_FAST "Build ROS-free FAST-Calib2 (fast_calib, rig_calib, fast_visualize)" ON)
option(HSCALIB_WITH_KALIBR "Build ROS-free Kalibr native core and Python extensions" OFF)
option(HSCALIB_BUILD_TESTING "Build and run each tool's own tests" ON)
if(CMAKE_INSTALL_PREFIX_INITIALIZED_TO_DEFAULT)
  set(CMAKE_INSTALL_PREFIX "${CMAKE_BINARY_DIR}/stage" CACHE PATH "Install prefix" FORCE)
endif()
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

set(forwarded
  -DCMAKE_BUILD_TYPE=${CMAKE_BUILD_TYPE}
  -DCMAKE_INSTALL_PREFIX=${CMAKE_INSTALL_PREFIX}
  -DBUILD_TESTING=${HSCALIB_BUILD_TESTING})
foreach(variable CMAKE_PREFIX_PATH CMAKE_C_COMPILER CMAKE_CXX_COMPILER CMAKE_OSX_ARCHITECTURES
                 CMAKE_OSX_DEPLOYMENT_TARGET CMAKE_TOOLCHAIN_FILE Python3_EXECUTABLE
                 BLA_VENDOR Boost_ROOT)
  if(DEFINED ${variable})
    string(REPLACE ";" "$<SEMICOLON>" value "${${variable}}")
    list(APPEND forwarded "-D${variable}=${value}")
  endif()
endforeach()

if(HSCALIB_BUILD_TESTING)
  set(test_step TEST_BEFORE_INSTALL TRUE TEST_COMMAND ${CMAKE_CTEST_COMMAND} --output-on-failure)
else()
  set(test_step TEST_COMMAND "")
endif()

if(HSCALIB_WITH_TSCM)
  # Installs TSCM_Calib into <prefix>/bin; the SDK calibration component compiles the sources.
  ExternalProject_Add(tscm
    SOURCE_DIR ${CMAKE_SOURCE_DIR}/algorithms/tscm
    BINARY_DIR ${CMAKE_BINARY_DIR}/tscm
    BUILD_ALWAYS ON  # source edits must rebuild; the sub-build's own dependency tracking keeps it incremental
    CMAKE_ARGS ${forwarded}
    ${test_step})
endif()

if(HSCALIB_WITH_FAST)
  ExternalProject_Add(fast_calib
    SOURCE_DIR ${CMAKE_SOURCE_DIR}/algorithms/fast_calib
    BINARY_DIR ${CMAKE_BINARY_DIR}/fast_calib
    BUILD_ALWAYS ON
    CMAKE_ARGS ${forwarded}
    ${test_step})
endif()

if(HSCALIB_WITH_KALIBR)
  ExternalProject_Add(kalibr
    SOURCE_DIR ${CMAKE_SOURCE_DIR}/algorithms/kalibr/rosfree/cmake
    BINARY_DIR ${CMAKE_BINARY_DIR}/kalibr
    BUILD_ALWAYS ON
    CMAKE_ARGS ${forwarded}
    TEST_COMMAND "")
endif()
