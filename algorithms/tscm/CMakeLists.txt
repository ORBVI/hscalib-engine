# SPDX-License-Identifier: MPL-2.0
# TSCM: Triple Sphere multi-fisheye calibration (clean-room implementation, see docs/DESIGN.md).
#   cmake -S . -B build -DCMAKE_BUILD_TYPE=Release && cmake --build build && ctest --test-dir build
# Targets kept for existing consumers:
#   tscm_calibration_core     OBJECT library with the whole calibration (SDK: $<TARGET_OBJECTS:...>)
#   tscm_calibration_options  option parsing and dataset discovery only
#   TSCM_Calib                command line tool
cmake_minimum_required(VERSION 3.16)
project(TSCM_Calib LANGUAGES CXX)

if(CMAKE_SOURCE_DIR STREQUAL PROJECT_SOURCE_DIR)
  set(TSCM_TOP_LEVEL ON)
else()
  set(TSCM_TOP_LEVEL OFF)
endif()
# Inside a parent project (the SDK calibration component) the parent's build type, compiler
# flags and standard apply; only a stand-alone build picks its own defaults.
if(TSCM_TOP_LEVEL AND NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()
if(NOT DEFINED CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()

option(TSCM_BUILD_GUI "Accepted for compatibility; this implementation has no GUI" OFF)
if(TSCM_BUILD_GUI)
  message(WARNING "TSCM_BUILD_GUI is ignored: the calibration tool is command line only")
endif()

# OpenCV >= 4.5 (Ubuntu 22.04 ships 4.5.4); results are reported with the OpenCV version used.
find_package(OpenCV 4.5 REQUIRED COMPONENTS core imgproc imgcodecs calib3d)
find_package(Ceres REQUIRED)
find_package(Threads REQUIRED)
if(TARGET Ceres::ceres)
  set(TSCM_CERES Ceres::ceres)
else()
  set(TSCM_CERES ${CERES_LIBRARIES})
endif()

function(tscm_compile_options target)
  if(MSVC)
    target_compile_options(${target} PRIVATE /W3 /bigobj /permissive- /utf-8)
    target_compile_definitions(${target} PRIVATE NOMINMAX _USE_MATH_DEFINES)
  else()
    target_compile_options(${target} PRIVATE -Wall -Wextra)
  endif()
endfunction()

add_library(tscm_calibration_options STATIC calibration_options.cpp)
target_include_directories(tscm_calibration_options PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
set_target_properties(tscm_calibration_options PROPERTIES POSITION_INDEPENDENT_CODE ON)
tscm_compile_options(tscm_calibration_options)

add_library(tscm_calibration_core OBJECT
  calibration_options.cpp
  calibration_transform.cpp
  calibration_solver.cpp
  camera_calibration.cpp
  DetectCorner/chessboard.cpp
  DetectCorner/findCorner.cpp)
target_include_directories(tscm_calibration_core PUBLIC
  ${CMAKE_CURRENT_SOURCE_DIR} ${CMAKE_CURRENT_SOURCE_DIR}/DetectCorner ${OpenCV_INCLUDE_DIRS})
target_link_libraries(tscm_calibration_core PUBLIC ${OpenCV_LIBS} ${TSCM_CERES} Threads::Threads)
set_target_properties(tscm_calibration_core PROPERTIES POSITION_INDEPENDENT_CODE ON)
tscm_compile_options(tscm_calibration_core)

add_executable(TSCM_Calib tscm_main.cpp)
target_link_libraries(TSCM_Calib PRIVATE tscm_calibration_core)
tscm_compile_options(TSCM_Calib)

if(TSCM_TOP_LEVEL)
  install(TARGETS TSCM_Calib RUNTIME DESTINATION bin)
endif()

include(CTest)
if(BUILD_TESTING)
  add_library(tscm_synthetic STATIC tests/synthetic_scene.cpp)
  target_link_libraries(tscm_synthetic PUBLIC tscm_calibration_core)
  target_include_directories(tscm_synthetic PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/tests)
  tscm_compile_options(tscm_synthetic)

  add_executable(tscm_synthesize tools/tscm_synthesize.cpp)
  target_link_libraries(tscm_synthesize PRIVATE tscm_synthetic)
  tscm_compile_options(tscm_synthesize)

  foreach(name IN ITEMS triple_sphere_camera checkerboard_detector calibration_solver
                        multi_calib_pose synthetic_calibration)
    add_executable(test_${name} tests/test_${name}.cpp)
    target_link_libraries(test_${name} PRIVATE tscm_synthetic)
    tscm_compile_options(test_${name})
    add_test(NAME ${name} COMMAND test_${name})
  endforeach()
  add_executable(test_calibration_options tests/test_calibration_options.cpp)
  target_link_libraries(test_calibration_options PRIVATE tscm_calibration_options)
  add_test(NAME calibration_options COMMAND test_calibration_options)
  # End to end: render a four-camera dataset, run the command line tool, check the result.
  add_test(NAME cli_end_to_end
    COMMAND ${CMAKE_COMMAND} -DSYNTH=$<TARGET_FILE:tscm_synthesize> -DCLI=$<TARGET_FILE:TSCM_Calib>
            -DWORK=${CMAKE_CURRENT_BINARY_DIR}/cli_end_to_end
            -P ${CMAKE_CURRENT_SOURCE_DIR}/tests/cli_end_to_end.cmake)
  set_tests_properties(cli_end_to_end synthetic_calibration PROPERTIES TIMEOUT 1200)
endif()
