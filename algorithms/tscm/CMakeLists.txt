cmake_minimum_required(VERSION 3.10)
project(TSCM_Calib)

include(CTest)

option(TSCM_BUILD_GUI "Build the optional Qt calibration display" OFF)

add_compile_options(-std=c++17)
# Respect the embedding project's build configuration. Standalone single-config
# builds default to Release; multi-config generators choose at build time.
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()
set(TSCM_OPENCV_COMPONENTS core imgproc imgcodecs calib3d)
if(TSCM_BUILD_GUI)
  list(APPEND TSCM_OPENCV_COMPONENTS highgui)
endif()
find_package(OpenCV REQUIRED COMPONENTS ${TSCM_OPENCV_COMPONENTS})
find_package(Ceres REQUIRED)
if(TSCM_BUILD_GUI)
  find_package(Qt5Widgets REQUIRED)
endif()

include_directories(
  .
  DetectCorner 
  ${OpenCV_INCLUDE_DIRECTORIES}
  ${CERES_INCLUDE_DIRS}
)

add_library(tscm_calibration_options
  calibration_options.cpp)
target_include_directories(tscm_calibration_options PUBLIC .)

add_library(tscm_calibration_transform
  calibration_transform.cpp)
target_include_directories(tscm_calibration_transform PUBLIC
  .
  ${OpenCV_INCLUDE_DIRS})
target_link_libraries(tscm_calibration_transform PUBLIC ${OpenCV_LIBRARIES})

add_library(tscm_calibration_core OBJECT
  calibration_solver.cpp
  calibration_options.cpp
  calibration_transform.cpp
  monocular_calibration.cpp
  TS.cpp
  multi_calib.cpp
  DetectCorner/findCorner.cpp
  DetectCorner/chessboard.cpp
)
set_target_properties(tscm_calibration_core PROPERTIES POSITION_INDEPENDENT_CODE ON
  CXX_VISIBILITY_PRESET hidden VISIBILITY_INLINES_HIDDEN YES)
target_include_directories(tscm_calibration_core PUBLIC . ${OpenCV_INCLUDE_DIRS})
target_link_libraries(tscm_calibration_core PUBLIC ${OpenCV_LIBRARIES} ${CERES_LIBRARIES})

add_executable(${PROJECT_NAME} main.cpp)
target_link_libraries(${PROJECT_NAME} tscm_calibration_core)

if(TSCM_BUILD_GUI)
  target_compile_definitions(${PROJECT_NAME} PRIVATE TSCM_HAVE_GUI=1)
  target_link_libraries(${PROJECT_NAME} Qt5::Widgets)
endif()

if(APPLE AND TSCM_BUILD_GUI)
  get_filename_component(QT5_INSTALL_PREFIX "${Qt5Core_DIR}/../../.." ABSOLUTE)
  target_include_directories(${PROJECT_NAME} BEFORE PRIVATE "${QT5_INSTALL_PREFIX}/include")
endif()

target_link_libraries(${PROJECT_NAME}
  ${OpenCV_LIBRARIES}
  ${CERES_LIBRARIES}
)


if(BUILD_TESTING)
  add_executable(test_calibration_solver tests/test_calibration_solver.cpp)
  target_link_libraries(test_calibration_solver tscm_calibration_core)
  add_test(NAME calibration_solver COMMAND test_calibration_solver)
  add_executable(test_calibration_options
    tests/test_calibration_options.cpp)
  target_link_libraries(test_calibration_options tscm_calibration_options)
  add_test(NAME calibration_options COMMAND test_calibration_options)

  add_executable(test_multi_calib_pose
    tests/test_multi_calib_pose.cpp
    multi_calib.cpp
    TS.cpp)
  target_link_libraries(test_multi_calib_pose
    tscm_calibration_transform
    ${OpenCV_LIBRARIES}
    ${CERES_LIBRARIES})
  add_test(NAME multi_calib_pose COMMAND test_multi_calib_pose)
endif()
