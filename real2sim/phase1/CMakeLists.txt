cmake_minimum_required(VERSION 3.16)
project(real2sim_phase1)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)

set(SP_VISION_DIR "/home/nesc/track_ws/src/dx_track/sp_vision_25" CACHE PATH "Path to sp_vision_25")
set(OpenVINO_DIR "/opt/intel/openvino_2024.6.0/runtime/cmake" CACHE PATH "OpenVINO runtime CMake config directory")

find_package(catkin REQUIRED COMPONENTS roscpp rosbag sensor_msgs tf2 tf2_ros tf2_msgs)
find_package(OpenCV REQUIRED)
find_package(fmt REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(spdlog REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(OpenVINO REQUIRED COMPONENTS Runtime)

add_library(tinympc_phase1 STATIC
  ${SP_VISION_DIR}/tasks/auto_aim/planner/tinympc/admm.cpp
  ${SP_VISION_DIR}/tasks/auto_aim/planner/tinympc/tiny_api.cpp
  ${SP_VISION_DIR}/tasks/auto_aim/planner/tinympc/rho_benchmark.cpp
)
target_include_directories(tinympc_phase1 BEFORE PUBLIC
  ${SP_VISION_DIR}/tasks/auto_aim/planner
  ${SP_VISION_DIR}/tasks/auto_aim/planner/include
  ${EIGEN3_INCLUDE_DIR}
)

set(SP_VISION_COMMON_SOURCES
  ${SP_VISION_DIR}/tools/exiter.cpp
  ${SP_VISION_DIR}/tools/extended_kalman_filter.cpp
  ${SP_VISION_DIR}/tools/img_tools.cpp
  ${SP_VISION_DIR}/tools/logger.cpp
  ${SP_VISION_DIR}/tools/math_tools.cpp
  ${SP_VISION_DIR}/tools/trajectory.cpp
  ${SP_VISION_DIR}/tasks/auto_aim/armor.cpp
  ${SP_VISION_DIR}/tasks/auto_aim/classifier.cpp
  ${SP_VISION_DIR}/tasks/auto_aim/detector.cpp
  ${SP_VISION_DIR}/tasks/auto_aim/solver.cpp
  ${SP_VISION_DIR}/tasks/auto_aim/aimer.cpp
  ${SP_VISION_DIR}/tasks/auto_aim/target.cpp
  ${SP_VISION_DIR}/tasks/auto_aim/tracker.cpp
  ${SP_VISION_DIR}/tasks/auto_aim/yolo.cpp
  ${SP_VISION_DIR}/tasks/auto_aim/yolos/detector_backend.cpp
  ${SP_VISION_DIR}/tasks/auto_aim/yolos/jlu_armor_yolov5.cpp
  ${SP_VISION_DIR}/tasks/auto_aim/yolos/yolov5.cpp
  ${SP_VISION_DIR}/tasks/auto_aim/yolos/yolov8.cpp
  ${SP_VISION_DIR}/tasks/auto_aim/yolos/yolo11.cpp
)

function(add_phase1_executable target source)
  add_executable(${target} ${source} ${SP_VISION_COMMON_SOURCES}
    ${SP_VISION_DIR}/tasks/auto_aim/planner/planner.cpp)
  target_include_directories(${target} PRIVATE
    ${catkin_INCLUDE_DIRS}
    ${SP_VISION_DIR}
    ${EIGEN3_INCLUDE_DIR}
    ${OpenCV_INCLUDE_DIRS}
  )
  target_compile_options(${target} PRIVATE -O3 -Wno-error=deprecated-declarations)
  target_link_libraries(${target} PRIVATE
    ${catkin_LIBRARIES}
    ${OpenCV_LIBS}
    fmt::fmt
    spdlog::spdlog
    yaml-cpp
    openvino::runtime
    tinympc_phase1
    pthread
  )
endfunction()

add_phase1_executable(bag_extract bag_extract.cpp)
add_phase1_executable(l0_bag_eval l0_bag_eval.cpp)
