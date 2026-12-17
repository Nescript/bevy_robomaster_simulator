cmake_minimum_required(VERSION 3.16)
project(daedalus_eval)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_BUILD_TYPE Release)

set(SP_VISION_DIR "/home/nesc/track_ws/src/dx_track/sp_vision_25" CACHE PATH "Path to sp_vision_25")

find_package(OpenCV REQUIRED)
find_package(fmt REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(spdlog REQUIRED)
find_package(yaml-cpp REQUIRED)
set(OpenVINO_DIR "/opt/intel/openvino_2024.6.0/runtime/cmake" CACHE PATH "OpenVINO runtime CMake config directory")
find_package(OpenVINO REQUIRED COMPONENTS Runtime)

include_directories(${EIGEN3_INCLUDE_DIR})
include_directories(${OpenCV_INCLUDE_DIRS})
include_directories(${SP_VISION_DIR})

add_library(tinympc_eval STATIC
  ${SP_VISION_DIR}/tasks/auto_aim/planner/tinympc/admm.cpp
  ${SP_VISION_DIR}/tasks/auto_aim/planner/tinympc/tiny_api.cpp
  ${SP_VISION_DIR}/tasks/auto_aim/planner/tinympc/rho_benchmark.cpp
)
target_include_directories(tinympc_eval BEFORE PUBLIC
  ${SP_VISION_DIR}/tasks/auto_aim/planner
  ${SP_VISION_DIR}/tasks/auto_aim/planner/include
)

set(DAEDALUS_EXTRA_SRCS)
foreach(opt_src
  "${SP_VISION_DIR}/tools/exiter.cpp"
  "${SP_VISION_DIR}/tasks/auto_aim/classifier.cpp"
  "${SP_VISION_DIR}/tasks/auto_aim/detector.cpp"
  "${SP_VISION_DIR}/tasks/auto_aim/aimer.cpp"
  "${SP_VISION_DIR}/tasks/auto_aim/auto_harmonic_estimator.cpp"
  "${SP_VISION_DIR}/tasks/auto_aim/target_kinematics.cpp"
  "${SP_VISION_DIR}/tasks/auto_aim/yolos/yolov5.cpp"
  "${SP_VISION_DIR}/tasks/auto_aim/yolos/yolov8.cpp"
  "${SP_VISION_DIR}/tasks/auto_aim/yolos/yolo11.cpp"
)
  if(EXISTS "${opt_src}")
    list(APPEND DAEDALUS_EXTRA_SRCS "${opt_src}")
  endif()
endforeach()

add_executable(daedalus_eval
  daedalus_eval.cpp
  ${DAEDALUS_EXTRA_SRCS}
  ${SP_VISION_DIR}/tools/extended_kalman_filter.cpp
  ${SP_VISION_DIR}/tools/imm_ekf.cpp
  ${SP_VISION_DIR}/tools/img_tools.cpp
  ${SP_VISION_DIR}/tools/logger.cpp
  ${SP_VISION_DIR}/tools/math_tools.cpp
  ${SP_VISION_DIR}/tools/trajectory.cpp
  ${SP_VISION_DIR}/tasks/auto_aim/armor.cpp
  ${SP_VISION_DIR}/tasks/auto_aim/solver.cpp
  ${SP_VISION_DIR}/tasks/auto_aim/target.cpp
  ${SP_VISION_DIR}/tasks/auto_aim/tracker.cpp
  ${SP_VISION_DIR}/tasks/auto_aim/yolo.cpp
  ${SP_VISION_DIR}/tasks/auto_aim/yolos/detector_backend.cpp
  ${SP_VISION_DIR}/tasks/auto_aim/yolos/jlu_armor_yolov5.cpp
  ${SP_VISION_DIR}/tasks/auto_aim/planner/planner.cpp
)

target_include_directories(daedalus_eval PRIVATE
  ${SP_VISION_DIR}
  ${EIGEN3_INCLUDE_DIR}
  ${OpenCV_INCLUDE_DIRS}
)

target_compile_options(daedalus_eval PRIVATE -O3 -Wno-error=deprecated-declarations)

target_link_libraries(daedalus_eval PRIVATE
  ${OpenCV_LIBS}
  fmt::fmt
  spdlog::spdlog
  yaml-cpp
  openvino::runtime
  tinympc_eval
  pthread
)
