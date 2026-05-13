cmake_minimum_required(VERSION 3.8)
project(perception)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

find_package(ament_cmake REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(seame_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(OpenCV REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(CUDA QUIET)

set(TENSORRT_ROOT "$ENV{TENSORRT_ROOT}" CACHE PATH "Root directory of TensorRT installation")

find_path(TENSORRT_INCLUDE_DIR
  NvInfer.h
  HINTS
    ${TENSORRT_ROOT}
    ${TENSORRT_ROOT}/include
    /usr/include/aarch64-linux-gnu
    /usr/include/x86_64-linux-gnu
    /usr/include
    /usr/local/include
)

find_library(TENSORRT_NVINFER_LIB
  NAMES nvinfer
  HINTS
    ${TENSORRT_ROOT}
    ${TENSORRT_ROOT}/lib
    ${TENSORRT_ROOT}/lib64
    ${TENSORRT_ROOT}/targets/aarch64-linux-gnu/lib
    ${TENSORRT_ROOT}/targets/x86_64-linux-gnu/lib
    /lib/aarch64-linux-gnu
    /lib/x86_64-linux-gnu
    /usr/lib/aarch64-linux-gnu
    /usr/lib/x86_64-linux-gnu
    /usr/lib
    /usr/local/lib
)

find_library(TENSORRT_PLUGIN_LIB
  NAMES nvinfer_plugin
  HINTS
    ${TENSORRT_ROOT}
    ${TENSORRT_ROOT}/lib
    ${TENSORRT_ROOT}/lib64
    ${TENSORRT_ROOT}/targets/aarch64-linux-gnu/lib
    ${TENSORRT_ROOT}/targets/x86_64-linux-gnu/lib
    /lib/aarch64-linux-gnu
    /lib/x86_64-linux-gnu
    /usr/lib/aarch64-linux-gnu
    /usr/lib/x86_64-linux-gnu
    /usr/lib
    /usr/local/lib
)

set(PERCEPTION_TRT_AVAILABLE FALSE)
if(CUDA_FOUND AND TENSORRT_INCLUDE_DIR AND TENSORRT_NVINFER_LIB AND TENSORRT_PLUGIN_LIB)
  set(PERCEPTION_TRT_AVAILABLE TRUE)
else()
  message(WARNING "CUDA/TensorRT not found. bisenet_trt_projector will not be built.")
endif()

# 메시지 인터페이스 생성
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/LanePnt.msg"
  "msg/Lane.msg"
)


# 실행파일, include 경로
add_executable(CameraProcessing
  src/CamNode.cpp
  ${CMAKE_CURRENT_SOURCE_DIR}/../global/global.cpp
)

target_include_directories(CameraProcessing
  PRIVATE
    include
    ${CMAKE_CURRENT_SOURCE_DIR}/..
    ${OpenCV_INCLUDE_DIRS}
    ${EIGEN3_INCLUDE_DIRS}   
)


ament_target_dependencies(CameraProcessing
  seame_msgs
  rclcpp
  sensor_msgs
  cv_bridge
  OpenCV
  yaml-cpp
  
)

target_link_libraries(CameraProcessing
  Eigen3::Eigen              
  ${OpenCV_LIBRARIES}
  yaml-cpp
)

rosidl_get_typesupport_target(cpp_typesupport_target
  ${PROJECT_NAME} "rosidl_typesupport_cpp")
target_link_libraries(CameraProcessing
  ${cpp_typesupport_target}
)

add_executable(lane_pf_localizer
  src/laneLocalizerNode.cpp
)

target_include_directories(lane_pf_localizer
  PRIVATE
    include
    ${CMAKE_CURRENT_SOURCE_DIR}/..
)

ament_target_dependencies(lane_pf_localizer
  ament_index_cpp
  seame_msgs
  rclcpp
  geometry_msgs
  nav_msgs
  sensor_msgs
  tf2
  tf2_ros
  yaml-cpp
  OpenCV
)

target_include_directories(lane_pf_localizer
  PRIVATE ${OpenCV_INCLUDE_DIRS}
)

target_link_libraries(lane_pf_localizer
  yaml-cpp
  ${OpenCV_LIBRARIES}
)

add_executable(ipm_lane_detection_cpp
  src/Ipm_lane_detector.cpp
)

target_include_directories(ipm_lane_detection_cpp
  PRIVATE
    include
    ${CMAKE_CURRENT_SOURCE_DIR}/..
    ${OpenCV_INCLUDE_DIRS}
    ${EIGEN3_INCLUDE_DIRS}
)

ament_target_dependencies(ipm_lane_detection_cpp
  ament_index_cpp
  seame_msgs
  rclcpp
  rcl_interfaces
  sensor_msgs
  cv_bridge
  OpenCV
  yaml-cpp
)

target_link_libraries(ipm_lane_detection_cpp
  yaml-cpp
  ${OpenCV_LIBRARIES}
)

add_executable(ipm_lane_detection_model
  src/Ipm_lane_detection_model.cpp
)

target_include_directories(ipm_lane_detection_model
  PRIVATE
    include
    ${CMAKE_CURRENT_SOURCE_DIR}/..
    ${OpenCV_INCLUDE_DIRS}
    ${EIGEN3_INCLUDE_DIRS}
)

ament_target_dependencies(ipm_lane_detection_model
  ament_index_cpp
  rclcpp
  rcl_interfaces
  sensor_msgs
  cv_bridge
  OpenCV
  yaml-cpp
)

target_link_libraries(ipm_lane_detection_model
  yaml-cpp
  ${OpenCV_LIBRARIES}
)

add_executable(direct_mask_projector
  src/direct_mask_projector.cpp
)

ament_target_dependencies(direct_mask_projector
  rclcpp
  sensor_msgs
)

set(PERCEPTION_TARGETS
  CameraProcessing
  lane_pf_localizer
  ipm_lane_detection_cpp
  ipm_lane_detection_model
  direct_mask_projector
)

if(PERCEPTION_TRT_AVAILABLE)
  add_executable(bisenet_trt_projector
    src/bisenet_trt_projector.cpp
  )

  target_include_directories(bisenet_trt_projector
    PRIVATE
      include
      ${OpenCV_INCLUDE_DIRS}
      ${CUDA_INCLUDE_DIRS}
      ${TENSORRT_INCLUDE_DIR}
  )

  ament_target_dependencies(bisenet_trt_projector
    rclcpp
    sensor_msgs
  )

  target_link_libraries(bisenet_trt_projector
    ${OpenCV_LIBRARIES}
    ${CUDA_CUDART_LIBRARY}
    ${TENSORRT_NVINFER_LIB}
    ${TENSORRT_PLUGIN_LIB}
  )

  list(APPEND PERCEPTION_TARGETS bisenet_trt_projector)
endif()

ament_export_dependencies(rosidl_default_runtime)

install(TARGETS
  ${PERCEPTION_TARGETS}
  DESTINATION lib/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/checkerboard_extrinsics_calibrator.py
  scripts/bfmc_map_making.py
  scripts/lab_map_making.py
  scripts/check_engine.py
  scripts/bench_trt.py
  scripts/dl3_status_monitor.py
  src/bisenet_lane_node.py
  scripts/localization_serial_node.py
  DESTINATION lib/${PROJECT_NAME}
)

install(PROGRAMS
  src/bisenet_trt_lane_node.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME bisenet_trt_lane_node
)

install(FILES
  ${CMAKE_CURRENT_SOURCE_DIR}/../Params/lane_filtering.yaml
  ${CMAKE_CURRENT_SOURCE_DIR}/../Params/LanePF.yaml
  DESTINATION share/${PROJECT_NAME}/config
)

install(FILES
  ${CMAKE_CURRENT_SOURCE_DIR}/models/finetuned.pth
  ${CMAKE_CURRENT_SOURCE_DIR}/models/bisenetv2.py
  DESTINATION share/${PROJECT_NAME}/models
)

install(FILES
  ${CMAKE_CURRENT_SOURCE_DIR}/../map/bfmc/track.graphml
  ${CMAKE_CURRENT_SOURCE_DIR}/../map/bfmc/track.png
  ${CMAKE_CURRENT_SOURCE_DIR}/../map/bfmc/bfmc_track.pgm
  ${CMAKE_CURRENT_SOURCE_DIR}/../map/bfmc/bfmc_track.png
  ${CMAKE_CURRENT_SOURCE_DIR}/../map/lab/lab_track_v1.graphml
  ${CMAKE_CURRENT_SOURCE_DIR}/../map/lab/lab_track.png
  ${CMAKE_CURRENT_SOURCE_DIR}/../map/lab/lab_track.pgm
  DESTINATION share/${PROJECT_NAME}/maps
)

# stopline_mask.png가 존재하면 함께 설치
if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/../map/bfmc/stopline_mask.png")
  install(FILES
    ${CMAKE_CURRENT_SOURCE_DIR}/../map/bfmc/stopline_mask.png
    DESTINATION share/${PROJECT_NAME}/maps
  )
endif()

ament_export_dependencies(
  ament_index_cpp
  rclcpp
  geometry_msgs
  nav_msgs
  sensor_msgs
  cv_bridge
  OpenCV
  Eigen3
  tf2
  tf2_ros
  yaml-cpp
)

ament_package()
