cmake_minimum_required(VERSION 3.8)
project(perception_2)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(message_filters REQUIRED)
find_package(OpenCV REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(vision_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(seame_msgs REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(CUDA REQUIRED)

set(TENSORRT_ROOT "$ENV{TENSORRT_ROOT}" CACHE PATH "Root directory of TensorRT installation")

find_path(TENSORRT_INCLUDE_DIR
  NvInfer.h
  HINTS
    ${TENSORRT_ROOT}
    ${TENSORRT_ROOT}/include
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
    ${TENSORRT_ROOT}/targets/x86_64-linux-gnu/lib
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
    ${TENSORRT_ROOT}/targets/x86_64-linux-gnu/lib
    /usr/lib/x86_64-linux-gnu
    /usr/lib
    /usr/local/lib
)

if(NOT TENSORRT_INCLUDE_DIR OR NOT TENSORRT_NVINFER_LIB OR NOT TENSORRT_PLUGIN_LIB)
  message(FATAL_ERROR "TensorRT headers/libraries not found. Set TENSORRT_ROOT or pass TENSORRT_INCLUDE_DIR/TENSORRT_NVINFER_LIB/TENSORRT_PLUGIN_LIB to CMake.")
endif()

set(TENSORRT_LIBRARIES
  ${TENSORRT_NVINFER_LIB}
  ${TENSORRT_PLUGIN_LIB}
)

set(PERCEPTION_2_COMMON_DEPENDENCIES
  rclcpp
  sensor_msgs
  nav_msgs
  geometry_msgs
  std_msgs
  cv_bridge
  vision_msgs
  visualization_msgs
  seame_msgs
  ament_index_cpp
  message_filters
  tf2
  tf2_ros
  tf2_geometry_msgs
)


add_executable(new_obj_detect_lane_node
  src/new_obj_detect_lane.cpp
  src/yolo_trt.cpp
  src/yolo_fusion_config.cpp
  src/yolo_depth_processor.cpp
)

target_include_directories(new_obj_detect_lane_node PRIVATE
  include
  ${OpenCV_INCLUDE_DIRS}
  ${CUDA_INCLUDE_DIRS}
  ${TENSORRT_INCLUDE_DIR}
)

ament_target_dependencies(new_obj_detect_lane_node
  ${PERCEPTION_2_COMMON_DEPENDENCIES}
)

target_link_libraries(new_obj_detect_lane_node
  ${OpenCV_LIBRARIES}
  ${CUDA_CUDART_LIBRARY}
  ${TENSORRT_LIBRARIES}
)

install(TARGETS
  new_obj_detect_lane_node
  DESTINATION lib/${PROJECT_NAME}
)

# -----------------------------------------------------------------------------
# Tracking (Phase 1: CAR only, world-space Kalman + greedy NN association).
# -----------------------------------------------------------------------------
add_library(simple_tracker
  src/simple_tracker.cpp
)
target_include_directories(simple_tracker PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(simple_tracker
  rclcpp
  OpenCV
)

add_executable(tracking_node
  src/tracking_node.cpp
)
target_link_libraries(tracking_node
  simple_tracker
)
ament_target_dependencies(tracking_node
  rclcpp
  vision_msgs
  seame_msgs
  geometry_msgs
  tf2
  tf2_ros
  tf2_geometry_msgs
)

add_executable(obstacle_roi_filter_cpp_node
  src/obstacle_roi_filter_cpp_node.cpp
)
if(CMAKE_COMPILER_IS_GNUCXX)
  target_compile_options(obstacle_roi_filter_cpp_node PRIVATE -Wno-psabi)
endif()
ament_target_dependencies(obstacle_roi_filter_cpp_node
  rclcpp
  nav_msgs
  geometry_msgs
  sensor_msgs
  std_msgs
  vision_msgs
  visualization_msgs
  seame_msgs
)

install(TARGETS
  simple_tracker
  tracking_node
  obstacle_roi_filter_cpp_node
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/obstacle_roi_filter.py
  scripts/traffic_light_selector.py
  scripts/path_index_marker.py
  scripts/crosswalk_zone_boxes_marker.py

  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY
  scripts/obstacle_roi_filter
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY
  launch
  model
  params
  DESTINATION share/${PROJECT_NAME}
)

install(DIRECTORY include/
  DESTINATION include
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
