cmake_minimum_required(VERSION 3.8)
project(planning)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(seame_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(ament_index_cpp REQUIRED)

# 너 프로젝트가 실제로 perception을 써서 필요하면 유지
find_package(perception REQUIRED)

find_package(yaml-cpp REQUIRED)

# ✅ OpenCV/Eigen을 변수/타겟로 쓰고 있으니 명시적으로 찾기
find_package(OpenCV REQUIRED)
find_package(Eigen3 REQUIRED)

# ✅ tinyxml2 (Ubuntu 패키지는 tinyxml2Config.cmake 제공 안 함)
find_path(TINYXML2_INCLUDE_DIR tinyxml2.h)
find_library(TINYXML2_LIBRARY tinyxml2)

if(NOT TINYXML2_INCLUDE_DIR OR NOT TINYXML2_LIBRARY)
  message(FATAL_ERROR "tinyxml2 not found. Install: sudo apt install libtinyxml2-dev")
endif()

message(STATUS "tinyxml2 include: ${TINYXML2_INCLUDE_DIR}")
message(STATUS "tinyxml2 library: ${TINYXML2_LIBRARY}")

# =========================
# Targets
# =========================

add_executable(planning_node
  src/planning_node.cpp
  ${CMAKE_CURRENT_SOURCE_DIR}/../global/global.cpp
)

add_executable(global_planning
  src/global_planning.cpp
  ${CMAKE_CURRENT_SOURCE_DIR}/../global/global.cpp
)

# =========================
# Include dirs
# =========================
target_include_directories(planning_node PRIVATE
  include
  ${CMAKE_CURRENT_SOURCE_DIR}/..
  ${OpenCV_INCLUDE_DIRS}
  ${EIGEN3_INCLUDE_DIRS}
)

target_include_directories(global_planning PRIVATE
  include
  ${CMAKE_CURRENT_SOURCE_DIR}/..
  ${OpenCV_INCLUDE_DIRS}
  ${EIGEN3_INCLUDE_DIRS}
  ${TINYXML2_INCLUDE_DIR}
)

# =========================
# Link libs
# =========================
target_link_libraries(planning_node
  Eigen3::Eigen
  ${OpenCV_LIBRARIES}
  yaml-cpp
)

target_link_libraries(global_planning
  Eigen3::Eigen
  ${OpenCV_LIBRARIES}
  yaml-cpp
  ${TINYXML2_LIBRARY}
)

# =========================
# ament deps
# =========================
ament_target_dependencies(planning_node
  seame_msgs
  rclcpp
  geometry_msgs
  nav_msgs
  visualization_msgs
  std_msgs
  perception
)

ament_target_dependencies(global_planning
  seame_msgs
  rclcpp
  geometry_msgs
  nav_msgs
  visualization_msgs
  std_msgs
  tf2_ros
  ament_index_cpp
  perception
)

# =========================
# Install
# =========================
install(TARGETS
  planning_node
  global_planning
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
