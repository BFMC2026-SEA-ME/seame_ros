cmake_minimum_required(VERSION 3.8)
project(control)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(seame_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(ackermann_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(OpenCV REQUIRED)




add_executable(global_control_node
  src/global_control_node.cpp
  ${CMAKE_CURRENT_SOURCE_DIR}/../global/global.cpp
)

target_include_directories(global_control_node  PRIVATE include
    ${CMAKE_CURRENT_SOURCE_DIR}/..
    ${OpenCV_INCLUDE_DIRS}
    ${EIGEN3_INCLUDE_DIRS} )

ament_target_dependencies(global_control_node
  seame_msgs
  rclcpp
  geometry_msgs
  ackermann_msgs
  std_msgs
  visualization_msgs
  yaml-cpp
  nav_msgs
  OpenCV
)


target_link_libraries(global_control_node
  Eigen3::Eigen              
  ${OpenCV_LIBRARIES}
  yaml-cpp
)

install(TARGETS 
  global_control_node
  DESTINATION lib/${PROJECT_NAME})

ament_package()
