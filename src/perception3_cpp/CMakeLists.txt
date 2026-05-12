cmake_minimum_required(VERSION 3.8)
project(perception3_cpp)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic -O3)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)

add_executable(direct_mask_projector src/direct_mask_projector.cpp)
target_compile_features(direct_mask_projector PUBLIC cxx_std_17)
ament_target_dependencies(direct_mask_projector
  rclcpp
  sensor_msgs
)

install(TARGETS direct_mask_projector
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
