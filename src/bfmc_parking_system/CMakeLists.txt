cmake_minimum_required(VERSION 3.8)
project(bfmc_parking_system)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclpy REQUIRED)

install(PROGRAMS
  scripts/bfmc_parking_orchestrator.py
  scripts/bfmc_vehicle_detector.py
  scripts/bfmc_legacy2ackermann.py
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY
  launch
  config
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
