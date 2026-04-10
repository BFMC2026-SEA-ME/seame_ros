cmake_minimum_required(VERSION 3.8)
project(parking_system)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclpy REQUIRED)

install(PROGRAMS
  scripts/sequential_drive.py
  scripts/parking_orchestrator.py
  scripts/parking_checkpoint_probe.py
  scripts/simple_parking_orchestrator.py
  scripts/parking_sign_trigger.py
  scripts/vehicle_detector.py
  scripts/legacy_command_to_ackermann.py
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY
  launch
  config
  maps
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
