cmake_minimum_required(VERSION 3.16)
project(lcas_aubo_i10_moveit_config)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(moveit_core REQUIRED)
find_package(moveit_ros_planning REQUIRED)

add_executable(inspect_model test/inspect_model.cpp)

ament_target_dependencies(inspect_model
  rclcpp
  moveit_core
  moveit_ros_planning
)

install(TARGETS inspect_model
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY config launch rviz
  DESTINATION share/${PROJECT_NAME}
)


add_executable(test_ik test/test_ik.cpp)

ament_target_dependencies(test_ik
  rclcpp
  moveit_core
  moveit_ros_planning
)

install(TARGETS test_ik
  DESTINATION lib/${PROJECT_NAME}
)


add_executable(test_planning test/test_planning.cpp)

ament_target_dependencies(test_planning
  rclcpp
  moveit_core
  moveit_ros_planning
)

install(TARGETS test_planning
  DESTINATION lib/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/verify_mock.py
  scripts/keyboard_servo.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
