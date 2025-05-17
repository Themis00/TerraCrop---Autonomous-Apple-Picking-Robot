cmake_minimum_required(VERSION 3.5)
project(mirte_arm_controller)

# Find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(trajectory_msgs REQUIRED)
find_package(control_msgs REQUIRED)

# Add include directory
include_directories(include)

# Add executable and link dependencies
add_executable(mirte_arm_controller src/mirte_arm_controller.cpp)

ament_target_dependencies(mirte_arm_controller
  rclcpp
  rclcpp_action
  trajectory_msgs
  control_msgs
)

install(TARGETS
  mirte_arm_controller
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
