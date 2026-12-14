cmake_minimum_required(VERSION 3.8)
project(spine_interfaces)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(action_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(rosidl_default_generators REQUIRED)

# Generate the C++ and Python interfaces
rosidl_generate_interfaces(${PROJECT_NAME}
  "action/AlignToTrajectory.action"
  "msg/AlignStatus.msg"
  "msg/AlignmentTelemetry.msg"
  "msg/CameraLockStatus.msg"
  "msg/BridgeStatus.msg"
  "msg/DashboardStatus.msg"
  "msg/JogCommand.msg"
  DEPENDENCIES builtin_interfaces geometry_msgs std_msgs
)

ament_package()