cmake_minimum_required(VERSION 3.8)
project(body_control_interfaces)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(std_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/LEDControl.msg"
  "msg/ButtonEvent.msg"
  "msg/DoorStatus.msg"
  "msg/LightStatus.msg"
  "msg/CanFrame.msg"
  "msg/ServiceStatus.msg"
  "msg/LatencyTest.msg"
  "srv/SetHeadlightMode.srv"
  "srv/LockDoor.srv"
  "srv/UnlockDoor.srv"
  "srv/GetSpeed.srv"
  "srv/StartDiagnostic.srv"
  "srv/RegisterService.srv"
  "srv/Heartbeat.srv"
  "srv/DiscoverService.srv"
  DEPENDENCIES builtin_interfaces std_msgs
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()