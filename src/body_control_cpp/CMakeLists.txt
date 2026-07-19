cmake_minimum_required(VERSION 3.8)
project(body_control_cpp)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(can_msgs REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(body_control_interfaces REQUIRED)
find_package(rosidl_default_generators REQUIRED)

# GPIO 库
find_package(PkgConfig REQUIRED)
pkg_check_modules(GPIOD REQUIRED libgpiod libgpiodcxx)

include_directories(include)

# ========== 驱动节点 ==========
add_executable(gpio_driver_node src/gpio_driver_node.cpp)
ament_target_dependencies(gpio_driver_node rclcpp std_msgs body_control_interfaces)
target_link_libraries(gpio_driver_node ${GPIOD_LIBRARIES})
target_include_directories(gpio_driver_node PRIVATE ${GPIOD_INCLUDE_DIRS})

add_executable(can_driver_node src/can_driver_node.cpp)
ament_target_dependencies(can_driver_node rclcpp can_msgs)

# ========== 原子服务节点 ==========
add_executable(button_service_node src/button_service_node.cpp)
ament_target_dependencies(button_service_node rclcpp std_msgs body_control_interfaces)

add_executable(headlight_service_node src/headlight_service_node.cpp)
ament_target_dependencies(headlight_service_node rclcpp body_control_interfaces)

add_executable(door_service_node src/door_service_node.cpp)
ament_target_dependencies(door_service_node rclcpp body_control_interfaces can_msgs)

add_executable(vehicle_speed_service_node src/vehicle_speed_service_node.cpp)
ament_target_dependencies(vehicle_speed_service_node rclcpp can_msgs body_control_interfaces)

add_executable(diagnostic_service_node src/diagnostic_service_node.cpp)
ament_target_dependencies(diagnostic_service_node rclcpp body_control_interfaces can_msgs)

# ========== 业务逻辑节点 ==========
add_executable(business_logic_node src/business_logic_node.cpp)
ament_target_dependencies(business_logic_node rclcpp std_msgs body_control_interfaces)

# ========== 服务注册中心 ==========
add_executable(service_registry_node src/service_registry_node.cpp)
ament_target_dependencies(service_registry_node rclcpp body_control_interfaces)

# ========== 性能测试辅助节点 ==========
add_executable(latency_echo_node src/latency_echo_node.cpp)
ament_target_dependencies(latency_echo_node rclcpp body_control_interfaces)

# ========== 安装 ==========
install(TARGETS
  gpio_driver_node
  can_driver_node
  button_service_node
  headlight_service_node
  door_service_node
  vehicle_speed_service_node
  diagnostic_service_node
  business_logic_node
  service_registry_node
  latency_echo_node
  DESTINATION lib/${PROJECT_NAME}
)

# 安装 Python 监控节点
install(PROGRAMS
  src/remote_consumer_node.py
  DESTINATION lib/${PROJECT_NAME}
)

# 安装 launch 文件
install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

# 安装测试脚本
install(DIRECTORY test/
  DESTINATION share/${PROJECT_NAME}/test
  PATTERN "__pycache__" EXCLUDE
)

# ========== 测试 ==========
if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()

  find_package(launch_testing_ament_cmake QUIET)
  if(launch_testing_ament_cmake_FOUND)
    # Performance and integration tests
    add_launch_test(test/test_service_latency.py)
    add_launch_test(test/test_topic_latency.py)
    add_launch_test(test/test_functionality.py)
    add_launch_test(test/test_soa_features.py)
    add_launch_test(test/test_reliability.py)
    add_launch_test(test/test_qos_comparison.py)
    add_launch_test(test/test_baseline.py)
  endif()
endif()

ament_package()