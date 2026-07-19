cmake_minimum_required(VERSION 3.8)
project(ros2_can_interface)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# 查找依赖
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)

# 重要：先生成接口（必须在 add_executable 之前）
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/CanFrame.msg"
  "srv/CanSend.srv"
  DEPENDENCIES std_msgs
)

# 添加可执行文件
add_executable(can_node src/can_node.cpp)

# 重要：正确设置目标依赖
# 方法1：使用 ament_target_dependencies（推荐）
# ament_target_dependencies(can_node 
#   rclcpp 
#   std_msgs 
#   ${PROJECT_NAME}
# )
# 方案2
ament_target_dependencies(can_node rclcpp std_msgs)
# 添加这行
target_link_libraries(can_node ${PROJECT_NAME}__rosidl_typesupport_cpp)

# 方法2：如果上面不行，可以显式链接生成的接口库（备选）
# target_link_libraries(can_node ${PROJECT_NAME}__rosidl_typesupport_cpp)

# 安装规则
install(TARGETS
  can_node
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

# 导出运行时依赖
ament_export_dependencies(rosidl_default_runtime)

ament_package()