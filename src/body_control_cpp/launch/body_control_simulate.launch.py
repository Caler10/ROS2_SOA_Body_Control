from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        # 驱动节点
        Node(package='body_control_cpp', executable='gpio_driver_node', name='gpio_driver_node', parameters=[{'simulate': True}]),
        Node(package='body_control_cpp', executable='can_driver_node', name='can_driver_node',
             parameters=[{'interface': 'vcan0'}]),
        # 原子服务节点
        Node(package='body_control_cpp', executable='button_service_node', name='button_service_node'),
        Node(package='body_control_cpp', executable='headlight_service_node', name='headlight_service_node'),
        Node(package='body_control_cpp', executable='door_service_node', name='door_service_node'),
        Node(package='body_control_cpp', executable='vehicle_speed_service_node', name='vehicle_speed_service_node'),
        Node(package='body_control_cpp', executable='diagnostic_service_node', name='diagnostic_service_node'),
        # 业务逻辑节点
        Node(package='body_control_cpp', executable='business_logic_node', name='business_logic_node'),
        # 服务注册中心
        Node(package='body_control_cpp', executable='service_registry_node', name='service_registry_node'),
    ])