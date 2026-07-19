"""
Performance test launch file.

Launches all nodes in simulate mode (no physical hardware required).
Used by performance and integration test scripts.

Usage:
  ros2 launch body_control_cpp perf_test.launch.py
  ros2 launch body_control_cpp perf_test.launch.py qos_reliability:=best_effort qos_history_depth:=1
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    # Declare QoS arguments (passable from test scripts)
    qos_reliability_arg = DeclareLaunchArgument(
        'qos_reliability', default_value='reliable',
        description='QoS reliability: reliable or best_effort'
    )
    qos_history_depth_arg = DeclareLaunchArgument(
        'qos_history_depth', default_value='10',
        description='QoS history depth'
    )

    qos_reliability = LaunchConfiguration('qos_reliability')
    qos_history_depth = LaunchConfiguration('qos_history_depth')

    # Common QoS parameters for all nodes
    qos_params = [{'qos_reliability': qos_reliability, 'qos_history_depth': qos_history_depth}]

    # Setup vcan0 interface (if not already existing)
    setup_vcan = ExecuteProcess(
        cmd=['bash', '-c',
             'ip link show vcan0 > /dev/null 2>&1 || '
             '(ip link add dev vcan0 type vcan && ip link set up vcan0)'],
        name='setup_vcan'
    )

    # Service Registry (must start first)
    service_registry = Node(
        package='body_control_cpp',
        executable='service_registry_node',
        name='service_registry_node',
        output='log',
    )

    # Latency Echo Node (for ping-pong tests)
    latency_echo = Node(
        package='body_control_cpp',
        executable='latency_echo_node',
        name='latency_echo_node',
        parameters=qos_params,
        output='log',
    )

    # GPIO Driver (simulate mode - no real hardware)
    gpio_driver = Node(
        package='body_control_cpp',
        executable='gpio_driver_node',
        name='gpio_driver_node',
        parameters=[{'simulate': True}],
        output='log',
    )

    # CAN Driver (using vcan0)
    can_driver = Node(
        package='body_control_cpp',
        executable='can_driver_node',
        name='can_driver_node',
        parameters=[{'interface': 'vcan0'}],
        output='log',
    )

    # Atomic service nodes
    button_service = Node(
        package='body_control_cpp',
        executable='button_service_node',
        name='button_service_node',
        parameters=qos_params,
        output='log',
    )

    headlight_service = Node(
        package='body_control_cpp',
        executable='headlight_service_node',
        name='headlight_service_node',
        parameters=qos_params,
        output='log',
    )

    door_service = Node(
        package='body_control_cpp',
        executable='door_service_node',
        name='door_service_node',
        parameters=qos_params,
        output='log',
    )

    vehicle_speed_service = Node(
        package='body_control_cpp',
        executable='vehicle_speed_service_node',
        name='vehicle_speed_service_node',
        parameters=qos_params,
        output='log',
    )

    diagnostic_service = Node(
        package='body_control_cpp',
        executable='diagnostic_service_node',
        name='diagnostic_service_node',
        output='log',
    )

    # Business logic node
    business_logic = Node(
        package='body_control_cpp',
        executable='business_logic_node',
        name='business_logic_node',
        output='log',
    )

    return LaunchDescription([
        qos_reliability_arg,
        qos_history_depth_arg,
        setup_vcan,
        service_registry,
        latency_echo,
        gpio_driver,
        can_driver,
        button_service,
        headlight_service,
        door_service,
        vehicle_speed_service,
        diagnostic_service,
        business_logic,
    ])
