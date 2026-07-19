#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32
from body_control_interfaces.msg import DoorStatus
from body_control_interfaces.srv import LockDoor, UnlockDoor

class RemoteConsumerNode(Node):
    def __init__(self):
        super().__init__('remote_consumer_node')
        self.get_logger().info('Remote Consumer Node started')

        # Publisher for vehicle speed
        self.speed_pub = self.create_publisher(Float32, 'vehicle_speed', 10)

        # Subscriber for door status
        self.door_sub = self.create_subscription(
            DoorStatus, 'door_status', self.door_callback, 10)

        # Clients for services
        self.lock_client = self.create_client(LockDoor, 'lock_door')
        self.unlock_client = self.create_client(UnlockDoor, 'unlock_door')

        # Timer to simulate speed publishing
        self.timer = self.create_timer(1.0, self.publish_speed)

    def publish_speed(self):
        msg = Float32()
        msg.data = 10.0  # Simulate speed
        self.speed_pub.publish(msg)

    def door_callback(self, msg):
        self.get_logger().info(f'Door status: FL locked: {msg.front_left_locked}')

def main(args=None):
    rclpy.init(args=args)
    node = RemoteConsumerNode()
    rclpy.spin(node)
    rclpy.shutdown()

if __name__ == '__main__':
    main()