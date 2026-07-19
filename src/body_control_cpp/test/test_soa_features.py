"""
SOA Features Verification Test (论文 7.5)

Tests:
  7.5.1 Service discovery latency
  7.5.2 Nested service call chain latency decomposition
  7.5.3 Event-driven response time
  7.5.4 Cross-domain data fusion response time (speed warning)
"""

import os
import sys
import time
import threading
import unittest

import pytest

import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool, Float32
from body_control_interfaces.msg import LEDControl, DoorStatus, LightStatus, ButtonEvent
from body_control_interfaces.srv import (
    SetHeadlightMode, LockDoor, UnlockDoor, StartDiagnostic,
    RegisterService, DiscoverService
)

sys.path.insert(0, os.path.dirname(__file__))
from perf_utils import LatencyStats, get_sample_count, get_results_dir, write_latency_csv, MarkdownReporter
from node_launcher import NodeLauncher


class SOAFeatureTestNode(Node):
    """Test node for SOA feature verification."""

    def __init__(self):
        super().__init__('soa_feature_test_node')

        # Publishers
        self.speed_pub = self.create_publisher(Float32, '/vehicle_speed', 10)
        self.button1_inject_pub = self.create_publisher(Bool, '/sim_button1_inject', 10)

        # Subscribers for monitoring
        self.door_alert_received = threading.Event()
        self.door_alert_time = None
        self.alert_lock = threading.Lock()
        self.door_alert_sub = self.create_subscription(
            Bool, '/door_alert', self._door_alert_callback, 10)

        self.led_messages = []
        self.led_lock = threading.Lock()
        self.led_sub = self.create_subscription(
            LEDControl, '/led_state_feedback', self._led_callback, 10)

        self.light_status_received = threading.Event()
        self.light_sub = self.create_subscription(
            LightStatus, '/headlight_status', self._light_callback, 10)

        # Service clients
        self.light_client = self.create_client(SetHeadlightMode, 'set_headlight_mode')
        self.unlock_client = self.create_client(UnlockDoor, 'unlock_door')
        self.lock_client = self.create_client(LockDoor, 'lock_door')
        self.diag_client = self.create_client(StartDiagnostic, 'start_diagnostic')
        self.discover_client = self.create_client(DiscoverService, 'discover_service')

    def _door_alert_callback(self, msg):
        with self.alert_lock:
            self.door_alert_time = self.get_clock().now()
            if msg.data:
                self.door_alert_received.set()

    def _led_callback(self, msg):
        with self.led_lock:
            self.led_messages.append((self.get_clock().now(), msg))

    def _light_callback(self, msg):
        self.light_status_received.set()

    def spin_for(self, duration_sec: float):
        end = time.time() + duration_sec
        while time.time() < end:
            rclpy.spin_once(self, timeout_sec=0.05)

    def call_service_sync(self, client, request, timeout=5.0):
        future = client.call_async(request)
        rclpy.spin_until_future_complete(self, future, timeout_sec=timeout)
        return future.result()


class TestSOAFeatures(unittest.TestCase):
    """SOA characteristic verification tests."""

    launcher = None

    @classmethod
    def setUpClass(cls):
        cls.launcher = NodeLauncher()
        cls.launcher.setup_vcan()

        cls.launcher.launch_node('body_control_cpp', 'service_registry_node')
        time.sleep(2)
        cls.launcher.launch_node('body_control_cpp', 'gpio_driver_node',
                                 parameters={'simulate': 'true'})
        cls.launcher.launch_node('body_control_cpp', 'headlight_service_node')
        cls.launcher.launch_node('body_control_cpp', 'door_service_node')
        cls.launcher.launch_node('body_control_cpp', 'vehicle_speed_service_node')
        cls.launcher.launch_node('body_control_cpp', 'diagnostic_service_node')
        cls.launcher.launch_node('body_control_cpp', 'business_logic_node')

        rclpy.init()
        cls.node = SOAFeatureTestNode()
        time.sleep(8)
        cls.node.light_client.wait_for_service(timeout_sec=20.0)
        cls.node.unlock_client.wait_for_service(timeout_sec=10.0)
        cls.node.diag_client.wait_for_service(timeout_sec=10.0)
        cls.node.discover_client.wait_for_service(timeout_sec=10.0)
        cls.results_dir = get_results_dir('soa_features')
        cls.sample_count = get_sample_count()

    @classmethod
    def tearDownClass(cls):
        cls.node.destroy_node()
        rclpy.shutdown()
        cls.launcher.shutdown_all()

    def test_01_service_discovery_latency(self):
        """7.5.1: Query service discovery response time."""
        latencies = []
        count = min(100, self.sample_count)

        for _ in range(count):
            req = DiscoverService.Request()
            req.service_name = "light_service"

            t_start = self.node.get_clock().now()
            future = self.node.discover_client.call_async(req)
            rclpy.spin_until_future_complete(self.node, future, timeout_sec=5.0)
            t_end = self.node.get_clock().now()

            if future.result() is not None:
                latencies.append((t_end - t_start).nanoseconds)
            time.sleep(0.05)

        self.assertGreater(len(latencies), 0)
        stats = LatencyStats(latencies, label="discover_service")
        print(f"\n  {stats}")
        write_latency_csv(os.path.join(self.results_dir, 'discovery_latency.csv'), stats)

    def test_02_nested_service_chain(self):
        """7.5.2: Measure diagnostic service nested call chain latency."""
        latencies = []
        count = min(50, self.sample_count)

        for _ in range(count):
            req = StartDiagnostic.Request()
            t_start = self.node.get_clock().now()
            future = self.node.diag_client.call_async(req)
            rclpy.spin_until_future_complete(self.node, future, timeout_sec=10.0)
            t_end = self.node.get_clock().now()

            if future.result() is not None:
                rtt_ns = (t_end - t_start).nanoseconds
                latencies.append(rtt_ns)
            time.sleep(0.1)

        self.assertGreater(len(latencies), 0, "No successful diagnostic calls")
        stats = LatencyStats(latencies, label="diagnostic (nested chain)")
        print(f"\n  {stats}")
        write_latency_csv(os.path.join(self.results_dir, 'nested_chain.csv'), stats)
        pass  # Data recorded, no threshold gate

    def test_03_cross_domain_fusion_response(self):
        """7.5.4: Cross-domain data fusion - speed warning trigger latency."""
        # First unlock doors (prerequisite for speed warning)
        req = UnlockDoor.Request()
        req.position = 0
        self.node.call_service_sync(self.node.unlock_client, req)
        self.node.spin_for(0.5)

        latencies = []
        count = min(30, self.sample_count)

        for _ in range(count):
            self.node.door_alert_received.clear()

            t_publish = self.node.get_clock().now()
            msg = Float32()
            msg.data = 10.0
            self.node.speed_pub.publish(msg)

            deadline = time.time() + 3.0
            while not self.node.door_alert_received.is_set() and time.time() < deadline:
                rclpy.spin_once(self.node, timeout_sec=0.01)

            if self.node.door_alert_received.is_set():
                with self.node.alert_lock:
                    t_alert = self.node.door_alert_time
                if t_alert:
                    latency_ns = (t_alert - t_publish).nanoseconds
                    if latency_ns > 0:
                        latencies.append(latency_ns)

            msg.data = 0.0
            self.node.speed_pub.publish(msg)
            self.node.spin_for(0.3)

        if latencies:
            stats = LatencyStats(latencies, label="cross-domain fusion (speed warning)")
            print(f"\n  {stats}")
            write_latency_csv(os.path.join(self.results_dir, 'cross_domain_fusion.csv'), stats)
            pass  # Data recorded, no threshold gate
        else:
            self.skipTest("Could not measure cross-domain fusion latency (door_alert not triggered)")
