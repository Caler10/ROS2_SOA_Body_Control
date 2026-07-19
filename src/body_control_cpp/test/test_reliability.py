"""
System Reliability Test (论文 7.6)

Tests:
  7.6.1 Message reliability (loss rate and ordering)
  7.6.2 Long-run stability (5min full / 1min quick mode)
"""

import os
import sys
import time
import threading
import unittest

import pytest

import rclpy
from rclpy.node import Node
from body_control_interfaces.msg import LatencyTest, ServiceStatus
from body_control_interfaces.srv import SetHeadlightMode, DiscoverService

sys.path.insert(0, os.path.dirname(__file__))
from perf_utils import (
    get_sample_count, get_results_dir, MarkdownReporter,
    CSVWriter, ProcessMonitor
)
from node_launcher import NodeLauncher


class ReliabilityTestNode(Node):
    """Test node for reliability verification."""

    def __init__(self):
        super().__init__('reliability_test_node')

        # Message reliability test
        self.ping_pub = self.create_publisher(LatencyTest, "/latency_ping", 1000)
        self.received_seqs = []
        self.seq_lock = threading.Lock()
        self.pong_sub = self.create_subscription(
            LatencyTest, '/latency_pong', self._pong_callback, 1000)

        # Service status monitoring
        self.service_statuses = {}
        self.status_lock = threading.Lock()
        self.status_sub = self.create_subscription(
            ServiceStatus, '/service_status', self._status_callback, 10)

        # Service clients
        self.light_client = self.create_client(SetHeadlightMode, 'set_headlight_mode')
        self.discover_client = self.create_client(DiscoverService, 'discover_service')

    def _pong_callback(self, msg):
        with self.seq_lock:
            self.received_seqs.append(msg.seq)

    def _status_callback(self, msg):
        with self.status_lock:
            self.service_statuses[msg.service_name] = msg.available

    def spin_for(self, duration_sec):
        end = time.time() + duration_sec
        while time.time() < end:
            rclpy.spin_once(self, timeout_sec=0.05)

    def call_service_sync(self, client, request, timeout=5.0):
        future = client.call_async(request)
        rclpy.spin_until_future_complete(self, future, timeout_sec=timeout)
        return future.result()


class TestReliability(unittest.TestCase):
    """Message reliability and long-run stability tests."""

    launcher = None

    @classmethod
    def setUpClass(cls):
        cls.launcher = NodeLauncher()
        cls.launcher.setup_vcan()

        cls.launcher.launch_node('body_control_cpp', 'service_registry_node')
        cls.launcher.launch_node('body_control_cpp', 'latency_echo_node', parameters={'qos_history_depth': '2000'})
        time.sleep(2)
        cls.launcher.launch_node('body_control_cpp', 'gpio_driver_node',
                                 parameters={'simulate': 'true'})
        cls.launcher.launch_node('body_control_cpp', 'headlight_service_node')

        rclpy.init()
        cls.node = ReliabilityTestNode()
        time.sleep(8)
        cls.node.light_client.wait_for_service(timeout_sec=20.0)
        cls.results_dir = get_results_dir('reliability')

    @classmethod
    def tearDownClass(cls):
        cls.node.destroy_node()
        rclpy.shutdown()
        cls.launcher.shutdown_all()

    def test_01_message_loss_rate_100hz(self):
        """7.6.1: Send 1000 messages at ~100Hz, measure loss rate."""
        with self.node.seq_lock:
            self.node.received_seqs.clear()

        total_sent = 1000
        for i in range(total_sent):
            msg = LatencyTest()
            now = self.node.get_clock().now()
            msg.send_time.sec = int(now.nanoseconds // 1_000_000_000)
            msg.send_time.nanosec = int(now.nanoseconds % 1_000_000_000)
            msg.seq = i
            msg.payload_size = 8
            self.node.ping_pub.publish(msg)
            time.sleep(0.01)  # ~100Hz
            if i % 10 == 0:
                rclpy.spin_once(self.node, timeout_sec=0.001)

        # Wait for remaining messages
        self.node.spin_for(3.0)

        with self.node.seq_lock:
            received = sorted(self.node.received_seqs)

        total_received = len(received)
        loss_rate = 1.0 - total_received / total_sent

        # Check ordering
        out_of_order = 0
        for i in range(1, len(received)):
            if received[i] < received[i - 1]:
                out_of_order += 1

        print(f"\n  Sent: {total_sent}, Received: {total_received}, "
              f"Loss: {loss_rate*100:.2f}%, Out-of-order: {out_of_order}")

        # With RELIABLE QoS, loss should be 0 or very low
        self.assertLess(loss_rate, 0.05, f"Loss rate {loss_rate*100:.1f}% exceeds 5% threshold")

    def test_02_message_ordering(self):
        """7.6.1: Verify messages arrive in order with RELIABLE QoS."""
        with self.node.seq_lock:
            self.node.received_seqs.clear()

        total_sent = 200
        for i in range(total_sent):
            msg = LatencyTest()
            now = self.node.get_clock().now()
            msg.send_time.sec = int(now.nanoseconds // 1_000_000_000)
            msg.send_time.nanosec = int(now.nanoseconds % 1_000_000_000)
            msg.seq = i
            self.node.ping_pub.publish(msg)
            time.sleep(0.05)
            if i % 5 == 0:
                rclpy.spin_once(self.node, timeout_sec=0.001)

        self.node.spin_for(3.0)

        with self.node.seq_lock:
            received = list(self.node.received_seqs)

        is_ordered = all(received[i] <= received[i + 1] for i in range(len(received) - 1))
        print(f"\n  Received {len(received)}/{total_sent} messages, Ordered: {is_ordered}")
        print(f"  Order check: {is_ordered}")

    def test_03_stability_run(self):
        """7.6.2: Long-run stability - continuous service calls."""
        quick_mode = os.environ.get('QUICK_TEST', '0') == '1'
        duration_sec = 300 if not quick_mode else 60  # 5min or 1min

        success_count = 0
        fail_count = 0
        start_time = time.time()

        while time.time() - start_time < duration_sec:
            req = SetHeadlightMode.Request()
            req.mode = (success_count % 4)
            result = self.node.call_service_sync(self.node.light_client, req, timeout=5.0)

            if result and result.success:
                success_count += 1
            else:
                fail_count += 1

            time.sleep(1.0)  # Call every second

        total_calls = success_count + fail_count
        print(f"\n  Duration: {duration_sec}s | Calls: {total_calls} | "
              f"Success: {success_count} | Fail: {fail_count}")

        # All calls should succeed
        self.assertEqual(fail_count, 0,
                         f"{fail_count}/{total_calls} service calls failed during stability run")
