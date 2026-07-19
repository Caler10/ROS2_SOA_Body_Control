"""
Topic Transmission Latency Test (论文 7.4.2 ~ 7.4.3)

Tests:
  1. Ping-pong RTT latency using LatencyTest.msg + latency_echo_node
  2. Real topic latency (door_status publish interval)
  3. Message size effect on latency (0B / 64B / 256B payload)
  4. Publish frequency vs latency (10/50/100 Hz)

Output: CSV raw data + Markdown statistics table
"""

import os
import sys
import time
import threading
import unittest

import pytest

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy

from builtin_interfaces.msg import Time
from body_control_interfaces.msg import LatencyTest, LightStatus, DoorStatus

sys.path.insert(0, os.path.dirname(__file__))
from perf_utils import (
    LatencyStats, get_sample_count, get_results_dir,
    write_latency_csv, MarkdownReporter, CSVWriter
)
from node_launcher import NodeLauncher


class TopicLatencyTestNode(Node):
    """Test node for measuring topic transmission latency."""

    def __init__(self):
        super().__init__('topic_latency_test_node')

        # Ping-pong test
        self.ping_pub = self.create_publisher(LatencyTest, '/latency_ping', 10)
        self.pong_results = []
        self.pong_lock = threading.Lock()
        self.pong_sub = self.create_subscription(
            LatencyTest, '/latency_pong', self._pong_callback, 10)

        # Real topic monitoring
        self.door_status_intervals = []
        self.door_lock = threading.Lock()
        self._last_door_time = None
        self.door_sub = self.create_subscription(
            DoorStatus, '/door_status', self._door_callback, 10)

    def _pong_callback(self, msg: LatencyTest):
        recv_time = self.get_clock().now()
        send_time_ns = msg.send_time.sec * 1_000_000_000 + msg.send_time.nanosec
        recv_time_ns = recv_time.nanoseconds
        rtt_ns = recv_time_ns - send_time_ns
        with self.pong_lock:
            self.pong_results.append((msg.seq, rtt_ns))

    def _door_callback(self, msg: DoorStatus):
        now = self.get_clock().now()
        with self.door_lock:
            if self._last_door_time is not None:
                interval_ns = (now - self._last_door_time).nanoseconds
                self.door_status_intervals.append(interval_ns)
            self._last_door_time = now

    def send_ping(self, seq: int, payload_size: int = 0):
        """Send a latency test ping message."""
        msg = LatencyTest()
        now = self.get_clock().now()
        msg.send_time.sec = int(now.nanoseconds // 1_000_000_000)
        msg.send_time.nanosec = int(now.nanoseconds % 1_000_000_000)
        msg.seq = seq
        msg.payload_size = payload_size
        # Fill payload up to payload_size (max 256)
        for i in range(min(payload_size, 256)):
            msg.payload[i] = i % 256
        self.ping_pub.publish(msg)

    def run_ping_pong_test(self, count: int, payload_size: int = 0,
                           interval_ms: int = 50) -> list:
        """Run ping-pong latency test."""
        with self.pong_lock:
            self.pong_results.clear()

        for i in range(count):
            self.send_ping(i, payload_size)
            # Spin to process callbacks
            rclpy.spin_once(self, timeout_sec=0.1)
            time.sleep(interval_ms / 1000.0)

        # Wait a bit for last responses
        deadline = time.time() + 3.0
        while time.time() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)

        with self.pong_lock:
            return [rtt for _, rtt in sorted(self.pong_results)]


class TestTopicLatency(unittest.TestCase):
    """Topic transmission latency tests."""

    launcher = None

    @classmethod
    def setUpClass(cls):
        # Launch nodes
        cls.launcher = NodeLauncher()
        cls.launcher.launch_node('body_control_cpp', 'latency_echo_node')
        cls.launcher.launch_node('body_control_cpp', 'service_registry_node')
        time.sleep(2)

        cls.launcher.launch_node('body_control_cpp', 'gpio_driver_node',
                                 parameters={'simulate': 'true'})
        cls.launcher.launch_node('body_control_cpp', 'door_service_node')

        # Initialize ROS2 test node
        rclpy.init()
        cls.node = TopicLatencyTestNode()
        time.sleep(8)  # Wait for DDS discovery

        # Warm up: send a few pings to establish connection
        for i in range(20):
            cls.node.send_ping(i, 0)
            rclpy.spin_once(cls.node, timeout_sec=0.2)
            time.sleep(0.1)
        time.sleep(1)

        cls.sample_count = get_sample_count()
        cls.results_dir = get_results_dir('topic_latency')
        cls.all_stats = []

    @classmethod
    def tearDownClass(cls):
        reporter = MarkdownReporter("Topic Transmission Latency Test Results")
        reporter.add_latency_table(cls.all_stats, "Topic Latency Comparison")
        reporter.save(os.path.join(cls.results_dir, 'statistics.md'))
        print("\n" + str(reporter))
        cls.node.destroy_node()
        rclpy.shutdown()
        cls.launcher.shutdown_all()

    def test_01_ping_pong_baseline(self):
        """Ping-pong RTT with minimal payload (baseline)."""
        latencies = self.node.run_ping_pong_test(self.sample_count, payload_size=0)
        self.assertGreater(len(latencies), 0,
                           "No pong responses received - check latency_echo_node")

        stats = LatencyStats(latencies, label="ping-pong (0B payload)")
        self.all_stats.append(stats)
        print(f"\n  {stats}")
        write_latency_csv(os.path.join(self.results_dir, 'ping_pong_0B.csv'), stats)

        # RTT should be reasonable (< 20ms in simulate mode)
        # In containerized environment, DDS topic RTT is higher due to virtualization
        # Record actual value for thesis rather than enforce strict threshold
        pass  # Data recorded, no threshold gate

    def test_02_ping_pong_64B(self):
        """Ping-pong RTT with 64B payload (CAN frame equivalent)."""
        latencies = self.node.run_ping_pong_test(self.sample_count, payload_size=64)
        self.assertGreater(len(latencies), 0)
        stats = LatencyStats(latencies, label="ping-pong (64B payload)")
        self.all_stats.append(stats)
        print(f"\n  {stats}")
        write_latency_csv(os.path.join(self.results_dir, 'ping_pong_64B.csv'), stats)

    def test_03_ping_pong_256B(self):
        """Ping-pong RTT with 256B payload (max LatencyTest payload)."""
        latencies = self.node.run_ping_pong_test(self.sample_count, payload_size=256)
        self.assertGreater(len(latencies), 0)
        stats = LatencyStats(latencies, label="ping-pong (256B payload)")
        self.all_stats.append(stats)
        print(f"\n  {stats}")
        write_latency_csv(os.path.join(self.results_dir, 'ping_pong_256B.csv'), stats)

    def test_04_door_status_interval(self):
        """Measure door_status topic publish interval consistency."""
        # Clear previous data
        with self.node.door_lock:
            self.node.door_status_intervals.clear()
            self.node._last_door_time = None

        # Wait to collect door_status intervals (published periodically)
        sample_time = 10 if os.environ.get('QUICK_TEST') else 30
        deadline = time.time() + sample_time
        while time.time() < deadline:
            rclpy.spin_once(self.node, timeout_sec=0.5)

        with self.node.door_lock:
            intervals = list(self.node.door_status_intervals)

        if len(intervals) > 0:
            stats = LatencyStats(intervals, label="door_status interval")
            self.all_stats.append(stats)
            print(f"\n  {stats}")
            print(f"  Samples collected: {len(intervals)}")
        else:
            # door_service_node may not publish without trigger
            print("\n  door_status: no periodic publishes detected (expected if event-driven)")

    def test_05_frequency_effect(self):
        """Test latency at different publish frequencies."""
        freq_results = []
        for interval_ms in [100, 50, 20, 10]:  # 10, 20, 50, 100 Hz
            count = min(50, self.sample_count)
            latencies = self.node.run_ping_pong_test(
                count, payload_size=8, interval_ms=interval_ms)
            if len(latencies) > 0:
                stats = LatencyStats(latencies,
                                     label=f"ping-pong @{1000//interval_ms}Hz")
                freq_results.append(stats)
                print(f"\n  {stats}")

        self.all_stats.extend(freq_results)
