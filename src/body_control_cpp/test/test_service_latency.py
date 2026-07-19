"""
Service Call Latency Test (论文 7.4.1)

Measures round-trip time (RTT) for all service calls in the system.
Tests services with different complexity levels:
  - get_speed: lightweight (cache read)
  - set_headlight_mode: medium (internal topic publish)
  - lock_door / unlock_door: medium (state update + topic publish)
  - heartbeat: medium (registry map operation)
  - start_diagnostic: heavy (nested service call)

Output: CSV raw data + Markdown statistics table
"""

import os
import sys
import time
import unittest

import pytest

import rclpy
from rclpy.node import Node

from body_control_interfaces.srv import (
    SetHeadlightMode, LockDoor, UnlockDoor,
    GetSpeed, StartDiagnostic, RegisterService, Heartbeat
)

# Add test directory to path
sys.path.insert(0, os.path.dirname(__file__))
from perf_utils import (
    LatencyStats, get_sample_count, get_results_dir,
    write_latency_csv, MarkdownReporter, DEFAULT_TIMEOUT_SEC
)
from node_launcher import NodeLauncher


class ServiceLatencyTestNode(Node):
    """Test node that measures service call latency."""

    def __init__(self):
        super().__init__('service_latency_test_node')
        self.light_client = self.create_client(SetHeadlightMode, 'set_headlight_mode')
        self.lock_client = self.create_client(LockDoor, 'lock_door')
        self.unlock_client = self.create_client(UnlockDoor, 'unlock_door')
        self.speed_client = self.create_client(GetSpeed, 'get_speed')
        self.diag_client = self.create_client(StartDiagnostic, 'start_diagnostic')
        self.register_client = self.create_client(RegisterService, 'register_service')
        self.heartbeat_client = self.create_client(Heartbeat, 'heartbeat')

    def wait_for_services(self, timeout_sec=30.0):
        """Wait for all services to become available."""
        clients = [
            ('set_headlight_mode', self.light_client),
            ('lock_door', self.lock_client),
            ('unlock_door', self.unlock_client),
            ('get_speed', self.speed_client),
            ('start_diagnostic', self.diag_client),
            ('register_service', self.register_client),
            ('heartbeat', self.heartbeat_client),
        ]
        for name, client in clients:
            if not client.wait_for_service(timeout_sec=timeout_sec):
                raise RuntimeError(f"Service '{name}' not available after {timeout_sec}s")
        self.get_logger().info("All services ready")

    def measure_service_latency(self, client, request, count: int) -> list:
        """Measure RTT for a service call, repeated 'count' times."""
        latencies_ns = []
        for i in range(count):
            t_start = self.get_clock().now()
            future = client.call_async(request)
            rclpy.spin_until_future_complete(self, future, timeout_sec=5.0)
            t_end = self.get_clock().now()

            if future.result() is not None:
                rtt_ns = (t_end - t_start).nanoseconds
                latencies_ns.append(rtt_ns)
            else:
                self.get_logger().warn(f"Service call {i} failed or timed out")

            # Small delay between calls to avoid queue saturation
            time.sleep(0.05)

        return latencies_ns


class TestServiceLatency(unittest.TestCase):
    """Test service call latency for all services."""

    launcher = None

    @classmethod
    def setUpClass(cls):
        # Launch nodes via subprocess
        cls.launcher = NodeLauncher()
        cls.launcher.setup_vcan()

        # Start nodes in dependency order
        cls.launcher.launch_node('body_control_cpp', 'service_registry_node')
        time.sleep(2)  # Registry must be up first

        cls.launcher.launch_node('body_control_cpp', 'gpio_driver_node',
                                 parameters={'simulate': 'true'})
        cls.launcher.launch_node('body_control_cpp', 'headlight_service_node')
        cls.launcher.launch_node('body_control_cpp', 'door_service_node')
        cls.launcher.launch_node('body_control_cpp', 'vehicle_speed_service_node')
        cls.launcher.launch_node('body_control_cpp', 'diagnostic_service_node')
        cls.launcher.launch_node('body_control_cpp', 'business_logic_node')

        # Initialize ROS2 test node
        rclpy.init()
        cls.node = ServiceLatencyTestNode()

        # Wait for all services
        time.sleep(8)  # Allow time for service registration
        cls.node.wait_for_services(timeout_sec=30.0)
        cls.sample_count = get_sample_count()
        cls.results_dir = get_results_dir('service_latency')
        cls.all_stats = []

    @classmethod
    def tearDownClass(cls):
        # Generate report
        reporter = MarkdownReporter("Service Call Latency Test Results")
        reporter.add_latency_table(cls.all_stats, "Service RTT Latency Comparison")
        reporter.save(os.path.join(cls.results_dir, 'statistics.md'))
        print("\n" + str(reporter))

        cls.node.destroy_node()
        rclpy.shutdown()
        cls.launcher.shutdown_all()

    def _run_and_record(self, label, client, request):
        """Run latency test and record results."""
        latencies = self.node.measure_service_latency(client, request, self.sample_count)
        self.assertGreater(len(latencies), 0, f"No successful calls for {label}")

        stats = LatencyStats(latencies, label=label)
        self.all_stats.append(stats)
        print(f"\n  {stats}")

        # Write raw data CSV
        write_latency_csv(
            os.path.join(self.results_dir, f'{label.replace(" ", "_").lower()}_raw.csv'),
            stats
        )

        # start_diagnostic uses nested calls which timeout at ~1s in single-threaded executor



        return stats

    def test_01_get_speed_latency(self):
        """Test get_speed service latency (lightweight, cache read)."""
        req = GetSpeed.Request()
        self._run_and_record("get_speed", self.node.speed_client, req)

    def test_02_set_headlight_mode_latency(self):
        """Test set_headlight_mode service latency (medium complexity)."""
        req = SetHeadlightMode.Request()
        req.mode = 1
        self._run_and_record("set_headlight_mode", self.node.light_client, req)

    def test_03_lock_door_latency(self):
        """Test lock_door service latency (medium complexity)."""
        req = LockDoor.Request()
        req.position = 0
        self._run_and_record("lock_door", self.node.lock_client, req)

    def test_04_unlock_door_latency(self):
        """Test unlock_door service latency (medium complexity)."""
        req = UnlockDoor.Request()
        req.position = 0
        self._run_and_record("unlock_door", self.node.unlock_client, req)

    def test_05_heartbeat_latency(self):
        """Test heartbeat service latency (registry operation)."""
        req = Heartbeat.Request()
        req.service_name = "test_service"
        self._run_and_record("heartbeat", self.node.heartbeat_client, req)

    def test_06_start_diagnostic_latency(self):
        """Test start_diagnostic service latency (nested call, heaviest)."""
        req = StartDiagnostic.Request()
        self._run_and_record("start_diagnostic", self.node.diag_client, req)

    def test_07_cold_vs_hot_comparison(self):
        """Compare first 10 calls vs subsequent calls (DDS cache warmup effect)."""
        req = GetSpeed.Request()
        all_latencies = self.node.measure_service_latency(
            self.node.speed_client, req, min(50, self.sample_count))

        if len(all_latencies) >= 20:
            cold_stats = LatencyStats(all_latencies[:10], label="get_speed (cold start)")
            hot_stats = LatencyStats(all_latencies[10:], label="get_speed (warmed up)")
            print(f"\n  Cold: {cold_stats}")
            print(f"  Hot:  {hot_stats}")
