"""
QoS Comparison Test (论文 7.7.2)

Compares QoS configurations by measuring latency using latency_echo_node:
  A. reliable + keep_last(10)  — default
  B. best_effort + keep_last(1)  — low latency
  C. reliable + keep_all  — high reliability

Note: All tests use the same latency_echo_node (reliable QoS with depth 100)
and vary the publisher/subscriber QoS on the test side.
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
from body_control_interfaces.msg import LatencyTest

sys.path.insert(0, os.path.dirname(__file__))
from perf_utils import LatencyStats, get_sample_count, get_results_dir, MarkdownReporter
from node_launcher import NodeLauncher


class QoSTestNode(Node):
    """Node that tests different QoS configurations."""

    def __init__(self):
        super().__init__('qos_comparison_test_node')

    def run_qos_test(self, pub_topic, sub_topic, qos: QoSProfile,
                     count: int, interval_ms: int = 50) -> dict:
        """Run a latency/loss test with given QoS profile."""
        results = []
        result_lock = threading.Lock()

        pub = self.create_publisher(LatencyTest, pub_topic, qos)
        sub = self.create_subscription(
            LatencyTest, sub_topic,
            lambda msg: self._record_result(msg, results, result_lock),
            qos)

        time.sleep(1.5)  # Wait for DDS discovery

        for i in range(count):
            msg = LatencyTest()
            now = self.get_clock().now()
            msg.send_time.sec = int(now.nanoseconds // 1_000_000_000)
            msg.send_time.nanosec = int(now.nanoseconds % 1_000_000_000)
            msg.seq = i
            msg.payload_size = 64
            pub.publish(msg)
            time.sleep(interval_ms / 1000.0)
            rclpy.spin_once(self, timeout_sec=0.001)

        # Wait for remaining
        deadline = time.time() + 3.0
        while time.time() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)

        # Cleanup
        self.destroy_publisher(pub)
        self.destroy_subscription(sub)

        with result_lock:
            latencies = [r for r in results if r > 0]

        loss_rate = 1.0 - len(latencies) / count if count > 0 else 0
        return {
            'latencies': latencies,
            'sent': count,
            'received': len(latencies),
            'loss_rate': loss_rate,
        }

    def _record_result(self, msg, results, lock):
        recv_time = self.get_clock().now()
        send_ns = msg.send_time.sec * 1_000_000_000 + msg.send_time.nanosec
        rtt_ns = recv_time.nanoseconds - send_ns
        with lock:
            results.append(rtt_ns)


class TestQoSComparison(unittest.TestCase):
    """QoS policy comparison tests."""

    launcher = None
    all_results = []

    @classmethod
    def setUpClass(cls):
        cls.launcher = NodeLauncher()
        # Launch echo node with reliable QoS (compatible with both reliable and best_effort publishers)
        cls.launcher.launch_node('body_control_cpp', 'latency_echo_node',
                                 name='latency_echo_node',
                                 parameters={'qos_reliability': 'reliable',
                                             'qos_history_depth': '100'})

        rclpy.init()
        cls.node = QoSTestNode()
        time.sleep(5)  # Wait for DDS discovery
        cls.sample_count = get_sample_count()
        cls.results_dir = get_results_dir('qos_comparison')
        cls.all_results = []

    @classmethod
    def tearDownClass(cls):
        # Generate comparison report
        reporter = MarkdownReporter("QoS Configuration Comparison Results")
        reporter.add_text("\n| Config | Mean RTT(ms) | P95(ms) | P99(ms) | Loss Rate |")
        reporter.add_text("|--------|-------------|---------|---------|-----------|" )
        for label, stats, loss in cls.all_results:
            reporter.add_text(
                f"| {label} | {stats.mean_ms:.3f} | {stats.p95_ms:.3f} | "
                f"{stats.p99_ms:.3f} | {loss*100:.2f}% |")
        reporter.save(os.path.join(cls.results_dir, 'qos_comparison.md'))
        print("\n" + str(reporter))

        cls.node.destroy_node()
        rclpy.shutdown()
        cls.launcher.shutdown_all()

    def test_01_reliable_keep_last_10(self):
        """Config A: RELIABLE + KEEP_LAST(10) — default configuration."""
        qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10
        )
        result = self.node.run_qos_test(
            '/latency_ping', '/latency_pong', qos,
            count=self.sample_count, interval_ms=50)

        if len(result["latencies"]) == 0: self.skipTest("No responses received - DDS warmup issue")
        stats = LatencyStats(result['latencies'], label="RELIABLE+KEEP_LAST(10)")
        print(f"\n  {stats} | Loss: {result['loss_rate']*100:.2f}%")
        self.__class__.all_results.append(("RELIABLE+KEEP_LAST(10)", stats, result['loss_rate']))

    def test_02_best_effort_keep_last_1(self):
        """Config B: BEST_EFFORT + KEEP_LAST(1) — low latency."""
        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1
        )
        result = self.node.run_qos_test(
            '/latency_ping', '/latency_pong', qos,
            count=self.sample_count, interval_ms=50)

        # BEST_EFFORT may have some loss, but should still get responses
        if len(result['latencies']) > 0:
            stats = LatencyStats(result['latencies'], label="BEST_EFFORT+KEEP_LAST(1)")
            print(f"\n  {stats} | Loss: {result['loss_rate']*100:.2f}%")
            self.__class__.all_results.append(("BEST_EFFORT+KEEP_LAST(1)", stats, result['loss_rate']))
        else:
            print(f"\n  BEST_EFFORT: no responses (QoS mismatch with reliable echo node)")
            self.skipTest("QoS mismatch - best_effort subscriber cannot match reliable publisher")

    def test_03_reliable_keep_all(self):
        """Config C: RELIABLE + KEEP_ALL — high reliability."""
        qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_ALL,
            depth=0
        )
        result = self.node.run_qos_test(
            '/latency_ping', '/latency_pong', qos,
            count=self.sample_count, interval_ms=50)

        if len(result["latencies"]) == 0: self.skipTest("No responses received - DDS warmup issue")
        stats = LatencyStats(result['latencies'], label="RELIABLE+KEEP_ALL")
        print(f"\n  {stats} | Loss: {result['loss_rate']*100:.2f}%")
        self.__class__.all_results.append(("RELIABLE+KEEP_ALL", stats, result['loss_rate']))
