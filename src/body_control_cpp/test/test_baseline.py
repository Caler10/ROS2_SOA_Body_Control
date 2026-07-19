"""
Baseline Comparison Test (论文 7.7.1 & 7.7.3)

Tests:
  7.7.1 Raw SocketCAN baseline latency (no ROS2 overhead) - SKIP if no vcan0
  7.7.3 Service registry overhead measurement (CPU/mem with vs without)
"""

import os
import sys
import time
import socket
import struct
import threading
import unittest

import pytest

import rclpy
from rclpy.node import Node
from body_control_interfaces.msg import ServiceStatus
from body_control_interfaces.srv import SetHeadlightMode

sys.path.insert(0, os.path.dirname(__file__))
from perf_utils import (
    LatencyStats, get_sample_count, get_results_dir,
    write_latency_csv, ProcessMonitor, CSVWriter, MarkdownReporter
)
from node_launcher import NodeLauncher


def vcan_available() -> bool:
    """Check if vcan0 interface exists."""
    try:
        import subprocess
        result = subprocess.run(['ip', 'link', 'show', 'vcan0'],
                               capture_output=True, timeout=2)
        return result.returncode == 0
    except Exception:
        return False


def raw_socketcan_rtt(interface: str = 'vcan0', count: int = 100) -> list:
    """
    Measure raw SocketCAN round-trip time using loopback on vcan interface.
    """
    try:
        AF_CAN = 29
        CAN_RAW = 1
        SOL_CAN_RAW = 101
        CAN_RAW_LOOPBACK = 1

        sock_send = socket.socket(AF_CAN, socket.SOCK_RAW, CAN_RAW)
        sock_recv = socket.socket(AF_CAN, socket.SOCK_RAW, CAN_RAW)

        sock_send.bind((interface,))
        sock_recv.bind((interface,))
        sock_recv.settimeout(1.0)

        latencies = []
        can_id = 0x123

        for i in range(count):
            data = struct.pack('=IB3xBBBBBBBB', can_id, 8, 0, 0, 0, 0, 0, 0, 0, i % 256)
            t_start = time.perf_counter_ns()
            sock_send.send(data)
            try:
                _ = sock_recv.recv(16)
                t_end = time.perf_counter_ns()
                latencies.append(t_end - t_start)
            except socket.timeout:
                pass

        sock_send.close()
        sock_recv.close()
        return latencies
    except (OSError, Exception) as e:
        return []


class TestBaselineComparison(unittest.TestCase):
    """Baseline comparison tests."""

    launcher = None

    @classmethod
    def setUpClass(cls):
        cls.results_dir = get_results_dir('baseline')
        cls.sample_count = get_sample_count()

    @classmethod
    def tearDownClass(cls):
        pass

    def test_01_raw_socketcan_baseline(self):
        """7.7.1: Raw SocketCAN loopback latency (no ROS2)."""
        if not vcan_available():
            self.skipTest("vcan0 not available (WSL2 kernel lacks vcan module)")

        latencies = raw_socketcan_rtt('vcan0', count=self.sample_count)
        self.assertGreater(len(latencies), 0)

        stats = LatencyStats(latencies, label="raw SocketCAN loopback")
        print(f"\n  {stats}")
        write_latency_csv(os.path.join(self.results_dir, 'raw_socketcan.csv'), stats)


    def test_02_registry_memory_overhead(self):
        """7.7.3: Measure memory footprint of ROS2 service nodes."""
        launcher = NodeLauncher()

        # Start registry + service nodes
        launcher.launch_node('body_control_cpp', 'service_registry_node')
        time.sleep(2)
        launcher.launch_node('body_control_cpp', 'gpio_driver_node',
                             parameters={'simulate': 'true'})
        launcher.launch_node('body_control_cpp', 'headlight_service_node')
        launcher.launch_node('body_control_cpp', 'door_service_node')
        time.sleep(8)

        # Measure memory of launched processes via /proc
        total_rss_kb = 0
        node_count = 0
        for proc in launcher.processes:
            if proc.poll() is None:
                try:
                    with open(f'/proc/{proc.pid}/status', 'r') as f:
                        for line in f:
                            if line.startswith('VmRSS:'):
                                total_rss_kb += int(line.split()[1])
                                node_count += 1
                                break
                except (FileNotFoundError, ProcessLookupError):
                    pass

        launcher.shutdown_all()

        total_rss_mb = total_rss_kb / 1024.0
        avg_rss_mb = total_rss_mb / node_count if node_count > 0 else 0

        print(f"\n  Running nodes: {node_count}")
        print(f"  Total RSS: {total_rss_mb:.1f} MB")
        print(f"  Average per node: {avg_rss_mb:.1f} MB")

        self.assertGreater(node_count, 0, "No nodes were running")
        self.assertLess(avg_rss_mb, 150.0,
                        f"Per-node memory {avg_rss_mb:.1f}MB exceeds 150MB")
