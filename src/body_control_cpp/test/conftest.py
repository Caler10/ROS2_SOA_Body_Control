"""
Pytest configuration for body_control_cpp performance tests.

Environment variables:
  QUICK_TEST=1  : Run in quick mode (fewer samples, shorter durations)
  ROS_DOMAIN_ID : Override ROS2 domain ID for test isolation
"""

import os
import pytest


def pytest_configure(config):
    """Register custom markers."""
    config.addinivalue_line("markers", "launch_test: marks tests that launch ROS2 nodes")
    config.addinivalue_line("markers", "slow: marks tests that take > 60 seconds")


def pytest_collection_modifyitems(config, items):
    """Skip slow tests in quick mode."""
    if os.environ.get('QUICK_TEST', '0') == '1':
        skip_slow = pytest.mark.skip(reason="Skipped in QUICK_TEST mode")
        for item in items:
            if "slow" in item.keywords:
                item.add_marker(skip_slow)
