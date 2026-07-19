"""
Utility to launch ROS2 nodes as subprocesses for testing.
Used by all test files to start required nodes in setUpClass.
"""
import subprocess
import time
import os
import signal


class NodeLauncher:
    """Manages ROS2 node subprocesses for testing."""

    def __init__(self):
        self.processes = []
        self._env = os.environ.copy()
        self._env['RMW_IMPLEMENTATION'] = 'rmw_cyclonedds_cpp'
        self._env['ROS_DOMAIN_ID'] = os.environ.get('ROS_DOMAIN_ID', '24')

    def launch_node(self, package, executable, name=None, parameters=None):
        """Launch a ROS2 node as subprocess."""
        cmd = ['ros2', 'run', package, executable]
        if name or parameters:
            cmd.append('--ros-args')
        if name:
            cmd.extend(['-r', f'__node:={name}'])
        if parameters:
            for key, value in parameters.items():
                cmd.extend(['-p', f'{key}:={value}'])

        proc = subprocess.Popen(
            cmd, env=self._env,
            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL
        )
        self.processes.append(proc)
        return proc

    def setup_vcan(self):
        """Try to set up vcan0 (may fail in WSL2)."""
        subprocess.run(
            ['bash', '-c',
             'ip link show vcan0 > /dev/null 2>&1 || '
             '(ip link add dev vcan0 type vcan && ip link set up vcan0) 2>/dev/null; true'],
            capture_output=True
        )

    def wait_for_nodes(self, timeout_sec=10.0):
        """Wait for nodes to initialize."""
        time.sleep(timeout_sec)

    def shutdown_all(self):
        """Terminate all launched nodes."""
        for proc in self.processes:
            try:
                proc.send_signal(signal.SIGINT)
            except (ProcessLookupError, OSError):
                pass

        # Wait for graceful shutdown
        for proc in self.processes:
            try:
                proc.wait(timeout=5)
            except subprocess.TimeoutExpired:
                proc.kill()
                proc.wait(timeout=2)

        self.processes.clear()
