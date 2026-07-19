"""
Performance test utility module for ROS2 SOA Body Control system.

Provides:
- LatencyStats: Statistical analysis of latency measurements
- CSVWriter: Time-series data export
- MarkdownReporter: Generate publication-ready tables
- ProcessMonitor: CPU/memory monitoring via /proc
- Helper functions for test setup
"""

import os
import csv
import time
import math
from datetime import datetime
from typing import List, Dict, Optional, Tuple


# ============================================================
# Default test parameters
# ============================================================
DEFAULT_SAMPLE_COUNT = 1000
QUICK_SAMPLE_COUNT = 100        # Quick mode for daily development
DEFAULT_SEND_INTERVAL_MS = 50   # Interval between measurements
DEFAULT_TIMEOUT_SEC = 10.0

# Output directory for test results
RESULTS_DIR = os.path.join(os.path.dirname(__file__), '..', '..', '..', '..', 'test_results')


def get_results_dir(subdir: str = '') -> str:
    """Get or create the test results output directory."""
    path = os.path.join(RESULTS_DIR, subdir) if subdir else RESULTS_DIR
    os.makedirs(path, exist_ok=True)
    return path


def get_sample_count(quick_mode: bool = False) -> int:
    """Return sample count based on mode. Check QUICK_TEST env var."""
    if quick_mode or os.environ.get('QUICK_TEST', '0') == '1':
        return QUICK_SAMPLE_COUNT
    return DEFAULT_SAMPLE_COUNT


# ============================================================
# Statistical Analysis
# ============================================================
class LatencyStats:
    """Compute and store latency statistics from a list of measurements (in nanoseconds)."""

    def __init__(self, data_ns: List[int], label: str = ""):
        self.label = label
        self.data_ns = sorted(data_ns)
        self.count = len(data_ns)

        if self.count == 0:
            self.mean_ns = 0
            self.std_ns = 0
            self.min_ns = 0
            self.max_ns = 0
            self.p50_ns = 0
            self.p95_ns = 0
            self.p99_ns = 0
            return

        self.mean_ns = sum(data_ns) / self.count
        variance = sum((x - self.mean_ns) ** 2 for x in data_ns) / self.count
        self.std_ns = math.sqrt(variance)
        self.min_ns = self.data_ns[0]
        self.max_ns = self.data_ns[-1]
        self.p50_ns = self._percentile(50)
        self.p95_ns = self._percentile(95)
        self.p99_ns = self._percentile(99)

    def _percentile(self, p: int) -> int:
        """Calculate the p-th percentile."""
        if self.count == 0:
            return 0
        idx = int(self.count * p / 100)
        idx = min(idx, self.count - 1)
        return self.data_ns[idx]

    @property
    def mean_ms(self) -> float:
        return self.mean_ns / 1_000_000

    @property
    def std_ms(self) -> float:
        return self.std_ns / 1_000_000

    @property
    def min_ms(self) -> float:
        return self.min_ns / 1_000_000

    @property
    def max_ms(self) -> float:
        return self.max_ns / 1_000_000

    @property
    def p50_ms(self) -> float:
        return self.p50_ns / 1_000_000

    @property
    def p95_ms(self) -> float:
        return self.p95_ns / 1_000_000

    @property
    def p99_ms(self) -> float:
        return self.p99_ns / 1_000_000

    def summary_dict(self) -> Dict[str, float]:
        """Return summary as dict (values in ms)."""
        return {
            'label': self.label,
            'count': self.count,
            'mean_ms': round(self.mean_ms, 3),
            'std_ms': round(self.std_ms, 3),
            'min_ms': round(self.min_ms, 3),
            'max_ms': round(self.max_ms, 3),
            'p50_ms': round(self.p50_ms, 3),
            'p95_ms': round(self.p95_ms, 3),
            'p99_ms': round(self.p99_ms, 3),
        }

    def __str__(self) -> str:
        return (
            f"[{self.label}] n={self.count} | "
            f"mean={self.mean_ms:.3f}ms | std={self.std_ms:.3f}ms | "
            f"p50={self.p50_ms:.3f}ms | p95={self.p95_ms:.3f}ms | p99={self.p99_ms:.3f}ms | "
            f"min={self.min_ms:.3f}ms | max={self.max_ms:.3f}ms"
        )


# ============================================================
# CSV Writer
# ============================================================
class CSVWriter:
    """Write time-series or measurement data to CSV files."""

    def __init__(self, filepath: str, headers: List[str]):
        self.filepath = filepath
        os.makedirs(os.path.dirname(filepath), exist_ok=True)
        self.file = open(filepath, 'w', newline='')
        self.writer = csv.writer(self.file)
        self.writer.writerow(headers)

    def write_row(self, row: List):
        self.writer.writerow(row)

    def close(self):
        self.file.close()

    def __enter__(self):
        return self

    def __exit__(self, *args):
        self.close()


def write_latency_csv(filepath: str, stats: LatencyStats):
    """Write raw latency data to CSV."""
    os.makedirs(os.path.dirname(filepath), exist_ok=True)
    with open(filepath, 'w', newline='') as f:
        writer = csv.writer(f)
        writer.writerow(['seq', 'latency_ns', 'latency_ms'])
        for i, val in enumerate(stats.data_ns):
            writer.writerow([i, val, round(val / 1_000_000, 4)])


# ============================================================
# Markdown Reporter
# ============================================================
class MarkdownReporter:
    """Generate publication-ready Markdown tables from test results."""

    def __init__(self, title: str):
        self.title = title
        self.sections: List[str] = []
        self.sections.append(f"# {title}\n")
        self.sections.append(f"Generated: {datetime.now().strftime('%Y-%m-%d %H:%M:%S')}\n")

    def add_latency_table(self, stats_list: List[LatencyStats], table_title: str = ""):
        """Add a latency comparison table."""
        if table_title:
            self.sections.append(f"\n## {table_title}\n")

        header = "| Service/Topic | Count | Mean(ms) | Std(ms) | P50(ms) | P95(ms) | P99(ms) | Min(ms) | Max(ms) |"
        sep = "|---|---|---|---|---|---|---|---|---|"
        self.sections.append(header)
        self.sections.append(sep)

        for s in stats_list:
            row = (f"| {s.label} | {s.count} | {s.mean_ms:.3f} | {s.std_ms:.3f} | "
                   f"{s.p50_ms:.3f} | {s.p95_ms:.3f} | {s.p99_ms:.3f} | "
                   f"{s.min_ms:.3f} | {s.max_ms:.3f} |")
            self.sections.append(row)
        self.sections.append("")

    def add_pass_fail_table(self, results: List[Dict], table_title: str = ""):
        """Add a pass/fail test results table."""
        if table_title:
            self.sections.append(f"\n## {table_title}\n")

        header = "| Test Case | Iterations | Pass | Fail | Pass Rate |"
        sep = "|---|---|---|---|---|"
        self.sections.append(header)
        self.sections.append(sep)

        for r in results:
            total = r.get('pass', 0) + r.get('fail', 0)
            rate = f"{r['pass']/total*100:.1f}%" if total > 0 else "N/A"
            row = f"| {r['name']} | {total} | {r['pass']} | {r['fail']} | {rate} |"
            self.sections.append(row)
        self.sections.append("")

    def add_text(self, text: str):
        self.sections.append(text)

    def save(self, filepath: str):
        """Save report to file."""
        os.makedirs(os.path.dirname(filepath), exist_ok=True)
        with open(filepath, 'w') as f:
            f.write('\n'.join(self.sections))

    def __str__(self):
        return '\n'.join(self.sections)


# ============================================================
# Process Monitor (for CPU/Memory tracking)
# ============================================================
class ProcessMonitor:
    """Monitor CPU and memory usage of processes via /proc filesystem."""

    def __init__(self):
        self.samples: List[Dict] = []
        self._last_cpu_times: Dict[int, Tuple[float, float]] = {}  # pid -> (cpu_time, wall_time)

    def sample_process(self, pid: int) -> Optional[Dict]:
        """Sample CPU and memory for a single PID."""
        try:
            # Read RSS from /proc/[pid]/status
            rss_kb = 0
            with open(f'/proc/{pid}/status', 'r') as f:
                for line in f:
                    if line.startswith('VmRSS:'):
                        rss_kb = int(line.split()[1])
                        break

            # Read CPU time from /proc/[pid]/stat
            with open(f'/proc/{pid}/stat', 'r') as f:
                fields = f.read().split()
                # fields[13] = utime, fields[14] = stime (in clock ticks)
                utime = int(fields[13])
                stime = int(fields[14])
                cpu_ticks = utime + stime

            # Calculate CPU percentage
            clock_ticks_per_sec = os.sysconf('SC_CLK_TCK')
            cpu_time = cpu_ticks / clock_ticks_per_sec
            wall_time = time.time()

            cpu_percent = 0.0
            if pid in self._last_cpu_times:
                last_cpu, last_wall = self._last_cpu_times[pid]
                dt = wall_time - last_wall
                if dt > 0:
                    cpu_percent = (cpu_time - last_cpu) / dt * 100.0

            self._last_cpu_times[pid] = (cpu_time, wall_time)

            return {
                'pid': pid,
                'timestamp': wall_time,
                'cpu_percent': round(cpu_percent, 2),
                'rss_mb': round(rss_kb / 1024, 2),
            }
        except (FileNotFoundError, ProcessLookupError, IndexError):
            return None

    def sample_all_ros_nodes(self) -> Dict:
        """Sample all ROS2 node processes (heuristic: look for node executables)."""
        import subprocess
        result = subprocess.run(
            ['pgrep', '-f', 'body_control_cpp|service_registry|latency_echo'],
            capture_output=True, text=True
        )
        pids = [int(p) for p in result.stdout.strip().split('\n') if p]

        total_cpu = 0.0
        total_rss = 0.0
        for pid in pids:
            sample = self.sample_process(pid)
            if sample:
                total_cpu += sample['cpu_percent']
                total_rss += sample['rss_mb']

        record = {
            'timestamp': time.time(),
            'total_cpu_percent': round(total_cpu, 2),
            'total_rss_mb': round(total_rss, 2),
            'num_processes': len(pids),
        }
        self.samples.append(record)
        return record

    def get_summary(self) -> Dict:
        """Get summary statistics of all samples."""
        if not self.samples:
            return {}
        cpus = [s['total_cpu_percent'] for s in self.samples]
        mems = [s['total_rss_mb'] for s in self.samples]
        return {
            'cpu_mean': round(sum(cpus) / len(cpus), 2),
            'cpu_max': round(max(cpus), 2),
            'mem_mean': round(sum(mems) / len(mems), 2),
            'mem_max': round(max(mems), 2),
            'samples': len(self.samples),
        }
