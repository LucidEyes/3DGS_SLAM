"""仅使用 CPU 回归测试 GPU 空闲触发条件，不启动 GPU 计算任务。

运行命令（Bash，仅 CPU 测试）：
    cd /nvme/cch/3DGS_SLAM
    python3 deployment/server/test/test_gpu_watch.py
"""

import math
import fcntl
import json
from pathlib import Path
import tempfile
import sys
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "run"))

import gpu_metrics
import watch_blackwell
from watch_blackwell import IdleTracker, MEMORY_LIMIT_BYTES


def gpu(uuid="blackwell-a", util=0, memory=10, name="NVIDIA RTX PRO 6000 Blackwell Workstation Edition"):
    return dict(uuid=uuid, index=2 if uuid == "blackwell-a" else 5, name=name,
                utilization_percent=util, memory_used_mib=memory)


def advance(tracker, start, end, rows=None):
    result = []
    for now in range(start, end + 1, 10):
        result = tracker.update(rows or [gpu()], now)
    return result


class IdleTests(unittest.TestCase):
    def test_300_seconds_required(self):
        tracker = IdleTracker()
        self.assertEqual(advance(tracker, 0, 290)[0]["idle_seconds"], 290)
        self.assertEqual(tracker.update([gpu()], 300)[0]["idle_seconds"], 300)

    def test_strict_thresholds(self):
        for row in (gpu(util=5), gpu(util=100), gpu(memory=MEMORY_LIMIT_BYTES / 2**20),
                    gpu(memory=1024), gpu(util=math.nan), gpu(memory=math.inf), gpu(memory=-1)):
            with self.subTest(row=row):
                tracker = IdleTracker()
                advance(tracker, 0, 290)
                self.assertFalse(tracker.update([row], 300)[0]["eligible"])
                self.assertEqual(tracker.update([gpu()], 310)[0]["idle_seconds"], 0)

    def test_memory_threshold_is_used_not_free(self):
        row = gpu(memory=90_000)
        row["memory_free_mib"] = 8000
        self.assertFalse(IdleTracker().update([row], 0)[0]["eligible"])

    def test_same_gpu_must_remain_idle(self):
        tracker = IdleTracker()
        advance(tracker, 0, 150, [gpu(), gpu("blackwell-b", util=50)])
        rows = tracker.update([gpu(util=50), gpu("blackwell-b")], 160)
        self.assertEqual(rows[1]["idle_seconds"], 0)
        self.assertEqual(advance(tracker, 170, 300, [gpu(util=50), gpu("blackwell-b")])[1]["idle_seconds"], 140)

    def test_independent_timers(self):
        tracker = IdleTracker()
        advance(tracker, 0, 290, [gpu(), gpu("blackwell-b")])
        rows = tracker.update([gpu(util=10), gpu("blackwell-b")], 300)
        self.assertEqual(rows[0]["idle_seconds"], 0)
        self.assertEqual(rows[1]["idle_seconds"], 300)

    def test_missing_gpu_and_query_error_reset(self):
        tracker = IdleTracker()
        advance(tracker, 0, 290)
        tracker.update([], 300)
        self.assertEqual(tracker.update([gpu()], 310)[0]["idle_seconds"], 0)
        tracker.reset()  # 监控程序在查询失败时调用此方法。
        self.assertEqual(tracker.update([gpu()], 320)[0]["idle_seconds"], 0)

    def test_sampling_gap_and_clock_reversal_reset(self):
        for next_time in (321, 100):
            tracker = IdleTracker()
            advance(tracker, 0, 290)
            self.assertEqual(tracker.update([gpu()], next_time)[0]["idle_seconds"], 0)

    def test_ada_excluded(self):
        self.assertEqual(IdleTracker().update([gpu(name="NVIDIA RTX 5880 Ada Generation")], 0), [])


class MetricsTests(unittest.TestCase):
    def test_invalid_smi_values_rejected(self):
        for value in ("nan", "[N/A]", "-1", "101"):
            with self.subTest(value=value):
                result = type("Result", (), {"stdout": f"2, GPU-test, Blackwell, 10, 98000, {value}\n"})()
                with patch.object(gpu_metrics.subprocess, "run", return_value=result):
                    with self.assertRaises(ValueError):
                        gpu_metrics.query_gpus()

    def test_atomic_json(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "status.json"
            gpu_metrics.atomic_json(path, dict(state="waiting"))
            gpu_metrics.atomic_json(path, dict(state="completed"))
            self.assertIn("completed", path.read_text())
            self.assertFalse(path.with_suffix(".json.tmp").exists())


class MonitorTests(unittest.TestCase):
    def test_one_shot_launch_and_exit_status(self):
        # 加速模拟时钟并模拟子进程，无需实际等待或使用 GPU。
        for exitcode in (0, 1):
            with self.subTest(exitcode=exitcode), tempfile.TemporaryDirectory() as directory:
                root = Path(directory)
                work = root / ".deployment/gpu-watch"
                clock = [0.]
                def query():
                    clock[0] += 10
                    return [gpu()]
                child = type("Child", (), {"pid": 12345, "wait": lambda self: exitcode})()
                with patch.object(watch_blackwell, "ROOT", root), patch.object(watch_blackwell, "WORK", work), \
                     patch.object(watch_blackwell, "query_gpus", side_effect=query), \
                     patch.object(watch_blackwell.time, "monotonic", side_effect=lambda: clock[0]), \
                     patch.object(watch_blackwell.time, "sleep"), patch.object(watch_blackwell.signal, "signal"), \
                     patch.object(watch_blackwell.subprocess, "Popen", return_value=child) as launch, patch("builtins.print"):
                    self.assertEqual(watch_blackwell.monitor(), exitcode)
                launch.assert_called_once()
                command = launch.call_args.args[0]
                self.assertEqual(command[command.index("--gpu-uuid") + 1], "blackwell-a")
                state = json.loads((work / "status.json").read_text())
                self.assertEqual(state["state"], "completed" if exitcode == 0 else "failed")
                self.assertGreaterEqual(state["selected_gpu"]["idle_seconds"], 300)
                self.assertTrue(Path(state["console_log"]).exists())

    def test_duplicate_monitor_rejected(self):
        with tempfile.TemporaryDirectory() as directory:
            work = Path(directory)
            with (work / "monitor.lock").open("a") as lock:
                fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
                with patch.object(watch_blackwell, "WORK", work), patch("builtins.print"):
                    self.assertEqual(watch_blackwell.monitor(), 2)
            self.assertFalse((work / "status.json").exists())


if __name__ == "__main__":
    unittest.main(verbosity=2)
