"""仅使用 CPU 的退出流程回归测试，不导入 ROS、PyTorch 或 CUDA。

运行命令（Bash，仅 CPU 阻塞测试，无需激活 ROS 环境）：
    cd /nvme/cch/3DGS_SLAM
    CUDA_VISIBLE_DEVICES='' .envs/gs-humble/bin/python deployment/server/test/test_slam_shutdown.py
"""

import ast
import multiprocessing as mp
import os
from pathlib import Path
import signal
import sys
import time
import unittest

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / "MonoGS"))
from utils.process_shutdown import BACKEND_STOPPED, finish_backend, shutdown_backend


class DelayedPayload:
    """暂停序列化，直到旧清理逻辑完成 empty() 检查。"""

    def __init__(self, entered, send):
        self.entered, self.send = entered, send

    def __reduce__(self):
        self.entered.set()
        if not self.send.wait(10):
            raise TimeoutError("Test did not release serialization")
        return bytes, (bytes(4 * 1024 * 1024),)


def legacy_backend(updates, entered, send, cleaned):
    updates.put(["sync_backend", DelayedPayload(entered, send)])
    if not entered.wait(10):
        raise TimeoutError("Feeder did not start")
    # 旧版后端退出逻辑；此时消息仍处于序列化过程中。
    while not updates.empty():
        updates.get()
    cleaned.set()


def backend_worker(commands, updates, released, ready, mode, entered, send):
    if mode == "crash":
        ready.set()
        os._exit(7)
    if mode == "unacknowledged":
        ready.set()
        return
    if mode in ("stuck", "ignore_terminate"):
        if mode == "ignore_terminate":
            signal.signal(signal.SIGTERM, signal.SIG_IGN)
        ready.set()
        while True:
            time.sleep(0.1)
    if mode == "stuck_after_ack":
        ready.set()
        commands.get(timeout=10)
        finish_backend(updates, released)
        while True:
            time.sleep(0.1)
    if mode == "delayed":
        updates.put(["sync_backend", DelayedPayload(entered, send)])
        if not entered.wait(10):
            raise TimeoutError("Feeder did not start")
    if mode in ("backlog", "delayed"):
        for _ in range(6):
            updates.put(["keyframe", bytes(1024 * 1024)])

    # 执行正式代码中的后端循环，不导入其 GPU 依赖。
    # 由于没有活动窗口，此测试不会执行建图。
    tree = ast.parse((ROOT / "MonoGS/utils/slam_backend.py").read_text())
    backend = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == "BackEnd")
    run = next(n for n in backend.body if isinstance(n, ast.FunctionDef) and n.name == "run")
    namespace = {"signal": signal, "time": time, "finish_backend": finish_backend}
    exec(compile(ast.Module(body=[run], type_ignores=[]), "<production BackEnd.run>", "exec"), namespace)
    harness = type("CPUBackend", (), {})()
    harness.backend_queue, harness.frontend_queue = commands, updates
    harness.pause, harness.current_window = True, []
    ready.set()
    namespace["run"](harness, released)


class ShutdownTests(unittest.TestCase):
    def setUp(self):
        self.ctx = mp.get_context("spawn")
        self.commands, self.updates = self.ctx.Queue(), self.ctx.Queue()
        self.released, self.ready = self.ctx.Event(), self.ctx.Event()
        self.entered, self.send = self.ctx.Event(), self.ctx.Event()
        self.process = None

    def tearDown(self):
        self.send.set()
        self.released.set()
        if self.process is not None and self.process.is_alive():
            self.process.kill()
            self.process.join(timeout=3)
        for queue in (self.commands, self.updates):
            queue.cancel_join_thread()
            queue.close()

    def start(self, mode):
        self.process = self.ctx.Process(target=backend_worker, args=(
            self.commands, self.updates, self.released, self.ready,
            mode, self.entered, self.send,
        ))
        self.process.start()
        self.assertTrue(self.ready.wait(10), "CPU worker did not start")

    def stop(self, timeout=5):
        shutdown_backend(self.process, self.commands, self.updates, self.released, timeout=timeout)

    def test_previous_cleanup_blocks_until_parent_reads(self):
        cleaned = self.ctx.Event()
        self.process = self.ctx.Process(target=legacy_backend, args=(
            self.updates, self.entered, self.send, cleaned,
        ))
        self.process.start()
        self.assertTrue(cleaned.wait(10))
        self.send.set()
        self.process.join(timeout=0.3)
        self.assertTrue(self.process.is_alive(), "Expected old queue cleanup to block")
        message = self.updates.get(timeout=3)
        self.assertEqual(len(message[1]), 4 * 1024 * 1024)
        self.process.join(timeout=3)
        self.assertEqual(self.process.exitcode, 0)

    def test_idle_backend(self):
        self.start("idle")
        self.stop()
        self.assertEqual(self.process.exitcode, 0)

    def test_multiple_pending_large_updates(self):
        self.start("backlog")
        self.stop()
        self.assertEqual(self.process.exitcode, 0)

    def test_update_not_visible_until_serialization_finishes(self):
        self.start("delayed")
        self.assertTrue(self.updates.empty())
        self.send.set()
        self.stop()
        self.assertEqual(self.process.exitcode, 0)

    def test_backend_stays_alive_until_parent_confirms_receipt(self):
        self.start("backlog")
        self.commands.put(["stop"])
        received = 0
        while True:
            message = self.updates.get(timeout=3)
            if message[0] == BACKEND_STOPPED:
                break
            received += 1
            del message
        self.assertEqual(received, 6)
        self.process.join(timeout=0.2)
        self.assertTrue(self.process.is_alive(), "Producer must survive until receipt is acknowledged")
        self.released.set()
        self.process.join(timeout=3)
        self.assertEqual(self.process.exitcode, 0)

    def test_crashed_backend_is_reported_and_reaped(self):
        self.start("crash")
        self.process.join(timeout=3)
        with self.assertRaisesRegex(RuntimeError, "exitcode=7"):
            self.stop()
        self.assertFalse(self.process.is_alive())

    def test_exit_without_acknowledgement_is_failure(self):
        self.start("unacknowledged")
        self.process.join(timeout=3)
        with self.assertRaisesRegex(RuntimeError, "without shutdown acknowledgement"):
            self.stop()

    def test_unresponsive_backend_has_bounded_cleanup(self):
        self.start("stuck")
        started = time.monotonic()
        with self.assertRaises(TimeoutError):
            self.stop(timeout=0.3)
        self.assertLess(time.monotonic() - started, 4)
        self.assertFalse(self.process.is_alive())

    def test_backend_ignoring_terminate_is_killed(self):
        self.start("ignore_terminate")
        started = time.monotonic()
        with self.assertRaises(TimeoutError):
            self.stop(timeout=0.3)
        self.assertLess(time.monotonic() - started, 6)
        self.assertFalse(self.process.is_alive())

    def test_backend_stuck_after_ack_is_cleaned_up(self):
        self.start("stuck_after_ack")
        with self.assertRaisesRegex(TimeoutError, "acknowledged stop but did not exit"):
            self.stop(timeout=0.3)
        self.assertFalse(self.process.is_alive())

    @classmethod
    def tearDownClass(cls):
        if "torch" in sys.modules or "rclpy" in sys.modules:
            raise AssertionError("CPU shutdown tests must not import GPU or ROS dependencies")


if __name__ == "__main__":
    unittest.main(verbosity=2)
