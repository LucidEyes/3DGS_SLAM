"""在本服务器上运行并验证固定帧数的无界面 RGB-D SLAM 会话。

运行命令（Bash，将 GPU-实际UUID 替换为已分配的 GPU UUID）：
    cd /nvme/cch/3DGS_SLAM
    source deployment/server/env/activate.sh
    CUDA_VISIBLE_DEVICES=GPU-实际UUID python deployment/server/test/check_slam.py
纯 RGB 测试或 Ctrl+C 保存退出测试（分别运行）：
    CUDA_VISIBLE_DEVICES=GPU-实际UUID python deployment/server/test/check_slam.py --rgb
    CUDA_VISIBLE_DEVICES=GPU-实际UUID python deployment/server/test/check_slam.py --interrupt
"""

import os
import argparse
from pathlib import Path
import signal
import subprocess
import sys
import time


def stop(process):
    if process.poll() is None:
        os.killpg(process.pid, signal.SIGINT)
        try:
            process.wait(timeout=15)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid, signal.SIGTERM)
            process.wait(timeout=10)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--interrupt", action="store_true", help="Verify Ctrl+C saving and shutdown instead of finite completion")
    parser.add_argument("--rgb", action="store_true", help="Run RGB-only input with UniDepth-estimated intrinsics and depth")
    args = parser.parse_args()
    if not os.environ.get("CUDA_VISIBLE_DEVICES"):
        raise SystemExit("Set CUDA_VISIBLE_DEVICES to your allocated GPU before testing")
    root = Path(__file__).resolve().parents[3]
    logs = root / ".deployment/logs"
    logs.mkdir(parents=True, exist_ok=True)
    config = "configs/live/ROS_smoke.yaml"
    if args.interrupt:
        config_path = root / ".deployment/slam-interrupt.yaml"
        config_path.write_text("inherit_from: configs/live/ROS_smoke.yaml\nDataset:\n  max_frames: 999999\n")
        config = str(config_path)
    if args.rgb:
        if args.interrupt:
            parser.error("Use --rgb and --interrupt in separate runs")
        config_path = root / ".deployment/slam-rgb.yaml"
        config_path.write_text("inherit_from: configs/live/ROS_smoke.yaml\nDataset:\n  max_frames: 3\nROS_topics:\n  camera_info_topic: 'None'\n  depth_topic: 'None'\n")
        config = str(config_path)
    environment = dict(os.environ, ROS_DOMAIN_ID="83")
    with (logs / "synthetic-camera.log").open("w") as camera_log, (logs / "slam-smoke.log").open("w") as slam_log:
        camera = subprocess.Popen([sys.executable, str(root / "deployment/server/test/synthetic_camera.py"), "--seconds", "180", "--require-output"], env=environment, stdout=camera_log, stderr=subprocess.STDOUT, start_new_session=True)
        slam = None
        started = time.time()
        try:
            time.sleep(1)
            slam = subprocess.Popen([sys.executable, "slam.py", "--headless", "--config", config], cwd=root / "MonoGS", env=environment, stdout=slam_log, stderr=subprocess.STDOUT, start_new_session=True)
            if args.interrupt:
                deadline = time.monotonic() + 90
                while "cloud:" not in (logs / "synthetic-camera.log").read_text():
                    if slam.poll() is not None or time.monotonic() >= deadline:
                        raise RuntimeError("SLAM did not initialize before interrupt test")
                    time.sleep(0.2)
                time.sleep(1)
                os.killpg(slam.pid, signal.SIGINT)
            code = slam.wait(timeout=150)
            if code:
                raise RuntimeError(f"SLAM exited with {code}; see {logs / 'slam-smoke.log'}")
            time.sleep(1)
            stop(camera)
            if camera.returncode:
                raise RuntimeError(f"Synthetic input/output check exited with {camera.returncode}; see {logs / 'synthetic-camera.log'}")
            result_root = root / ".deployment/smoke-results"
            trajectories = sorted(result_root.glob("**/trajectory.tum"), key=lambda path: path.stat().st_mtime)
            if not trajectories or trajectories[-1].stat().st_mtime < started:
                raise RuntimeError("No trajectory saved by this run")
            result = trajectories[-1].parent
            rows = [line for line in trajectories[-1].read_text().splitlines() if line and not line.startswith("#")]
            expected_frames = 3 if args.rgb else 6
            assert len(rows) >= 1 if args.interrupt else len(rows) == expected_frames, f"Unexpected trajectory sample count: {len(rows)}"
            for line in rows:
                values = [float(value) for value in line.split()]
                assert len(values) == 8 and all(abs(value) < 1e20 for value in values)
            ply = result / "point_cloud/final/point_cloud.ply"
            assert ply.exists() and ply.stat().st_size > 1024, "Missing/empty Gaussian PLY"
            mode = "RGB" if args.rgb else "Ctrl+C" if args.interrupt else "finite"
            print(f"Headless SLAM {mode} test PASSED; {len(rows)} frames; results: {result}")
        finally:
            if slam is not None:
                stop(slam)
            stop(camera)


if __name__ == "__main__":
    main()
