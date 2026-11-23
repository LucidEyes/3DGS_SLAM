"""Reproducible headless SLAM performance suite; all outputs are kept on disk.

Uses production iterations and a deterministic synthetic textured plane, so it
measures server performance, not trajectory accuracy or SSH/network performance.
Run via run_benchmark.sh so ROS and the pinned UniDepth runtime are activated.
"""

import argparse
from contextlib import redirect_stdout, redirect_stderr
import fcntl
import json
import math
import os
from pathlib import Path
import signal
import statistics
import subprocess
import sys
import threading
import time
import traceback

from gpu_metrics import atomic_json, compute_processes, query_gpus, timestamp


ROOT = Path(__file__).resolve().parents[1]


def summary(values):
    if not values:
        return {"count": 0}
    ordered = sorted(values)
    def percentile(p):
        position = (len(ordered) - 1) * p
        low = int(position)
        high = min(low + 1, len(ordered) - 1)
        return ordered[low] + (ordered[high] - ordered[low]) * (position - low)
    return {"count": len(values), "mean": statistics.mean(values), "median": statistics.median(values),
            "p95": percentile(.95), "min": ordered[0], "max": ordered[-1]}


def stop_group(process):
    if process is None:
        return
    # Each child starts a private process group; also stop descendants if its
    # leader has already exited after an exception.
    for signum, timeout in ((signal.SIGINT, 20), (signal.SIGTERM, 10), (signal.SIGKILL, 5)):
        try:
            os.killpg(process.pid, signum)
        except ProcessLookupError:
            process.wait()
            return
        try:
            process.wait(timeout=timeout)
        except subprocess.TimeoutExpired:
            continue
        time.sleep(.2)
        try:
            os.killpg(process.pid, 0)
        except ProcessLookupError:
            return


def camera_worker(args):
    import cv2
    import numpy as np
    import rclpy
    from cv_bridge import CvBridge
    from nav_msgs.msg import Path as RosPath
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import CameraInfo, Image, PointCloud2
    from rclpy.signals import SignalHandlerOptions

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node("gs_benchmark_camera")
    bridge = CvBridge()
    publishers = [node.create_publisher(kind, topic, qos_profile_sensor_data) for kind, topic in (
        (Image, "/camera/color/image_raw"), (Image, "/camera/aligned_depth_to_color/image_raw"),
        (CameraInfo, "/camera/color/camera_info"))]
    counts = {"published_frames": 0, "cloud_messages": 0, "path_messages": 0,
              "largest_cloud_points": 0, "largest_path_poses": 0}
    def cloud(message):
        if message.width and message.header.frame_id == "map":
            if len(message.data) != message.width * 16:
                raise RuntimeError("Invalid PointCloud2 payload")
            counts["cloud_messages"] += 1
            counts["largest_cloud_points"] = max(counts["largest_cloud_points"], message.width)
    def trajectory(message):
        if message.poses and message.header.frame_id == "map":
            counts["path_messages"] += 1
            counts["largest_path_poses"] = max(counts["largest_path_poses"], len(message.poses))
    node.create_subscription(PointCloud2, "/monoGS/cloud", cloud, 10)
    node.create_subscription(RosPath, "/monoGS/trajectory", trajectory, 10)
    width, height = args.width, args.height
    # Seeded multiscale texture; sinusoidal subpixel translation of a 2 m plane.
    rng = np.random.default_rng(20261121)
    texture = rng.integers(20, 235, (height, width, 3), dtype=np.uint8)
    texture = cv2.GaussianBlur(texture, (3, 3), .6)
    depth = np.full((height, width), 2000, dtype=np.uint16)
    info = CameraInfo()
    info.width, info.height = width, height
    focal = width * .875
    info.k = [focal, 0., width / 2, 0., focal, height / 2, 0., 0., 1.]
    info.d, info.distortion_model = [0.] * 5, "plumb_bob"
    started = time.monotonic()
    def publish():
        phase = 2 * math.pi * (time.monotonic() - started) / 30
        translation = np.float32([[1, 0, width * .08 * math.sin(phase)],
                                  [0, 1, height * .04 * math.sin(phase * .7)]])
        image = cv2.warpAffine(texture, translation, (width, height), borderMode=cv2.BORDER_WRAP)
        info.header.stamp = node.get_clock().now().to_msg()
        info.header.frame_id = "camera_color_optical_frame"
        rgb = bridge.cv2_to_imgmsg(image, encoding="bgr8")
        dep = bridge.cv2_to_imgmsg(depth, encoding="16UC1")
        rgb.header = dep.header = info.header
        publishers[2].publish(info)
        publishers[0].publish(rgb)
        publishers[1].publish(dep)
        counts["published_frames"] += 1
    node.create_timer(1 / args.source_fps, publish)
    try:
        atomic_json(args.directory / "camera-ready.json", {"pid": os.getpid()})
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=.1)
    except KeyboardInterrupt:
        pass
    finally:
        counts["wall_seconds"] = time.monotonic() - started
        atomic_json(args.directory / "camera.json", counts)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def slam_worker(args):
    import cv2  # Load Conda JPEG/PNG before torchvision's bundled libraries.
    import torch
    import runpy

    sys.path.insert(0, str(ROOT / "MonoGS"))
    from utils.dataset import ROSDataset
    from utils.slam_frontend import FrontEnd
    metrics = {"frame_acquisition": [], "tracking": []}
    acquire, track, run = ROSDataset.__getitem__, FrontEnd.tracking, FrontEnd.run
    def acquire_timed(dataset, index):
        torch.cuda.synchronize()
        started = time.perf_counter()
        result = acquire(dataset, index)
        torch.cuda.synchronize()
        metrics["frame_acquisition"].append({"frame": index, "seconds": time.perf_counter() - started})
        return result
    def track_timed(frontend, index, viewpoint):
        torch.cuda.synchronize()
        started = time.perf_counter()
        result = track(frontend, index, viewpoint)
        torch.cuda.synchronize()
        finished = time.perf_counter()
        metrics["tracking"].append({"frame": index, "seconds": finished - started, "finished": finished})
        return result
    def run_timed(frontend):
        torch.cuda.reset_peak_memory_stats()
        started = time.perf_counter()
        try:
            return run(frontend)
        finally:
            torch.cuda.synchronize()
            metrics.update(frontend_wall_seconds=time.perf_counter() - started,
                           processed_frames=len(frontend.cameras), keyframes=len(frontend.kf_indices),
                           gaussians=0 if frontend.gaussians is None else len(frontend.gaussians.get_xyz),
                           frontend_peak_allocated_mib=torch.cuda.max_memory_allocated() / 2**20,
                           frontend_peak_reserved_mib=torch.cuda.max_memory_reserved() / 2**20)
            atomic_json(args.directory / "timing.json", metrics)
    ROSDataset.__getitem__, FrontEnd.tracking, FrontEnd.run = acquire_timed, track_timed, run_timed
    os.chdir(ROOT / "MonoGS")
    sys.argv = ["slam.py", "--headless", "--config", str(args.directory / "config.yaml")]
    runpy.run_path(str(ROOT / "MonoGS/slam.py"), run_name="__main__")


def depth_worker(args):
    import cv2
    import numpy as np
    import torch
    from unidepth.models import UniDepthV2
    from unidepth.utils.camera import Pinhole
    torch.manual_seed(20261121)
    model = UniDepthV2.from_pretrained(str(ROOT / ".deployment/models/unidepth-v2-vitl14"), strict=True).eval().cuda()
    image = torch.randint(20, 235, (3, args.height, args.width), dtype=torch.uint8)
    intrinsic = torch.tensor([[args.width * .875, 0., args.width / 2],
                              [0., args.width * .875, args.height / 2], [0., 0., 1.]])
    measurements = {}
    for mode in ("known_intrinsics", "estimated_intrinsics"):
        camera = Pinhole(K=intrinsic.unsqueeze(0)) if mode == "known_intrinsics" else None
        latencies = []
        torch.cuda.reset_peak_memory_stats()
        for index in range(args.warmup + args.iterations):
            torch.cuda.synchronize()
            started = time.perf_counter()
            output = model.infer(image, camera)
            torch.cuda.synchronize()
            elapsed = time.perf_counter() - started
            depth = output["depth"]
            if depth.shape[-2:] != (args.height, args.width) or not torch.isfinite(depth).all() or not (depth > 0).all():
                raise RuntimeError("UniDepth returned invalid depth")
            if index >= args.warmup:
                latencies.append(elapsed * 1000)
            del output, depth
        measurements[mode] = dict(latency_ms=summary(latencies), fps=1000 / statistics.mean(latencies),
                                  peak_allocated_mib=torch.cuda.max_memory_allocated() / 2**20,
                                  peak_reserved_mib=torch.cuda.max_memory_reserved() / 2**20,
                                  samples_ms=latencies)
    atomic_json(args.directory / "depth.json", dict(warmup=args.warmup, iterations=args.iterations,
                input_size=[args.width, args.height], input_device="CPU", model_dtype=str(next(model.parameters()).dtype),
                shape_constraints=model.shape_constraints, measurements=measurements))


def monitored_run(command, directory, environment, uuid, timeout):
    import psutil
    stopped = threading.Event()
    samples = []
    log = (directory / "process.log").open("w")
    process = subprocess.Popen(command, cwd=ROOT, env=environment, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
    started = time.perf_counter()
    def collect():
        with (directory / "gpu-samples.jsonl").open("w", buffering=1) as output:
            while not stopped.is_set():
                try:
                    gpu = next(row for row in query_gpus() if row["uuid"] == uuid)
                    pids = {process.pid}
                    try:
                        pids.update(p.pid for p in psutil.Process(process.pid).children(recursive=True))
                    except psutil.NoSuchProcess:
                        pass
                    gpu.update(time=timestamp(), elapsed_seconds=time.perf_counter() - started,
                               benchmark_process_memory_mib=sum(p["memory_used_mib"] for p in compute_processes(uuid) if p["pid"] in pids))
                    samples.append(gpu)
                    output.write(json.dumps(gpu) + "\n")
                except Exception as exc:
                    output.write(json.dumps(dict(time=timestamp(), error=str(exc))) + "\n")
                stopped.wait(1)
    thread = threading.Thread(target=collect, daemon=True)
    thread.start()
    try:
        code = process.wait(timeout=timeout)
        elapsed = time.perf_counter() - started
        if code:
            raise RuntimeError(f"Process exited {code}; see {directory / 'process.log'}")
        return {"process_wall_seconds": elapsed, "gpu_utilization_percent": summary([s["utilization_percent"] for s in samples]),
                "process_gpu_memory_mib": summary([s["benchmark_process_memory_mib"] for s in samples]),
                "device_memory_used_mib": summary([s["memory_used_mib"] for s in samples])}
    finally:
        stopped.set()
        thread.join(timeout=35)
        stop_group(process)
        log.close()


def run_slam(args, mode, directory, environment):
    import yaml
    sys.path.insert(0, str(ROOT / "MonoGS"))
    from utils.config_utils import load_config
    # Inherited config paths are relative to MonoGS in the production entrypoint.
    previous = Path.cwd()
    try:
        os.chdir(ROOT / "MonoGS")
        config = load_config("configs/live/ROS_headless.yaml")
    finally:
        os.chdir(previous)
    config.pop("inherit_from", None)
    config["Dataset"].update(max_frames=args.frames, startup_timeout=120, frame_timeout=60,
                              depth_model=str(ROOT / ".deployment/models/unidepth-v2-vitl14"))
    config["Results"].update(save_dir=str(directory / "results"))
    if mode == "rgbd":
        config["ROS_topics"].update(depth_topic="/camera/aligned_depth_to_color/image_raw", depth_scale=.001)
    else:
        config["ROS_topics"].update(depth_topic="None", camera_info_topic="None")
    (directory / "config.yaml").write_text(yaml.safe_dump(config, sort_keys=False))
    camera = None
    with (directory / "camera.log").open("w") as camera_log:
        try:
            camera = subprocess.Popen(worker_command(args, "camera", directory), env=environment,
                                      stdout=camera_log, stderr=subprocess.STDOUT, start_new_session=True)
            deadline = time.monotonic() + 30
            while not (directory / "camera-ready.json").exists():
                if camera.poll() is not None or time.monotonic() > deadline:
                    raise RuntimeError(f"Camera did not start; see {directory / 'camera.log'}")
                time.sleep(.1)
            result = monitored_run(worker_command(args, "slam", directory), directory, environment, args.gpu_uuid, args.timeout)
            time.sleep(.5)
        finally:
            stop_group(camera)
    timing = json.loads((directory / "timing.json").read_text())
    camera_result = json.loads((directory / "camera.json").read_text())
    if timing["processed_frames"] != args.frames or not camera_result["cloud_messages"] or not camera_result["path_messages"]:
        raise RuntimeError("Frame count or nonempty ROS output validation failed")
    trajectories = list((directory / "results").glob("**/trajectory.tum"))
    if len(trajectories) != 1:
        raise RuntimeError("Expected one saved trajectory")
    rows = [line for line in trajectories[0].read_text().splitlines() if line and not line.startswith("#")]
    if len(rows) != args.frames or any(not math.isfinite(float(v)) for line in rows for v in line.split()):
        raise RuntimeError("Saved trajectory is invalid")
    if not (trajectories[0].parent / "point_cloud/final/point_cloud.ply").exists():
        raise RuntimeError("Gaussian PLY not saved")
    steady = [row for row in timing["tracking"] if row["frame"] >= args.slam_warmup_frames]
    steady_fps = ((len(steady) - 1) / (steady[-1]["finished"] - steady[0]["finished"])) if len(steady) >= 2 else None
    result.update(processed_frames=timing["processed_frames"], keyframes=timing["keyframes"], gaussians=timing["gaussians"],
                  frontend_wall_seconds=timing["frontend_wall_seconds"],
                  frontend_fps_including_initialization=args.frames / timing["frontend_wall_seconds"],
                  steady_tracking_completion_fps=steady_fps, steady_samples=len(steady),
                  tracking_latency_ms=summary([row["seconds"] * 1000 for row in steady]),
                  acquisition_latency_ms=summary([row["seconds"] * 1000 for row in timing["frame_acquisition"] if row["frame"] >= args.slam_warmup_frames]),
                  frontend_peak_allocated_mib=timing["frontend_peak_allocated_mib"],
                  camera=camera_result, saved_result_directory=str(trajectories[0].parent))
    return result


def worker_command(args, mode, directory):
    return [sys.executable, "-u", str(Path(__file__).resolve()), "--worker", mode, "--directory", str(directory),
            "--width", str(args.width), "--height", str(args.height), "--source-fps", str(args.source_fps),
            "--warmup", str(args.warmup), "--iterations", str(args.iterations)]


def write_report(report, output):
    atomic_json(output / "summary.json", report)
    lines = ["# 服务器性能基准报告", "", f"开始时间：{report['started_at']}", f"状态：{report['status']}", "",
             f"GPU：{report['gpu']['name']}（{report['gpu']['uuid']}）", "",
             f"输入：{report['parameters']['width']}×{report['parameters']['height']}，合成纹理平面；正式在线优化配置。", "",
             "本测试不包含 SSH/Zenoh 网络传输，不评价真实轨迹精度。GPU 利用率为整卡采样；进程显存统计包含测试主进程及建图子进程。", "",
             "## 在线 SLAM", "", "| 模式 | 帧数 | 含初始化 FPS | 预热后完成帧率 | Tracking 中位延迟 ms | 进程峰值显存 MiB |",
             "|---|---:|---:|---:|---:|---:|"]
    for mode in ("rgbd", "rgb"):
        result = report["stages"].get(mode, {})
        if result.get("status") == "passed":
            fmt = lambda v: "—" if v is None else f"{v:.2f}"
            lines.append(f"| {mode} | {result['processed_frames']} | {fmt(result['frontend_fps_including_initialization'])} | {fmt(result['steady_tracking_completion_fps'])} | {fmt(result['tracking_latency_ms'].get('median'))} | {fmt(result['process_gpu_memory_mib'].get('max'))} |")
        elif result:
            lines.append(f"| {mode} | 失败：{result.get('error')} | | | | |")
    depth = report["stages"].get("depth", {})
    if depth.get("status") == "passed":
        lines += ["", "## UniDepth 单独推理", "", "| 内参 | 中位延迟 ms | P95 ms | FPS | PyTorch 峰值分配 MiB |", "|---|---:|---:|---:|---:|"]
        for mode, data in depth["measurements"].items():
            lines.append(f"| {mode} | {data['latency_ms']['median']:.2f} | {data['latency_ms']['p95']:.2f} | {data['fps']:.2f} | {data['peak_allocated_mib']:.2f} |")
    lines += ["", "## 测量口径", "", "- 每个阶段独立进程，CUDA 计时前后同步；保持生产配置中的节流、保存与后台建图行为。",
              f"- SLAM 每模式处理 {report['parameters']['frames']} 帧；预热后帧率剔除前 {report['parameters']['slam_warmup_frames']} 帧，以 tracking 完成时刻计算，包含两次完成之间的推理、等待、调度及建图竞争。",
              "- 含初始化 FPS = 帧数 / FrontEnd.run 墙钟时间，包含首次建图与保存；模型加载和 Python 启动另计于 process_wall_seconds。",
              "- Tracking 延迟不包含深度推理；acquisition_latency 包含取帧与 RGB 模式的深度推理。",
              "- 遥测每秒采样，进程显存峰值是采样值而非分配器精确峰值；summary.json 同时保留前端 PyTorch 精确峰值。",
              "- 合成画面、地图规模、单轮样本量和共享服务器负载都会影响结果，不可代替 TUM 等真实序列基准。", "",
              "完整配置、每帧计时、模型推理样本、GPU 采样、标准输出和异常均保存在本报告所在目录。"]
    (output / "report.md").write_text("\n".join(lines) + "\n")


class Tee:
    def __init__(self, *outputs):
        self.outputs = outputs

    def write(self, text):
        for output in self.outputs:
            output.write(text)
            output.flush()
        return len(text)

    def flush(self):
        for output in self.outputs:
            output.flush()


def suite(args):
    if not args.gpu_uuid:
        raise SystemExit("--gpu-uuid is required")
    output = args.output_dir or ROOT / ".deployment/benchmarks" / time.strftime("%Y%m%d-%H%M%S")
    output = output.resolve()
    output.mkdir(parents=True, exist_ok=False)
    with (output / "suite.log").open("w", buffering=1) as log:
        with redirect_stdout(Tee(sys.stdout, log)), redirect_stderr(Tee(sys.stderr, log)):
            try:
                return run_suite(args, output)
            except BaseException:
                traceback.print_exc()
                raise


def run_suite(args, output):
    os.environ.update(CUDA_VISIBLE_DEVICES=args.gpu_uuid, CUDA_DEVICE_ORDER="PCI_BUS_ID")
    gpu = next(row for row in query_gpus() if row["uuid"] == args.gpu_uuid)
    report = dict(started_at=timestamp(), status="running", gpu=gpu, stages={},
                  parameters={k: v for k, v in vars(args).items() if not isinstance(v, Path)})
    environment = dict(os.environ, ROS_DOMAIN_ID="84", PYTHONUNBUFFERED="1")
    atomic_json(output / "environment.json", {key: environment.get(key) for key in (
        "CUDA_VISIBLE_DEVICES", "CUDA_DEVICE_ORDER", "CONDA_PREFIX", "OMP_NUM_THREADS", "OPENBLAS_NUM_THREADS",
        "ROS_DOMAIN_ID", "RMW_IMPLEMENTATION", "CYCLONEDDS_URI", "PYTHONPATH")})
    with (output / "nvidia-smi-before.txt").open("w") as handle:
        subprocess.run(["nvidia-smi"], stdout=handle, stderr=subprocess.STDOUT, timeout=20, check=True)
    with (output / "pip-freeze.txt").open("w") as handle:
        subprocess.run([sys.executable, "-m", "pip", "freeze"], stdout=handle, stderr=subprocess.STDOUT, timeout=60, check=True)
    write_report(report, output)
    try:
        for mode in ("environment", "bridge", "rgbd", "rgb", "depth"):
            directory = output / mode
            directory.mkdir()
            print(f"[{timestamp()}] Starting {mode}: {directory}", flush=True)
            try:
                if mode in ("rgbd", "rgb"):
                    result = run_slam(args, mode, directory, environment)
                elif mode == "depth":
                    result = monitored_run(worker_command(args, "depth", directory), directory, environment, args.gpu_uuid, args.timeout)
                    result.update(json.loads((directory / "depth.json").read_text()))
                else:
                    script = "check_environment.py" if mode == "environment" else "check_bridge.py"
                    command = [sys.executable, "-u", str(ROOT / "deployment" / script)]
                    if mode == "bridge":
                        command.extend(["--output-dir", str(directory / "bridge")])
                    result = monitored_run(command, directory, environment, args.gpu_uuid, 120)
                report["stages"][mode] = dict(status="passed", **result)
                print(f"[{timestamp()}] {mode}: passed", flush=True)
            except Exception as exc:
                (directory / "error.txt").write_text(traceback.format_exc())
                report["stages"][mode] = dict(status="failed", error=str(exc))
                print(f"[{timestamp()}] {mode}: FAILED: {exc}", flush=True)
            write_report(report, output)
        report["status"] = "passed" if all(row["status"] == "passed" for row in report["stages"].values()) else "failed"
    except BaseException:
        report["status"] = "interrupted"
        raise
    finally:
        report["finished_at"] = timestamp()
        write_report(report, output)
    print(f"Results: {output / 'report.md'}", flush=True)
    return 0 if report["status"] == "passed" else 1


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--gpu-uuid")
    parser.add_argument("--output-dir", type=Path)
    parser.add_argument("--width", type=int, default=640)
    parser.add_argument("--height", type=int, default=480)
    parser.add_argument("--frames", type=int, default=30)
    parser.add_argument("--source-fps", type=float, default=30)
    parser.add_argument("--slam-warmup-frames", type=int, default=5)
    parser.add_argument("--warmup", type=int, default=3)
    parser.add_argument("--iterations", type=int, default=10)
    parser.add_argument("--timeout", type=float, default=1200)
    parser.add_argument("--worker", choices=("camera", "slam", "depth"), help=argparse.SUPPRESS)
    parser.add_argument("--directory", type=Path, help=argparse.SUPPRESS)
    args = parser.parse_args()
    if min(args.width, args.height, args.frames, args.iterations, args.source_fps, args.timeout) <= 0 or args.warmup < 0 or args.slam_warmup_frames < 0:
        parser.error("Sizes, counts, rate and timeout must be positive; warmup must be nonnegative")
    if args.worker:
        {"camera": camera_worker, "slam": slam_worker, "depth": depth_worker}[args.worker](args)
        return 0
    def interrupted(signum, frame):
        raise KeyboardInterrupt(f"Received signal {signum}")
    signal.signal(signal.SIGTERM, interrupted)
    lock_path = ROOT / ".deployment/benchmark.lock"
    lock_path.parent.mkdir(exist_ok=True)
    with lock_path.open("w") as lock:
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            raise SystemExit("A benchmark suite is already running")
        return suite(args)


if __name__ == "__main__":
    raise SystemExit(main())
