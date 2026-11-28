"""验证两个隔离 DDS 域之间的 Zenoh 双向路由。

运行命令（Bash，需先安装 Zenoh 桥接器）：
    cd /nvme/cch/3DGS_SLAM
    source deployment/server/env/activate.sh
    python deployment/shared/test/check_bridge.py
"""

import argparse
import json
import os
import socket
from pathlib import Path
import subprocess
import sys
import time


def worker(domain, remote):
    os.environ["ROS_DOMAIN_ID"] = str(domain)
    import rclpy
    from std_msgs.msg import String

    rclpy.init()
    node = rclpy.create_node(f"gs_bridge_probe_{domain}")
    received = []
    node.create_subscription(String, f"/gs_probe/domain{remote}", lambda message: received.append(message.data), 10)
    publisher = node.create_publisher(String, f"/gs_probe/domain{domain}", 10)
    node.create_timer(0.2, lambda: publisher.publish(String(data=f"from-domain-{domain}")))
    deadline = time.monotonic() + 30
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.1)
        if len(received) >= 5:
            break
    node.destroy_node()
    rclpy.shutdown()
    if not received or any(message != f"from-domain-{remote}" for message in received):
        raise SystemExit(f"Domain {domain}: cross-bridge messages missing or invalid")
    print(f"Domain {domain}: received {len(received)} valid messages from domain {remote}", flush=True)


def main(output_dir=None):
    root = Path(__file__).resolve().parents[3]
    work = output_dir or root / ".deployment/bridge-test"
    work.mkdir(parents=True, exist_ok=True)
    processes, handles = [], []
    environment = dict(os.environ, ROS_LOCALHOST_ONLY="0", RMW_IMPLEMENTATION="rmw_cyclonedds_cpp", RUST_LOG="warn", TOKIO_WORKER_THREADS="2", CYCLONEDDS_URI=f"file://{root}/deployment/shared/config/cyclonedds.xml")
    try:
        for domain, mode in ((81, "router"), (82, "client")):
            config = {
                "mode": mode,
                "scouting": {"multicast": {"enabled": False}},
                "plugins": {"ros2dds": {"domain": domain, "ros_localhost_only": False}},
            }
            config["listen" if mode == "router" else "connect"] = {"endpoints": ["tcp/127.0.0.1:17448"]}
            path = work / f"{domain}.json"
            path.write_text(json.dumps(config))
            log = (work / f"bridge-{domain}.log").open("w")
            handles.append(log)
            processes.append(subprocess.Popen([str(root / ".deployment/bin/zenoh-bridge-ros2dds"), "-c", str(path)], env=dict(environment, ROS_DOMAIN_ID=str(domain)), stdout=log, stderr=subprocess.STDOUT))
            if mode == "router":
                deadline = time.monotonic() + 10
                while True:
                    try:
                        with socket.create_connection(("127.0.0.1", 17448), timeout=0.2):
                            break
                    except OSError:
                        if time.monotonic() >= deadline:
                            raise RuntimeError("Router did not open its test port")
                        time.sleep(0.1)
        time.sleep(1)
        for process in processes:
            if process.poll() is not None:
                raise RuntimeError(f"Bridge exited early; see {work}")
        probes = []
        for domain, remote in ((81, 82), (82, 81)):
            probes.append(subprocess.Popen([sys.executable, __file__, "--worker", str(domain), str(remote)], env=environment, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True))
        processes.extend(probes)
        failures = []
        for process in probes:
            output, _ = process.communicate(timeout=40)
            print(output, end="")
            if process.returncode:
                failures.append(process.returncode)
        if failures:
            raise SystemExit("Bidirectional bridge check FAILED")
        print("Bidirectional bridge check PASSED (DDS domains 81 and 82; no direct DDS path)")
    finally:
        for process in reversed(processes):
            if process.poll() is None:
                process.terminate()
                try:
                    process.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    process.kill()
                    process.wait()
        for handle in handles:
            handle.close()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--worker", nargs=2, type=int)
    parser.add_argument("--output-dir", type=Path, help="Keep bridge configs and logs in this directory")
    args = parser.parse_args()
    if args.worker:
        worker(*args.worker)
    else:
        main(args.output_dir)
