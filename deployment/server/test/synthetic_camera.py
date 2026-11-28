"""发布合成 RGB-D 帧以测试数据链路，无需真实相机或模型。

运行命令（Bash）：
    cd /nvme/cch/3DGS_SLAM
    source deployment/server/env/activate.sh
    python deployment/server/test/synthetic_camera.py --seconds 90
若另一个终端已运行同一 ROS_DOMAIN_ID 的 SLAM，可要求收到点云和轨迹：
    python deployment/server/test/synthetic_camera.py --seconds 90 --require-output
"""

import argparse
import time

import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image, PointCloud2
from nav_msgs.msg import Path


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seconds", type=float, default=90)
    parser.add_argument("--require-output", action="store_true")
    args = parser.parse_args()
    rclpy.init()
    node = rclpy.create_node("gs_synthetic_camera")
    bridge = CvBridge()
    rgb_pub = node.create_publisher(Image, "/camera/color/image_raw", qos_profile_sensor_data)
    depth_pub = node.create_publisher(Image, "/camera/aligned_depth_to_color/image_raw", qos_profile_sensor_data)
    info_pub = node.create_publisher(CameraInfo, "/camera/color/camera_info", qos_profile_sensor_data)
    received = {"cloud": 0, "trajectory": 0}

    def cloud_callback(message):
        assert message.header.frame_id == "map"
        assert message.point_step == 16 and len(message.data) == message.width * 16
        if message.width:
            received["cloud"] += 1
            print(f"cloud: {message.width} points", flush=True)

    def path_callback(message):
        assert message.header.frame_id == "map"
        if message.poses:
            received["trajectory"] += 1
            print(f"trajectory: {len(message.poses)} poses", flush=True)

    node.create_subscription(PointCloud2, "/monoGS/cloud", cloud_callback, 10)
    node.create_subscription(Path, "/monoGS/trajectory", path_callback, 10)
    width, height = 160, 120
    rng = np.random.default_rng(42)
    texture = rng.integers(30, 230, (height, width, 3), dtype=np.uint8)
    depth = np.full((height, width), 2000, dtype=np.uint16)
    info = CameraInfo()
    info.width, info.height = width, height
    info.k = [140., 0., width / 2, 0., 140., height / 2, 0., 0., 1.]
    info.d = [0.] * 5
    info.distortion_model = "plumb_bob"
    started = time.monotonic()
    frames = 0

    def publish():
        nonlocal frames
        stamp = node.get_clock().now().to_msg()
        info.header.stamp = stamp
        info.header.frame_id = "camera_color_optical_frame"
        # 缓慢平移图像以验证跟踪流程；这些数据不用于精度评估。
        image = bridge.cv2_to_imgmsg(np.roll(texture, frames // 2, axis=1), encoding="bgr8")
        depth_message = bridge.cv2_to_imgmsg(depth, encoding="16UC1")
        image.header = info.header
        depth_message.header = info.header
        info_pub.publish(info)
        rgb_pub.publish(image)
        depth_pub.publish(depth_message)
        frames += 1

    node.create_timer(0.2, publish)
    try:
        while rclpy.ok() and time.monotonic() - started < args.seconds:
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    print(received, flush=True)
    if args.require_output and not all(received.values()):
        raise SystemExit("Missing SLAM point cloud or trajectory output")


if __name__ == "__main__":
    main()
