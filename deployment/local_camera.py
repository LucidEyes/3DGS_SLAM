"""Publish a local webcam/video as raw ROS RGB, optionally with calibration.

No calibration: set camera_info_topic: 'None' on the server.
Calibration JSON: {"width":640,"height":480,"K":[...9 values...],"D":[...]}
"""

import argparse
import json

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--device", default="0", help="Camera index or video filename")
    parser.add_argument("--width", type=int, default=640)
    parser.add_argument("--height", type=int, default=480)
    parser.add_argument("--fps", type=float, default=5)
    parser.add_argument("--calibration", help="Camera calibration JSON file")
    args = parser.parse_args()
    if args.fps <= 0 or args.width <= 0 or args.height <= 0:
        parser.error("fps, width and height must be positive")
    capture = cv2.VideoCapture(int(args.device) if args.device.isdigit() else args.device)
    if not capture.isOpened():
        raise RuntimeError(f"Cannot open camera/video: {args.device}")
    capture.set(cv2.CAP_PROP_FRAME_WIDTH, args.width)
    capture.set(cv2.CAP_PROP_FRAME_HEIGHT, args.height)
    capture.set(cv2.CAP_PROP_FPS, args.fps)
    calibration = None
    if args.calibration:
        with open(args.calibration) as source:
            calibration = json.load(source)
    rclpy.init()
    node = rclpy.create_node("gs_local_camera")
    image_pub = node.create_publisher(Image, "/camera/color/image_raw", qos_profile_sensor_data)
    info_pub = node.create_publisher(CameraInfo, "/camera/color/camera_info", qos_profile_sensor_data)
    bridge = CvBridge()

    def publish():
        ok, frame = capture.read()
        if not ok:
            raise RuntimeError("Camera disconnected or video ended")
        frame = cv2.resize(frame, (args.width, args.height))
        stamp = node.get_clock().now().to_msg()
        if calibration:
            intrinsic = np.asarray(calibration["K"], dtype=np.float64).reshape(3, 3).copy()
            intrinsic[0] *= args.width / calibration["width"]
            intrinsic[1] *= args.height / calibration["height"]
            distortion = np.asarray(calibration.get("D", [0.] * 5), dtype=np.float64)
            frame = cv2.undistort(frame, intrinsic, distortion)
            info = CameraInfo()
            info.header.stamp = stamp
            info.header.frame_id = "camera_color_optical_frame"
            info.width, info.height = args.width, args.height
            info.k = intrinsic.reshape(-1).tolist()
            info.distortion_model = "plumb_bob"
            info.d = [0.] * 5
            info_pub.publish(info)
        message = bridge.cv2_to_imgmsg(frame, encoding="bgr8")
        message.header.stamp = stamp
        message.header.frame_id = "camera_color_optical_frame"
        image_pub.publish(message)

    node.create_timer(1 / args.fps, publish)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        capture.release()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
