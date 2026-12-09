"""Exercise dynamic map -> odom over ROS 2 on the CPU in DDS domain 84."""

from pathlib import Path
import sys
import time
import unittest

import numpy as np
import rclpy
from geometry_msgs.msg import TransformStamped
from rclpy.executors import SingleThreadedExecutor
from rclpy.parameter import Parameter
from rclpy.time import Time
from rosgraph_msgs.msg import Clock
from scipy.spatial.transform import Rotation
from std_msgs.msg import Header
from tf2_msgs.msg import TFMessage
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / "MonoGS"))
from utils.map_odom import MapOdomPublisher
from utils.ros_utils import OPTICAL_TO_ROS


def make_tf(parent, child, time_ns, matrix):
    msg = TransformStamped()
    msg.header.frame_id = parent
    msg.header.stamp = Time(nanoseconds=time_ns).to_msg()
    msg.child_frame_id = child
    p = msg.transform.translation
    p.x, p.y, p.z = matrix[:3, 3].tolist()
    q = msg.transform.rotation
    q.x, q.y, q.z, q.w = Rotation.from_matrix(matrix[:3, :3]).as_quat().tolist()
    return msg


class MapOdomTest(unittest.TestCase):
    def test_delayed_tf_image_time_and_expiry(self):
        rclpy.init(domain_id=84)
        self.addCleanup(rclpy.shutdown)
        driver = rclpy.create_node("test_odometry")
        self.addCleanup(driver.destroy_node)
        slam = rclpy.create_node(
            "test_slam", parameter_overrides=[Parameter("use_sim_time", value=True)]
        )
        self.addCleanup(slam.destroy_node)
        executor = SingleThreadedExecutor()
        self.addCleanup(executor.shutdown)
        executor.add_node(slam)
        executor.add_node(driver)

        correction = MapOdomPublisher(slam, {"max_pose_age_sec": 1.0})
        self.addCleanup(correction.close)
        clock = driver.create_publisher(Clock, "/clock", 10)
        odom = TransformBroadcaster(driver)
        camera = StaticTransformBroadcaster(driver)
        messages = []

        def receive(msg):
            messages.extend(
                tf for tf in msg.transforms
                if tf.header.frame_id == "map" and tf.child_frame_id == "odom"
            )

        driver.create_subscription(TFMessage, "/tf", receive, 10)

        def spin_until(condition):
            deadline = time.monotonic() + 3.0
            while not condition():
                self.assertLess(time.monotonic(), deadline, "timed out waiting for ROS messages")
                executor.spin_once(timeout_sec=0.01)

        def advance_clock(ns):
            clock.publish(Clock(clock=Time(nanoseconds=ns).to_msg()))
            spin_until(lambda: slam.get_clock().now().nanoseconds == ns)
            for _ in range(5):
                executor.spin_once(timeout_sec=0.01)

        spin_until(lambda: clock.get_subscription_count() > 0)
        spin_until(lambda: odom.pub_tf.get_subscription_count() >= 2)
        advance_clock(2_010_000_000)

        camera_extrinsic = OPTICAL_TO_ROS.copy()
        camera_extrinsic[:3, 3] = [0.2, -0.1, 0.4]
        desired_map_from_odom = np.eye(4)
        desired_map_from_odom[:3, :3] = Rotation.from_euler("z", 35, degrees=True).as_matrix()
        desired_map_from_odom[:3, 3] = [2.0, -1.0, 0.2]
        first_odom = np.eye(4)
        last_odom = np.eye(4)
        last_odom[0, 3] = 1.0
        at_image_time = (first_odom + last_odom) / 2
        map_from_camera = desired_map_from_odom @ at_image_time @ camera_extrinsic
        optical_frame = "oakd_rgb_camera_optical_frame"
        header = Header(stamp=Time(nanoseconds=1_500_000_000).to_msg(), frame_id=optical_frame)
        correction.update(header, map_from_camera)
        advance_clock(2_100_000_000)
        self.assertEqual(messages, [])

        camera.sendTransform(make_tf("base_link", optical_frame, 0, camera_extrinsic))
        odom.sendTransform([
            make_tf("odom", "base_link", 1_000_000_000, first_odom),
            make_tf("odom", "base_link", 2_000_000_000, last_odom),
        ])
        advance_clock(2_200_000_000)
        spin_until(lambda: len(messages) >= 1)
        tf = messages[-1]
        p, q = tf.transform.translation, tf.transform.rotation
        np.testing.assert_allclose([p.x, p.y, p.z], desired_map_from_odom[:3, 3])
        np.testing.assert_allclose(
            Rotation.from_quat([q.x, q.y, q.z, q.w]).as_matrix(),
            desired_map_from_odom[:3, :3],
            atol=1e-10,
        )
        self.assertEqual(Time.from_msg(tf.header.stamp).nanoseconds, 2_200_000_000)

        count = len(messages)
        advance_clock(2_300_000_000)
        spin_until(lambda: len(messages) > count)
        advance_clock(2_600_000_000)
        self.assertEqual(Time.from_msg(messages[-1].header.stamp).nanoseconds, 2_300_000_000)

        header.stamp = Time(nanoseconds=2_000_000_000).to_msg()
        correction.update(header, desired_map_from_odom @ last_odom @ camera_extrinsic)
        count = len(messages)
        advance_clock(2_700_000_000)
        spin_until(lambda: len(messages) > count)
        self.assertEqual(Time.from_msg(messages[-1].header.stamp).nanoseconds, 2_700_000_000)


if __name__ == "__main__":
    unittest.main()
