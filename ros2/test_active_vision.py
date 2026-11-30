"""使用合成图像与运动话题验证主动视觉采集，无需相机和蓝牙。"""

from __future__ import annotations

import math
import time
import unittest
from typing import Callable

import rclpy
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import Image, JointState
from std_msgs.msg import Header

from motion_math import HeadYaw, pose_twist, time_message
from mousepods_ros.msg import FrameMotion, HeadMotion
from stereo_sync import StereoSync


def yaw_quaternion(angle_deg: float) -> tuple[float, float, float, float]:
    half_angle = math.radians(angle_deg) / 2
    return (0., 0., math.sin(half_angle), math.cos(half_angle))


class MotionMathTests(unittest.TestCase):
    def test_heading_cancels_vehicle_turn_through_pi(self) -> None:
        heading = HeadYaw()
        for index, angle in enumerate((0, 45, 90, 135, 180, 225, 270, 315, 360)):
            base_angle = math.atan2(math.sin(math.radians(angle)), math.cos(math.radians(angle)))
            yaw, rate = heading.update(yaw_quaternion(angle + 15), index * 40_000_000, base_angle)
            self.assertAlmostEqual(yaw, 0.0)
            if index > 0:
                self.assertAlmostEqual(rate, 0.0)
        yaw, rate = heading.update(yaw_quaternion(385), 9 * 40_000_000, 0.0)
        self.assertAlmostEqual(yaw, math.radians(10))
        self.assertAlmostEqual(rate, math.radians(250))

    def test_pose_difference_uses_camera_axes_and_quaternion_sign(self) -> None:
        q = tuple(-value for value in yaw_quaternion(90))
        twist = pose_twist((0., 0., 0.), yaw_quaternion(0), (0., 0.2, 0.), q, 0.1)
        self.assertAlmostEqual(twist.linear.x, 2.0)
        self.assertAlmostEqual(twist.linear.y, 0.0)
        self.assertAlmostEqual(twist.angular.z, math.pi / 0.2)


class StereoTopicsTest(unittest.TestCase):
    def setUp(self) -> None:
        rclpy.init(args=[
            "--ros-args", "-p", "base_odom_topic:=/test/base",
            "-p", "servo_joint_topic:=/test/servo",
        ])
        self.addCleanup(rclpy.try_shutdown)
        self.executor = SingleThreadedExecutor()
        self.addCleanup(self.executor.shutdown)
        self.sync = StereoSync()
        self.peer = Node("active_vision_test")
        for node in (self.sync, self.peer):
            self.executor.add_node(node)
            self.addCleanup(node.destroy_node)
            self.addCleanup(self.executor.remove_node, node)

        self.frames: list[FrameMotion] = []
        self.previews: list[Image] = []
        self.peer.create_subscription(FrameMotion, "/dataset/frame_motion", self.frames.append, 10)
        self.peer.create_subscription(Image, "/zed/preview/image", self.previews.append, 10)
        self.left = self.peer.create_publisher(Image, "/zed/left/image_rect_color", 10)
        self.right = self.peer.create_publisher(Image, "/zed/right/image_rect_color", 10)
        self.head = self.peer.create_publisher(HeadMotion, "/airpods/head_motion", 10)
        self.camera = self.peer.create_publisher(TwistStamped, "/zed/twist", 10)
        self.base = self.peer.create_publisher(Odometry, "/test/base", 10)
        self.servo = self.peer.create_publisher(JointState, "/test/servo", 10)
        self.assertTrue(self.wait_for(lambda: all(pub.get_subscription_count() for pub in (
            self.left, self.right, self.head, self.camera, self.base, self.servo,
            self.sync.frame_pub, self.sync.preview_pub))))

    def wait_for(self, condition: Callable[[], bool], timeout: float = 3.0) -> bool:
        deadline = time.monotonic() + timeout
        while not condition() and time.monotonic() < deadline:
            self.executor.spin_once(timeout_sec=0.02)
        return condition()

    def image(self, stamp: int) -> Image:
        return Image(
            header=Header(stamp=time_message(stamp), frame_id="optical"),
            height=1, width=2, encoding="bgr8", step=6, data=bytes(6))

    def test_stereo_pair_preview_and_timestamped_motion(self) -> None:
        stamp = 1_000_000_000
        self.left.publish(self.image(stamp))
        self.right.publish(self.image(stamp + 1))
        self.assertFalse(self.wait_for(lambda: bool(self.frames or self.previews), timeout=0.12))

        self.head.publish(HeadMotion(header=Header(stamp=time_message(stamp - 10_000_000))))
        camera = TwistStamped(header=Header(stamp=time_message(stamp), frame_id="camera"))
        camera.twist.linear.x = 1.25
        self.camera.publish(camera)
        base = Odometry(header=Header(stamp=time_message(stamp + 20_000_000)),
                        child_frame_id="base_link")
        base.twist.twist.linear.x = 0.5
        self.base.publish(base)
        self.servo.publish(JointState(header=Header(stamp=time_message(stamp)),
                                      name=["camera_yaw_joint"], position=[0.2]))
        self.right.publish(self.image(stamp))
        self.assertTrue(self.wait_for(lambda: bool(self.frames and self.previews)))
        frame = self.frames[0]
        self.assertEqual(frame.header.stamp, time_message(stamp))
        self.assertTrue(frame.head_available)
        self.assertTrue(frame.camera_twist_available)
        self.assertEqual(frame.camera_twist.twist.linear.x, 1.25)
        self.assertTrue(frame.base_twist_available)
        self.assertEqual(frame.base_twist.header.frame_id, "base_link")
        self.assertEqual(frame.base_twist.twist.linear.x, 0.5)
        self.assertTrue(frame.servo_feedback_available)
        self.assertAlmostEqual(frame.servo_position_rad, 0.2)
        self.assertEqual(self.previews[0].width, 4)

        later = stamp + 200_000_000
        self.left.publish(self.image(later))
        self.right.publish(self.image(later))
        self.assertTrue(self.wait_for(lambda: len(self.frames) == 2))
        missing = self.frames[1]
        self.assertFalse(missing.head_available)
        self.assertFalse(missing.camera_twist_available)
        self.assertFalse(missing.base_twist_available)
        self.assertFalse(missing.servo_feedback_available)


if __name__ == "__main__":
    unittest.main()
