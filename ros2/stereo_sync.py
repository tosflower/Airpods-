#!/usr/bin/env python3
"""精确匹配双目图像，发布并排预览和按图像时间关联的运动信息。"""

from __future__ import annotations

import math
import time
from collections import deque

import message_filters
import numpy as np
import rclpy
from builtin_interfaces.msg import Time
from cv_bridge import CvBridge, CvBridgeError
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, JointState
from std_msgs.msg import Header

from motion_math import TimedHistory, stamp_ns
from mousepods_ros.msg import FrameMotion, HeadMotion


class StereoSync(Node):
    def __init__(self) -> None:
        super().__init__("stereo_sync")
        base_topic = self.declare_parameter("base_odom_topic", "").value
        servo_topic = self.declare_parameter("servo_joint_topic", "").value
        self.servo_joint_name = self.declare_parameter("servo_joint_name", "camera_yaw_joint").value
        wait_ms = self.declare_parameter("sync_wait_ms", 65).value
        max_skew_ms = self.declare_parameter("max_skew_ms", 50).value
        if not 0 <= wait_ms <= 1000 or not 0 < max_skew_ms <= 1000:
            raise ValueError("sync_wait_ms 应在 [0, 1000]，max_skew_ms 应在 (0, 1000]")
        self.wait_ns = wait_ms * 1_000_000
        self.max_skew_ns = max_skew_ms * 1_000_000
        self.bridge = CvBridge()
        self.pending: deque[tuple[int, Header]] = deque()
        self.head: TimedHistory[HeadMotion] = TimedHistory()
        self.camera: TimedHistory[TwistStamped] = TimedHistory()
        self.base: TimedHistory[TwistStamped] = TimedHistory()
        self.servo: TimedHistory[tuple[Time, float]] = TimedHistory()

        self.preview_pub = self.create_publisher(Image, "zed/preview/image", 1)
        self.frame_pub = self.create_publisher(FrameMotion, "dataset/frame_motion", 10)
        self.create_subscription(HeadMotion, "airpods/head_motion", self.on_head, qos_profile_sensor_data)
        self.create_subscription(TwistStamped, "zed/twist", self.on_camera, qos_profile_sensor_data)
        if base_topic:
            self.create_subscription(Odometry, base_topic, self.on_base, qos_profile_sensor_data)
        if servo_topic:
            self.create_subscription(JointState, servo_topic, self.on_servo, qos_profile_sensor_data)
        self.left = message_filters.Subscriber(
            self, Image, "zed/left/image_rect_color", qos_profile=qos_profile_sensor_data)
        self.right = message_filters.Subscriber(
            self, Image, "zed/right/image_rect_color", qos_profile=qos_profile_sensor_data)
        self.stereo = message_filters.TimeSynchronizer([self.left, self.right], 10)
        self.stereo.registerCallback(self.on_stereo)
        self.create_timer(0.01, self.publish_frames)

    def on_head(self, message: HeadMotion) -> None:
        self.head.append(stamp_ns(message.header.stamp), message)

    def on_camera(self, message: TwistStamped) -> None:
        self.camera.append(stamp_ns(message.header.stamp), message)

    def on_base(self, message: Odometry) -> None:
        timestamp = stamp_ns(message.header.stamp)
        v, w = message.twist.twist.linear, message.twist.twist.angular
        if timestamp > 0 and message.child_frame_id and all(
                map(math.isfinite, (v.x, v.y, v.z, w.x, w.y, w.z))):
            self.base.append(timestamp, TwistStamped(
                header=Header(stamp=message.header.stamp, frame_id=message.child_frame_id),
                twist=message.twist.twist))

    def on_servo(self, message: JointState) -> None:
        timestamp = stamp_ns(message.header.stamp)
        for name, position in zip(message.name, message.position):
            if name == self.servo_joint_name and timestamp > 0 and math.isfinite(position):
                self.servo.append(timestamp, (message.header.stamp, position))
                return

    def on_stereo(self, left: Image, right: Image) -> None:
        self.pending.append((time.monotonic_ns() + self.wait_ns, left.header))
        self.publish_frames()
        if not self.preview_pub.get_subscription_count():
            return
        try:
            left_bgr = self.bridge.imgmsg_to_cv2(left, desired_encoding="bgr8")
            right_bgr = self.bridge.imgmsg_to_cv2(right, desired_encoding="bgr8")
            preview = self.bridge.cv2_to_imgmsg(
                np.concatenate((left_bgr, right_bgr), axis=1), encoding="bgr8")
        except (CvBridgeError, ValueError) as error:
            self.get_logger().warning(f"无法生成双目预览（{error}）", throttle_duration_sec=2.0)
            return
        preview.header = left.header
        self.preview_pub.publish(preview)

    def publish_frames(self) -> None:
        now = time.monotonic_ns()
        while self.pending and self.pending[0][0] <= now:
            _, header = self.pending.popleft()
            timestamp = stamp_ns(header.stamp)
            message = FrameMotion(header=header)

            # ZED 的速度与图像来自同一次采集，只允许同一帧的速度。
            camera = self.camera.nearest(timestamp, 0)
            if camera is not None:
                message.camera_twist_available = True
                message.camera_twist = camera
            head = self.head.nearest(timestamp, self.max_skew_ns)
            if head is not None:
                message.head_available = True
                message.head = head
            base = self.base.nearest(timestamp, self.max_skew_ns)
            if base is not None:
                message.base_twist_available = True
                message.base_twist = base
            servo = self.servo.nearest(timestamp, self.max_skew_ns)
            if servo is not None:
                message.servo_feedback_available = True
                message.servo_feedback_stamp, message.servo_position_rad = servo
            self.frame_pub.publish(message)


def main() -> int:
    rclpy.init()
    node = None
    try:
        node = StereoSync()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
