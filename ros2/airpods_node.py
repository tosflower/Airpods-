#!/usr/bin/env python3
"""将 AirPods 姿态与 IMU 打包成 HeadMotion，并输出已有的舵机目标话题。"""

from __future__ import annotations

import math
import re
from collections import deque
from contextlib import closing
from threading import Event, Thread
from typing import Any, Optional

import rclpy
from geometry_msgs.msg import Vector3
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import Int32

from motion_math import HeadYaw, TimedHistory, base_heading, quaternion_message, stamp_ns, time_message
from mousepods_ros.msg import HeadMotion
from servo_airpods import servo_angle_for_yaw
from stream_airpods import AAPClient, read_samples


class AirPodsNode(Node):
    def __init__(self) -> None:
        super().__init__("airpods")
        address = self.declare_parameter("address", "auto").value
        self.address = address if address == "auto" else address.upper()
        self.yaw_range = self.declare_parameter("yaw_range_deg", 90.0).value
        self.invert = self.declare_parameter("invert", False).value
        self.base_topic = self.declare_parameter("base_odom_topic", "").value
        max_skew = self.declare_parameter("base_max_skew_ms", 100).value
        if not re.fullmatch(r"auto|(?:[\dA-F]{2}:){5}[\dA-F]{2}", self.address):
            raise ValueError("address 必须是 auto 或 AA:BB:CC:DD:EE:FF")
        if not 0 < self.yaw_range <= 180 or not 0 < max_skew <= 1000:
            raise ValueError("yaw_range_deg 应在 (0, 180]，base_max_skew_ms 应在 (0, 1000]")
        self.base_max_skew_ns = max_skew * 1_000_000

        self.head_pub = self.create_publisher(HeadMotion, "airpods/head_motion", 10)
        self.servo_pub = self.create_publisher(Int32, "servo/angle", 1)
        self.base_history: TimedHistory[Odometry] = TimedHistory()
        if self.base_topic:
            self.create_subscription(Odometry, self.base_topic, self.on_base, qos_profile_sensor_data)

        # 接收线程独立于 ROS 执行器，时间戳取收包侧；积压时保留最近样本。
        self.samples: deque[tuple[int, int, dict[str, Any]]] = deque(maxlen=8)
        self.stop = Event()
        self.worker = Thread(target=self.read_bluetooth, name="airpods-aap", daemon=True)
        self.yaw = HeadYaw()
        self.session: Optional[int] = None
        self.create_timer(0.01, self.publish_sample)

    def on_base(self, message: Odometry) -> None:
        timestamp = stamp_ns(message.header.stamp)
        if timestamp > 0:
            self.base_history.append(timestamp, message)

    def read_bluetooth(self) -> None:
        session = 0
        while not self.stop.is_set():
            try:
                client = AAPClient(self.address, auto_connect=False)
                try:
                    client.connect()
                    if self.stop.is_set():
                        return
                    session += 1
                    self.get_logger().info("AirPods 已连接，请面向正前方以标定偏航零点")
                    with closing(read_samples(client, self.stop)) as samples:
                        for sample in samples:
                            if self.stop.is_set():
                                return
                            self.samples.append((session, self.get_clock().now().nanoseconds, sample))
                finally:
                    client.close()
            except (OSError, ValueError) as error:
                if not self.stop.is_set():
                    self.get_logger().warning(f"AirPods 采集失败，2 秒后重试（{error}）")
            self.stop.wait(2.0)

    def publish_sample(self) -> None:
        if not self.samples:
            return
        session, timestamp, sample = self.samples.popleft()
        if session != self.session:
            self.yaw = HeadYaw()
            self.session = session

        message = HeadMotion()
        message.header.stamp = time_message(timestamp)
        message.header.frame_id = "airpods_imu"
        message.sensor_timestamp_ns = sample["sensor_timestamp_ns"]
        message.angular_velocity_rad_s = Vector3(**sample["angular_velocity_rad_s"])
        message.linear_acceleration_m_s2 = Vector3(**sample["user_acceleration_m_s2"])

        orientation = sample["orientation_xyzw"]
        if orientation is not None:
            q = (orientation["x"], orientation["y"], orientation["z"], orientation["w"])
            message.orientation_valid = True
            message.orientation = quaternion_message(q)
            self.set_heading(message, q, timestamp)
        self.head_pub.publish(message)

    def set_heading(self, message: HeadMotion, q: tuple[float, float, float, float],
                    timestamp: int) -> None:
        body_yaw = 0.0
        if self.base_topic:
            base = self.base_history.nearest(timestamp, self.base_max_skew_ns)
            heading = base_heading(base) if base is not None else None
            if heading is None:
                return   # 车身数据缺失时不发送未经车身补偿的目标。
            body_yaw = heading
            message.body_compensated = True
            message.body_stamp = base.header.stamp

        result = self.yaw.update(q, message.sensor_timestamp_ns, body_yaw)
        if result is None:
            return
        yaw, rate = result
        message.yaw_valid = True
        message.yaw_rad = yaw
        if rate is not None:
            message.yaw_rate_valid = True
            message.yaw_rate_rad_s = rate
        angle = servo_angle_for_yaw(math.degrees(yaw), self.yaw_range, self.invert)
        message.servo_target_deg = angle
        self.servo_pub.publish(Int32(data=angle))


def main() -> int:
    rclpy.init()
    node = None
    try:
        node = AirPodsNode()
        node.worker.start()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except ValueError as error:
        print(f"AirPods 参数错误（{error}）")
        return 1
    finally:
        if node is not None:
            node.stop.set()
            node.worker.join(timeout=10.0)
            node.destroy_node()
        rclpy.try_shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
