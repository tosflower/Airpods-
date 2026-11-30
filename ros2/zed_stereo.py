#!/usr/bin/env python3
"""读取 ZED 2i 的双目图像，发布左目位姿和由相邻有效位姿算出的速度。"""

from __future__ import annotations

import math
import sys
from pathlib import Path
from typing import Any, Optional

import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import Point, PoseStamped, TwistStamped
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import Header

from motion_math import NS_PER_SECOND, pose_twist, quaternion_message, time_message


class ZedStereo(Node):
    def __init__(self, sdk: Any) -> None:
        super().__init__("zed_stereo")
        self.sdk = sdk
        self.camera = sdk.Camera()
        self.left = sdk.Mat()
        self.right = sdk.Mat()
        self.pose = sdk.Pose()
        self.translation = sdk.Translation()
        self.orientation = sdk.Orientation()
        self.runtime = sdk.RuntimeParameters()
        self.bridge = CvBridge()
        self.previous: Optional[tuple[int, tuple[float, ...], tuple[float, ...]]] = None
        self.recording = False
        self.left_pub = self.create_publisher(Image, "zed/left/image_rect_color", qos_profile_sensor_data)
        self.right_pub = self.create_publisher(Image, "zed/right/image_rect_color", qos_profile_sensor_data)
        self.pose_pub = self.create_publisher(PoseStamped, "zed/pose", 10)
        self.twist_pub = self.create_publisher(TwistStamped, "zed/twist", 10)

    def open(self) -> None:
        sdk = self.sdk
        resolution = self.declare_parameter("resolution", "HD720").value.upper()
        fps = self.declare_parameter("fps", 30).value
        svo_path = self.declare_parameter("svo_path", "").value
        if resolution not in ("VGA", "HD720", "HD1080", "HD2K") or fps <= 0:
            raise ValueError("resolution 必须是 VGA、HD720、HD1080 或 HD2K，fps 必须为正")
        if svo_path and Path(svo_path).exists():
            raise ValueError(f"录制文件已存在：{svo_path}")
        init = sdk.InitParameters()
        init.camera_resolution = getattr(sdk.RESOLUTION, resolution)
        init.camera_fps = fps
        init.coordinate_units = sdk.UNIT.METER
        init.coordinate_system = sdk.COORDINATE_SYSTEM.RIGHT_HANDED_Z_UP_X_FWD
        init.depth_mode = sdk.DEPTH_MODE.PERFORMANCE
        status = self.camera.open(init)
        if status != sdk.ERROR_CODE.SUCCESS:
            raise RuntimeError(f"打开 ZED 失败：{status}")

        tracking = sdk.PositionalTrackingParameters()
        tracking.enable_imu_fusion = True
        # 采集局部连续轨迹，避免回环重定位带来的位姿跳变被差分成速度。
        tracking.enable_area_memory = False
        status = self.camera.enable_positional_tracking(tracking)
        if status != sdk.ERROR_CODE.SUCCESS:
            raise RuntimeError(f"ZED 位姿跟踪启动失败：{status}")
        if svo_path:
            status = self.camera.enable_recording(sdk.RecordingParameters(
                svo_path, sdk.SVO_COMPRESSION_MODE.LOSSLESS))
            if status != sdk.ERROR_CODE.SUCCESS:
                raise RuntimeError(f"ZED SVO 录制启动失败：{status}")
            self.recording = True
        self.create_timer(0.5 / fps, self.capture)

    def capture(self) -> None:
        sdk = self.sdk
        status = self.camera.grab(self.runtime)
        if status != sdk.ERROR_CODE.SUCCESS:
            self.previous = None
            self.get_logger().warning(f"ZED 取帧失败：{status}", throttle_duration_sec=2.0)
            return

        # SDK 的 IMAGE 时间是本机 Unix 纳秒；一次 grab 的左右图使用同一个时间戳。
        timestamp = self.camera.get_timestamp(sdk.TIME_REFERENCE.IMAGE).get_nanoseconds()
        left_status = self.camera.retrieve_image(self.left, sdk.VIEW.LEFT)
        right_status = self.camera.retrieve_image(self.right, sdk.VIEW.RIGHT)
        if left_status == right_status == sdk.ERROR_CODE.SUCCESS:
            stamp = time_message(timestamp)
            left = self.bridge.cv2_to_imgmsg(self.left.get_data(), encoding="bgra8")
            right = self.bridge.cv2_to_imgmsg(self.right.get_data(), encoding="bgra8")
            left.header = Header(stamp=stamp, frame_id="zed_left_optical_frame")
            right.header = Header(stamp=stamp, frame_id="zed_right_optical_frame")
            self.left_pub.publish(left)
            self.right_pub.publish(right)
        self.publish_motion(timestamp)

    def publish_motion(self, image_timestamp: int) -> None:
        sdk = self.sdk
        status = self.camera.get_position(self.pose, sdk.REFERENCE_FRAME.WORLD)
        if status != sdk.POSITIONAL_TRACKING_STATE.OK or not self.pose.valid:
            self.previous = None
            return

        timestamp = self.pose.timestamp.get_nanoseconds()
        x, y, z = map(float, self.pose.get_translation(self.translation).get())
        qx, qy, qz, qw = map(float, self.pose.get_orientation(self.orientation).get())
        norm = math.hypot(qx, qy, qz, qw)
        if timestamp <= 0 or not all(map(math.isfinite, (x, y, z, norm))) or norm < 1e-6:
            self.previous = None
            return
        position = (x, y, z)
        q = (qx / norm, qy / norm, qz / norm, qw / norm)
        stamp = time_message(timestamp)
        message = PoseStamped(header=Header(stamp=stamp, frame_id="zed_odom"))
        message.pose.position = Point(x=x, y=y, z=z)
        message.pose.orientation = quaternion_message(q)
        self.pose_pub.publish(message)

        if self.previous is not None:
            previous_stamp, previous_position, previous_q = self.previous
            dt = (timestamp - previous_stamp) / NS_PER_SECOND
            if 0 < dt <= 0.25:
                twist = pose_twist(previous_position, previous_q, position, q, dt)
                # 速度来自本次 grab，使用该次双目图像的时间作为配对键。
                self.twist_pub.publish(TwistStamped(
                    header=Header(stamp=time_message(image_timestamp), frame_id="zed_left_camera_frame"),
                    twist=twist))
        self.previous = (timestamp, position, q)

    def close(self) -> None:
        if self.recording:
            self.camera.disable_recording()
        self.camera.close()


def main() -> int:
    try:
        import pyzed.sl as sdk
    except (ImportError, OSError) as error:
        print(f"加载 ZED Python SDK 失败，请在 ROS 使用的 Python 环境安装 pyzed（{error}）",
              file=sys.stderr)
        return 1
    rclpy.init()
    node = None
    try:
        node = ZedStereo(sdk)
        node.open()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except (RuntimeError, ValueError) as error:
        print(str(error), file=sys.stderr)
        return 1
    finally:
        if node is not None:
            node.close()
            node.destroy_node()
        rclpy.try_shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
