"""ROS 时间配对、偏航标定与离散位姿差分。"""

from __future__ import annotations

import math
from collections import deque
from typing import Generic, Optional, Tuple, TypeVar

from builtin_interfaces.msg import Time
from geometry_msgs.msg import Quaternion, Twist, Vector3
from nav_msgs.msg import Odometry

from servo_airpods import Quaternion as QuaternionValues, relative_yaw

NS_PER_SECOND = 1_000_000_000
Vector = Tuple[float, float, float]
Sample = TypeVar("Sample")


def stamp_ns(stamp: Time) -> int:
    return stamp.sec * NS_PER_SECOND + stamp.nanosec


def time_message(nanoseconds: int) -> Time:
    sec, nanosec = divmod(nanoseconds, NS_PER_SECOND)
    return Time(sec=sec, nanosec=nanosec)


class TimedHistory(Generic[Sample]):
    """用源消息的时间戳匹配样本，拒绝超出窗口的数据。"""

    def __init__(self, max_samples: int = 64) -> None:
        self.samples: deque[tuple[int, Sample]] = deque(maxlen=max_samples)

    def append(self, timestamp: int, sample: Sample) -> None:
        self.samples.append((timestamp, sample))

    def nearest(self, timestamp: int, tolerance_ns: int) -> Optional[Sample]:
        closest = min(self.samples, key=lambda item: abs(item[0] - timestamp), default=None)
        if closest is not None and abs(closest[0] - timestamp) <= tolerance_ns:
            return closest[1]
        return None


def wrap_angle(angle: float) -> float:
    return (angle + math.pi) % math.tau - math.pi


def base_heading(odom: Odometry) -> Optional[float]:
    q = odom.pose.pose.orientation
    norm = math.hypot(q.x, q.y, q.z, q.w)
    if not math.isfinite(norm) or norm < 1e-6:
        return None
    yaw = relative_yaw((q.x / norm, q.y / norm, q.z / norm, q.w / norm), (0., 0., 0., 1.))
    return None if yaw is None else math.radians(yaw)


class HeadYaw:
    """把耳机与可选底盘航向的启动零点对齐，并展开 ±π 跳变。"""

    def __init__(self) -> None:
        self.center: Optional[QuaternionValues] = None
        self.body_zero = 0.0
        self.previous_yaw = 0.0
        self.accumulated_yaw = 0.0
        self.previous_timestamp: Optional[int] = None

    def update(self, orientation: QuaternionValues, timestamp: int,
               body_yaw: float) -> Optional[tuple[float, Optional[float]]]:
        if self.center is None:
            self.center = orientation
            self.body_zero = body_yaw
        yaw_deg = relative_yaw(orientation, self.center)
        if yaw_deg is None:
            return None
        yaw = wrap_angle(math.radians(yaw_deg) - (body_yaw - self.body_zero))
        delta = wrap_angle(yaw - self.previous_yaw)
        self.accumulated_yaw += delta

        # 长间隔或耳机时钟重置时保留角度，略过跨间隔的差分角速度。
        rate = None
        if self.previous_timestamp is not None:
            dt = (timestamp - self.previous_timestamp) / NS_PER_SECOND
            if 0 < dt <= 0.25:
                rate = delta / dt
        self.previous_yaw = yaw
        self.previous_timestamp = timestamp
        return self.accumulated_yaw, rate


def conjugate(q: QuaternionValues) -> QuaternionValues:
    x, y, z, w = q
    return -x, -y, -z, w


def quaternion_product(a: QuaternionValues, b: QuaternionValues) -> QuaternionValues:
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return (
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
        aw * bw - ax * bx - ay * by - az * bz,
    )


def pose_twist(previous_position: Vector, previous_q: QuaternionValues,
               position: Vector, q: QuaternionValues, dt: float) -> Twist:
    """通过位姿差分求速度，线速度和角速度都用当前相机坐标轴表示。"""
    vx, vy, vz = ((b - a) / dt for a, b in zip(previous_position, position))
    local_velocity = quaternion_product(
        quaternion_product(conjugate(q), (vx, vy, vz, 0.0)), q)

    # 四元数的正负号可以在帧间翻转，始终选择最短旋转。
    x, y, z, w = quaternion_product(conjugate(previous_q), q)
    axis_norm = math.hypot(x, y, z)
    scale = 0.0
    if axis_norm > 1e-12:
        scale = math.copysign(2 * math.atan2(axis_norm, abs(w)) / (axis_norm * dt), w)
    return Twist(
        linear=Vector3(x=local_velocity[0], y=local_velocity[1], z=local_velocity[2]),
        angular=Vector3(x=x * scale, y=y * scale, z=z * scale),
    )


def quaternion_message(q: QuaternionValues) -> Quaternion:
    return Quaternion(x=q[0], y=q[1], z=q[2], w=q[3])
