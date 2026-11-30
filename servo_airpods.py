"""从标准输入读取 AirPods 四元数，以最高 25 Hz 控制 ESP32 舵机。"""

import argparse
import json
import math
import sys
import time
from concurrent.futures import Future, ThreadPoolExecutor
from itertools import chain
from typing import Iterable, Iterator

from servo_serial import DEFAULT_LINUX_PORT, ServoError, ServoSerial


Quaternion = tuple[float, float, float, float]
Target = tuple[float, int]
COMMAND_INTERVAL = 1 / 25


def read_orientation(line: str) -> Quaternion | None:
    """无有效姿态的样本不用于校准或控制。"""
    try:
        orientation = json.loads(line)["orientation_xyzw"]
        values = tuple(orientation[axis] for axis in "xyzw")
        if not all(type(value) in (int, float) for value in values):
            return None
        x, y, z, w = map(float, values)
    except (ValueError, KeyError, TypeError, OverflowError):
        return None
    norm = math.hypot(x, y, z, w)
    if not math.isfinite(norm) or norm < 1e-6:
        return None
    return (x / norm, y / norm, z / norm, w / norm)


def relative_yaw(current: Quaternion, center: Quaternion) -> float | None:
    """先算当前姿态乘以校准姿态的逆，再提取绕世界 Z 轴的偏航。"""
    x, y, z, w = current
    cx, cy, cz, cw = center
    rx = x * cw - w * cx - y * cz + z * cy
    ry = y * cw - w * cy - z * cx + x * cz
    rz = z * cw - w * cz - x * cy + y * cx
    rw = w * cw + x * cx + y * cy + z * cz
    sine = 2 * (rw * rz + rx * ry)
    cosine = 1 - 2 * (ry * ry + rz * rz)
    if math.hypot(sine, cosine) < 1e-6:
        return None  # 相对朝向接近竖直时，水平投影无法提供可靠偏航角。
    return math.degrees(math.atan2(sine, cosine))


def servo_targets(lines: Iterable[str], yaw_range: float, invert: bool) -> Iterator[Target]:
    center = None
    previous_yaw = accumulated_yaw = 0.0
    scale = -90 if invert else 90
    for line in lines:
        current = read_orientation(line)
        if current is None:
            continue
        if center is None:
            center = current
            yield 0.0, 90
            continue
        yaw = relative_yaw(current, center)
        if yaw is None:
            continue
        # 展开 ±180° 边界，避免持续转动时直接从一个舵机端点跳到另一个。
        accumulated_yaw += (yaw - previous_yaw + 180) % 360 - 180
        previous_yaw = yaw
        fraction = max(-1.0, min(1.0, accumulated_yaw / yaw_range))
        yield accumulated_yaw, round(90 + fraction * scale)


def print_target(yaw: float, angle: int, confirmed: bool) -> None:
    status = "固件已确认" if confirmed else "预览"
    print(f"偏航 {yaw:+6.1f}° → 舵机目标 {angle:3d}°（{status}）", flush=True)


def send_targets(targets: Iterable[Target], servo: ServoSerial) -> None:
    next_write = 0.0

    def send(yaw: float, angle: int) -> None:
        nonlocal next_write
        delay = next_write - time.monotonic()
        if delay > 0:
            time.sleep(delay)
        next_write = time.monotonic() + COMMAND_INTERVAL
        servo.set_angle(angle)
        print_target(yaw, angle, confirmed=True)

    # 串口等回执时继续读姿态，跳过期间的目标，避免之后补发过时角度。
    with ThreadPoolExecutor(max_workers=1) as worker:
        pending: Future[None] | None = None
        for yaw, angle in targets:
            if pending is not None:
                if not pending.done():
                    continue
                pending.result()
            pending = worker.submit(send, yaw, angle)
        if pending is not None:
            pending.result()


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", default=DEFAULT_LINUX_PORT, help="ESP32-C3 串口，默认 %(default)s")
    parser.add_argument("--yaw-range", type=float, default=90.0, metavar="度数",
                        help="从正前方转到舵机端点所需的偏航角，默认 90°")
    parser.add_argument("--invert", action="store_true", help="反转舵机跟随方向")
    parser.add_argument("--dry-run", action="store_true", help="打印目标角度，跳过串口写入")
    args = parser.parse_args()
    if not 0 < args.yaw_range <= 180:
        parser.error("--yaw-range 必须大于 0 且不超过 180")

    print("请面向正前方，首条有效姿态将校准为 90°。", file=sys.stderr, flush=True)
    try:
        targets = servo_targets(sys.stdin, args.yaw_range, args.invert)
        center = next(targets, None)
        if center is None:
            print("输入已结束，未收到有效的 AirPods 四元数。", file=sys.stderr)
            return 1
        targets = chain((center,), targets)
        if args.dry_run:
            for yaw, angle in targets:
                print_target(yaw, angle, confirmed=False)
        else:
            servo = ServoSerial(args.port)
            try:
                send_targets(targets, servo)
            finally:
                servo.close()
    except KeyboardInterrupt:
        return 0
    except (OSError, ServoError) as error:
        print(f"AirPods 舵机控制停止：{error}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
