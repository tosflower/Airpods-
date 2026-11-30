"""验证 AirPods 相对偏航到舵机角度的转换。"""

import json
import math
import unittest

from servo_airpods import servo_targets


def sample(yaw: float, pitch: float = 0.0) -> str:
    """生成同时含有偏航和俯仰的 XYZW 测试样本。"""
    y = math.radians(yaw) / 2
    p = math.radians(pitch) / 2
    return json.dumps({"orientation_xyzw": {
        "x": -math.sin(y) * math.sin(p),
        "y": math.cos(y) * math.sin(p),
        "z": math.sin(y) * math.cos(p),
        "w": math.cos(y) * math.cos(p),
    }})


class ServoAirPodsTests(unittest.TestCase):
    def test_centers_from_first_valid_pose_and_clamps_at_both_ends(self) -> None:
        lines = ["bad json", '{"orientation_xyzw":null}']
        lines.extend(sample(yaw, pitch=27) for yaw in (15, -75, -95, -30, 15, 60, 105, 125))
        self.assertEqual([angle for _, angle in servo_targets(lines, 90, False)],
                         [90, 0, 0, 45, 90, 135, 180, 180])

    def test_up_down_from_center_does_not_move_servo(self) -> None:
        lines = [sample(0, pitch) for pitch in (0, 30, -30, 90, 0)]
        self.assertEqual([angle for _, angle in servo_targets(lines, 90, False)], [90, 90, 90, 90])

    def test_reverses_direction_and_reaches_endpoints_with_smaller_turns(self) -> None:
        lines = [sample(yaw) for yaw in (0, -45, 0, 45)]
        self.assertEqual([angle for _, angle in servo_targets(lines, 45, True)], [90, 180, 90, 0])

    def test_does_not_reverse_at_yaw_wraparound(self) -> None:
        lines = [sample(yaw) for yaw in (0, 80, 170, 179, -179, -170, 179, 80, 0)]
        self.assertEqual([angle for _, angle in servo_targets(lines, 90, False)],
                         [90, 170, 180, 180, 180, 180, 180, 170, 90])


if __name__ == "__main__":
    unittest.main()
