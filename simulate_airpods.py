#!/usr/bin/env python3
"""模拟 1 Hz 的 AirPods 四元数，用三维头部模型显示姿态。"""

import argparse
import math
from pathlib import Path

import matplotlib
from matplotlib import font_manager
from matplotlib.animation import FuncAnimation, PillowWriter
from matplotlib.colors import to_rgb
from mpl_toolkits.mplot3d.art3d import Poly3DCollection
import numpy as np


FRAME_COUNT = 12
AXIS_COLORS = ("#ff858d", "#68dfae", "#7dbbff")


def pose_at(second: int) -> tuple[dict[str, float], tuple[float, float, float]]:
    """生成与采集脚本一致的 XYZW 四元数，同时保留模拟角度供读数显示。"""
    phase = math.tau * second / FRAME_COUNT
    roll = 22 * math.sin(phase)
    pitch = 19 * math.sin(2 * phase + 0.6)
    yaw = 55 * math.cos(phase)
    r, p, y = (math.radians(angle) / 2 for angle in (roll, pitch, yaw))
    sr, sp, sy = map(math.sin, (r, p, y))
    cr, cp, cy = map(math.cos, (r, p, y))
    orientation_xyzw = {
        "x": sr * cp * cy - cr * sp * sy,
        "y": cr * sp * cy + sr * cp * sy,
        "z": cr * cp * sy - sr * sp * cy,
        "w": cr * cp * cy + sr * sp * sy,
    }
    return orientation_xyzw, (roll, pitch, yaw)


def rotation_matrix(orientation_xyzw: dict[str, float]) -> np.ndarray:
    """将单位四元数转换成从模型坐标系到显示坐标系的旋转矩阵。"""
    x, y, z, w = (orientation_xyzw[axis] for axis in "xyzw")
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def ellipsoid(center: tuple[float, float, float], radii: tuple[float, float, float]) -> np.ndarray:
    """以四边形网格构造头部和耳机部件。"""
    longitude, latitude = np.meshgrid(np.linspace(0, math.tau, 25), np.linspace(0, math.pi, 17))
    xyz = np.stack((np.sin(latitude) * np.cos(longitude),
                    np.sin(latitude) * np.sin(longitude), np.cos(latitude)), axis=-1)
    xyz = xyz * np.array(radii) + np.array(center)
    return np.stack((xyz[:-1, :-1], xyz[1:, :-1], xyz[1:, 1:], xyz[:-1, 1:]), axis=2).reshape(-1, 4, 3)


def head_mesh() -> tuple[np.ndarray, np.ndarray]:
    """模型的 +X 朝前，+Y 朝左，+Z 朝上。"""
    parts = [
        ((0, 0, 0.08), (0.65, 0.61, 0.82), "#43a6c0"),
        ((0.22, 0, -0.36), (0.48, 0.47, 0.45), "#43a6c0"),
        ((0.60, 0, 0.035), (0.23, 0.105, 0.13), "#43a6c0"),
    ]
    for side in (-1, 1):
        parts.extend([
            ((0.10, 0.58 * side, -0.005), (0.14, 0.115, 0.23), "#43a6c0"),
            ((0.18, 0.68 * side, -0.025), (0.105, 0.075, 0.08), "#f4fbff"),
            ((0.23, 0.69 * side, -0.15), (0.035, 0.033, 0.14), "#f4fbff"),
            ((0.61, 0.24 * side, 0.19), (0.044, 0.078, 0.05), "#103148"),
        ])
    faces = [ellipsoid(center, radii) for center, radii, _ in parts]
    colors = [np.tile(to_rgb(color), (len(mesh), 1)) for mesh, (_, _, color) in zip(faces, parts)]
    return np.concatenate(faces), np.concatenate(colors)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--save", type=Path, metavar="预览.gif", help="保存一轮 12 秒的动图")
    args = parser.parse_args()
    if args.save and args.save.suffix.lower() != ".gif":
        parser.error("预览文件需使用 .gif 扩展名")
    if args.save:
        matplotlib.use("Agg")

    import matplotlib.pyplot as plt

    # 选择可用的中文字体。缺少中文字体时仍可用英文读数运行仿真。
    families = {font.name for font in font_manager.fontManager.ttflist}
    cjk = next((family for family in ("Noto Sans CJK SC", "Noto Sans CJK JP", "Droid Sans Fallback")
                if family in families), None)
    font = font_manager.FontProperties(family=cjk or "DejaVu Sans")
    bg, panel, muted, ink = "#0b1727", "#11243a", "#afc5d8", "#edf6fc"
    fig = plt.figure(figsize=(10, 5.6), facecolor=bg)
    fig.canvas.manager.set_window_title("AirPods IMU")
    fig.text(0.055, 0.91, "AirPods IMU  /  " + ("三维姿态仿真" if cjk else "3D pose simulation"),
             color=ink, fontsize=22, fontproperties=font, fontweight="bold")
    fig.text(0.055, 0.856, "每秒更新一次姿态" if cjk else "One pose update per second",
             color=muted, fontsize=10, fontproperties=font)

    scene = fig.add_axes([0.04, 0.09, 0.58, 0.72], projection="3d", facecolor=bg)
    scene.set(xlim=(-1.4, 1.4), ylim=(-1.4, 1.4), zlim=(-1.35, 1.45))
    scene.set_box_aspect((1, 1, 1), zoom=1.2)
    scene.set_axis_off()
    scene.view_init(elev=21, azim=31)
    for offset in np.linspace(-1.35, 1.35, 10):
        scene.plot([-1.35, 1.35], [offset, offset], [-1.1, -1.1], color="#26405a", linewidth=0.55)
        scene.plot([offset, offset], [-1.35, 1.35], [-1.1, -1.1], color="#26405a", linewidth=0.55)

    base_faces, base_colors = head_mesh()
    normals = np.cross(base_faces[:, 1] - base_faces[:, 0], base_faces[:, 2] - base_faces[:, 0])
    normals /= np.maximum(np.linalg.norm(normals, axis=1, keepdims=True), 1e-12)
    light = np.array([0.60, 0.45, 0.66])
    head = Poly3DCollection([], linewidths=0, antialiased=False)
    scene.add_collection3d(head)
    axis_lines = [scene.plot([], [], [], color=color, linewidth=2.2, marker=".")[0] for color in AXIS_COLORS]
    axis_labels = [scene.text(0, 0, 0, axis, color=color, weight="bold", fontsize=12)
                   for axis, color in zip("XYZ", AXIS_COLORS)]

    values = fig.add_axes([0.64, 0.17, 0.31, 0.61], facecolor=panel)
    values.set_xticks([])
    values.set_yticks([])
    for spine in values.spines.values():
        spine.set_edgecolor("#2b435a")
    values.text(0.10, 0.85, "姿态角" if cjk else "Euler angles", color=ink, fontsize=14, fontproperties=font)
    angle_fields = []
    labels = ("X  横滚", "Y  俯仰", "Z  偏航") if cjk else ("X  Roll", "Y  Pitch", "Z  Yaw")
    for y, label, color in zip((0.72, 0.61, 0.50), labels, AXIS_COLORS):
        values.text(0.10, y, label, color=color, fontsize=12, fontproperties=font)
        angle_fields.append(values.text(0.90, y, "", ha="right", color=ink, family="monospace", fontsize=13))
    values.plot([0.10, 0.90], [0.43, 0.43], color="#2b435a", transform=values.transAxes)
    values.set(xlim=(0, 1), ylim=(0, 1))
    values.text(0.10, 0.32, "四元数 XYZW" if cjk else "Quaternion XYZW",
                color=ink, fontsize=13, fontproperties=font)
    quaternion_field = values.text(0.10, 0.12, "", color=muted, family="monospace", fontsize=11, linespacing=1.55)
    status = fig.text(0.055, 0.065, "", color=muted, fontsize=10, fontproperties=font)

    def update(frame: int) -> None:
        orientation, angles = pose_at(frame)
        rotation = rotation_matrix(orientation)
        head.set_verts(base_faces @ rotation.T)
        shade = 0.58 + 0.42 * np.maximum(0, normals @ rotation.T @ light)
        head.set_facecolor(base_colors * shade[:, None])
        for endpoint, line, label, angle_field, angle in zip(rotation.T * 1.12, axis_lines, axis_labels,
                                                            angle_fields, angles):
            x, y, z = endpoint
            line.set_data_3d([0, x], [0, y], [0, z])
            label.set_position_3d(1.11 * endpoint)
            angle_field.set_text(f"{angle:+5.1f}°")
        x, y, z, w = (orientation[axis] for axis in "xyzw")
        quaternion_field.set_text(f"x {x:+.3f}    y {y:+.3f}\nz {z:+.3f}    w {w:+.3f}")
        hint = "  ·  拖动旋转视角" if cjk else "  ·  Drag to orbit"
        status.set_text(f"t = {frame:02d} s" + ("" if args.save else hint))

    update(0)
    animation = FuncAnimation(fig, update, frames=FRAME_COUNT, interval=1000, repeat=True)
    if args.save:
        animation.save(args.save, writer=PillowWriter(fps=1), dpi=96)
        print(f"已保存预览 {args.save}")
        plt.close(fig)
    else:
        plt.show()


if __name__ == "__main__":
    main()
