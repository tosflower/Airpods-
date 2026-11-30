#!/usr/bin/env python3
"""通过 MousePods 读取实时耳机姿态，以 25 Hz 输出 JSON。"""

from __future__ import annotations

import argparse
import json
import logging
import math
import re
import socket
import struct
import sys
import time
from collections import Counter
from contextlib import closing
from pathlib import Path
from threading import Event
from typing import Any, Iterator, Optional

sys.path.insert(0, str(Path(__file__).resolve().parent / "upstream"))

from airpods_mouse_controller import (
    AAPClient, HDR, RHID_PREFIX, SVC_ACTIVITY, SVC_DEVMOTION6, WX_PREFIX,
    parse_accel, parse_block, pb_fields,
)
from l2cap import BT_SECURITY, L2CAP_OPTIONS, SOL_BLUETOOTH, SOL_L2CAP
from opentrack_out import quat_from_att


NS_PER_SECOND = 1_000_000_000
OUTPUT_INTERVAL_NS = NS_PER_SECOND // 25


def decode_sample(block: bytes) -> dict[str, Any]:
    """沿用 MousePods 的数据布局与量程，保持耳机坐标系。"""
    timestamp_ns, rotation_deg_s, gravity = parse_block(block)
    # 上游按 WXYZ 解码，JSON 字段用 XYZW，便于后续转成 ROS2 消息。
    quaternion = quat_from_att(struct.unpack_from("<hhh", block, 20))
    orientation = None
    if quaternion is not None:
        length = math.hypot(*quaternion)
        w, x, y, z = quaternion
        orientation = {axis: value / length for axis, value in zip("xyzw", (x, y, z, w))}
    return {
        "sensor_timestamp_ns": timestamp_ns,
        "orientation_xyzw": orientation,
        "angular_velocity_rad_s": dict(zip("xyz", map(math.radians, rotation_deg_s))),
        "user_acceleration_m_s2": dict(zip("xyz", parse_accel(block))),
        "gravity_g": {axis: value / 1000.0 for axis, value in zip("xyz", gravity)},
    }


def packet_summary(packet: bytes) -> str:
    """记录报文种类和字段长度，区分启动应答与实际运动样本。"""
    if packet.startswith(WX_PREFIX) and len(packet) >= 12:
        fields = []
        size, = struct.unpack_from("<H", packet, 10)
        try:
            for tag, value in pb_fields(packet[12:12 + size]):
                if tag == 7 and isinstance(value, bytes):
                    report = dict(pb_fields(value))
                    data = report.get(3)
                    fields.append(f"7[服务={report.get(1)},长度={len(data) if isinstance(data, bytes) else 0}]")
                elif tag != 1:  # 事务流水号变化不影响报文分类。
                    if tag == 9 and isinstance(value, bytes):
                        status = {k: v for k, v in pb_fields(value) if isinstance(v, int)}
                        fields.append(f"9{status}")
                    else:
                        fields.append(str(tag))
        except ValueError:
            return f"SensorDataWX 损坏报文 {len(packet)} B"
        return f"SensorDataWX 字段={','.join(fields) or '-'}"
    if packet.startswith(RHID_PREFIX):
        return f"RemoteHID {len(packet)} B"
    if packet.startswith(HDR) and len(packet) >= 6:
        opcode, = struct.unpack_from("<H", packet, 4)
        return f"AAP 0x{opcode:02x}"
    return f"其他 {len(packet)} B"


def link_summary(channel: socket.socket) -> str:
    try:
        security = channel.getsockopt(SOL_BLUETOOTH, BT_SECURITY, 2)
        mtu = channel.getsockopt(SOL_L2CAP, L2CAP_OPTIONS, 12)
        outgoing, incoming = struct.unpack_from("<HH", mtu)
        return f"安全等级={security[0]}，接收 MTU={incoming}，发送 MTU={outgoing}"
    except (OSError, IndexError, struct.error):
        return "未能读取 L2CAP 参数"


def read_samples(client: AAPClient, stop: Optional[Event] = None) -> Iterator[dict[str, Any]]:
    """持续接收运动包，每 40 毫秒的时段最多输出一条新样本。"""
    channel = client.sock
    if channel is None:
        raise ConnectionError("AirPods 蓝牙通道尚未打开")
    channel.settimeout(1.0)
    # AirPods Pro 2 有 devmotion6 50 Hz 的实测记录。保持每个请求一段时间，
    # 避免快速启动又关闭兼容服务，让首条运动报告来不及到达。
    requests: tuple[tuple[int | None, int], ...] = ((None, client.interval_us),)
    if client.pid == "2014":
        requests = ((SVC_DEVMOTION6, 20000), (SVC_DEVMOTION6, 40000), (SVC_ACTIVITY, 40000))
    request_index = 0
    received_motion = False
    received: Counter[str] = Counter()

    def start() -> None:
        service, interval = requests[request_index]
        client.interval_us = interval
        if service is None:
            client.start_tracking()
            return
        logging.info("请求 AirPods 运动流：%d Hz，服务 0x%02x", 1_000_000 // interval, service)
        if service == SVC_ACTIVITY:
            client.stream(SVC_DEVMOTION6, 0)
        client.stream(service, interval)

    try:
        start()
        last_sample = last_start = time.monotonic_ns()
        next_output_at = last_sample
        while stop is None or not stop.is_set():
            try:
                packet = channel.recv(8192)
            except socket.timeout:
                blocks = []
            else:
                if not packet:
                    raise ConnectionError("蓝牙连接已断开")
                blocks = client.process(packet)
                if not blocks:
                    received[packet_summary(packet)] += 1
                client.stem_events.clear()

            now = time.monotonic_ns()
            if blocks:
                if not received_motion:
                    next_output_at = now
                received_motion = True
                last_sample = now
                received.clear()
                # 固定 40 ms 节拍，跳过错过的时段，收到一批样本时取最后一条。
                if now >= next_output_at:
                    periods = (now - next_output_at) // OUTPUT_INTERVAL_NS + 1
                    next_output_at += periods * OUTPUT_INTERVAL_NS
                    yield decode_sample(blocks[-1])
            elif now - last_sample >= 12 * NS_PER_SECOND:
                counts = ", ".join(f"{kind}×{count}" for kind, count in received.most_common(8))
                logging.warning("运动流诊断：%s；佩戴状态=%s；接收=%s",
                                link_summary(channel), client.place or "未知", counts or "无报文")
                raise TimeoutError("12 秒内没有收到可解码的运动样本")
            elif now - last_sample >= 4 * NS_PER_SECOND and now - last_start >= 4 * NS_PER_SECOND:
                if not received_motion:
                    request_index = min(request_index + 1, len(requests) - 1)
                start()
                last_start = time.monotonic_ns()
    finally:
        if requests[request_index][0] == SVC_ACTIVITY:
            client.stream(SVC_ACTIVITY, 0)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--address", default="auto", help="耳机蓝牙地址，默认选择已连接的 AirPods")
    parser.add_argument("--count", type=int, help="输出指定条数后退出，默认持续采集")
    args = parser.parse_args()
    if args.address != "auto" and not re.fullmatch(r"(?:[\da-fA-F]{2}:){5}[\da-fA-F]{2}", args.address):
        parser.error("--address 应是蓝牙地址，例如 01:23:45:67:89:AB")
    if args.count is not None and args.count <= 0:
        parser.error("--count 必须是正整数")

    logging.basicConfig(level=logging.INFO, format="%(levelname)s %(message)s")
    client = AAPClient(args.address.upper() if args.address != "auto" else "auto", auto_connect=False)
    try:
        client.connect()
        with closing(read_samples(client)) as samples:
            for index, sample in enumerate(samples, 1):
                print(json.dumps(sample, allow_nan=False), flush=True)
                if index == args.count:
                    break
    except KeyboardInterrupt:
        return 0
    except OSError as error:
        print(f"AirPods 采集停止：{error}", file=sys.stderr)
        return 1
    finally:
        client.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
