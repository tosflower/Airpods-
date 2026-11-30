"""以模拟 AAP 通道验证 AirPods Pro 2 的启动请求与收包。"""

import socket
import struct
import unittest
from itertools import islice
from typing import Any
from unittest.mock import patch

import stream_airpods as stream
from airpods_mouse_controller import SVC_ACTIVITY, SVC_DEVMOTION6, WX_PREFIX, pb_fields


class AirPodsPeer:
    def __init__(self, accepted: tuple[int, int]) -> None:
        self.accepted = accepted
        self.requests: list[tuple[int, int]] = []
        self.now_ns = 0
        self.sample_count = 0

    def settimeout(self, timeout: float) -> None:
        self.timeout = timeout

    def send(self, packet: bytes) -> None:
        if packet.startswith(WX_PREFIX):
            setting = dict(pb_fields(packet[12:]))[8]
            fields = dict(pb_fields(setting))
            self.requests.append((fields[1], int.from_bytes(fields[3][1:], "little")))

    def recv(self, size: int) -> bytes:
        if self.requests and self.requests[-1] == self.accepted:
            block = bytearray(58)
            interval_ns = self.accepted[1] * 1000
            struct.pack_into("<Q", block, 1, 123456789 + self.sample_count * interval_ns)
            struct.pack_into("<hhh", block, 20, 0, 0, 16384)
            self.sample_count += 1
            self.now_ns += interval_ns
            report = bytes([8, self.accepted[0], 26, len(block)]) + block
            body = bytes([58, len(report)]) + report
            return WX_PREFIX + struct.pack("<H", len(body)) + body
        self.now_ns += round(self.timeout * stream.NS_PER_SECOND)
        raise socket.timeout()

    def getsockopt(self, level: int, option: int, size: int) -> bytes:
        return b"\x02\x00" if size == 2 else struct.pack("<HH8x", 672, 2582)


class StreamStartupTests(unittest.TestCase):
    def samples_from(self, peer: AirPodsPeer, count: int = 1) -> list[dict[str, Any]]:
        client = stream.AAPClient(auto_connect=False)
        client.pid = "2014"
        client.sock = peer
        with patch.object(stream.time, "monotonic_ns", side_effect=lambda: peer.now_ns):
            samples = stream.read_samples(client)
            try:
                return list(islice(samples, count))
            finally:
                samples.close()

    def test_pro2_firmware_accepting_50hz_returns_quaternion(self) -> None:
        peer = AirPodsPeer((SVC_DEVMOTION6, 20000))
        sample, = self.samples_from(peer)
        self.assertEqual(peer.requests[0], (SVC_DEVMOTION6, 20000))
        self.assertEqual(sample["sensor_timestamp_ns"], 123456789)
        self.assertAlmostEqual(sample["orientation_xyzw"]["z"], 0.5)

    def test_falls_back_to_legacy_request_and_stops_it(self) -> None:
        peer = AirPodsPeer((SVC_ACTIVITY, 40000))
        self.samples_from(peer)
        self.assertIn((SVC_DEVMOTION6, 40000), peer.requests)
        self.assertEqual(peer.requests[-2:], [(SVC_ACTIVITY, 40000), (SVC_ACTIVITY, 0)])

    def test_outputs_fresh_samples_at_25hz_from_both_stream_rates(self) -> None:
        for interval_us, expected_blocks in ((20000, 5), (40000, 3)):
            with self.subTest(interval_us=interval_us):
                peer = AirPodsPeer((SVC_DEVMOTION6, interval_us))
                samples = self.samples_from(peer, 3)
                self.assertEqual(
                    [sample["sensor_timestamp_ns"] for sample in samples],
                    [123456789, 163456789, 203456789],
                )
                self.assertEqual(peer.sample_count, expected_blocks)

    def test_diagnostics_distinguish_acknowledgement_from_sample(self) -> None:
        body = b"\x08\x01\x4a\x02\x08\x10"
        packet = WX_PREFIX + struct.pack("<H", len(body)) + body
        self.assertEqual(stream.AAPClient().process(packet), [])
        self.assertEqual(stream.packet_summary(packet), "SensorDataWX 字段=9{1: 16}")


if __name__ == "__main__":
    unittest.main()
