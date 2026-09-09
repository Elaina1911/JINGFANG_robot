"""串口诊断工具协议层回归测试。"""

import struct
import unittest

from protocol import (
    ACK, CMD_MANUAL, FLAG_ACK_REQ, Frame, StreamParser, TELEM_BASE,
    TELEM_BATTERY, TELEM_IMU, TELEM_LIFT, TELEM_MOTOR, TELEM_TOF,
    TELEM_WHEEL, crc16_modbus, decode_payload, encode_frame, pack_manual,
)


class ProtocolTest(unittest.TestCase):
    def test_crc_known_manual_frame(self) -> None:
        raw = bytes.fromhex(
            "AA 55 02 15 10 01 0C 00 00 00 00 00 BC 02 96 00 00 00 00 00 3B DF"
        )
        self.assertEqual(crc16_modbus(raw[2:-2]), 0xDF3B)
        self.assertEqual(
            encode_frame(CMD_MANUAL, 0x10,
                         pack_manual(0, 0, 700, 150), FLAG_ACK_REQ), raw
        )

    def test_k7_original_continuous_speed_frame(self) -> None:
        """锁定 K7 teleop_chassis.py 使用的原始 <hhHHBBH> 布局。"""
        expected = bytes.fromhex(
            "AA 55 02 15 02 00 0C 00 00 00 00 00 2C 01 00 00 00 01 00 00 00 E8"
        )
        actual = encode_frame(
            CMD_MANUAL, 2, pack_manual(0, 0, 300, 0, buttons=0x01)
        )
        self.assertEqual(actual, expected)

    def test_half_packet_and_sticky_packets(self) -> None:
        parser = StreamParser()
        one = encode_frame(ACK, 1, struct.pack("<IBBBBI", 10, 0x11, 1, 0, 0, 0))
        two = encode_frame(ACK, 2, struct.pack("<IBBBBI", 11, 0x11, 2, 0, 0, 0))
        self.assertEqual(parser.feed(one[:5]), [])
        frames = parser.feed(one[5:] + two)
        self.assertEqual([f.sequence for f in frames], [1, 2])

    def test_bad_head_length_crc_resync(self) -> None:
        parser = StreamParser()
        valid = encode_frame(ACK, 3, struct.pack("<IBBBBI", 12, 0x11, 3, 0, 0, 0))
        bad_crc = bytearray(valid)
        bad_crc[-1] ^= 0x80
        bad_length = bytearray(valid)
        bad_length[6:8] = b"\xFF\x7F"
        frames = parser.feed(b"noise" + bad_length + bad_crc + valid)
        self.assertEqual(len(frames), 1)
        self.assertGreater(parser.stats.discarded_bytes, 0)
        self.assertGreater(parser.stats.length_errors, 0)
        self.assertGreater(parser.stats.crc_errors, 0)

    def test_decode_base(self) -> None:
        payload = struct.pack("<IBBBBHHLHHBBBB", 123, 2, 2, 6, 1,
                              0, 0, 0x40, 9, 20, 0, 1, 0x1B, 0)
        frame = Frame(2, TELEM_BASE, 1, 2, payload, b"")
        decoded = decode_payload(frame)
        self.assertEqual(decoded["active_faults"], 0x40)
        self.assertEqual(decoded["link_status"], 0x1B)

    def test_all_current_telemetry_layouts(self) -> None:
        """固定长度样本必须和固件遥测组包格式完全一致。"""
        samples = {
            TELEM_WHEEL: struct.pack("<IiiiiiiIHH", 1, 2, 3, 4, 5, 6, 7, 8, 15, 3),
            TELEM_IMU: struct.pack("<IhhhhiiiiiihhhhH", 1, 2, 3, 4, 5,
                                   6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 0x7F),
            TELEM_TOF: struct.pack("<IHHHHHBBBBBBBBBBH", 1, 2, 3, 4, 5, 6,
                                   7, 8, 9, 10, 11, 0x1F, 0, 0, 0x1F, 0, 0),
            TELEM_BATTERY: struct.pack("<IHhHBBhH", 1, 12000, -3, 800, 1, 8, 2500, 0),
            TELEM_LIFT: struct.pack("<IBBBBHH", 1, 0, 1, 6, 7, 8, 300),
            TELEM_MOTOR: struct.pack("<IiiiihhhhHH", 1, 2, 3, 4, 5,
                                     6, 7, 8, 9, 10, 11),
        }
        for frame_type, payload in samples.items():
            with self.subTest(frame_type=frame_type):
                decoded = decode_payload(Frame(2, frame_type, 1, 2, payload, b""))
                self.assertIn("stamp_ms", decoded)

    def test_global_telemetry_sequence_gap(self) -> None:
        """下位机所有上行类型共用一个序号，不能按 TYPE 分别统计空洞。"""
        parser = StreamParser()
        one = encode_frame(TELEM_BASE, 10, bytes(24))
        two = encode_frame(TELEM_WHEEL, 11, bytes(36))
        parser.feed(one + two)
        self.assertEqual(parser.stats.sequence_gaps, 0)


if __name__ == "__main__":
    unittest.main()
