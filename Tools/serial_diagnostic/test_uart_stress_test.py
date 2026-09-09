from __future__ import annotations

import struct
import unittest

from protocol import ACK, CMD_TWIST, FLAG_ACK_REQ, StreamParser, TELEM_BASE, encode_frame
from uart_stress_test import StressLink


class FakeSerial:
    def __init__(self, incoming: bytes = b"") -> None:
        self.incoming = bytearray(incoming)
        self.writes: list[bytes] = []

    @property
    def in_waiting(self) -> int:
        return len(self.incoming)

    def read(self, size: int) -> bytes:
        chunk = bytes(self.incoming[:size])
        del self.incoming[:size]
        return chunk

    def write(self, data: bytes) -> int:
        self.writes.append(data)
        return len(data)

    def flush(self) -> None:
        pass


def make_base(last_sequence: int, age_ms: int) -> bytes:
    payload = struct.pack(
        "<IBBBBHHLHHBBBB", 1, 1, 0, 1, 0, 0, 0, 0,
        last_sequence, age_ms, 0, 0, 1, 0,
    )
    return encode_frame(TELEM_BASE, 1, payload, 0x02)


class UartStressTest(unittest.TestCase):
    def test_syncs_after_last_accepted_command(self) -> None:
        link = StressLink(FakeSerial(make_base(0x7E, 12)))
        link.wait_for_base(0.1)
        self.assertEqual(link.next_sequence, 0x7F)

    def test_saturated_age_still_uses_reported_sequence(self) -> None:
        link = StressLink(FakeSerial(make_base(0x5B, 0xFFFF)))
        link.wait_for_base(0.1)
        self.assertEqual(link.next_sequence, 0x5C)

    def test_stress_frame_is_ack_requested_zero_twist(self) -> None:
        serial_port = FakeSerial()
        link = StressLink(serial_port)
        link.next_sequence = 9
        link.send_stress_frame(1.0)

        frames = StreamParser().feed(serial_port.writes[0])
        self.assertEqual(len(frames), 1)
        self.assertEqual(frames[0].type, CMD_TWIST)
        self.assertEqual(frames[0].flags, FLAG_ACK_REQ)
        self.assertEqual(frames[0].payload, struct.pack("<hhhhHBB", 0, 0, 0, 0, 150, 0, 0))

    def test_matching_ack_clears_outstanding(self) -> None:
        serial_port = FakeSerial()
        link = StressLink(serial_port)
        link.next_sequence = 7
        link.send_stress_frame(10.0)
        ack_payload = struct.pack("<IBBBBI", 2, CMD_TWIST, 7, 0, 0, 0)
        serial_port.incoming.extend(encode_frame(ACK, 3, ack_payload, 0x02))

        link.process_responses(10.005, 0.25)
        self.assertEqual(link.stats.ack_frames, 1)
        self.assertEqual(link.stats.ack_timeouts, 0)
        self.assertFalse(link.outstanding)


if __name__ == "__main__":
    unittest.main()
