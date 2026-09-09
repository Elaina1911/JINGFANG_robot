from __future__ import annotations

import importlib.util
from pathlib import Path
import struct
import sys
import unittest


SCRIPT = Path(__file__).resolve().parents[1] / "linux_uart_drive.py"
SPEC = importlib.util.spec_from_file_location("linux_uart_drive", SCRIPT)
assert SPEC is not None and SPEC.loader is not None
linux_uart_drive = importlib.util.module_from_spec(SPEC)
sys.modules[SPEC.name] = linux_uart_drive
SPEC.loader.exec_module(linux_uart_drive)

from protocol import ACK, CMD_TWIST, TELEM_BASE, encode_frame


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


def base_frame(last_seq: int, age_ms: int) -> bytes:
    payload = struct.pack(
        "<IBBBBHHLHHBBBB", 10, 1, 0, 1, 0, 0, 0, 0,
        last_seq, age_ms, 0, 0, 1, 0,
    )
    return encode_frame(TELEM_BASE, 9, payload, 0x02)


class LinuxUartDriveTest(unittest.TestCase):
    def test_base_sync_uses_next_accepted_sequence(self) -> None:
        link = linux_uart_drive.ChassisLink(FakeSerial(base_frame(0x42, 10)))
        base = link.wait_for_base(0.1)
        self.assertEqual(base["last_cmd_seq"], 0x42)
        self.assertEqual(link.next_sequence, 0x43)

    def test_saturated_age_still_uses_reported_sequence(self) -> None:
        link = linux_uart_drive.ChassisLink(FakeSerial(base_frame(0x99, 0xFFFF)))
        link.wait_for_base(0.1)
        self.assertEqual(link.next_sequence, 0x9A)

    def test_ack_is_matched_by_referenced_type_and_sequence(self) -> None:
        response = struct.pack("<IBBBBI", 20, CMD_TWIST, 7, 0, 0, 0)
        serial_port = FakeSerial(encode_frame(ACK, 15, response, 0x02))
        link = linux_uart_drive.ChassisLink(serial_port)
        link.next_sequence = 7
        decoded = link.send_with_ack(
            CMD_TWIST, linux_uart_drive.pack_twist(0, 0, 150),
            timeout_s=0.1, retries=0,
        )
        self.assertEqual(decoded["ref_seq"], 7)
        self.assertEqual(len(serial_port.writes), 1)

    def test_navigation_twist_matches_protocol_encoder(self) -> None:
        actual = linux_uart_drive.encode_frame(
            linux_uart_drive.CMD_TWIST, 0x12,
            linux_uart_drive.pack_twist(200, -500, 150),
        )
        expected = encode_frame(
            CMD_TWIST, 0x12, struct.pack("<hhhhHBB", 200, -500, 0, 0, 150, 0, 0)
        )
        self.assertEqual(actual, expected)


if __name__ == "__main__":
    unittest.main()
