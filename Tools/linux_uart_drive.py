#!/usr/bin/env python3
"""Linux 下绕过 ROS2，通过 0x10 Twist 执行一次定时导航模式动作。"""

from __future__ import annotations

import argparse
from dataclasses import dataclass
import struct
import sys
import time
from typing import Any


SYNC = b"\xAA\x55"
VERSION = 0x02
MAX_PAYLOAD = 64
FLAG_ACK_REQ = 0x01
CMD_MODE = 0x11
CMD_TWIST = 0x10
TELEM_BASE = 0x80
ACK = 0x86
NACK = 0x87


def crc16_modbus(data: bytes | bytearray | memoryview) -> int:
    crc = 0xFFFF
    for value in data:
        crc ^= value
        for _ in range(8):
            crc = (crc >> 1) ^ (0xA001 if crc & 1 else 0)
    return crc & 0xFFFF


@dataclass(frozen=True)
class Frame:
    version: int
    type: int
    sequence: int
    flags: int
    payload: bytes
    raw: bytes


class StreamParser:
    """支持半包、粘包和错误后重新同步的最小 V2 流解析器。"""

    def __init__(self) -> None:
        self.buffer = bytearray()

    def feed(self, data: bytes) -> list[Frame]:
        self.buffer.extend(data)
        frames: list[Frame] = []
        while True:
            sync_index = self.buffer.find(SYNC)
            if sync_index < 0:
                keep = 1 if self.buffer.endswith(SYNC[:1]) else 0
                if len(self.buffer) > keep:
                    del self.buffer[:len(self.buffer) - keep]
                break
            if sync_index:
                del self.buffer[:sync_index]
            if len(self.buffer) < 8:
                break
            payload_length = self.buffer[6] | (self.buffer[7] << 8)
            if payload_length > MAX_PAYLOAD:
                del self.buffer[0]
                continue
            frame_length = payload_length + 10
            if len(self.buffer) < frame_length:
                break
            raw = bytes(self.buffer[:frame_length])
            received_crc = struct.unpack_from("<H", raw, frame_length - 2)[0]
            if crc16_modbus(raw[2:-2]) != received_crc:
                del self.buffer[0]
                continue
            del self.buffer[:frame_length]
            if raw[2] != VERSION:
                continue
            frames.append(Frame(raw[2], raw[3], raw[4], raw[5], raw[8:-2], raw))
        return frames


def encode_frame(frame_type: int, sequence: int, payload: bytes = b"",
                 flags: int = 0) -> bytes:
    if len(payload) > MAX_PAYLOAD:
        raise ValueError("payload 超过协议上限")
    body = struct.pack(
        "<BBBBH", VERSION, frame_type & 0xFF, sequence & 0xFF,
        flags & 0xFF, len(payload),
    ) + payload
    return SYNC + body + struct.pack("<H", crc16_modbus(body))


def pack_twist(vx_mm_s: int, wz_mrad_s: int, ttl_ms: int = 150,
               control_flags: int = 0) -> bytes:
    return struct.pack(
        "<hhhhHBB", vx_mm_s, wz_mrad_s, 0, 0,
        ttl_ms, control_flags, 0,
    )


def pack_mode(mode: int, source: int = 6, mode_flags: int = 0) -> bytes:
    return struct.pack("<BBBB", mode, source, mode_flags, 0)


def decode_payload(frame: Frame) -> dict[str, Any]:
    if frame.type == TELEM_BASE:
        fmt = "<IBBBBHHLHHBBBB"
        keys = (
            "stamp_ms", "robot_state", "mode", "source", "motion_allowed",
            "motion_inhibits", "reserved0", "active_faults", "last_cmd_seq",
            "last_cmd_age_ms", "estop_latched", "control_active",
            "link_status", "reserved1",
        )
    elif frame.type in (ACK, NACK):
        fmt = "<IBBBBI"
        keys = (
            "stamp_ms", "ref_type", "ref_seq", "status", "reserved", "detail",
        )
    else:
        return {"raw": frame.payload}
    if struct.calcsize(fmt) != len(frame.payload):
        raise ValueError(f"0x{frame.type:02X} payload 长度错误")
    return dict(zip(keys, struct.unpack(fmt, frame.payload)))


DEFAULT_PORT = "/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0"
ACTION_CHOICES = ("forward", "reverse", "left", "right")
ACTION_NAMES = {
    "forward": "前进",
    "reverse": "后退",
    "left": "左转",
    "right": "右转",
}


class ProtocolError(RuntimeError):
    """串口可打开，但协议握手或下位机响应不符合预期。"""


class ChassisLink:
    """单线程串口事务器；全部下行命令共享同一个 8 位 SEQ。"""

    def __init__(self, serial_port: Any) -> None:
        self.serial = serial_port
        self.parser = StreamParser()
        self.next_sequence: int | None = None
        self.latest_base: dict[str, Any] | None = None

    def _read_frames(self, timeout_s: float) -> list[Any]:
        deadline = time.monotonic() + timeout_s
        frames: list[Any] = []
        while time.monotonic() < deadline:
            waiting = int(getattr(self.serial, "in_waiting", 0))
            chunk = self.serial.read(max(waiting, 1))
            if not chunk:
                continue
            parsed = self.parser.feed(chunk)
            for frame in parsed:
                if frame.type == TELEM_BASE:
                    self.latest_base = decode_payload(frame)
            frames.extend(parsed)
            if parsed:
                break
        return frames

    def wait_for_base(self, timeout_s: float) -> dict[str, Any]:
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            for frame in self._read_frames(min(0.2, deadline - time.monotonic())):
                if frame.type != TELEM_BASE:
                    continue
                base = decode_payload(frame)
                last_sequence = int(base["last_cmd_seq"])
                # age=65535 同时表示“从未接受”或“旧命令年龄已饱和”，不能靠
                # age 区分。始终取上报序号的下一值；首次启动时从 1 开始也合法。
                self.next_sequence = (last_sequence + 1) & 0xFF
                self.latest_base = base
                return base
        raise ProtocolError(
            "未收到 TELEM_BASE_STATE(0x80)：请检查端口、921600 8N1、"
            "TX/RX 交叉、共地，以及 STM32 是否冷启动后卡死"
        )

    def _take_sequence(self) -> int:
        if self.next_sequence is None:
            raise ProtocolError("尚未通过 0x80 同步命令序号")
        sequence = self.next_sequence
        self.next_sequence = (sequence + 1) & 0xFF
        return sequence

    def send(self, frame_type: int, payload: bytes, flags: int = 0) -> int:
        sequence = self._take_sequence()
        self.serial.write(encode_frame(frame_type, sequence, payload, flags))
        self.serial.flush()
        return sequence

    def send_with_ack(self, frame_type: int, payload: bytes,
                      timeout_s: float = 0.15, retries: int = 2) -> dict[str, Any]:
        sequence = self._take_sequence()
        raw = encode_frame(frame_type, sequence, payload, FLAG_ACK_REQ)

        for attempt in range(retries + 1):
            self.serial.write(raw)
            self.serial.flush()
            deadline = time.monotonic() + timeout_s
            while time.monotonic() < deadline:
                for frame in self._read_frames(
                        min(0.03, deadline - time.monotonic())):
                    if frame.type not in (ACK, NACK):
                        continue
                    response = decode_payload(frame)
                    if (int(response["ref_type"]) != frame_type or
                            int(response["ref_seq"]) != sequence):
                        continue
                    status = int(response["status"])
                    if frame.type == NACK or status != 0:
                        raise ProtocolError(
                            f"命令 0x{frame_type:02X}/SEQ=0x{sequence:02X} "
                            f"被拒绝：status={status}, detail={response['detail']}"
                        )
                    return response
            if attempt < retries:
                print(f"ACK 超时，原 SEQ=0x{sequence:02X} 重传 {attempt + 1}/{retries}")

        raise ProtocolError(
            f"命令 0x{frame_type:02X}/SEQ=0x{sequence:02X} ACK 超时"
        )

    def enter_navigation_active(self, base: dict[str, Any]) -> None:
        if int(base["mode"]) != 0:
            print(f"当前 mode={base['mode']}，先安全切回 STANDBY")
            self.send_with_ack(CMD_MODE, pack_mode(0, source=1))

        print("发送导航零速度 Twist 握手")
        self.send_with_ack(CMD_TWIST, pack_twist(0, 0, 150))
        print("切换 ACTIVE 导航模式（source=ROS）")
        self.send_with_ack(CMD_MODE, pack_mode(1, source=1))

    def drive(self, action: str, speed_mm_s: int, turn_rate_mrad_s: int,
              duration_s: float, rate_hz: float) -> None:
        vx_mm_s = 0
        wz_mrad_s = 0
        if action == "forward":
            vx_mm_s = speed_mm_s
        elif action == "reverse":
            vx_mm_s = -speed_mm_s
        elif action == "left":
            wz_mrad_s = turn_rate_mrad_s
        elif action == "right":
            wz_mrad_s = -turn_rate_mrad_s
        period_s = 1.0 / rate_hz
        deadline = time.monotonic() + duration_s
        next_send = time.monotonic()

        print(
            f"开始{ACTION_NAMES[action]}：vx={vx_mm_s} mm/s、"
            f"wz={wz_mrad_s} mrad/s、"
            f"{rate_hz:g} Hz、{duration_s:g} 秒"
        )
        while time.monotonic() < deadline:
            self.send(
                CMD_TWIST, pack_twist(vx_mm_s, wz_mrad_s, 150),
            )
            # 顺手消费遥测，避免长时间动作撑满主机串口缓冲区。
            self._read_frames(0.001)
            next_send += period_s
            remaining = next_send - time.monotonic()
            if remaining > 0:
                time.sleep(remaining)

    def stop_and_standby(self) -> None:
        """退出路径尽力停车；某一步失败也继续尝试后续安全命令。"""
        if self.next_sequence is None:
            return
        try:
            self.send_with_ack(
                CMD_TWIST, pack_twist(0, 0, 150),
                timeout_s=0.15, retries=0,
            )
            print("已发送单次零速并收到 ACK")
        except Exception as exc:
            print(f"警告：零速 ACK 未确认：{exc}", file=sys.stderr)
        try:
            self.send_with_ack(
                CMD_MODE, pack_mode(0, source=1), timeout_s=0.15, retries=0
            )
            print("已切回 STANDBY")
        except Exception as exc:
            print(f"警告：STANDBY ACK 未确认：{exc}", file=sys.stderr)


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="绕过 ROS2，通过 0x10 Twist 测试一次 ACTIVE 导航动作"
    )
    parser.add_argument("--port", default=DEFAULT_PORT, help="串口设备路径")
    parser.add_argument("--baud", type=int, default=921600, help="波特率")
    parser.add_argument("--action", choices=ACTION_CHOICES, default="forward",
                        help="动作方向")
    parser.add_argument("--speed", type=int, default=200,
                        help="前进/后退线速度 mm/s，范围 1..250")
    parser.add_argument("--turn-rate", type=int, default=500,
                        help="左转/右转角速度 mrad/s，范围 1..1000")
    parser.add_argument("--duration", type=float, default=2.0,
                        help="动作持续秒数")
    parser.add_argument("--rate", type=float, default=20.0,
                        help="非零命令刷新频率 Hz")
    parser.add_argument("--base-timeout", type=float, default=3.0,
                        help="等待第一帧 0x80 的秒数")
    args = parser.parse_args()
    if not 1 <= args.speed <= 250:
        parser.error("--speed 必须在 1..250 mm/s")
    if not 1 <= args.turn_rate <= 1000:
        parser.error("--turn-rate 必须在 1..1000 mrad/s")
    if not 0 < args.duration <= 60:
        parser.error("--duration 必须在 0..60 秒")
    if not 10 <= args.rate <= 50:
        parser.error("--rate 必须在 10..50 Hz")
    if args.base_timeout <= 0:
        parser.error("--base-timeout 必须大于 0")
    return args


def main() -> int:
    args = parse_args()
    try:
        import serial
    except ImportError:
        print("缺少 pyserial，请执行：python3 -m pip install pyserial", file=sys.stderr)
        return 2

    connection = None
    link: ChassisLink | None = None
    try:
        connection = serial.Serial(
            args.port, args.baud, bytesize=8, parity="N", stopbits=1,
            timeout=0.02, write_timeout=0.25, exclusive=True,
        )
        link = ChassisLink(connection)
        print(f"已打开 {args.port}，等待下位机基础遥测 0x80...")
        base = link.wait_for_base(args.base_timeout)
        print(
            f"已同步：state={base['robot_state']} mode={base['mode']} "
            f"faults=0x{int(base['active_faults']):08X} "
            f"next_seq=0x{int(link.next_sequence):02X}"
        )
        link.enter_navigation_active(base)
        link.drive(
            args.action, args.speed, args.turn_rate, args.duration, args.rate
        )
        print("定时动作完成")
        return 0
    except KeyboardInterrupt:
        print("\n收到 Ctrl-C，执行停车退出", file=sys.stderr)
        return 130
    except (OSError, ProtocolError) as exc:
        print(f"失败：{exc}", file=sys.stderr)
        return 1
    finally:
        if link is not None:
            link.stop_and_standby()
        if connection is not None:
            connection.close()


if __name__ == "__main__":
    raise SystemExit(main())
