"""金房机器人串口 V2 协议编解码。

本模块不依赖 GUI 和串口库，可单独进行主机单元测试。所有多字节字段均为小端，
CRC16-Modbus 的输入从 VER 开始，到 payload 结束，不包含帧头和 CRC 本身。
"""

from __future__ import annotations

from dataclasses import dataclass
import struct
from typing import Any


SYNC = b"\xAA\x55"
VERSION = 0x02
FRAME_OVERHEAD = 10
MAX_PAYLOAD = 64

FLAG_ACK_REQ = 0x01
FLAG_RESPONSE = 0x02
FLAG_URGENT = 0x04

CMD_TWIST = 0x10
CMD_MODE = 0x11
CMD_PARAM_SET = 0x12
CMD_PARAM_GET = 0x13
CMD_TIME_SYNC = 0x14
CMD_MANUAL = 0x15
CMD_LIFT = 0x16
CMD_ESTOP = 0x1F

TELEM_BASE = 0x80
TELEM_WHEEL = 0x81
TELEM_IMU = 0x82
TELEM_TOF = 0x83
TELEM_BATTERY = 0x84
EVENT_FAULT = 0x85
ACK = 0x86
NACK = 0x87
PARAM_VALUE = 0x88
TELEM_LIFT = 0x89
TELEM_MOTOR = 0x8A

TYPE_NAMES = {
    CMD_TWIST: "CMD_TWIST", CMD_MODE: "CMD_MODE",
    CMD_PARAM_SET: "CMD_PARAM_SET", CMD_PARAM_GET: "CMD_PARAM_GET",
    CMD_TIME_SYNC: "CMD_TIME_SYNC", CMD_MANUAL: "CMD_MANUAL",
    CMD_LIFT: "CMD_LIFT", CMD_ESTOP: "CMD_ESTOP",
    TELEM_BASE: "BASE_STATE", TELEM_WHEEL: "WHEEL_ODOM",
    TELEM_IMU: "IMU", TELEM_TOF: "TOF", TELEM_BATTERY: "BATTERY",
    EVENT_FAULT: "FAULT_EVENT", ACK: "ACK", NACK: "NACK",
    PARAM_VALUE: "PARAM_VALUE", TELEM_LIFT: "LIFT_STATE",
    TELEM_MOTOR: "MOTOR_DIAG",
}

EXPECTED_LENGTHS = {
    CMD_TWIST: 12, CMD_MODE: 4, CMD_PARAM_SET: 8, CMD_PARAM_GET: 4,
    CMD_TIME_SYNC: 8, CMD_MANUAL: 12, CMD_LIFT: 4, CMD_ESTOP: 4,
    TELEM_BASE: 24, TELEM_WHEEL: 36, TELEM_IMU: 46, TELEM_TOF: 26,
    TELEM_BATTERY: 16, EVENT_FAULT: 16, ACK: 12, NACK: 12,
    PARAM_VALUE: 12, TELEM_LIFT: 12, TELEM_MOTOR: 32,
}


def crc16_modbus(data: bytes | bytearray | memoryview) -> int:
    """计算 CRC16-Modbus，返回主机整数形式的 16 位结果。"""
    crc = 0xFFFF
    for value in data:
        crc ^= value
        for _ in range(8):
            crc = (crc >> 1) ^ (0xA001 if crc & 1 else 0)
    return crc & 0xFFFF


@dataclass(frozen=True)
class Frame:
    """已经通过帧头、长度和 CRC 校验的协议帧。"""

    version: int
    type: int
    sequence: int
    flags: int
    payload: bytes
    raw: bytes

    @property
    def name(self) -> str:
        return TYPE_NAMES.get(self.type, f"UNKNOWN_0x{self.type:02X}")


@dataclass
class ParserStats:
    """流解析累计统计，用于诊断串口质量和协议适配错误。"""

    valid_frames: int = 0
    discarded_bytes: int = 0
    crc_errors: int = 0
    length_errors: int = 0
    version_errors: int = 0
    sequence_gaps: int = 0


class StreamParser:
    """增量流解析器，支持半包、粘包、错头和错误帧后重新同步。"""

    def __init__(self, max_payload: int = MAX_PAYLOAD) -> None:
        self.buffer = bytearray()
        self.max_payload = max_payload
        self.stats = ParserStats()
        self._last_sequence: int | None = None

    def reset(self) -> None:
        self.buffer.clear()
        self.stats = ParserStats()
        self._last_sequence = None

    def feed(self, data: bytes) -> list[Frame]:
        """追加任意长度字节并返回本次形成的全部合法帧。"""
        self.buffer.extend(data)
        frames: list[Frame] = []
        while True:
            sync_index = self.buffer.find(SYNC)
            if sync_index < 0:
                keep = 1 if self.buffer.endswith(SYNC[:1]) else 0
                dropped = len(self.buffer) - keep
                if dropped:
                    del self.buffer[:dropped]
                    self.stats.discarded_bytes += dropped
                break
            if sync_index:
                del self.buffer[:sync_index]
                self.stats.discarded_bytes += sync_index
            if len(self.buffer) < 8:
                break

            payload_length = self.buffer[6] | (self.buffer[7] << 8)
            expected = EXPECTED_LENGTHS.get(self.buffer[3])
            if payload_length > self.max_payload or (
                expected is not None and payload_length != expected
            ):
                del self.buffer[0]
                self.stats.length_errors += 1
                continue

            frame_length = FRAME_OVERHEAD + payload_length
            if len(self.buffer) < frame_length:
                break
            raw = bytes(self.buffer[:frame_length])
            received_crc = raw[-2] | (raw[-1] << 8)
            calculated_crc = crc16_modbus(raw[2:-2])
            if received_crc != calculated_crc:
                del self.buffer[0]
                self.stats.crc_errors += 1
                continue

            del self.buffer[:frame_length]
            frame = Frame(raw[2], raw[3], raw[4], raw[5], raw[8:-2], raw)
            if frame.version != VERSION:
                self.stats.version_errors += 1
                continue
            self.stats.valid_frames += 1
            previous = self._last_sequence
            if previous is not None and frame.sequence != ((previous + 1) & 0xFF):
                self.stats.sequence_gaps += 1
            self._last_sequence = frame.sequence
            frames.append(frame)
        return frames


def encode_frame(frame_type: int, sequence: int, payload: bytes = b"",
                 flags: int = 0) -> bytes:
    """编码完整发送帧，并拒绝超长 payload。"""
    if len(payload) > MAX_PAYLOAD:
        raise ValueError("payload 超过协议上限")
    body = struct.pack("<BBBBH", VERSION, frame_type & 0xFF,
                       sequence & 0xFF, flags & 0xFF, len(payload)) + payload
    return SYNC + body + struct.pack("<H", crc16_modbus(body))


def pack_twist(vx_mm_s: int, wz_mrad_s: int, ttl_ms: int = 150,
               control_flags: int = 0) -> bytes:
    return struct.pack("<hhhhHBB", vx_mm_s, wz_mrad_s, 0, 0,
                       ttl_ms, control_flags, 0)


def pack_manual(linear_axis: int, angular_axis: int, speed_scale: int,
                ttl_ms: int = 150, control_flags: int = 0,
                buttons: int = 0, gear: int = 0) -> bytes:
    return struct.pack("<hhHHBBBB", linear_axis, angular_axis, speed_scale,
                       ttl_ms, control_flags, buttons, gear, 0)


def pack_mode(mode: int, source: int = 6, mode_flags: int = 0) -> bytes:
    return struct.pack("<BBBB", mode, source, mode_flags, 0)


def pack_lift(action: int, source: int = 6, hold_ms: int = 300) -> bytes:
    if action == 0:
        hold_ms = 0
    return struct.pack("<BBH", action, source, hold_ms)


def pack_estop(asserted: bool, source: int = 6, reason: int = 0) -> bytes:
    return struct.pack("<BBBB", 0 if asserted else 1, source, reason, 0)


def _unpack(fmt: str, payload: bytes) -> tuple[Any, ...]:
    if struct.calcsize(fmt) != len(payload):
        raise ValueError(f"payload 长度 {len(payload)} 与 {fmt} 不匹配")
    return struct.unpack(fmt, payload)


def decode_payload(frame: Frame) -> dict[str, Any]:
    """将所有当前正式遥测转换为带字段名的字典。"""
    p = frame.payload
    if frame.type == TELEM_BASE:
        values = _unpack("<IBBBBHHLHHBBBB", p)
        keys = ("stamp_ms", "robot_state", "mode", "source", "motion_allowed",
                "motion_inhibits", "reserved0", "active_faults", "last_cmd_seq",
                "last_cmd_age_ms", "estop_latched", "control_active",
                "link_status", "reserved1")
    elif frame.type == TELEM_WHEEL:
        values = _unpack("<IiiiiiiIHH", p)
        keys = ("stamp_ms", "left_ticks", "right_ticks", "left_mrpm",
                "right_mrpm", "vx_mm_s", "wz_mrad_s", "sample_period_us",
                "status_flags", "source_flags")
    elif frame.type == TELEM_IMU:
        values = _unpack("<IhhhhiiiiiihhhhH", p)
        keys = ("stamp_ms", "qw_q14", "qx_q14", "qy_q14", "qz_q14",
                "gx_mdps", "gy_mdps", "gz_mdps", "ax_mg", "ay_mg", "az_mg",
                "mx_uT10", "my_uT10", "mz_uT10", "temp_cdeg", "status_flags")
    elif frame.type == TELEM_TOF:
        values = _unpack("<IHHHHHBBBBBBBBBBH", p)
        keys = ("stamp_ms", "left_side_mm", "left_front_mm", "front_center_mm",
                "right_front_mm", "right_side_mm", "left_side_status",
                "left_front_status", "front_center_status", "right_front_status",
                "right_side_status", "valid_mask", "blocked_mask",
                "unavailable_mask", "health_mask", "flags", "reserved")
    elif frame.type == TELEM_BATTERY:
        values = _unpack("<IHhHBBhH", p)
        keys = ("stamp_ms", "voltage_mv", "current_ma", "soc_x10",
                "battery_state", "battery_flags", "temp_cdeg", "reserved")
    elif frame.type in (ACK, NACK):
        values = _unpack("<IBBBBI", p)
        keys = ("stamp_ms", "ref_type", "ref_seq", "status", "reserved", "detail")
    elif frame.type == PARAM_VALUE:
        values = _unpack("<IHBBI", p)
        keys = ("stamp_ms", "param_id", "value_type", "flags", "value_raw")
    elif frame.type == TELEM_LIFT:
        values = _unpack("<IBBBBHH", p)
        keys = ("stamp_ms", "actual_action", "requested_action", "source",
                "status_flags", "command_age_ms", "hold_ms")
    elif frame.type == TELEM_MOTOR:
        values = _unpack("<IiiiihhhhHH", p)
        keys = ("stamp_ms", "left_target_mrpm", "right_target_mrpm",
                "left_measured_mrpm", "right_measured_mrpm",
                "left_controller_duty", "right_controller_duty",
                "left_accepted_duty", "right_accepted_duty",
                "status_flags", "sample_age_ms")
    elif frame.type == EVENT_FAULT:
        values = _unpack("<IBBHIHH", p)
        keys = ("stamp_ms", "event_type", "source", "fault_id",
                "active_faults", "detail", "reserved")
    else:
        return {"payload_hex": p.hex(" ").upper()}
    return dict(zip(keys, values))
