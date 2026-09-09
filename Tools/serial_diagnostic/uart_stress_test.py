#!/usr/bin/env python3
"""当前主线固件的 Windows 串口双向高压测试（全程零速度）。"""

from __future__ import annotations

import argparse
from collections import Counter
from dataclasses import dataclass
import msvcrt
import sys
import time
from typing import Any

import serial
from serial.tools import list_ports

from protocol import (
    ACK,
    CMD_MODE,
    CMD_TWIST,
    FLAG_ACK_REQ,
    NACK,
    TELEM_BASE,
    TYPE_NAMES,
    StreamParser,
    decode_payload,
    encode_frame,
    pack_mode,
    pack_twist,
)


@dataclass
class StressStats:
    tx_frames: int = 0
    tx_bytes: int = 0
    rx_bytes: int = 0
    ack_frames: int = 0
    nack_frames: int = 0
    ack_timeouts: int = 0
    unexpected_acks: int = 0
    max_ack_latency_ms: float = 0.0


def available_ports() -> list[Any]:
    return sorted(list_ports.comports(), key=lambda item: item.device)


def choose_port(requested: str | None) -> str:
    if requested:
        return requested

    ports = available_ports()
    candidates = [
        item for item in ports
        if "bluetooth" not in item.description.lower()
        and "蓝牙" not in item.description.lower()
        and "jlink" not in item.description.lower()
    ]
    if len(candidates) == 1:
        item = candidates[0]
        print(f"自动选择 {item.device}  {item.description}")
        return item.device

    print("未能唯一确定底盘串口，当前端口：")
    for item in ports:
        print(f"  {item.device:8s} {item.description}  {item.hwid}")
    if not ports:
        print("  （未发现串口）")
    value = input("请输入底盘串口（例如 COM29）：").strip()
    if not value:
        raise RuntimeError("未选择串口")
    return value


class StressLink:
    def __init__(self, connection: Any) -> None:
        self.connection = connection
        self.parser = StreamParser()
        self.next_sequence: int | None = None
        self.stats = StressStats()
        self.type_counts: Counter[int] = Counter()
        self.outstanding: dict[int, float] = {}

    def read_frames(self) -> list[Any]:
        waiting = int(self.connection.in_waiting)
        chunk = self.connection.read(max(waiting, 1))
        if not chunk:
            return []
        self.stats.rx_bytes += len(chunk)
        frames = self.parser.feed(chunk)
        self.type_counts.update(frame.type for frame in frames)
        return frames

    def wait_for_base(self, timeout_s: float) -> dict[str, Any]:
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            for frame in self.read_frames():
                if frame.type != TELEM_BASE:
                    continue
                base = decode_payload(frame)
                # age=65535 也可能只是旧命令年龄饱和，不能据此判定无历史命令。
                # 始终从上报序号的下一值开始；从未接受命令时 MCU 上报 0，从 1
                # 开始同样属于合法的新序号。
                self.next_sequence = (int(base["last_cmd_seq"]) + 1) & 0xFF
                return base
        raise RuntimeError(
            "3 秒内未收到 0x80；当前固件未运行、串口选错、接线错误或端口被占用"
        )

    def take_sequence(self) -> int:
        if self.next_sequence is None:
            raise RuntimeError("尚未同步下行 SEQ")
        value = self.next_sequence
        self.next_sequence = (value + 1) & 0xFF
        return value

    def write_frame(self, frame_type: int, payload: bytes,
                    flags: int = 0, sequence: int | None = None) -> int:
        if sequence is None:
            sequence = self.take_sequence()
        raw = encode_frame(frame_type, sequence, payload, flags)
        self.connection.write(raw)
        self.stats.tx_frames += 1
        self.stats.tx_bytes += len(raw)
        return sequence

    def command_with_ack(self, frame_type: int, payload: bytes,
                         timeout_s: float = 0.3) -> dict[str, Any]:
        sequence = self.write_frame(frame_type, payload, FLAG_ACK_REQ)
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            for frame in self.read_frames():
                if frame.type not in (ACK, NACK):
                    continue
                response = decode_payload(frame)
                if (int(response["ref_type"]) != frame_type or
                        int(response["ref_seq"]) != sequence):
                    continue
                if frame.type == NACK or int(response["status"]) != 0:
                    raise RuntimeError(
                        f"命令 0x{frame_type:02X} 被拒绝："
                        f"status={response['status']} detail={response['detail']}"
                    )
                return response
        raise RuntimeError(
            f"命令 0x{frame_type:02X}/SEQ=0x{sequence:02X} ACK 超时"
        )

    def enter_safe_standby(self) -> None:
        self.command_with_ack(CMD_MODE, pack_mode(0))

    def send_stress_frame(self, now: float) -> None:
        sequence = self.take_sequence()
        previous = self.outstanding.pop(sequence, None)
        if previous is not None:
            self.stats.ack_timeouts += 1
        self.write_frame(
            CMD_TWIST, pack_twist(0, 0, ttl_ms=150),
            FLAG_ACK_REQ, sequence,
        )
        self.outstanding[sequence] = now

    def process_responses(self, now: float, ack_timeout_s: float) -> None:
        for frame in self.read_frames():
            if frame.type not in (ACK, NACK):
                continue
            response = decode_payload(frame)
            if int(response["ref_type"]) != CMD_TWIST:
                continue
            sequence = int(response["ref_seq"])
            sent_at = self.outstanding.pop(sequence, None)
            if sent_at is None:
                self.stats.unexpected_acks += 1
                continue
            latency_ms = (now - sent_at) * 1000.0
            self.stats.max_ack_latency_ms = max(
                self.stats.max_ack_latency_ms, latency_ms
            )
            if frame.type == NACK or int(response["status"]) != 0:
                self.stats.nack_frames += 1
            else:
                self.stats.ack_frames += 1

        expired = [
            sequence for sequence, sent_at in self.outstanding.items()
            if now - sent_at > ack_timeout_s
        ]
        for sequence in expired:
            self.outstanding.pop(sequence, None)
            self.stats.ack_timeouts += 1

    def final_safe_stop(self) -> None:
        if self.next_sequence is None:
            return
        try:
            self.write_frame(CMD_TWIST, pack_twist(0, 0, ttl_ms=150))
            self.connection.flush()
            self.command_with_ack(CMD_MODE, pack_mode(0), timeout_s=0.3)
            print("已发送最终零速并确认 STANDBY")
        except Exception as exc:
            print(f"警告：最终 STANDBY 未确认：{exc}", file=sys.stderr)


def stop_requested() -> bool:
    if not msvcrt.kbhit():
        return False
    key = msvcrt.getwch().lower()
    return key == "q" or key == "\x1b"


def type_summary(counts: Counter[int]) -> str:
    selected = []
    for frame_type, count in sorted(counts.items()):
        if frame_type in (ACK, NACK) or frame_type >= 0x80:
            name = TYPE_NAMES.get(frame_type, f"0x{frame_type:02X}")
            selected.append(f"{name}:{count}")
    return " ".join(selected)


def print_report(link: StressLink, elapsed: float, final: bool = False) -> None:
    parser_stats = link.parser.stats
    stats = link.stats
    tx_rate = stats.tx_frames / elapsed if elapsed > 0 else 0.0
    rx_rate = stats.rx_bytes / elapsed if elapsed > 0 else 0.0
    prefix = "最终" if final else "进度"
    print(
        f"[{prefix} {elapsed:7.1f}s] "
        f"TX={stats.tx_frames} ({tx_rate:.0f}帧/s) "
        f"RX={parser_stats.valid_frames} ({rx_rate / 1024:.1f}KiB/s) "
        f"ACK={stats.ack_frames} pending={len(link.outstanding)} "
        f"timeout={stats.ack_timeouts} NACK={stats.nack_frames} "
        f"CRC={parser_stats.crc_errors} LEN={parser_stats.length_errors} "
        f"VER={parser_stats.version_errors} GAP={parser_stats.sequence_gaps} "
        f"ACKmax={stats.max_ack_latency_ms:.1f}ms",
        flush=True,
    )
    if final:
        print("帧分类：" + type_summary(link.type_counts), flush=True)


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="STM32 主线 V2 串口双向高压测试，全程零速度"
    )
    parser.add_argument("--port", help="例如 COM29；省略时自动选择或提示输入")
    parser.add_argument("--baud", type=int, default=921600)
    parser.add_argument("--rate", type=float, default=500.0,
                        help="发送帧率，默认 500 Hz")
    parser.add_argument("--duration", type=float, default=0.0,
                        help="持续秒数；0 表示直到按 Q/Ctrl+C")
    parser.add_argument("--report", type=float, default=1.0,
                        help="状态刷新周期，默认 1 秒")
    parser.add_argument("--ack-timeout", type=float, default=0.25,
                        help="流水 ACK 超时，默认 0.25 秒")
    args = parser.parse_args()
    if not 1 <= args.rate <= 2000:
        parser.error("--rate 必须在 1..2000 Hz")
    if args.duration < 0:
        parser.error("--duration 不能小于 0")
    if args.report <= 0 or args.ack_timeout <= 0:
        parser.error("--report 和 --ack-timeout 必须大于 0")
    return args


def run() -> int:
    args = parse_args()
    port_name = choose_port(args.port)
    connection = None
    link: StressLink | None = None
    interrupted = False
    try:
        connection = serial.Serial(
            port_name, args.baud, timeout=0.002, write_timeout=0.2,
            rtscts=False, dsrdtr=False,
        )
        connection.dtr = False
        connection.rts = False
        connection.reset_input_buffer()
        link = StressLink(connection)

        print(f"已打开 {port_name} @ {args.baud}，等待 0x80 同步...")
        base = link.wait_for_base(3.0)
        print(
            f"下位机在线：state={base['robot_state']} mode={base['mode']} "
            f"faults=0x{int(base['active_faults']):08X} "
            f"next_seq=0x{int(link.next_sequence):02X}"
        )
        link.enter_safe_standby()
        print(
            f"已确认 STANDBY；开始 {args.rate:g} Hz 零速度双向压力测试。"
            "按 Q、Esc 或 Ctrl+C 随时停止。"
        )

        start = time.monotonic()
        next_send = start
        next_report = start + args.report
        period = 1.0 / args.rate
        while True:
            now = time.monotonic()
            if args.duration > 0 and now - start >= args.duration:
                break
            if stop_requested():
                print("收到停止按键。")
                break

            catchup = 0
            while now >= next_send and catchup < 8:
                link.send_stress_frame(now)
                next_send += period
                catchup += 1
            if now - next_send > period * 8:
                # 主机调度明显落后时从当前时刻续跑，不制造瞬时巨型突发。
                next_send = now + period

            link.process_responses(now, args.ack_timeout)
            if now >= next_report:
                print_report(link, now - start)
                next_report = now + args.report
            time.sleep(min(0.0005, period / 4.0))

        drain_deadline = time.monotonic() + args.ack_timeout
        while link.outstanding and time.monotonic() < drain_deadline:
            link.process_responses(time.monotonic(), args.ack_timeout)
        elapsed = time.monotonic() - start
        print_report(link, elapsed, final=True)
    except KeyboardInterrupt:
        interrupted = True
        print("\n收到 Ctrl+C，正在安全停止...")
    except Exception as exc:
        print(f"测试失败：{exc}", file=sys.stderr)
        return 2
    finally:
        if link is not None:
            link.final_safe_stop()
        if connection is not None:
            connection.close()

    if interrupted:
        return 0
    assert link is not None
    parser_stats = link.parser.stats
    failed = (
        link.stats.nack_frames > 0 or link.stats.ack_timeouts > 0 or
        parser_stats.crc_errors > 0 or parser_stats.length_errors > 0 or
        parser_stats.version_errors > 0 or parser_stats.sequence_gaps > 0
    )
    print("结论：" + ("FAIL（存在错误计数）" if failed else "PASS"))
    return 1 if failed else 0


if __name__ == "__main__":
    raise SystemExit(run())
