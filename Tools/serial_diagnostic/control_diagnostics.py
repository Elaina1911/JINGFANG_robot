"""遥控失败现场诊断：只解释已有快照，不发送命令或清除故障。"""
from __future__ import annotations

from collections.abc import Mapping
from typing import Any

from protocol import ACK, NACK, TELEM_BASE, TELEM_MOTOR, TYPE_NAMES

FAULT_NAMES = {
    0x01: "命令超时", 0x02: "调度故障", 0x04: "控制故障", 0x08: "硬件故障",
    0x10: "通信故障", 0x20: "ToF 故障", 0x40: "IMU 故障",
    0x80: "急停", 0x80000000: "内部故障",
}


def control_reason(base: Mapping[str, Any] | None, age_s: float | None) -> str:
    if not base or "robot_state" not in base:
        return "尚无基础状态，无法判断；先检查串口和 0x80 遥测。"
    if age_s is None or age_s > 0.6:
        return "基础状态已过期，当前故障原因尚不能确认。"
    faults = int(base.get("active_faults", 0))
    state = int(base["robot_state"])
    if state == 4 or base.get("estop_latched") or faults & 0x80:
        return "急停仍锁存，需要明确解除急停，再重新握手。"
    if faults & 0x10:
        return "通信故障已锁存；零速握手不会清掉它。保留诊断后需检查接收链及故障恢复。"
    if state == 3:
        if faults == 0x01:
            return "命令超时锁存，需要新的零速握手；非零速度不会清除该故障。"
        names = [name for bit, name in FAULT_NAMES.items() if faults & bit]
        return "底盘处于 FAULT：" + ("、".join(names) or f"未知故障 0x{faults:08X}")
    if base.get("mode") != 2:
        return "尚未确认 MANUAL 模式，请检查零速和模式命令的 ACK/NACK。"
    if state == 2 and base.get("motion_allowed"):
        return "运动已允许；若电机不动，继续检查 0x8A 目标转速、反馈和输出接受位。"
    if state == 2:
        return "已进入 ACTIVE 但运动被禁止，请对照故障、运动抑制和命令年龄。"
    if state == 1:
        return "MANUAL 零速待命，尚未使能运动；方向命令到达后才申请使能。"
    return "状态尚未就绪，请保留诊断中的模式、故障和命令应答。"


def control_report(latest: Mapping[int, Mapping[str, Any]],
                   received_at: Mapping[int, float], now: float,
                   next_sequence: int | None) -> str:
    """保留原字段和帧年龄，使单向遥测不能被误解为双向通信已正常。"""
    stamp = received_at.get(TELEM_BASE)
    age = None if stamp is None else max(0.0, now - stamp)
    lines = ["JINGFANG 遥控现场诊断", "判断：" + control_reason(latest.get(TELEM_BASE), age),
             f"上位机下一个下行 SEQ：{next_sequence if next_sequence is not None else '未同步'}",
             "注意：link_status.bit0 表示命令仍新鲜，不代表 RX 硬件健康；数据刷新仅能证明收到遥测。"]
    for kind in (TELEM_BASE, TELEM_MOTOR, ACK, NACK):
        data = latest.get(kind)
        received = received_at.get(kind)
        age_text = "未知" if received is None else f"{max(0.0, now - received):.3f}s"
        lines.append(f"\n0x{kind:02X} {TYPE_NAMES.get(kind, '')}（距收到 {age_text}）")
        if data is None:
            lines.append("  尚未收到；不能据此认定接收链故障")
            continue
        for key, value in data.items():
            if key in ("active_faults", "motion_inhibits", "link_status", "status_flags"):
                value = f"0x{int(value):08X} ({value})"
            lines.append(f"  {key} = {value}")
    lines.append("\n复现说明：请注明整机冷上电还是按 RST 后、使用的上位机/固件版本，以及是否仍在发送命令。")
    return "\n".join(lines)
