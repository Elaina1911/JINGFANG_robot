"""串口遥测健康诊断规则。

本模块不依赖 Tk 或串口，可由 UI 和自动化测试共同使用。诊断只依据协议明确
提供的有效位、故障位和跨帧控制链关系，不把静止时的零值误报为传感器故障。
"""

from __future__ import annotations

from dataclasses import dataclass
from enum import IntEnum
from typing import Any, Mapping

from protocol import (
    ACK, EVENT_FAULT, NACK, PARAM_VALUE, TELEM_BASE, TELEM_BATTERY,
    TELEM_IMU, TELEM_LIFT, TELEM_MOTOR, TELEM_TOF, TELEM_WHEEL,
)


class HealthLevel(IntEnum):
    """按严重程度排序的诊断级别。"""

    WAITING = 0
    NORMAL = 1
    NOTICE = 2
    ERROR = 3


@dataclass(frozen=True)
class HealthResult:
    """一项遥测或字段的健康结果。"""

    level: HealthLevel
    label: str
    detail: str


NORMAL = HealthResult(HealthLevel.NORMAL, "正常", "数据有效")
WAITING = HealthResult(HealthLevel.WAITING, "等待", "尚未收到数据")


FRAME_TIMEOUT_S = {
    TELEM_BASE: 0.60,
    TELEM_WHEEL: 0.30,
    TELEM_IMU: 0.30,
    TELEM_TOF: 0.65,
    TELEM_BATTERY: 1.50,
    TELEM_LIFT: 0.65,
    TELEM_MOTOR: 0.30,
}


def _result(level: HealthLevel, label: str, detail: str) -> HealthResult:
    return HealthResult(level, label, detail)


def _worst(*results: HealthResult) -> HealthResult:
    """选择最严重的结果；同级时保留更靠前的具体原因。"""
    return max(results, key=lambda item: item.level)


def stale_result(frame_type: int, age_s: float | None) -> HealthResult | None:
    """在帧从未出现或超过该类型合理周期时给出链路诊断。"""
    if age_s is None:
        return WAITING
    timeout = FRAME_TIMEOUT_S.get(frame_type)
    if timeout is not None and age_s > timeout:
        return _result(HealthLevel.ERROR, "超时", f"已 {age_s:.1f}s 未更新")
    return None


def diagnose_base(data: Mapping[str, Any]) -> tuple[HealthResult, dict[str, HealthResult]]:
    """诊断状态机、故障、急停和运动许可。"""
    fields: dict[str, HealthResult] = {}
    state = int(data.get("robot_state", -1))
    faults = int(data.get("active_faults", 0))
    inhibits = int(data.get("motion_inhibits", 0))
    estop = bool(data.get("estop_latched", 0))
    link = int(data.get("link_status", 0))

    if state in (3, 4) or estop:
        fields["robot_state"] = _result(HealthLevel.ERROR, "异常", "FAULT/ESTOP 状态")
    elif state in (1, 2, 5):
        fields["robot_state"] = NORMAL
    else:
        fields["robot_state"] = _result(HealthLevel.NOTICE, "注意", "启动或未知状态")

    fields["active_faults"] = (
        NORMAL if faults == 0 else
        _result(HealthLevel.ERROR if state in (3, 4) else HealthLevel.NOTICE,
                "异常" if state in (3, 4) else "告警", f"故障位图 0x{faults:08X}")
    )
    fields["motion_inhibits"] = (
        NORMAL if inhibits == 0 else
        _result(HealthLevel.NOTICE, "受限", f"运动抑制 0x{inhibits:04X}")
    )
    fields["estop_latched"] = (
        _result(HealthLevel.ERROR, "急停", "急停已锁存") if estop else NORMAL
    )
    fields["link_status"] = (
        NORMAL if (link & 0x03) == 0x03 else
        _result(HealthLevel.NOTICE, "不完整", "命令接收或遥测发送存活位缺失")
    )
    fields["motion_allowed"] = (
        NORMAL if bool(data.get("motion_allowed", 0)) else
        _result(HealthLevel.NOTICE, "禁止", "当前状态不允许电机输出")
    )
    for key in ("reserved0", "reserved1"):
        fields[key] = NORMAL if int(data.get(key, 0)) == 0 else _result(
            HealthLevel.ERROR, "异常", "协议保留字段非零")
    return _worst(fields["robot_state"], fields["active_faults"],
                  fields["estop_latched"], fields["link_status"],
                  fields["reserved0"], fields["reserved1"]), fields


def diagnose_wheel(data: Mapping[str, Any],
                   motor: Mapping[str, Any] | None = None
                   ) -> tuple[HealthResult, dict[str, HealthResult]]:
    """诊断双轮反馈有效性，并关联目标和实际输出识别单侧失速。"""
    fields: dict[str, HealthResult] = {}
    status = int(data.get("status_flags", 0))
    sources = int(data.get("source_flags", 0))
    left_valid = bool(sources & 0x05)
    right_valid = bool(sources & 0x0A)
    fields["left_mrpm"] = NORMAL if left_valid else _result(
        HealthLevel.ERROR, "异常", "左轮反馈源无效")
    fields["right_mrpm"] = NORMAL if right_valid else _result(
        HealthLevel.ERROR, "异常", "右轮反馈源无效")

    missing = 0x0F & ~status
    fields["status_flags"] = NORMAL if missing == 0 else _result(
        HealthLevel.ERROR, "异常", f"轮速质量位缺失 0x{missing:02X}")
    sample_period = int(data.get("sample_period_us", 0))
    fields["sample_period_us"] = NORMAL if sample_period > 0 else _result(
        HealthLevel.ERROR, "异常", "采样周期为零或缺失")

    if motor:
        for side in ("left", "right"):
            target = abs(int(motor.get(f"{side}_target_mrpm", 0)))
            duty = abs(int(motor.get(f"{side}_accepted_duty", 0)))
            measured = abs(int(data.get(f"{side}_mrpm", 0)))
            if target >= 3000 and duty >= 1000 and measured < 500:
                fields[f"{side}_mrpm"] = _result(
                    HealthLevel.ERROR, "失速", "已有目标和输出，但轮速接近零")

    return _worst(fields["status_flags"], fields["left_mrpm"],
                  fields["right_mrpm"], fields["sample_period_us"]), fields


def diagnose_imu(data: Mapping[str, Any]) -> tuple[HealthResult, dict[str, HealthResult]]:
    """诊断 IMU 的四元数、陀螺仪、加速度及数据新鲜度。"""
    fields: dict[str, HealthResult] = {}
    flags = int(data.get("status_flags", 0))
    essential = ((0x01, "四元数"), (0x02, "陀螺仪"),
                 (0x04, "加速度"), (0x40, "新鲜度"))
    missing_names = [name for bit, name in essential if not (flags & bit)]
    fields["status_flags"] = NORMAL if not missing_names else _result(
        HealthLevel.ERROR, "异常", "缺少" + "、".join(missing_names))
    quaternion_zero = all(int(data.get(key, 0)) == 0 for key in
                          ("qw_q14", "qx_q14", "qy_q14", "qz_q14"))
    quaternion_norm2 = sum(int(data.get(key, 0)) ** 2 for key in
                           ("qw_q14", "qx_q14", "qy_q14", "qz_q14"))
    if quaternion_zero:
        fields["qw_q14"] = _result(HealthLevel.ERROR, "异常", "四元数全零")
    elif not 12000 ** 2 <= quaternion_norm2 <= 20000 ** 2:
        fields["qw_q14"] = _result(
            HealthLevel.NOTICE, "漂移", "Q14 四元数模长超出合理范围")
    else:
        fields["qw_q14"] = NORMAL
    optional_missing = [name for bit, name in ((0x08, "磁力计"),
                                                (0x10, "温度"),
                                                (0x20, "完整组合"))
                        if not (flags & bit)]
    optional = (NORMAL if not optional_missing else
                _result(HealthLevel.NOTICE, "不完整", "缺少" + "、".join(optional_missing)))
    return _worst(fields["status_flags"], fields["qw_q14"], optional), fields


def diagnose_tof(data: Mapping[str, Any]) -> tuple[HealthResult, dict[str, HealthResult]]:
    """分别诊断五路 ToF；探测到障碍属于注意状态，不等同于传感器故障。"""
    fields: dict[str, HealthResult] = {}
    valid = int(data.get("valid_mask", 0)) & 0x1F
    health = int(data.get("health_mask", 0)) & 0x1F
    unavailable = int(data.get("unavailable_mask", 0)) & 0x1F
    blocked = int(data.get("blocked_mask", 0)) & 0x1F
    slots = (
        (0, "left_side_mm"), (1, "left_front_mm"),
        (2, "front_center_mm"), (3, "right_front_mm"),
        (4, "right_side_mm"),
    )
    results = []
    for bit, key in slots:
        mask = 1 << bit
        if unavailable & mask or not (health & mask):
            result = _result(HealthLevel.ERROR, "异常", "传感器不可用或不健康")
        elif not (valid & mask):
            result = _result(HealthLevel.NOTICE, "无效", "本次测距无有效值")
        elif blocked & mask:
            result = _result(HealthLevel.NOTICE, "阻挡", "检测到近距离障碍")
        else:
            result = NORMAL
        fields[key] = result
        results.append(result)
    return _worst(*results), fields


def diagnose_motor(data: Mapping[str, Any]) -> tuple[HealthResult, dict[str, HealthResult]]:
    """诊断命令、反馈、控制器与输出层组成的电机执行链。"""
    fields: dict[str, HealthResult] = {}
    flags = int(data.get("status_flags", 0))
    active_request = any(abs(int(data.get(key, 0))) >= 500 for key in
                         ("left_target_mrpm", "right_target_mrpm"))
    base_required = 0x0F
    missing = base_required & ~flags
    if missing:
        overall = _result(HealthLevel.ERROR, "异常", f"控制链基础位缺失 0x{missing:02X}")
    elif active_request and not (flags & 0x10):
        overall = _result(HealthLevel.ERROR, "拒绝", "有运动目标但输出层未接受")
    elif active_request and not (flags & 0x20):
        overall = _result(HealthLevel.ERROR, "禁止", "有运动目标但安全状态禁止输出")
    elif int(data.get("sample_age_ms", 0xFFFF)) > 300:
        overall = _result(HealthLevel.ERROR, "陈旧", "控制快照超时")
    elif flags & 0x40 and active_request:
        overall = _result(HealthLevel.NOTICE, "滑行", "有目标但控制周期请求滑行")
    else:
        overall = NORMAL
    fields["status_flags"] = overall
    fields["sample_age_ms"] = (
        NORMAL if int(data.get("sample_age_ms", 0xFFFF)) <= 300 else
        _result(HealthLevel.ERROR, "陈旧", "控制快照超过 300 ms")
    )
    for key in ("left_controller_duty", "right_controller_duty",
                "left_accepted_duty", "right_accepted_duty"):
        value = int(data.get(key, 0))
        fields[key] = NORMAL if -10000 <= value <= 10000 else _result(
            HealthLevel.ERROR, "越界", "占空比超出 -10000..10000")
    return _worst(overall, *fields.values()), fields


def diagnose_lift(data: Mapping[str, Any]) -> tuple[HealthResult, dict[str, HealthResult]]:
    """诊断升降杆初始化、驱动和邮箱状态。"""
    flags = int(data.get("status_flags", 0))
    if not (flags & 0x01):
        result = _result(HealthLevel.ERROR, "异常", "升降服务未初始化")
    elif flags & 0x60:
        result = _result(HealthLevel.ERROR, "异常", "驱动或命令邮箱错误")
    elif flags & 0x18:
        result = _result(HealthLevel.NOTICE, "已停止", "超时或安全条件触发停止")
    else:
        result = NORMAL
    fields = {"status_flags": result}
    actual = int(data.get("actual_action", 0))
    requested = int(data.get("requested_action", 0))
    fields["actual_action"] = NORMAL if actual in (0, 1, 2) else _result(
        HealthLevel.ERROR, "越界", "实际动作不在 STOP/UP/DOWN 中")
    fields["requested_action"] = NORMAL if requested in (0, 1, 2) else _result(
        HealthLevel.ERROR, "越界", "请求动作不在 STOP/UP/DOWN 中")
    if requested in (1, 2) and actual == 0 and (flags & 0x04) and not (flags & 0x18):
        fields["actual_action"] = _result(
            HealthLevel.NOTICE, "未动作", "新鲜运行命令存在，但当前输出为 STOP")
    return _worst(*fields.values()), fields


def diagnose_battery(data: Mapping[str, Any]) -> tuple[HealthResult, dict[str, HealthResult]]:
    """诊断电池在线状态、BMS 告警、测量范围和电量。"""
    fields: dict[str, HealthResult] = {}
    voltage = int(data.get("voltage_mv", 0))
    soc = int(data.get("soc_x10", -1))
    state = int(data.get("battery_state", 0))
    flags = int(data.get("battery_flags", 0))
    fields["voltage_mv"] = NORMAL if voltage > 0 else _result(
        HealthLevel.ERROR, "异常", "电池电压为零或无效")
    fields["soc_x10"] = NORMAL if 0 <= soc <= 1000 else _result(
        HealthLevel.ERROR, "越界", "SoC 不在 0..100% 范围")
    if soc == 65535:
        fields["soc_x10"] = _result(HealthLevel.NOTICE, "未知", "尚无有效电量估算")
    elif flags & 0x80 and 0 <= soc <= 1000:
        fields["soc_x10"] = _result(
            HealthLevel.NOTICE, "估算", "3S 电压估算；负载及充电会影响准确度")
    for field in ("current_ma", "temp_cdeg"):
        if data.get(field) == -32768:
            fields[field] = _result(HealthLevel.NOTICE, "未测量", "硬件尚无该测量值")
    if state not in (0, 1, 2, 3, 4):
        fields["battery_state"] = _result(HealthLevel.ERROR, "越界", "未知电池状态")
    elif state == 4:
        fields["battery_state"] = _result(HealthLevel.ERROR, "故障", "电池状态报告故障")
    elif state == 0:
        fields["battery_state"] = _result(HealthLevel.NOTICE, "未知", "充放电状态未知")
    else:
        fields["battery_state"] = NORMAL
    if flags & 0x10:
        fields["battery_flags"] = _result(HealthLevel.ERROR, "BMS 故障", "BMS_FAULT 已置位")
    elif flags & 0x02:
        fields["battery_flags"] = _result(HealthLevel.ERROR, "电量危急", "CRITICAL 已置位")
    elif not (flags & 0x08):
        fields["battery_flags"] = _result(HealthLevel.ERROR, "离线", "ONLINE 位未置位")
    elif flags & 0x40:
        fields["battery_flags"] = _result(
            HealthLevel.ERROR, "采样故障", "电池或充电输入 ADC 采样失败/过期")
    elif flags & 0x01:
        fields["battery_flags"] = _result(HealthLevel.NOTICE, "低电量", "LOW 已置位")
    else:
        fields["battery_flags"] = NORMAL
    return _worst(fields["battery_flags"], *fields.values()), fields


def diagnose_frame(frame_type: int, data: Mapping[str, Any],
                   latest: Mapping[int, Mapping[str, Any]] | None = None
                   ) -> tuple[HealthResult, dict[str, HealthResult]]:
    """按消息类型返回总体和字段级健康结果。"""
    if "decode_error" in data:
        result = _result(HealthLevel.ERROR, "解析失败", str(data["decode_error"]))
        return result, {"decode_error": result}
    latest = latest or {}
    if frame_type == TELEM_BASE:
        return diagnose_base(data)
    if frame_type == TELEM_WHEEL:
        return diagnose_wheel(data, latest.get(TELEM_MOTOR))
    if frame_type == TELEM_IMU:
        return diagnose_imu(data)
    if frame_type == TELEM_TOF:
        return diagnose_tof(data)
    if frame_type == TELEM_MOTOR:
        return diagnose_motor(data)
    if frame_type == TELEM_LIFT:
        return diagnose_lift(data)
    if frame_type == TELEM_BATTERY:
        return diagnose_battery(data)
    if frame_type == NACK:
        result = _result(HealthLevel.ERROR, "拒绝", "下位机拒绝命令")
        return result, {"status": result}
    if frame_type in (ACK, PARAM_VALUE):
        return NORMAL, {}
    if frame_type == EVENT_FAULT:
        faults = int(data.get("active_faults", 0))
        result = NORMAL if faults == 0 else _result(
            HealthLevel.ERROR, "故障", f"故障位图 0x{faults:08X}")
        return result, {"active_faults": result}
    return NORMAL, {}
