"""主线只读电量诊断参数及报告，不依赖 UI 或串口。"""
from collections.abc import Mapping
from typing import Any

BATTERY_DIAGNOSTIC_PARAMS = {
    0x0042: "电池 ADC2 去极值原始均值（16 位）",
    0x0043: "充电 ADC3 去极值原始均值（12 位）",
    0x0044: "配置的 ADC 参考电压 mV（假设值，非实测）",
    0x0045: "采样有效位/电池标志",
    0x0046: "电池样本年龄 ms",
    0x0047: "充电输入滤波电压 mV",
    0x0048: "充电通路控制状态",
    0x0049: "电压达标停充门限 mV（估算）",
    0x004A: "电压达标连续确认时间 ms",
    0x004B: "移除输入解除停充锁存确认时间 ms",
}
BATTERY_DIAGNOSTIC_TYPES = {pid: 4 if pid in (0x004A, 0x004B) else 2
                            for pid in BATTERY_DIAGNOSTIC_PARAMS}


def battery_report(values: Mapping[int, int], telemetry: Mapping[str, Any] | None) -> str:
    lines = ["JINGFANG 主线电量诊断", "各参数独立回读，可能跨采样周期；电压仍基于配置参考值。"]
    for param_id, name in BATTERY_DIAGNOSTIC_PARAMS.items():
        value = values.get(param_id)
        text = "未收到（可能固件未更新/查询超时）" if value is None else str(value)
        if value == 65535 and BATTERY_DIAGNOSTIC_TYPES[param_id] == 2:
            text = "65535（样本无效或未知）"
        elif param_id == 0x0048 and value is not None:
            names = {0x1: "已初始化", 0x2: "PG6使能", 0x4: "等待稳定确认",
                     0x8: "无充电输入", 0x10: "采样无效", 0x20: "运动请求",
                     0x40: "非待机", 0x80: "GPIO错误", 0x100: "车轮未静止",
                     0x200: "升降杆运行/请求", 0x400: "控制周期过期", 0x800: "MOS关断RC等待",
                     0x1000: "电压达标停充锁存（估算）", 0x2000: "电压达标持续确认中"}
            text = f"0x{value:04X}（" + "、".join(name for bit, name in names.items() if value & bit) + "）"
        elif param_id == 0x0045 and value is not None:
            text = f"0x{value:04X}（有效位=0x{value >> 8:02X}，标志=0x{value & 255:02X}）"
        lines.append(f"0x{param_id:04X} {name}: {text}")
    raw = values.get(0x0042)
    reference = values.get(0x0044)
    if raw is not None and raw != 65535 and reference is not None and 2500 <= reference <= 3600:
        pin_mv = raw * reference / 65535
        battery_mv = pin_mv * 133 / 33
        lines.extend([
            f"由 raw 推算 PF13: {pin_mv / 1000:.4f} V（非万用表实测）",
            f"由 raw 按 100k/33k 推算本批电池电压: {battery_mv / 1000:.4f} V（未经过跨批滤波）",
        ])
    if telemetry is not None:
        lines.append(f"最新 0x84 原始字段: {dict(telemetry)!r}")
    lines.append("v12去掉了跨批慢IIR；各参数可能跨采样周期。电压达标停充是估算，阈值需与万用表校准；电流及真实充满状态未测量。")
    return "\n".join(lines)
