"""金房机器人串口诊断上位机。

UI 只负责串口生命周期、命令编排和展示。协议编解码位于 ``protocol.py``，健康
判断位于 ``health.py``；后二者均不依赖图形环境，可独立执行回归测试。
"""

from __future__ import annotations

from collections import deque
import queue
import re
import struct
import threading
import time
import tkinter as tk
from tkinter import messagebox, ttk
from typing import Any, Callable

import customtkinter as ctk

try:
    import serial
    from serial.tools import list_ports
except ImportError:  # 启动脚本会安装依赖；直接运行时给出可理解的错误。
    serial = None
    list_ports = None

from health import HealthLevel, HealthResult, diagnose_frame, stale_result
from control_diagnostics import control_reason, control_report
from battery_diagnostics import BATTERY_DIAGNOSTIC_PARAMS, BATTERY_DIAGNOSTIC_TYPES, battery_report
from tof_diagnostics import TOF_DIAGNOSTIC_PARAMS, tof_report
from protocol import (
    ACK, CMD_ESTOP, CMD_LIFT, CMD_MANUAL, CMD_MODE, CMD_TWIST, CMD_PARAM_GET, PARAM_VALUE,
    FLAG_ACK_REQ, NACK, TELEM_BASE, TELEM_BATTERY, TELEM_IMU,
    TELEM_LIFT, TELEM_MOTOR, TELEM_TOF, TELEM_WHEEL, TYPE_NAMES,
    StreamParser, decode_payload, encode_frame, pack_estop, pack_lift,
    pack_manual, pack_mode, pack_twist,
)


APP_TITLE = "金房机器人 · 串口诊断上位机"
DEFAULT_BAUD = 921600
REMOTE_SOURCE = 6
MAX_LOG_LINES = 800

BG = "#0B1120"
PANEL = "#111A2E"
PANEL_2 = "#162238"
BORDER = "#253653"
TEXT = "#E7EDF7"
MUTED = "#8FA2BF"
BLUE = "#2F80ED"
GREEN = "#34C98F"
AMBER = "#F5A524"
RED = "#F05252"

LEVEL_STYLE = {
    HealthLevel.WAITING: ("等待", MUTED),
    HealthLevel.NORMAL: ("正常", GREEN),
    HealthLevel.NOTICE: ("注意", AMBER),
    HealthLevel.ERROR: ("异常", RED),
}


def manual_session_ready(base_state: dict[str, Any]) -> bool:
    """MANUAL 会话由模式和状态机确认；非阻断型传感器故障只参与诊断。"""
    return (base_state.get("mode") == 2 and
            base_state.get("robot_state") in (1, 2))

FRAME_ORDER = (
    TELEM_BASE, TELEM_WHEEL, TELEM_IMU, TELEM_TOF,
    TELEM_BATTERY, TELEM_LIFT, TELEM_MOTOR,
)

FRAME_LABELS = {
    TELEM_BASE: "基础状态",
    TELEM_WHEEL: "轮速里程",
    TELEM_IMU: "IMU",
    TELEM_TOF: "五路 ToF",
    TELEM_BATTERY: "电池",
    TELEM_LIFT: "升降杆",
    TELEM_MOTOR: "电机链路",
}

STATE_NAMES = {0: "BOOT", 1: "STANDBY", 2: "ACTIVE", 3: "FAULT", 4: "ESTOP", 5: "DOCKING"}
MODE_NAMES = {0: "STANDBY", 1: "ACTIVE", 2: "MANUAL", 3: "DOCK_ASSIST", 4: "FAULT_RESET", 5: "ESTOP_ASSERT", 6: "ESTOP_RELEASE"}
SOURCE_NAMES = {0: "UI", 1: "ROS", 2: "SAFETY", 3: "SCRIPT", 4: "TEST", 5: "MAINTENANCE", 6: "REMOTE"}
FIELD_NAMES = {
    "stamp_ms": "设备时间", "robot_state": "机器人状态", "mode": "控制模式",
    "source": "控制来源", "motion_allowed": "运动许可", "motion_inhibits": "运动抑制",
    "active_faults": "活动故障", "last_cmd_seq": "末命令序号",
    "last_cmd_age_ms": "命令年龄", "estop_latched": "急停锁存",
    "control_active": "控制有效", "link_status": "链路状态",
    "left_ticks": "左轮计数", "right_ticks": "右轮计数",
    "left_mrpm": "左轮转速", "right_mrpm": "右轮转速",
    "vx_mm_s": "线速度", "wz_mrad_s": "角速度",
    "sample_period_us": "采样周期", "status_flags": "状态位",
    "source_flags": "反馈源位", "qw_q14": "四元数 W", "qx_q14": "四元数 X",
    "qy_q14": "四元数 Y", "qz_q14": "四元数 Z", "gx_mdps": "陀螺 X",
    "gy_mdps": "陀螺 Y", "gz_mdps": "陀螺 Z", "ax_mg": "加速度 X",
    "ay_mg": "加速度 Y", "az_mg": "加速度 Z", "mx_uT10": "磁场 X",
    "my_uT10": "磁场 Y", "mz_uT10": "磁场 Z", "temp_cdeg": "温度",
    "left_side_mm": "左侧 ToF", "left_front_mm": "左前 ToF",
    "front_center_mm": "正前 ToF", "right_front_mm": "右前 ToF",
    "right_side_mm": "右侧 ToF", "valid_mask": "有效位图",
    "blocked_mask": "阻挡位图", "unavailable_mask": "不可用位图",
    "health_mask": "健康位图", "voltage_mv": "电压", "current_ma": "电流",
    "soc_x10": "电量", "battery_state": "电池状态", "battery_flags": "电池标志",
    "actual_action": "实际动作", "requested_action": "请求动作",
    "command_age_ms": "升降命令年龄", "hold_ms": "保持时间",
    "left_target_mrpm": "左轮目标", "right_target_mrpm": "右轮目标",
    "left_measured_mrpm": "左轮反馈", "right_measured_mrpm": "右轮反馈",
    "left_controller_duty": "左 PID 输出", "right_controller_duty": "右 PID 输出",
    "left_accepted_duty": "左接受输出", "right_accepted_duty": "右接受输出",
    "sample_age_ms": "控制快照年龄", "ref_type": "应答命令", "ref_seq": "应答序号",
    "detail": "应答详情", "decode_error": "解析错误",
}

BITMAP_FIELDS = {
    "motion_inhibits", "active_faults", "link_status", "status_flags",
    "source_flags", "valid_mask", "blocked_mask", "unavailable_mask",
    "health_mask", "battery_flags", "flags",
}

TOF_SLOTS = {
    0x01: "左侧", 0x02: "左前", 0x04: "中前",
    0x08: "右前", 0x10: "右侧",
}

BIT_DEFINITIONS: dict[tuple[int, str], dict[int, str]] = {
    (TELEM_BASE, "active_faults"): {
        0x00000001: "命令超时", 0x00000002: "调度故障",
        0x00000004: "控制超时", 0x00000008: "硬件故障",
        0x00000010: "通信故障", 0x00000020: "ToF 传感器故障",
        0x00000040: "IMU 传感器故障", 0x00000080: "急停",
        0x80000000: "内部故障",
    },
    (TELEM_BASE, "motion_inhibits"): {
        0x0001: "前方障碍抑制", 0x0002: "障碍传感器抑制",
    },
    (TELEM_BASE, "link_status"): {
        0x01: "命令接收存活", 0x02: "遥测发送存活",
        0x04: "时间同步有效", 0x08: "IMU 有效",
        0x10: "里程计有效", 0x20: "ToF 有效", 0x40: "电池有效",
    },
    (TELEM_WHEEL, "status_flags"): {
        0x0001: "反馈快照成功", 0x0002: "双轮反馈有效",
        0x0004: "底盘速度换算成功", 0x0008: "反馈时间新鲜",
    },
    (TELEM_WHEEL, "source_flags"): {
        0x0001: "左轮 AB 霍尔", 0x0002: "右轮 AB 霍尔",
        0x0004: "左轮 MT6701", 0x0008: "右轮 MT6701",
        0x0010: "左轮方向反转", 0x0020: "右轮方向反转",
        0x0040: "本地积分位姿有效",
    },
    (TELEM_IMU, "status_flags"): {
        0x0001: "四元数有效", 0x0002: "陀螺仪有效",
        0x0004: "加速度有效", 0x0008: "磁力计有效",
        0x0010: "温度有效", 0x0020: "已校准", 0x0040: "数据新鲜",
    },
    (TELEM_TOF, "valid_mask"): TOF_SLOTS,
    (TELEM_TOF, "blocked_mask"): TOF_SLOTS,
    (TELEM_TOF, "unavailable_mask"): TOF_SLOTS,
    (TELEM_TOF, "health_mask"): TOF_SLOTS,
    (TELEM_TOF, "flags"): {
        0x01: "前方扇区触发", 0x02: "左侧触发",
        0x04: "右侧触发", 0x08: "ToF 导致全局运动抑制",
    },
    (TELEM_BATTERY, "battery_flags"): {
        0x01: "低电量", 0x02: "危急电量", 0x04: "充电通路已使能（非电流确认）",
        0x08: "电池在线", 0x10: "BMS 故障",
        0x20: "充电输入有电（非充电确认）", 0x40: "ADC 采样故障/过期",
        0x80: "电量为电压估算",
    },
    (TELEM_LIFT, "status_flags"): {
        0x01: "服务已初始化", 0x02: "已收到命令",
        0x04: "运行命令新鲜", 0x08: "超时停止",
        0x10: "安全停止", 0x20: "驱动错误", 0x40: "邮箱错误",
    },
    (TELEM_MOTOR, "status_flags"): {
        0x0001: "命令读取成功", 0x0002: "反馈读取成功",
        0x0004: "双轮反馈有效", 0x0008: "控制器计算成功",
        0x0010: "输出层已接受", 0x0020: "运动许可",
        0x0040: "请求滑行停止",
    },
}

BATTERY_STATE_NAMES = {0: "未知", 1: "放电", 2: "充电模式（通路使能）", 3: "电压达标停充（估算）", 4: "故障"}
LIFT_ACTION_NAMES = {0: "STOP", 1: "UP", 2: "DOWN"}


def port_display_name(port_info: Any) -> str:
    """生成 ``COMx · 设备名``，并移除描述中重复的端口后缀。"""
    device = str(port_info.device).strip()
    description = str(getattr(port_info, "description", "") or "").strip()
    if description.casefold() in ("", "n/a", "unknown"):
        description = str(getattr(port_info, "product", "") or "").strip()
    if description.casefold() in ("", "n/a", "unknown"):
        description = str(getattr(port_info, "manufacturer", "") or "").strip()
    if description:
        description = re.sub(
            rf"\s*\({re.escape(device)}\)\s*$", "", description,
            flags=re.IGNORECASE,
        ).strip()
    return f"{device}  ·  {description or '串口设备'}"


def port_sort_key(port_info: Any) -> tuple[str, int, str]:
    """让 COM3 排在 COM26 前，非标准端口名仍保持稳定排序。"""
    device = str(port_info.device).strip()
    match = re.fullmatch(r"([^0-9]*)([0-9]+)", device)
    if match:
        return match.group(1).casefold(), int(match.group(2)), device.casefold()
    return device.casefold(), -1, device.casefold()


def explain_serial_error(port: str, error: BaseException | str,
                         was_connected: bool) -> tuple[str, str]:
    """把 pyserial/Windows 原始异常转换为现场可执行的中文提示。"""
    raw = str(error)
    lowered = raw.casefold()
    access_denied = (
        "permissionerror" in lowered or "winerror 5" in lowered
        or "拒绝访问" in raw or "access is denied" in lowered
    )
    read_handle_failed = any(marker in lowered for marker in (
        "getoverlappedresult", "clearcommerror", "readfile failed",
        "writefile failed",
    ))
    missing_device = any(marker in lowered for marker in (
        "filenotfounderror", "winerror 2", "系统找不到指定的文件",
        "cannot find the file",
    ))

    if was_connected and (read_handle_failed or access_denied or missing_device):
        return (
            "串口连接已断开",
            f"{port} 的 Windows 串口句柄已失效，上位机已停止控制并关闭连接。\n\n"
            "常见原因：USB 转串口被拔插、机器人或转换器供电复位、USB 接触不良，"
            "或者驱动重新枚举了 COM 口。\n\n"
            "请检查 USB 和供电，等待设备管理器中的 COM 口稳定出现后，点击刷新并重新连接。",
        )
    if access_denied:
        return (
            "串口被占用",
            f"无法打开 {port}。该端口可能正被串口助手、IDE 串口监视器或另一个上位机占用。\n\n"
            "请关闭占用串口的程序，再刷新并重新连接。",
        )
    if missing_device:
        return (
            "串口不存在",
            f"系统中已经找不到 {port}。设备可能已拔出或重新分配了 COM 号。\n\n"
            "请检查连接，点击刷新后重新选择串口。",
        )
    return (
        "串口通信失败",
        f"{port} 无法继续通信，上位机已关闭连接。\n\n"
        "请检查串口选择、USB 连接、供电和驱动，然后刷新并重试。",
    )


def format_bitfield(frame_type: int, field: str, value: int) -> str:
    """同时显示位图原值、已知置位含义及未知位。"""
    definitions = BIT_DEFINITIONS.get((frame_type, field))
    width = 8 if field == "active_faults" else (
        4 if field in ("motion_inhibits", "status_flags", "source_flags") else 2)
    raw = f"0x{value:0{width}X}"
    if definitions is None:
        return raw
    known_mask = 0
    active: list[str] = []
    for bit, label in definitions.items():
        known_mask |= bit
        if value & bit:
            active.append(label)
    unknown = value & ~known_mask
    if unknown:
        active.append(f"未知位 0x{unknown:X}")
    return f"{raw} · {' | '.join(active) if active else '无置位'}"


def format_value(field: str, value: Any, frame_type: int) -> str:
    """把协议原始值转换成稳定、无副作用的显示字符串。"""
    if field in BITMAP_FIELDS and isinstance(value, int):
        return format_bitfield(frame_type, field, value)
    if field == "robot_state":
        return f"{value} · {STATE_NAMES.get(value, 'UNKNOWN')}"
    if field == "mode":
        return f"{value} · {MODE_NAMES.get(value, 'UNKNOWN')}"
    if field == "source":
        return f"{value} · {SOURCE_NAMES.get(value, 'UNKNOWN')}"
    if field == "battery_state":
        return f"{value} · {BATTERY_STATE_NAMES.get(value, 'UNKNOWN')}"
    if field in ("actual_action", "requested_action"):
        return f"{value} · {LIFT_ACTION_NAMES.get(value, 'UNKNOWN')}"
    if field in ("motion_allowed", "control_active", "estop_latched"):
        labels = {
            "motion_allowed": ("禁止", "允许"),
            "control_active": ("未激活", "已激活"),
            "estop_latched": ("未锁存", "已锁存"),
        }
        return f"{value} · {labels[field][1 if bool(value) else 0]}"
    if frame_type == TELEM_TOF and field.endswith("_status"):
        return f"{value} · 原始状态 0x{int(value):02X}"
    if field in ("last_cmd_seq", "ref_seq") and isinstance(value, int):
        return f"{value} · 0x{value & 0xFF:02X}"
    if field.endswith("_mrpm"):
        return f"{value} mrpm"
    if field.endswith("_mm") or field == "vx_mm_s":
        return f"{value} mm" if field.endswith("_mm") else f"{value} mm/s"
    if field == "wz_mrad_s":
        return f"{value} mrad/s"
    if field.endswith("_age_ms") or field in ("hold_ms", "stamp_ms"):
        return f"{value} ms"
    if field == "sample_period_us":
        return f"{value} us"
    if field == "voltage_mv":
        return f"{value / 1000:.3f} V"
    if field == "current_ma":
        if value == -32768:
            return "未知（未测量）"
        return f"{value} mA"
    if field == "soc_x10":
        if value == 65535:
            return "未知"
        return f"{value / 10:.1f}%"
    if field == "temp_cdeg":
        if frame_type == TELEM_BATTERY and value == -32768:
            return "未知（未测量）"
        return f"{value / 100:.2f} °C"
    if field == "ref_type" and isinstance(value, int):
        return f"0x{value:02X} · {TYPE_NAMES.get(value, 'UNKNOWN')}"
    if isinstance(value, bytes):
        return value.hex(" ").upper()
    return str(value)


class SerialSession(threading.Thread):
    """唯一持有串口对象的后台线程，串行化读写并向 UI 投递事件。"""

    def __init__(self, port: str, baud: int, events: queue.Queue[tuple[Any, ...]]) -> None:
        super().__init__(name="serial-diagnostic", daemon=True)
        self.port = port
        self.baud = baud
        self.events = events
        self.outgoing: queue.Queue[tuple[bytes, str]] = queue.Queue()
        self.stop_event = threading.Event()
        self.parser = StreamParser()

    def send(self, raw: bytes, description: str) -> None:
        self.outgoing.put((raw, description))

    def close(self) -> None:
        self.stop_event.set()

    def run(self) -> None:
        connection = None
        was_connected = False
        try:
            connection = serial.Serial(
                self.port, self.baud, bytesize=8, parity="N", stopbits=1,
                timeout=0.03, write_timeout=0.25,
            )
            was_connected = True
            self.events.put(("connected", self.port, self.baud))
            while not self.stop_event.is_set():
                self._drain_writes(connection)
                chunk = connection.read(max(connection.in_waiting, 1))
                if chunk:
                    self.events.put(("rx_raw", chunk))
                    for frame in self.parser.feed(chunk):
                        try:
                            decoded = decode_payload(frame)
                        except (ValueError, TypeError) as exc:
                            decoded = {"decode_error": str(exc)}
                        self.events.put(("frame", frame, decoded, time.monotonic()))
                    self.events.put(("stats", self.parser.stats))
            self._drain_writes(connection)
        except Exception as exc:
            title, explanation = explain_serial_error(
                self.port, exc, was_connected)
            self.events.put((
                "serial_error", title, explanation, str(exc), was_connected,
            ))
        finally:
            if connection is not None:
                try:
                    connection.close()
                except Exception:
                    pass
            self.events.put(("disconnected",))

    def _drain_writes(self, connection: Any) -> None:
        while True:
            try:
                raw, description = self.outgoing.get_nowait()
            except queue.Empty:
                return
            connection.write(raw)
            self.events.put(("tx_raw", raw, description))


class DiagnosticApp(ctk.CTk):
    POLL_MS = 30
    VIEW_REFRESH_MS = 100

    def __init__(self) -> None:
        super().__init__()
        self.title(APP_TITLE + " · 电量充电 r3 · 2026-11-17")
        self.geometry("1460x920")
        self.minsize(1180, 760)
        self.configure(fg_color=BG)
        self.protocol("WM_DELETE_WINDOW", self._on_close)

        self.events: queue.Queue[tuple[Any, ...]] = queue.Queue()
        self.session: SerialSession | None = None
        self.latest: dict[int, dict[str, Any]] = {}
        self.received_at: dict[int, float] = {}
        self.last_frames: dict[int, tuple[int, int]] = {}
        self.sequence: int | None = None
        self.pending_commands: dict[int, tuple[int, str]] = {}
        self.manual_ready = False
        # 只允许本次连接中由用户明确完成握手后进入人工控制。即使刚连接时
        # 下位机仍短暂报告 MANUAL，也不能沿用上一客户端留下的运动权限。
        self.manual_activation_pending = False
        self.last_control_failure_report: str | None = None
        self.battery_diagnostic_values: dict[int, int] = {}
        self.tof_diagnostic_values: dict[int, int] = {}
        self.tof_diagnostic_pending = False
        self.tof_diagnostic_timer: str | None = None
        self.battery_diagnostic_pending = False
        self.battery_diagnostic_timer: str | None = None
        self.held_button = 0
        self.held_lift = 0
        self.manual_timer: str | None = None
        self.lift_timer: str | None = None
        self.closing = False
        self.serial_failure_active = False
        self.log_buffer: deque[str] = deque()
        self.port_devices: dict[str, str] = {}
        self.last_view_refresh = 0.0
        self._stats_signature: tuple[int, ...] | None = None

        self._configure_ttk()
        self._build_layout()
        self._refresh_ports()
        self.after(self.POLL_MS, self._poll_events)

    def _configure_ttk(self) -> None:
        style = ttk.Style(self)
        style.theme_use("clam")
        style.configure(
            "Diagnostic.Treeview", background=PANEL, fieldbackground=PANEL,
            foreground=TEXT, rowheight=50, borderwidth=0, relief="flat",
            font=("Microsoft YaHei UI", 13),
        )
        style.configure(
            "Diagnostic.Treeview.Heading", background=PANEL_2, foreground=MUTED,
            relief="flat", font=("Microsoft YaHei UI", 13, "bold"), padding=(8, 12),
        )
        style.map("Diagnostic.Treeview", background=[("selected", "#244E82")])
        style.map("Diagnostic.Treeview.Heading", background=[("active", PANEL_2)])

    def _build_layout(self) -> None:
        self.grid_columnconfigure(1, weight=1)
        self.grid_rowconfigure(0, weight=1)
        self._build_sidebar()

        content = ctk.CTkFrame(self, fg_color="transparent")
        content.grid(row=0, column=1, sticky="nsew", padx=(0, 18), pady=18)
        content.grid_columnconfigure(0, weight=1)
        content.grid_rowconfigure(2, weight=1)

        header = ctk.CTkFrame(content, fg_color="transparent")
        header.grid(row=0, column=0, sticky="ew", pady=(0, 12))
        header.grid_columnconfigure(0, weight=1)
        ctk.CTkLabel(header, text="实时诊断台", font=("Microsoft YaHei UI", 26, "bold"), text_color=TEXT).grid(row=0, column=0, sticky="w")
        self.connection_badge = ctk.CTkLabel(header, text="● 未连接", text_color=MUTED, fg_color=PANEL, corner_radius=14, padx=14, pady=7)
        self.connection_badge.grid(row=0, column=1, sticky="e")

        self.cards = ctk.CTkFrame(content, fg_color="transparent")
        self.cards.grid(row=1, column=0, sticky="ew", pady=(0, 12))
        for column in range(len(FRAME_ORDER)):
            self.cards.grid_columnconfigure(column, weight=1, uniform="cards")
        self.card_widgets: dict[int, tuple[ctk.CTkLabel, ctk.CTkLabel, ctk.CTkFrame]] = {}
        for column, frame_type in enumerate(FRAME_ORDER):
            card = ctk.CTkFrame(self.cards, fg_color=PANEL, border_color=BORDER, border_width=1, corner_radius=12)
            card.grid(row=0, column=column, sticky="ew", padx=(0, 8 if column < len(FRAME_ORDER) - 1 else 0))
            name = ctk.CTkLabel(card, text=f"0x{frame_type:02X} {FRAME_LABELS[frame_type]}", text_color=MUTED, font=("Microsoft YaHei UI", 13))
            name.pack(anchor="w", padx=12, pady=(10, 2))
            status = ctk.CTkLabel(card, text="等待", text_color=MUTED, font=("Microsoft YaHei UI", 17, "bold"))
            status.pack(anchor="w", padx=12)
            age = ctk.CTkLabel(card, text="尚未收到", text_color=MUTED, font=("Consolas", 12))
            age.pack(anchor="w", padx=12, pady=(1, 10))
            self.card_widgets[frame_type] = (status, age, card)

        self.tabs = ctk.CTkTabview(content, fg_color=PANEL, segmented_button_fg_color=PANEL_2, segmented_button_selected_color=BLUE, corner_radius=12)
        self.tabs.grid(row=2, column=0, sticky="nsew")
        for tab_name in ("结构化遥测", "安全控制", "原始报文"):
            self.tabs.add(tab_name)
        self._build_telemetry_tab(self.tabs.tab("结构化遥测"))
        self._build_control_tab(self.tabs.tab("安全控制"))
        self._build_raw_tab(self.tabs.tab("原始报文"))

    def _build_sidebar(self) -> None:
        sidebar = ctk.CTkFrame(self, width=330, corner_radius=0, fg_color=PANEL)
        sidebar.grid(row=0, column=0, sticky="nsew", padx=(0, 18))
        sidebar.grid_propagate(False)
        sidebar.grid_columnconfigure(0, weight=1)

        ctk.CTkLabel(sidebar, text="JINGFANG", font=("Segoe UI", 13, "bold"), text_color=BLUE).grid(row=0, column=0, sticky="w", padx=22, pady=(26, 0))
        ctk.CTkLabel(sidebar, text="机器人诊断", font=("Microsoft YaHei UI", 22, "bold"), text_color=TEXT).grid(row=1, column=0, sticky="w", padx=22, pady=(0, 24))

        ctk.CTkLabel(sidebar, text="串口", text_color=MUTED).grid(row=2, column=0, sticky="w", padx=22)
        port_line = ctk.CTkFrame(sidebar, fg_color="transparent")
        port_line.grid(row=3, column=0, sticky="ew", padx=18, pady=(5, 10))
        port_line.grid_columnconfigure(0, weight=1)
        self.port_box = ctk.CTkComboBox(port_line, values=["未发现串口"], height=38, fg_color=PANEL_2, border_color=BORDER, button_color=BLUE)
        self.port_box.grid(row=0, column=0, sticky="ew", padx=(0, 6))
        ctk.CTkButton(port_line, text="↻", width=38, height=38, fg_color=PANEL_2, hover_color=BORDER, command=self._refresh_ports).grid(row=0, column=1)

        ctk.CTkLabel(sidebar, text="波特率", text_color=MUTED).grid(row=4, column=0, sticky="w", padx=22)
        self.baud_box = ctk.CTkComboBox(sidebar, values=["115200", "460800", "921600"], height=38, fg_color=PANEL_2, border_color=BORDER, button_color=BLUE)
        self.baud_box.set(str(DEFAULT_BAUD))
        self.baud_box.grid(row=5, column=0, sticky="ew", padx=18, pady=(5, 14))

        self.connect_button = ctk.CTkButton(sidebar, text="连接设备", height=42, fg_color=BLUE, hover_color="#2468C4", command=self._toggle_connection)
        self.connect_button.grid(row=6, column=0, sticky="ew", padx=18)

        self.tof_diagnostic_button = ctk.CTkButton(
            sidebar, text="读取并复制ToF诊断", height=42,
            command=self._read_tof_diagnostics, fg_color=BLUE, hover_color="#2468C4")
        self.tof_diagnostic_button.grid(row=7, column=0, sticky="ew", padx=18, pady=(10, 0))

        ctk.CTkFrame(sidebar, height=1, fg_color=BORDER).grid(row=8, column=0, sticky="ew", padx=18, pady=22)
        ctk.CTkLabel(sidebar, text="链路统计", text_color=TEXT, font=("Microsoft YaHei UI", 13, "bold")).grid(row=9, column=0, sticky="w", padx=22)
        self.stats_label = ctk.CTkLabel(sidebar, text="有效帧       0\nCRC 错误      0\n长度错误      0\n版本错误      0\n序号空洞      0\n丢弃字节      0", justify="left", anchor="w", text_color=MUTED, font=("Consolas", 14))
        self.stats_label.grid(row=10, column=0, sticky="ew", padx=22, pady=(8, 0))

        self.seq_label = ctk.CTkLabel(sidebar, text="控制序号：等待 0x80 同步", justify="left", text_color=AMBER, wraplength=282)
        self.seq_label.grid(row=11, column=0, sticky="sw", padx=22, pady=(28, 8))
        ctk.CTkButton(sidebar, text="复制遥控诊断", height=38,
                      command=self._copy_control_diagnosis, fg_color=PANEL_2,
                      hover_color=BORDER).grid(row=12, column=0, sticky="ew", padx=18, pady=(0, 10))
        ctk.CTkButton(sidebar, text="读取并复制电量诊断", height=38,
                      command=self._read_battery_diagnostics, fg_color=PANEL_2,
                      hover_color=BORDER).grid(row=13, column=0, sticky="ew", padx=18, pady=(0, 10))
        ctk.CTkLabel(sidebar, text="921600 · 8N1 · 无流控\n所有命令共享全局 SEQ", justify="left", text_color=MUTED, font=("Microsoft YaHei UI", 11)).grid(row=14, column=0, sticky="sw", padx=22, pady=(0, 24))
        sidebar.grid_rowconfigure(11, weight=1)

    def _build_telemetry_tab(self, tab: ctk.CTkFrame) -> None:
        tab.grid_columnconfigure(0, weight=1)
        tab.grid_rowconfigure(1, weight=1)
        top = ctk.CTkFrame(tab, fg_color="transparent")
        top.grid(row=0, column=0, sticky="ew", padx=8, pady=(8, 6))
        top.grid_columnconfigure(1, weight=1)
        ctk.CTkLabel(top, text="字段级诊断", text_color=TEXT, font=("Microsoft YaHei UI", 15, "bold")).grid(row=0, column=0, sticky="w")
        self.overall_label = ctk.CTkLabel(top, text="等待遥测", text_color=MUTED)
        self.overall_label.grid(row=0, column=1, sticky="e")

        table_frame = ctk.CTkFrame(tab, fg_color=PANEL, corner_radius=0)
        table_frame.grid(row=1, column=0, sticky="nsew", padx=8, pady=(0, 8))
        table_frame.grid_columnconfigure(0, weight=1)
        table_frame.grid_rowconfigure(0, weight=1)
        columns = ("field", "value", "health", "detail")
        self.telemetry_tree = ttk.Treeview(table_frame, columns=columns, show="tree headings", style="Diagnostic.Treeview")
        self.telemetry_tree.heading("#0", text="TYPE / 数据类")
        self.telemetry_tree.column("#0", width=260, minwidth=220, stretch=False)
        headings = {"field": "字段", "value": "当前值 / 位解析", "health": "诊断", "detail": "判断依据"}
        widths = {"field": 170, "value": 420, "health": 90, "detail": 340}
        for key in columns:
            self.telemetry_tree.heading(key, text=headings[key])
            self.telemetry_tree.column(key, width=widths[key], minwidth=80, stretch=key == "detail")
        self.telemetry_tree.tag_configure("normal", foreground=TEXT)
        self.telemetry_tree.tag_configure("notice", foreground=AMBER)
        self.telemetry_tree.tag_configure("error", foreground="#FF7777")
        self.telemetry_tree.tag_configure("waiting", foreground=MUTED)
        group_font = ("Microsoft YaHei UI", 13, "bold")
        self.telemetry_tree.tag_configure("group_normal", foreground=GREEN, background=PANEL_2, font=group_font)
        self.telemetry_tree.tag_configure("group_notice", foreground=AMBER, background=PANEL_2, font=group_font)
        self.telemetry_tree.tag_configure("group_error", foreground="#FF7777", background=PANEL_2, font=group_font)
        self.telemetry_tree.tag_configure("group_waiting", foreground=MUTED, background=PANEL_2, font=group_font)
        vertical = ttk.Scrollbar(table_frame, orient="vertical", command=self.telemetry_tree.yview)
        horizontal = ttk.Scrollbar(table_frame, orient="horizontal", command=self.telemetry_tree.xview)
        self.telemetry_tree.configure(yscrollcommand=vertical.set, xscrollcommand=horizontal.set)
        self.telemetry_tree.grid(row=0, column=0, sticky="nsew")
        vertical.grid(row=0, column=1, sticky="ns")
        horizontal.grid(row=1, column=0, sticky="ew")

    def _build_control_tab(self, tab: ctk.CTkFrame) -> None:
        tab.grid_columnconfigure((0, 1), weight=1, uniform="control")
        tab.grid_rowconfigure(0, weight=1)
        manual = self._panel(tab, "底盘手动控制", 0, 0)
        ctk.CTkLabel(manual, text="首次按方向键自动进入 MANUAL；按住时以 20 Hz 发送，松手只发送一次零速。", text_color=MUTED, wraplength=470, justify="left").grid(row=1, column=0, columnspan=3, sticky="w", padx=18, pady=(0, 12))
        self.manual_status = ctk.CTkLabel(manual, text="先连接并同步控制序号", text_color=AMBER,
                                         wraplength=450, justify="left")
        self.manual_status.grid(row=2, column=0, columnspan=3, pady=(0, 10))
        self.enter_manual_button = ctk.CTkButton(manual, text="零速握手并进入 MANUAL", command=self._enter_manual, fg_color=BLUE)
        self.enter_manual_button.grid(row=3, column=0, columnspan=3, sticky="ew", padx=18, pady=(0, 14))
        direction_specs = (("↑", 0x01, 4, 1), ("←", 0x04, 5, 0), ("停止", 0, 5, 1), ("→", 0x08, 5, 2), ("↓", 0x02, 6, 1))
        for text, bit, row, column in direction_specs:
            button = ctk.CTkButton(manual, text=text, height=46, width=90, fg_color=RED if bit == 0 else PANEL_2, hover_color="#314665")
            button.grid(row=row, column=column, padx=5, pady=5)
            if bit:
                button.bind("<ButtonPress-1>", lambda _event, value=bit: self._start_manual(value))
                button.bind("<ButtonRelease-1>", lambda _event: self._stop_manual())
            else:
                button.configure(command=self._stop_manual)
        self.manual_scale = tk.IntVar(value=300)
        self.manual_scale_label = ctk.CTkLabel(manual, text="连续速度比例：30%", text_color=MUTED)
        self.manual_scale_label.grid(row=7, column=0, columnspan=3, pady=(15, 5))
        ctk.CTkSlider(
            manual, from_=50, to=1000, number_of_steps=95,
            variable=self.manual_scale,
            command=lambda value: self.manual_scale_label.configure(
                text=f"连续速度比例：{round(value / 10):.0f}%"),
        ).grid(row=8, column=0, columnspan=3, sticky="ew", padx=18)
        ctk.CTkButton(manual, text="停止并回到 STANDBY", command=self._standby, fg_color=PANEL_2, hover_color=BORDER).grid(row=9, column=0, columnspan=3, sticky="ew", padx=18, pady=18)
        manual.grid_columnconfigure((0, 1, 2), weight=1)

        auxiliary = self._panel(tab, "诊断命令", 0, 1)
        ctk.CTkLabel(auxiliary, text="Twist 单帧诊断", text_color=TEXT, font=("Microsoft YaHei UI", 13, "bold")).grid(row=1, column=0, columnspan=2, sticky="w", padx=18)
        self.vx_entry = self._entry_row(auxiliary, "vx (mm/s)", "0", 2)
        self.wz_entry = self._entry_row(auxiliary, "wz (mrad/s)", "0", 3)
        ctk.CTkButton(auxiliary, text="发送单帧 Twist", fg_color=BLUE, command=self._send_twist).grid(row=4, column=0, columnspan=2, sticky="ew", padx=18, pady=(8, 18))

        ctk.CTkFrame(auxiliary, height=1, fg_color=BORDER).grid(row=5, column=0, columnspan=2, sticky="ew", padx=18)
        ctk.CTkLabel(auxiliary, text="升降杆（按住运行）", text_color=TEXT, font=("Microsoft YaHei UI", 13, "bold")).grid(row=6, column=0, columnspan=2, sticky="w", padx=18, pady=(18, 8))
        for column, (text, action) in enumerate((("上升", 1), ("下降", 2))):
            button = ctk.CTkButton(auxiliary, text=text, height=42, fg_color=PANEL_2, hover_color=BORDER)
            button.grid(row=7, column=column, sticky="ew", padx=(18 if column == 0 else 5, 5 if column == 0 else 18))
            button.bind("<ButtonPress-1>", lambda _event, value=action: self._start_lift(value))
            button.bind("<ButtonRelease-1>", lambda _event: self._stop_lift())

        ctk.CTkFrame(auxiliary, height=1, fg_color=BORDER).grid(row=8, column=0, columnspan=2, sticky="ew", padx=18, pady=(20, 0))
        ctk.CTkLabel(auxiliary, text="安全状态", text_color=TEXT, font=("Microsoft YaHei UI", 13, "bold")).grid(row=9, column=0, columnspan=2, sticky="w", padx=18, pady=(18, 8))
        ctk.CTkButton(auxiliary, text="急停", height=44, fg_color=RED, hover_color="#C43D3D", command=lambda: self._send_estop(True)).grid(row=10, column=0, sticky="ew", padx=(18, 5), pady=(0, 18))
        ctk.CTkButton(auxiliary, text="解除急停", height=44, fg_color=PANEL_2, hover_color=BORDER, command=lambda: self._send_estop(False)).grid(row=10, column=1, sticky="ew", padx=(5, 18), pady=(0, 18))
        auxiliary.grid_columnconfigure((0, 1), weight=1)

    def _panel(self, parent: Any, title: str, row: int, column: int) -> ctk.CTkFrame:
        panel = ctk.CTkFrame(parent, fg_color=PANEL_2, border_color=BORDER, border_width=1, corner_radius=12)
        panel.grid(row=row, column=column, sticky="nsew", padx=(8 if column == 0 else 6, 6 if column == 0 else 8), pady=8)
        ctk.CTkLabel(panel, text=title, text_color=TEXT, font=("Microsoft YaHei UI", 17, "bold")).grid(row=0, column=0, columnspan=3, sticky="w", padx=18, pady=(18, 8))
        return panel

    def _entry_row(self, parent: Any, label: str, default: str, row: int) -> ctk.CTkEntry:
        ctk.CTkLabel(parent, text=label, text_color=MUTED).grid(row=row, column=0, sticky="w", padx=18, pady=5)
        entry = ctk.CTkEntry(parent, fg_color=PANEL, border_color=BORDER)
        entry.insert(0, default)
        entry.grid(row=row, column=1, sticky="ew", padx=(5, 18), pady=5)
        return entry

    def _build_raw_tab(self, tab: ctk.CTkFrame) -> None:
        tab.grid_columnconfigure(0, weight=1)
        tab.grid_rowconfigure(1, weight=1)
        toolbar = ctk.CTkFrame(tab, fg_color="transparent")
        toolbar.grid(row=0, column=0, sticky="ew", padx=8, pady=8)
        toolbar.grid_columnconfigure(0, weight=1)
        ctk.CTkLabel(toolbar, text="收发与事件日志", text_color=TEXT, font=("Microsoft YaHei UI", 15, "bold")).grid(row=0, column=0, sticky="w")
        ctk.CTkButton(toolbar, text="清空", width=80, height=30, fg_color=PANEL_2, command=self._clear_log).grid(row=0, column=1)
        self.raw_text = ctk.CTkTextbox(tab, fg_color="#090F1C", text_color="#C9D5E8", font=("Consolas", 13), border_color=BORDER, border_width=1, corner_radius=8, wrap="none")
        self.raw_text.grid(row=1, column=0, sticky="nsew", padx=8, pady=(0, 8))
        self.raw_text.configure(state="disabled")

    def _refresh_ports(self) -> None:
        if list_ports is None:
            return
        current_label = self.port_box.get() if hasattr(self, "port_box") else ""
        current_device = self.port_devices.get(
            current_label, current_label.split("·", 1)[0].strip())
        port_infos = sorted(list_ports.comports(), key=port_sort_key)
        self.port_devices = {
            port_display_name(item): item.device for item in port_infos
        }
        values = list(self.port_devices) or ["未发现串口"]
        self.port_box.configure(values=values)
        selected = next(
            (label for label, device in self.port_devices.items()
             if device.casefold() == current_device.casefold()),
            values[0],
        )
        self.port_box.set(selected)

    def _toggle_connection(self) -> None:
        if self.session is not None:
            self._safe_stop_then_disconnect()
            return
        if serial is None:
            messagebox.showerror("缺少依赖", "未安装 pyserial。请运行“启动串口诊断工具.bat”。")
            return
        port_label = self.port_box.get().strip()
        port = self.port_devices.get(
            port_label, port_label.split("·", 1)[0].strip())
        if not port or port_label == "未发现串口":
            messagebox.showwarning("未选择串口", "请连接设备并刷新串口列表。")
            return
        try:
            baud = int(self.baud_box.get())
            if baud <= 0:
                raise ValueError
        except ValueError:
            messagebox.showwarning("波特率无效", "波特率必须是正整数。")
            return
        self.latest.clear()
        self._cancel_tof_diagnostics()
        self.received_at.clear()
        self.last_frames.clear()
        self.sequence = None
        self.pending_commands.clear()
        self.manual_ready = False
        self.manual_activation_pending = False
        self.serial_failure_active = False
        self.session = SerialSession(port, baud, self.events)
        self.session.start()
        self.connect_button.configure(text="正在连接…", state="disabled")
        self.connection_badge.configure(text="● 正在连接", text_color=AMBER)
        self._append_log(f"INFO  正在打开 {port} @ {baud}")

    def _safe_stop_then_disconnect(self) -> None:
        self._cancel_repeaters(send_stop=True)
        if self.sequence is not None and self.session is not None:
            self._send_command(CMD_LIFT, pack_lift(0), FLAG_ACK_REQ, "断开前升降停止")
            self._send_command(CMD_MODE, pack_mode(0), FLAG_ACK_REQ, "断开前 STANDBY")
        self.connect_button.configure(text="正在断开…", state="disabled")
        self.after(100, self._close_session)

    def _close_session(self) -> None:
        self._cancel_tof_diagnostics()
        if self.session is not None:
            self.session.close()

    def _poll_events(self) -> None:
        try:
            while True:
                self._handle_event(self.events.get_nowait())
        except queue.Empty:
            pass
        now = time.monotonic()
        if now - self.last_view_refresh >= self.VIEW_REFRESH_MS / 1000:
            self._refresh_diagnostics(now)
            self._flush_log()
            self.last_view_refresh = now
        if not self.closing:
            self.after(self.POLL_MS, self._poll_events)

    def _handle_event(self, event: tuple[Any, ...]) -> None:
        kind = event[0]
        if kind == "connected":
            self.serial_failure_active = False
            self.connect_button.configure(text="断开连接", state="normal", fg_color=PANEL_2)
            self.connection_badge.configure(text=f"● 已连接 {event[1]}", text_color=GREEN)
            self._append_log(f"INFO  已连接 {event[1]} @ {event[2]}")
        elif kind == "disconnected":
            self._cancel_tof_diagnostics()
            self.session = None
            self.sequence = None
            self.manual_ready = False
            self.manual_activation_pending = False
            self._cancel_repeaters(send_stop=False)
            if not self.closing:
                self.connect_button.configure(
                    text="重新连接" if self.serial_failure_active else "连接设备",
                    state="normal", fg_color=BLUE,
                )
                if self.serial_failure_active:
                    self.connection_badge.configure(text="● 异常断开", text_color=RED)
                    self.after(250, self._refresh_ports)
                else:
                    self.connection_badge.configure(text="● 未连接", text_color=MUTED)
                self.seq_label.configure(text="控制序号：等待 0x80 同步", text_color=AMBER)
                self.manual_status.configure(text="先连接并同步控制序号", text_color=AMBER)
                self._append_log(
                    "WARN  串口因异常关闭" if self.serial_failure_active
                    else "INFO  串口已关闭")
            else:
                self.destroy()
        elif kind == "serial_error":
            self.serial_failure_active = True
            title, explanation, raw_error = event[1], event[2], event[3]
            self.manual_ready = False
            self.manual_activation_pending = False
            self._cancel_repeaters(send_stop=False)
            self.connection_badge.configure(text="● 连接中断", text_color=RED)
            self.manual_status.configure(text="串口中断，周期控制已停止", text_color=RED)
            self._append_log(f"ERROR {title}：{raw_error}")
            if not self.closing:
                messagebox.showerror(title, explanation)
        elif kind == "rx_raw":
            self._append_log("RX    " + event[1].hex(" ").upper())
        elif kind == "tx_raw":
            self._append_log(f"TX    {event[2]} | " + event[1].hex(" ").upper())
        elif kind == "stats":
            stats = event[1]
            signature = (stats.valid_frames, stats.crc_errors, stats.length_errors, stats.version_errors, stats.sequence_gaps, stats.discarded_bytes)
            if signature != self._stats_signature:
                self._stats_signature = signature
                self.stats_label.configure(text=(
                    f"有效帧  {stats.valid_frames:7d}\nCRC 错误 {stats.crc_errors:7d}\n"
                    f"长度错误 {stats.length_errors:7d}\n版本错误 {stats.version_errors:7d}\n"
                    f"序号空洞 {stats.sequence_gaps:7d}\n丢弃字节 {stats.discarded_bytes:7d}"
                ))
        elif kind == "frame":
            frame, decoded, received = event[1], event[2], event[3]
            self.latest[frame.type] = decoded
            self.received_at[frame.type] = received
            self.last_frames[frame.type] = (frame.sequence, frame.flags)
            if frame.type == PARAM_VALUE and self.tof_diagnostic_pending:
                param_id = int(decoded.get("param_id", -1))
                if param_id in TOF_DIAGNOSTIC_PARAMS and decoded.get("value_type") == 4:
                    self.tof_diagnostic_values[param_id] = int(decoded["value_raw"])
                    if len(self.tof_diagnostic_values) == len(TOF_DIAGNOSTIC_PARAMS):
                        self._finish_tof_diagnostics()
            if frame.type == PARAM_VALUE and self.battery_diagnostic_pending:
                param_id = int(decoded.get("param_id", -1))
                if param_id in BATTERY_DIAGNOSTIC_PARAMS and decoded.get("value_type") == BATTERY_DIAGNOSTIC_TYPES[param_id]:
                    self.battery_diagnostic_values[param_id] = int(decoded["value_raw"])
                    if len(self.battery_diagnostic_values) == len(BATTERY_DIAGNOSTIC_PARAMS):
                        self._finish_battery_diagnostics()
            if frame.type == TELEM_BASE and self.sequence is None and "last_cmd_seq" in decoded:
                self.sequence = (int(decoded.get("last_cmd_seq", 0)) + 1) & 0xFF
                self.seq_label.configure(text=f"控制序号：已同步，下一个 0x{self.sequence:02X}", text_color=GREEN)
                self.manual_status.configure(text="序号已同步，可执行零速握手", text_color=GREEN)
                self._append_log(f"INFO  从 0x80 同步下行 SEQ，下一个为 0x{self.sequence:02X}")
            if frame.type in (ACK, NACK):
                self._handle_response(frame.type, decoded)
            elif frame.type == TELEM_BASE:
                if ((self.manual_activation_pending or self.manual_ready)
                        and manual_session_ready(decoded)):
                    self._set_manual_ready(True)
                    self.manual_activation_pending = False
                    status = "方向控制发送中" if self.held_button else "MANUAL 已就绪，当前零速待命"
                    self.manual_status.configure(text=status, text_color=GREEN)
                elif not manual_session_ready(decoded):
                    self._set_manual_ready(False)

    def _handle_response(self, frame_type: int, data: dict[str, Any]) -> None:
        ref_seq = int(data.get("ref_seq", -1))
        ref_type = int(data.get("ref_type", -1))
        pending = self.pending_commands.pop(ref_seq, None)
        description = pending[1] if pending else TYPE_NAMES.get(ref_type, f"0x{ref_type:02X}")
        if frame_type == NACK or int(data.get("status", 0)) != 0:
            if ref_type in (CMD_MANUAL, CMD_MODE, CMD_TWIST):
                # 在发送停机帧前冻结现场，避免后续遥测/复位覆盖拒绝时的证据。
                self.last_control_failure_report = (
                    f"拒绝应答：{data!r}\n" + control_report(
                        self.latest, self.received_at, time.monotonic(), self.sequence))
                self._set_manual_ready(False)
                self.manual_activation_pending = False
                self._send_manual_neutral()
            self._append_log(f"ERROR {description} 被拒绝：status={data.get('status')} detail=0x{int(data.get('detail', 0)):08X}")
            if ref_type in (CMD_MANUAL, CMD_MODE, CMD_TWIST):
                stamp = self.received_at.get(TELEM_BASE)
                age = None if stamp is None else time.monotonic() - stamp
                reason = control_reason(self.latest.get(TELEM_BASE), age)
                self.manual_status.configure(text=reason + "\n点击左侧“复制遥控诊断”保留现场。", text_color=RED)
                self._append_log("DIAG  " + self.last_control_failure_report)
        else:
            self._append_log(f"INFO  {description} ACK，SEQ=0x{ref_seq:02X}")
            if (ref_type == CMD_MODE and pending and "MANUAL" in pending[1]
                    and self.manual_activation_pending):
                self._set_manual_ready(True)
                self.manual_activation_pending = False
                self.manual_status.configure(text="MANUAL 已确认，当前零速待命", text_color=GREEN)

    def _cancel_tof_diagnostics(self) -> None:
        self.tof_diagnostic_pending = False
        self.tof_diagnostic_values.clear()
        if self.tof_diagnostic_timer is not None:
            self.after_cancel(self.tof_diagnostic_timer)
            self.tof_diagnostic_timer = None

    def _read_tof_diagnostics(self) -> None:
        if self.tof_diagnostic_pending:
            return
        if self.session is None or self.sequence is None:
            messagebox.showwarning("尚未就绪", "请连接设备，等待基础状态完成序号同步。")
            return
        self.tof_diagnostic_values.clear()
        self.tof_diagnostic_pending = True
        for param_id, name in TOF_DIAGNOSTIC_PARAMS.items():
            self._send_command(CMD_PARAM_GET, struct.pack("<HBB", param_id, 4, 0),
                               0, "读取ToF诊断：" + name)
        self.tof_diagnostic_timer = self.after(1500, self._finish_tof_diagnostics)

    def _finish_tof_diagnostics(self) -> None:
        if not self.tof_diagnostic_pending:
            return
        self.tof_diagnostic_pending = False
        if self.tof_diagnostic_timer is not None:
            self.after_cancel(self.tof_diagnostic_timer)
            self.tof_diagnostic_timer = None
        report = tof_report(self.tof_diagnostic_values, self.latest.get(TELEM_TOF))
        self.clipboard_clear()
        self.clipboard_append(report)
        self._append_log("DIAG  " + report)
        self._append_log("INFO  ToF诊断已复制，所有查询均为只读")

    def _read_battery_diagnostics(self) -> None:
        if self.battery_diagnostic_pending:
            return
        if self.session is None or self.sequence is None:
            messagebox.showwarning("尚未就绪", "请连接设备，等待基础状态完成序号同步。")
            return
        self.battery_diagnostic_values.clear()
        self.battery_diagnostic_pending = True
        # PARAM_GET 成功直接返回 PARAM_VALUE；不建立等待 ACK 的命令项。
        for param_id, name in BATTERY_DIAGNOSTIC_PARAMS.items():
            self._send_command(CMD_PARAM_GET, struct.pack("<HBB", param_id, BATTERY_DIAGNOSTIC_TYPES[param_id], 0),
                               0, "读取电量诊断：" + name)
        self.battery_diagnostic_timer = self.after(1500, self._finish_battery_diagnostics)

    def _finish_battery_diagnostics(self) -> None:
        if not self.battery_diagnostic_pending:
            return
        self.battery_diagnostic_pending = False
        if self.battery_diagnostic_timer is not None:
            self.after_cancel(self.battery_diagnostic_timer)
            self.battery_diagnostic_timer = None
        report = battery_report(self.battery_diagnostic_values, self.latest.get(TELEM_BATTERY))
        self.clipboard_clear()
        self.clipboard_append(report)
        self._append_log("DIAG  " + report)
        self._append_log("INFO  电量诊断已复制，可直接粘贴；所有查询均为只读")

    def _copy_control_diagnosis(self) -> None:
        report = control_report(self.latest, self.received_at, time.monotonic(), self.sequence)
        if self.last_control_failure_report:
            report = ("最近一次拒绝时的现场（可能早于本次连接）：\n" +
                      self.last_control_failure_report + "\n\n当前现场：\n" + report)
        self.clipboard_clear()
        self.clipboard_append(report)
        self._append_log("INFO  遥控诊断已复制，可直接粘贴；复制操作未发送命令或清除故障")

    def _next_sequence(self) -> int:
        if self.sequence is None:
            raise RuntimeError("尚未从基础遥测同步命令序号")
        value = self.sequence
        self.sequence = (self.sequence + 1) & 0xFF
        self.seq_label.configure(text=f"控制序号：已同步，下一个 0x{self.sequence:02X}", text_color=GREEN)
        return value

    def _send_command(self, frame_type: int, payload: bytes, flags: int, description: str) -> bool:
        if self.session is None or self.sequence is None:
            self._append_log(f"WARN  未发送 {description}：串口未连接或 SEQ 未同步")
            return False
        sequence = self._next_sequence()
        raw = encode_frame(frame_type, sequence, payload, flags)
        if flags & FLAG_ACK_REQ:
            self.pending_commands[sequence] = (frame_type, description)
        self.session.send(raw, f"{description} SEQ=0x{sequence:02X}")
        return True

    def _enter_manual(self, requested_button: int = 0) -> bool:
        self._set_manual_ready(False)
        self.manual_activation_pending = False
        if not self._send_command(CMD_MANUAL, pack_manual(0, 0, 700, 150), FLAG_ACK_REQ, "MANUAL 零速握手"):
            messagebox.showwarning("尚未就绪", "请先连接，并等待基础状态 0x80 完成序号同步。")
            return False
        if not self._send_command(CMD_MODE, pack_mode(2), FLAG_ACK_REQ, "切换 MANUAL"):
            return False
        self.held_button = requested_button
        self.manual_activation_pending = True
        status = "正在自动进入 MANUAL，确认后开始控制" if requested_button else "等待 MANUAL 确认"
        self.manual_status.configure(text=status, text_color=AMBER)
        return True

    def _manual_scale_value(self) -> int:
        return max(0, min(1000, int(self.manual_scale.get())))

    def _start_manual(self, button: int) -> None:
        if not self.manual_ready:
            if self.manual_activation_pending:
                self.held_button = button
                self.manual_status.configure(text="正在等待 MANUAL 确认", text_color=AMBER)
            else:
                self._enter_manual(requested_button=button)
            return
        self.held_button = button
        self._cancel_manual_timer()
        self._manual_tick()

    def _manual_tick(self) -> None:
        self.manual_timer = None
        if not self.manual_ready or not self.held_button:
            return
        button = self.held_button
        sent = self._send_command(
            CMD_MANUAL,
            pack_manual(0, 0, self._manual_scale_value(), 150, buttons=button),
            0,
            "手动方向",
        )
        if sent and self.manual_ready and self.held_button:
            self.manual_timer = self.after(50, self._manual_tick)

    def _stop_manual(self) -> None:
        self.held_button = 0
        self._cancel_manual_timer()
        self._send_manual_neutral()
        if self.manual_ready:
            self.manual_status.configure(text="MANUAL 已就绪，当前零速待命", text_color=GREEN)

    def _send_manual_neutral(self) -> bool:
        return self._send_command(
            CMD_MANUAL, pack_manual(0, 0, 700, 150), 0, "手动零速")

    def _cancel_manual_timer(self) -> None:
        if self.manual_timer is not None:
            self.after_cancel(self.manual_timer)
            self.manual_timer = None

    def _set_manual_ready(self, ready: bool) -> None:
        """提交 MANUAL 会话状态；周期发送器只由按键按下事件启动。"""
        self.manual_ready = ready
        if not ready:
            self.held_button = 0
            self._cancel_manual_timer()
        elif self.held_button and self.manual_timer is None:
            self._manual_tick()

    def _standby(self) -> None:
        self._stop_manual()
        self._set_manual_ready(False)
        self.manual_activation_pending = False
        self.after(120, lambda: self._send_command(CMD_MODE, pack_mode(0), FLAG_ACK_REQ, "切换 STANDBY"))
        self.manual_status.configure(text="正在停止并切回 STANDBY", text_color=AMBER)

    def _send_twist(self) -> None:
        try:
            vx = int(self.vx_entry.get())
            wz = int(self.wz_entry.get())
            if not -32768 <= vx <= 32767 or not -32768 <= wz <= 32767:
                raise ValueError
        except ValueError:
            messagebox.showwarning("输入无效", "vx 与 wz 必须是 -32768..32767 的整数。")
            return
        if not self._send_command(CMD_TWIST, pack_twist(vx, wz), FLAG_ACK_REQ, "Twist 单帧"):
            messagebox.showwarning("尚未就绪", "请先连接并等待 0x80 同步控制序号。")

    def _start_lift(self, action: int) -> None:
        if self.session is None or self.sequence is None:
            return
        self.held_lift = action
        self._lift_tick()

    def _lift_tick(self) -> None:
        self.lift_timer = None
        if not self.held_lift:
            return
        self._send_command(CMD_LIFT, pack_lift(self.held_lift), 0, "升降运行")
        self.lift_timer = self.after(100, self._lift_tick)

    def _stop_lift(self) -> None:
        self.held_lift = 0
        if self.lift_timer is not None:
            self.after_cancel(self.lift_timer)
            self.lift_timer = None
        self._send_command(CMD_LIFT, pack_lift(0), FLAG_ACK_REQ, "升降停止")

    def _send_estop(self, asserted: bool) -> None:
        if asserted:
            self._stop_manual()
            self._stop_lift()
            self._set_manual_ready(False)
            self.manual_activation_pending = False
        description = "急停" if asserted else "解除急停"
        if not self._send_command(CMD_ESTOP, pack_estop(asserted), FLAG_ACK_REQ, description):
            messagebox.showwarning("尚未就绪", "请先连接并等待 0x80 同步控制序号。")

    def _cancel_repeaters(self, send_stop: bool) -> None:
        if send_stop:
            self.held_button = 0
            self._cancel_manual_timer()
            self._send_manual_neutral()
            self._set_manual_ready(False)
            self._stop_lift()
        else:
            self._set_manual_ready(False)
            self.held_lift = 0
            for timer_name in ("lift_timer",):
                timer = getattr(self, timer_name)
                if timer is not None:
                    self.after_cancel(timer)
                    setattr(self, timer_name, None)

    def _refresh_diagnostics(self, now: float) -> None:
        rows: list[tuple[int, str, str, str, HealthResult]] = []
        groups: dict[int, tuple[HealthResult, float | None]] = {}
        overall_results: list[HealthResult] = []
        for frame_type in FRAME_ORDER:
            data = self.latest.get(frame_type)
            age = None if frame_type not in self.received_at else now - self.received_at[frame_type]
            stale = stale_result(frame_type, age)
            if data is None:
                result = stale
                fields: dict[str, HealthResult] = {}
            else:
                diagnosed, fields = diagnose_frame(frame_type, data, self.latest)
                result = stale if stale is not None and stale.level > diagnosed.level else diagnosed
                for field, value in data.items():
                    field_result = fields.get(
                        field,
                        result if field == "decode_error" else HealthResult(
                            HealthLevel.WAITING, "数据", "仅展示，不参与健康判定"),
                    )
                    rows.append((
                        frame_type, field, FIELD_NAMES.get(field, field),
                        format_value(field, value, frame_type), field_result,
                    ))
            if result is None:
                continue
            groups[frame_type] = (result, age)
            overall_results.append(result)
            label, color = LEVEL_STYLE[result.level]
            status_widget, age_widget, card = self.card_widgets[frame_type]
            status_widget.configure(text=result.label if result.label else label, text_color=color)
            age_widget.configure(text="尚未收到" if age is None else f"{age * 1000:.0f} ms 前", text_color=color if result.level >= HealthLevel.NOTICE else MUTED)
            card.configure(border_color=color if result.level >= HealthLevel.NOTICE else BORDER)

        self._replace_tree_rows(rows, groups)
        if overall_results:
            worst = max(overall_results, key=lambda item: item.level)
            _, color = LEVEL_STYLE[worst.level]
            self.overall_label.configure(text=f"总体：{worst.label} · {worst.detail}", text_color=color)
        else:
            self.overall_label.configure(text="等待遥测", text_color=MUTED)

    def _replace_tree_rows(
        self,
        rows: list[tuple[int, str, str, str, HealthResult]],
        groups: dict[int, tuple[HealthResult, float | None]],
    ) -> None:
        """以稳定 iid 更新可折叠 TYPE 分组，避免高频刷新造成闪烁。"""
        level_tags = {
            HealthLevel.NORMAL: "normal", HealthLevel.NOTICE: "notice",
            HealthLevel.ERROR: "error", HealthLevel.WAITING: "waiting",
        }
        wanted_children: dict[int, set[str]] = {frame_type: set() for frame_type in FRAME_ORDER}
        for frame_type in FRAME_ORDER:
            parent = f"type_{frame_type:02X}"
            result, age = groups.get(
                frame_type,
                (HealthResult(HealthLevel.WAITING, "等待", "尚未收到数据"), None),
            )
            title = (
                f"0x{frame_type:02X}  {TYPE_NAMES[frame_type]}\n"
                f"      {FRAME_LABELS[frame_type]}"
            )
            age_text = "尚未收到" if age is None else f"{age * 1000:.0f} ms 前"
            values = ("", age_text, result.label, result.detail)
            group_tag = f"group_{level_tags[result.level]}"
            if self.telemetry_tree.exists(parent):
                self.telemetry_tree.item(parent, text=title, values=values, tags=(group_tag,))
            else:
                self.telemetry_tree.insert(
                    "", "end", iid=parent, text=title, values=values,
                    tags=(group_tag,), open=True,
                )

        for frame_type, field_key, field_label, value, result in rows:
            parent = f"type_{frame_type:02X}"
            child = f"{parent}:{field_key}"
            wanted_children[frame_type].add(child)
            values = (field_label, value, result.label, result.detail)
            tag = level_tags[result.level]
            if self.telemetry_tree.exists(child):
                self.telemetry_tree.item(child, values=values, tags=(tag,))
            else:
                self.telemetry_tree.insert(parent, "end", iid=child, text="", values=values, tags=(tag,))

        for frame_type in FRAME_ORDER:
            parent = f"type_{frame_type:02X}"
            for child in self.telemetry_tree.get_children(parent):
                if child not in wanted_children[frame_type]:
                    self.telemetry_tree.delete(child)

    def _append_log(self, line: str) -> None:
        timestamp = time.strftime("%H:%M:%S")
        self.log_buffer.append(f"{timestamp}.{int(time.time() * 1000) % 1000:03d}  {line}\n")

    def _flush_log(self) -> None:
        if not self.log_buffer:
            return
        text = "".join(self.log_buffer)
        self.log_buffer.clear()
        self.raw_text.configure(state="normal")
        self.raw_text.insert("end", text)
        line_count = int(self.raw_text.index("end-1c").split(".")[0])
        if line_count > MAX_LOG_LINES:
            self.raw_text.delete("1.0", f"{line_count - MAX_LOG_LINES}.0")
        self.raw_text.see("end")
        self.raw_text.configure(state="disabled")

    def _clear_log(self) -> None:
        self.log_buffer.clear()
        self.raw_text.configure(state="normal")
        self.raw_text.delete("1.0", "end")
        self.raw_text.configure(state="disabled")

    def _on_close(self) -> None:
        if self.closing:
            return
        self.closing = True
        if self.session is None:
            self.destroy()
            return
        self._cancel_repeaters(send_stop=True)
        if self.sequence is not None:
            self._send_command(CMD_LIFT, pack_lift(0), 0, "退出前升降停止")
            self._send_command(CMD_MODE, pack_mode(0), 0, "退出前 STANDBY")
        self.after(120, self._close_session)
        self.after(600, self.destroy)


def main() -> None:
    ctk.set_appearance_mode("dark")
    ctk.set_default_color_theme("blue")
    ctk.set_widget_scaling(1.10)
    app = DiagnosticApp()
    app.mainloop()


if __name__ == "__main__":
    main()
