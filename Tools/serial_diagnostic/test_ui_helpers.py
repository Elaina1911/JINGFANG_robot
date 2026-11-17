"""不创建窗口的上位机显示辅助函数测试。"""

from types import SimpleNamespace
import struct
import unittest

from app import (
    CMD_MANUAL, DiagnosticApp, TELEM_BASE, TELEM_MOTOR, TELEM_TOF, TELEM_BATTERY,
    explain_serial_error,
    format_bitfield, format_value, manual_session_ready,
    port_display_name, port_sort_key,
)


class UiHelperTest(unittest.TestCase):
    def test_battery_unknowns_are_not_rendered_as_measurements(self) -> None:
        self.assertEqual(format_value("current_ma", -32768, TELEM_BATTERY), "未知（未测量）")
        self.assertEqual(format_value("temp_cdeg", -32768, TELEM_BATTERY), "未知（未测量）")
        self.assertEqual(format_value("soc_x10", 65535, TELEM_BATTERY), "未知")
        text = format_bitfield(TELEM_BATTERY, "battery_flags", 0xE8)
        self.assertIn("充电输入有电", text)
        self.assertIn("电量为电压估算", text)
        self.assertIn("ADC 采样故障", text)

    def test_charge_enable_is_not_presented_as_measured_current(self) -> None:
        text = format_bitfield(TELEM_BATTERY, "battery_flags", 0x04)
        self.assertIn("充电通路已使能", text)
        self.assertIn("非电流确认", text)
        self.assertIn("通路使能", format_value("battery_state", 2, TELEM_BATTERY))
        self.assertIn("电压达标停充（估算）", format_value("battery_state", 3, TELEM_BATTERY))

    def test_manual_session_allows_nonblocking_tof_fault(self) -> None:
        self.assertTrue(manual_session_ready({
            "mode": 2, "robot_state": 1, "active_faults": 0x20,
            "motion_inhibits": 0x03, "motion_allowed": 0,
        }))
        self.assertFalse(manual_session_ready({
            "mode": 2, "robot_state": 3, "active_faults": 0x08,
        }))

    def test_port_name_contains_device_description_without_duplicate_port(self) -> None:
        item = SimpleNamespace(
            device="COM29",
            description="USB-Enhanced-SERIAL CH343 (COM29)",
            product=None,
            manufacturer="WCH",
        )
        self.assertEqual(
            port_display_name(item),
            "COM29  ·  USB-Enhanced-SERIAL CH343",
        )

    def test_port_name_falls_back_to_product(self) -> None:
        item = SimpleNamespace(
            device="COM7", description="n/a",
            product="USB Serial Adapter", manufacturer="Vendor",
        )
        self.assertEqual(port_display_name(item), "COM7  ·  USB Serial Adapter")

    def test_com_ports_are_sorted_numerically(self) -> None:
        ports = [SimpleNamespace(device=name) for name in ("COM29", "COM3", "COM8")]
        self.assertEqual(
            [item.device for item in sorted(ports, key=port_sort_key)],
            ["COM3", "COM8", "COM29"],
        )

    def test_motor_status_bits_are_explained(self) -> None:
        rendered = format_bitfield(TELEM_MOTOR, "status_flags", 0x0047)
        self.assertIn("0x0047", rendered)
        self.assertIn("命令读取成功", rendered)
        self.assertIn("双轮反馈有效", rendered)
        self.assertIn("请求滑行停止", rendered)

    def test_fault_bits_and_unknown_bits_are_not_hidden(self) -> None:
        rendered = format_bitfield(TELEM_BASE, "active_faults", 0x00000140)
        self.assertIn("IMU 传感器故障", rendered)
        self.assertIn("未知位 0x100", rendered)

    def test_tof_flags_and_raw_status_are_explained(self) -> None:
        self.assertIn(
            "ToF 导致全局运动抑制",
            format_bitfield(TELEM_TOF, "flags", 0x08),
        )
        self.assertEqual(
            format_value("front_center_status", 7, TELEM_TOF),
            "7 · 原始状态 0x07",
        )

    def test_runtime_access_denied_is_reported_as_lost_connection(self) -> None:
        title, detail = explain_serial_error(
            "COM29",
            "GetOverlappedResult failed (PermissionError(13, '拒绝访问。', None, 5))",
            True,
        )
        self.assertEqual(title, "串口连接已断开")
        self.assertIn("USB 转串口", detail)
        self.assertNotIn("GetOverlappedResult", detail)

    def test_open_access_denied_is_reported_as_port_in_use(self) -> None:
        title, detail = explain_serial_error(
            "COM29",
            "could not open port 'COM29': PermissionError(13, '拒绝访问。')",
            False,
        )
        self.assertEqual(title, "串口被占用")
        self.assertIn("另一个上位机", detail)

    def test_manual_tick_is_silent_when_idle(self) -> None:
        sent = []
        scheduled = []
        fake = SimpleNamespace(
            manual_timer="old", manual_ready=True, held_button=0,
            _manual_scale_value=lambda: 300,
            _send_command=lambda *args: sent.append(args) or True,
            _manual_tick=lambda: None,
            after=lambda delay, callback: scheduled.append((delay, callback)) or "timer",
        )
        DiagnosticApp._manual_tick(fake)
        self.assertEqual(sent, [])
        self.assertEqual(scheduled, [])
        self.assertIsNone(fake.manual_timer)

    def test_manual_tick_sends_held_direction_with_continuous_scale(self) -> None:
        sent = []
        fake = SimpleNamespace(
            manual_timer=None, manual_ready=True, held_button=0x01,
            _manual_scale_value=lambda: 600,
            _send_command=lambda *args: sent.append(args) or True,
            _manual_tick=lambda: None,
            after=lambda _delay, _callback: "timer",
        )
        DiagnosticApp._manual_tick(fake)
        values = struct.unpack("<hhHHBBH", sent[0][1])
        self.assertEqual(values[2], 600)
        self.assertEqual(values[5], 0x01)
        self.assertEqual(values[6], 0)

    def test_manual_release_sends_one_neutral_without_rescheduling(self) -> None:
        sent = []
        cancelled = []
        fake = SimpleNamespace(
            manual_timer="timer", manual_ready=True, held_button=0x01,
            _cancel_manual_timer=lambda: cancelled.append(True),
            _send_manual_neutral=lambda: sent.append("neutral") or True,
            manual_status=SimpleNamespace(configure=lambda **_kwargs: None),
        )
        DiagnosticApp._stop_manual(fake)
        self.assertEqual(fake.held_button, 0)
        self.assertEqual(cancelled, [True])
        self.assertEqual(sent, ["neutral"])

    def test_first_direction_press_starts_manual_handshake(self) -> None:
        requested = []
        fake = SimpleNamespace(
            manual_ready=False, manual_activation_pending=False,
            _enter_manual=lambda requested_button=0: requested.append(requested_button) or True,
        )
        DiagnosticApp._start_manual(fake, 0x04)
        self.assertEqual(requested, [0x04])

    def test_manual_confirmation_starts_only_still_held_direction(self) -> None:
        ticks = []
        fake = SimpleNamespace(
            manual_ready=False, held_button=0x01, manual_timer=None,
            _cancel_manual_timer=lambda: None,
            _manual_tick=lambda: ticks.append(True),
        )
        DiagnosticApp._set_manual_ready(fake, True)
        self.assertTrue(fake.manual_ready)
        self.assertEqual(ticks, [True])

        fake.held_button = 0
        DiagnosticApp._set_manual_ready(fake, True)
        self.assertEqual(ticks, [True])


if __name__ == "__main__":
    unittest.main()
