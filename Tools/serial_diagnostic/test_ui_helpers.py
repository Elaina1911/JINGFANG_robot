"""不创建窗口的上位机显示辅助函数测试。"""

from types import SimpleNamespace
import struct
import unittest

from app import (
    CMD_MANUAL, DiagnosticApp, TELEM_BASE, TELEM_MOTOR, TELEM_TOF,
    explain_serial_error,
    format_bitfield, format_value, port_display_name, port_sort_key,
)


class UiHelperTest(unittest.TestCase):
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

    def test_manual_tick_sends_neutral_keepalive_when_idle(self) -> None:
        sent = []
        scheduled = []
        fake = SimpleNamespace(
            manual_timer="old", manual_ready=True, held_button=0,
            _gear_value=lambda: 1,
            _send_command=lambda *args: sent.append(args) or True,
            _manual_tick=lambda: None,
            after=lambda delay, callback: scheduled.append((delay, callback)) or "timer",
        )
        DiagnosticApp._manual_tick(fake)
        self.assertEqual(sent[0][0], CMD_MANUAL)
        values = struct.unpack("<hhHHBBBB", sent[0][1])
        self.assertEqual(values[0:2], (0, 0))
        self.assertEqual(values[4:7], (0, 0, 0))
        self.assertEqual(scheduled[0][0], 50)
        self.assertEqual(fake.manual_timer, "timer")

    def test_manual_tick_sends_held_direction_with_selected_gear(self) -> None:
        sent = []
        fake = SimpleNamespace(
            manual_timer=None, manual_ready=True, held_button=0x01,
            _gear_value=lambda: 2,
            _send_command=lambda *args: sent.append(args) or True,
            _manual_tick=lambda: None,
            after=lambda _delay, _callback: "timer",
        )
        DiagnosticApp._manual_tick(fake)
        values = struct.unpack("<hhHHBBBB", sent[0][1])
        self.assertEqual(values[2], 0)
        self.assertEqual(values[5], 0x01)
        self.assertEqual(values[6], 2)


if __name__ == "__main__":
    unittest.main()
