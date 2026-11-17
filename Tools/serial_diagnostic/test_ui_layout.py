"""Windows GUI regression: the ToF action must be visible below Connect."""
import os
import struct
import time
import unittest
from unittest.mock import patch
import customtkinter as ctk
from app import DiagnosticApp
from battery_diagnostics import BATTERY_DIAGNOSTIC_TYPES
from protocol import CMD_PARAM_GET, PARAM_VALUE, Frame


def close_test_app(app):
    # Multiple Tk interpreters in this suite: cancel callbacks before their Tcl commands disappear.
    for callback in app.tk.call("after", "info"):
        app.tk.call("after", "cancel", callback)
    app.destroy()


@unittest.skipUnless(os.name == "nt", "requires a Windows desktop")
class DiagnosticLayoutTest(unittest.TestCase):
    def test_battery_query_receives_u16_and_u32_and_copies_complete_report(self):
        app = DiagnosticApp()
        try:
            app.session = object()
            app.sequence = 1
            with patch.object(app, "_send_command") as send:
                app._read_battery_diagnostics()
            queries = {}
            for call in send.call_args_list:
                command, payload, flags, _ = call.args
                self.assertEqual((command, flags), (CMD_PARAM_GET, 0))
                param_id, hint, reserved = struct.unpack("<HBB", payload)
                self.assertEqual(reserved, 0)
                queries[param_id] = hint
            self.assertEqual(queries, BATTERY_DIAGNOSTIC_TYPES)
            frame = Frame(2, PARAM_VALUE, 0, 0, b"", b"")
            app._handle_event(("frame", frame, {"param_id": 0x004A, "value_type": 2,
                                               "value_raw": 30000}, time.monotonic()))
            self.assertNotIn(0x004A, app.battery_diagnostic_values)
            values = {0x0042: 59000, 0x0043: 3300, 0x0044: 3300, 0x0045: 0x03A8,
                      0x0046: 10, 0x0047: 15000, 0x0048: 0x1001,
                      0x0049: 12550, 0x004A: 30000, 0x004B: 500}
            for param_id, value in values.items():
                app._handle_event(("frame", frame, {"param_id": param_id,
                    "value_type": queries[param_id], "value_raw": value}, time.monotonic()))
            self.assertFalse(app.battery_diagnostic_pending)
            self.assertIsNone(app.battery_diagnostic_timer)
            report = app.clipboard_get()
            self.assertIn("电压达标停充锁存（估算）", report)
            self.assertIn("30000", report)
            self.assertEqual(app.battery_diagnostic_values, values)
        finally:
            app.session = None
            close_test_app(app)

    def test_tof_action_is_below_connect_at_supported_scaling(self):
        app = DiagnosticApp()
        try:
            for scale in (1.0, 1.1, 1.5):
                ctk.set_widget_scaling(scale)
                app.geometry("1180x760")
                app.update()
                button = app.tof_diagnostic_button
                connect = app.connect_button
                self.assertEqual(button.winfo_manager(), "grid")
                self.assertTrue(button.winfo_ismapped())
                self.assertEqual(int(button.grid_info()["row"]), 7)
                self.assertGreaterEqual(button.winfo_y(), connect.winfo_y() + connect.winfo_height())
                self.assertLessEqual(button.winfo_y() + button.winfo_height(), button.master.winfo_height())
                self.assertGreater(button.winfo_width(), 100)
                self.assertIn("电量充电 r3", app.title())
        finally:
            close_test_app(app)
            ctk.set_widget_scaling(1.1)
