"""Windows GUI regression: the ToF action must be visible below Connect."""
import os
import unittest
import customtkinter as ctk
from app import DiagnosticApp


@unittest.skipUnless(os.name == "nt", "requires a Windows desktop")
class DiagnosticLayoutTest(unittest.TestCase):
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
                self.assertIn("ToF诊断 r2", app.title())
        finally:
            app.destroy()
            ctk.set_widget_scaling(1.1)
