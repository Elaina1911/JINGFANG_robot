import struct
import unittest
from types import SimpleNamespace

from app import CMD_PARAM_GET, DiagnosticApp
from battery_diagnostics import BATTERY_DIAGNOSTIC_PARAMS, BATTERY_DIAGNOSTIC_TYPES, battery_report


class BatteryDiagnosticsTest(unittest.TestCase):
    def test_report_separates_raw_voltage_from_filtered_voltage(self):
        report = battery_report({0x42: 38434, 0x44: 3300}, {"voltage_mv": 7800})
        self.assertIn("1.9353 V", report)
        self.assertIn("7.8000 V", report)
        self.assertIn("非万用表实测", report)

    def test_missing_and_invalid_are_not_treated_as_voltage(self):
        report = battery_report({0x42: 65535}, None)
        self.assertIn("样本无效", report)
        self.assertIn("未收到", report)
        self.assertNotIn("由 raw 推算", report)

    def test_charge_control_status_is_explained(self):
        report = battery_report({0x48: 0x0801}, None)
        self.assertIn("MOS关断RC等待", report)
        self.assertIn("已初始化", report)

    def test_read_only_queries_do_not_send_movement_or_config_write(self):
        sent = []
        fake = SimpleNamespace(
            battery_diagnostic_pending=False, session=object(), sequence=1,
            battery_diagnostic_values={}, battery_diagnostic_timer=None,
            _send_command=lambda *args: sent.append(args),
            _finish_battery_diagnostics=lambda: None,
            after=lambda delay, cb: "timer",
        )
        DiagnosticApp._read_battery_diagnostics(fake)
        self.assertEqual(len(sent), 10)
        self.assertTrue(all(row[0] == CMD_PARAM_GET and row[2] == 0 for row in sent))
        self.assertEqual([struct.unpack("<HBB", row[1])[0] for row in sent],
                         list(BATTERY_DIAGNOSTIC_PARAMS))
        self.assertEqual([struct.unpack("<HBB", row[1])[1] for row in sent],
                         list(BATTERY_DIAGNOSTIC_TYPES.values()))

    def test_voltage_cutoff_is_reported_as_estimate(self):
        report = battery_report({0x48: 0x1001, 0x49: 12550, 0x4A: 30000, 0x4B: 500}, None)
        self.assertIn("停充锁存（估算）", report)
        self.assertIn("12550", report)
        self.assertIn("30000", report)
        self.assertIn("真实充满状态未测量", report)


if __name__ == "__main__":
    unittest.main()
