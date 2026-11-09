import unittest
from tof_diagnostics import tof_report, TOF_DIAGNOSTIC_PARAMS


class TofReportTest(unittest.TestCase):
    def test_fields_and_signed_error(self):
        self.assertEqual(list(TOF_DIAGNOSTIC_PARAMS), list(range(0x60, 0x68)))
        report = tof_report({0x60: (1 << 18) | 5, 0x61: 0xF3030607}, {"front_center_status": 0})
        self.assertIn("观测序号=7 接受序号=6", report)
        self.assertIn("API原码=-13", report)
        self.assertIn("150ms无新结果", report)
        self.assertIn("跨重启", report)

    def test_unknown_is_not_zero(self):
        report = tof_report({0x60: 0xFFFFFFFF}, None)
        self.assertEqual(report.count("未知/未收到"), 8)
