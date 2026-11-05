"""缺少现场日志时，不能把遥测到达当成 RX 健康。"""
import unittest
from types import SimpleNamespace

from app import DiagnosticApp
from control_diagnostics import control_reason, control_report
from protocol import TELEM_BASE, NACK


class ControlDiagnosticsTest(unittest.TestCase):
    def test_latched_communication_fault_is_explained(self):
        reason = control_reason({"robot_state": 3, "active_faults": 0x10}, 0.1)
        self.assertIn("通信故障已锁存", reason)
        self.assertIn("零速握手不会清掉", reason)

    def test_stale_or_missing_state_cannot_confirm_cause(self):
        self.assertIn("尚无基础状态", control_reason(None, None))
        self.assertIn("过期", control_reason({"robot_state": 3, "active_faults": 0x10}, 2.0))

    def test_estop_precedes_communication_fault(self):
        self.assertIn("急停仍锁存", control_reason({"robot_state": 4, "active_faults": 0x90}, 0.1))

    def test_nonblocking_sensor_bits_do_not_become_failure_cause(self):
        reason = control_reason({"robot_state": 1, "mode": 2,
                                 "active_faults": 0x60, "motion_inhibits": 3}, 0.1)
        self.assertIn("零速待命", reason)

    def test_report_preserves_cause_sequence_and_response_age(self):
        latest = {TELEM_BASE: {"robot_state": 3, "active_faults": 0x10,
                              "last_cmd_seq": 35, "last_cmd_age_ms": 20},
                  NACK: {"status": 3, "ref_seq": 36, "detail": 0}}
        report = control_report(latest, {TELEM_BASE: 10.0, NACK: 10.1}, 10.2, 37)
        self.assertIn("0x00000010 (16)", report)
        self.assertIn("last_cmd_seq = 35", report)
        self.assertIn("ref_seq = 36", report)
        self.assertIn("0.100s", report)
        self.assertIn("不能据此认定接收链故障", report)

    def test_copy_reads_state_and_preserves_prior_failure(self):
        copied = []
        fake = SimpleNamespace(
            latest={}, received_at={}, sequence=None,
            last_control_failure_report="故障发生时的证据",
            clipboard_clear=lambda: copied.clear(),
            clipboard_append=copied.append, _append_log=lambda _: None,
        )
        # 不提供发送/故障复位接口，复制仍必须完成。
        DiagnosticApp._copy_control_diagnosis(fake)
        self.assertIn("故障发生时的证据", copied[0])
        self.assertIn("当前现场", copied[0])


if __name__ == "__main__":
    unittest.main()
