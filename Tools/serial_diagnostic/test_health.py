"""遥测健康诊断规则回归测试。"""

import unittest

from health import (
    HealthLevel, diagnose_base, diagnose_battery, diagnose_imu, diagnose_lift,
    diagnose_motor, diagnose_tof, diagnose_wheel, stale_result,
)
from protocol import TELEM_IMU


class HealthTest(unittest.TestCase):
    def test_base_fault_is_error(self) -> None:
        result, fields = diagnose_base({
            "robot_state": 3, "active_faults": 0x20,
            "motion_inhibits": 0, "estop_latched": 0,
            "link_status": 3, "motion_allowed": 0,
        })
        self.assertEqual(result.level, HealthLevel.ERROR)
        self.assertEqual(fields["active_faults"].level, HealthLevel.ERROR)

    def test_stationary_valid_wheels_are_normal(self) -> None:
        result, _ = diagnose_wheel({
            "status_flags": 0x0F, "source_flags": 0x03,
            "left_mrpm": 0, "right_mrpm": 0, "sample_period_us": 20000,
        })
        self.assertEqual(result.level, HealthLevel.NORMAL)

    def test_left_stall_uses_target_and_accepted_output(self) -> None:
        result, fields = diagnose_wheel(
            {"status_flags": 0x0F, "source_flags": 0x03,
             "left_mrpm": 0, "right_mrpm": 12000,
             "sample_period_us": 20000},
            {"left_target_mrpm": 20000, "right_target_mrpm": 20000,
             "left_accepted_duty": 5000, "right_accepted_duty": 5000},
        )
        self.assertEqual(result.level, HealthLevel.ERROR)
        self.assertEqual(fields["left_mrpm"].label, "失速")

    def test_imu_all_zero_is_error_even_if_flags_claim_valid(self) -> None:
        data = {"status_flags": 0x7F, "qw_q14": 0, "qx_q14": 0,
                "qy_q14": 0, "qz_q14": 0}
        result, _ = diagnose_imu(data)
        self.assertEqual(result.level, HealthLevel.ERROR)

    def test_tof_obstacle_is_notice_not_sensor_error(self) -> None:
        data = {"valid_mask": 0x1F, "health_mask": 0x1F,
                "unavailable_mask": 0, "blocked_mask": 0x04}
        result, fields = diagnose_tof(data)
        self.assertEqual(result.level, HealthLevel.NOTICE)
        self.assertEqual(fields["front_center_mm"].label, "阻挡")

    def test_motor_output_rejection_is_error(self) -> None:
        result, _ = diagnose_motor({
            "left_target_mrpm": 10000, "right_target_mrpm": 10000,
            "status_flags": 0x0F, "sample_age_ms": 10,
        })
        self.assertEqual(result.level, HealthLevel.ERROR)

    def test_battery_requires_online_bit(self) -> None:
        result, fields = diagnose_battery({
            "voltage_mv": 24000, "soc_x10": 800,
            "battery_state": 1, "battery_flags": 0,
        })
        self.assertEqual(result.level, HealthLevel.ERROR)
        self.assertEqual(fields["battery_flags"].label, "离线")

    def test_battery_low_is_notice_but_measurement_is_valid(self) -> None:
        result, fields = diagnose_battery({
            "voltage_mv": 22000, "soc_x10": 150,
            "battery_state": 1, "battery_flags": 0x09,
        })
        self.assertEqual(result.level, HealthLevel.NOTICE)
        self.assertEqual(fields["voltage_mv"].level, HealthLevel.NORMAL)

    def test_battery_voltage_estimate_and_unknown_fields(self) -> None:
        result, fields = diagnose_battery({
            "voltage_mv": 12000, "soc_x10": 800, "battery_flags": 0xA8,
            "battery_state": 0, "current_ma": -32768, "temp_cdeg": -32768,
        })
        self.assertEqual(result.level, HealthLevel.NOTICE)
        self.assertEqual(fields["soc_x10"].label, "估算")
        self.assertEqual(fields["current_ma"].label, "未测量")
        self.assertEqual(fields["battery_state"].label, "未知")

    def test_battery_partial_adc_failure_is_error(self) -> None:
        result, fields = diagnose_battery({
            "voltage_mv": 12000, "soc_x10": 800, "battery_flags": 0xC8,
        })
        self.assertEqual(result.level, HealthLevel.ERROR)
        self.assertEqual(fields["battery_flags"].label, "采样故障")
        _, fields = diagnose_battery({"soc_x10": 65535, "battery_flags": 0x40})
        self.assertEqual(fields["soc_x10"].label, "未知")

    def test_lift_invalid_action_is_error(self) -> None:
        result, fields = diagnose_lift({
            "status_flags": 0x01, "actual_action": 9,
            "requested_action": 0,
        })
        self.assertEqual(result.level, HealthLevel.ERROR)
        self.assertEqual(fields["actual_action"].label, "越界")

    def test_motor_duty_range_is_validated(self) -> None:
        result, fields = diagnose_motor({
            "left_target_mrpm": 0, "right_target_mrpm": 0,
            "status_flags": 0x0F, "sample_age_ms": 10,
            "left_controller_duty": 10001,
        })
        self.assertEqual(result.level, HealthLevel.ERROR)
        self.assertEqual(fields["left_controller_duty"].label, "越界")

    def test_stale_frame(self) -> None:
        self.assertIsNone(stale_result(TELEM_IMU, 0.1))
        self.assertEqual(stale_result(TELEM_IMU, 1.0).level, HealthLevel.ERROR)


if __name__ == "__main__":
    unittest.main()
