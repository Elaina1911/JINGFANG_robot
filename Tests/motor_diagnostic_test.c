/**
 * @file motor_diagnostic_test.c
 * @brief 电机诊断跨任务快照的主机单元测试。
 */
#include <assert.h>
#include <stdio.h>

#include "motor_diagnostic.h"

int main(void)
{
  MotorDiagnosticSnapshot input = {
    .sample_time_ms = 1234U,
    .target_mrpm = {40000, -35000},
    .measured_mrpm = {38000, -33000},
    .controller_duty = {5200, -5100},
    .accepted_duty = {5200, -5100},
    .status_flags = MOTOR_DIAGNOSTIC_STATUS_COMMAND_READ |
                    MOTOR_DIAGNOSTIC_STATUS_FEEDBACK_READ |
                    MOTOR_DIAGNOSTIC_STATUS_FEEDBACK_BOTH_VALID |
                    MOTOR_DIAGNOSTIC_STATUS_CONTROLLER_OK |
                    MOTOR_DIAGNOSTIC_STATUS_OUTPUT_ACCEPTED |
                    MOTOR_DIAGNOSTIC_STATUS_MOTION_ALLOWED
  };
  MotorDiagnosticSnapshot output = {0};

  MotorDiagnostic_Reset();
  assert(!MotorDiagnostic_GetSnapshot(&output));
  assert(!MotorDiagnostic_GetSnapshot(NULL));
  MotorDiagnostic_Publish(NULL);
  assert(!MotorDiagnostic_GetSnapshot(&output));

  MotorDiagnostic_Publish(&input);
  assert(MotorDiagnostic_GetSnapshot(&output));
  assert(output.sample_time_ms == input.sample_time_ms);
  assert(output.target_mrpm[0] == input.target_mrpm[0]);
  assert(output.target_mrpm[1] == input.target_mrpm[1]);
  assert(output.measured_mrpm[0] == input.measured_mrpm[0]);
  assert(output.measured_mrpm[1] == input.measured_mrpm[1]);
  assert(output.controller_duty[0] == input.controller_duty[0]);
  assert(output.controller_duty[1] == input.controller_duty[1]);
  assert(output.accepted_duty[0] == input.accepted_duty[0]);
  assert(output.accepted_duty[1] == input.accepted_duty[1]);
  assert(output.status_flags == input.status_flags);

  puts("motor_diagnostic_test: PASS");
  return 0;
}
