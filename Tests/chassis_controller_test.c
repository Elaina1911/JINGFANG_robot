#include "chassis_controller.h"

#include <assert.h>
#include <stdio.h>

static ChassisController NewController(void)
{
  ChassisController controller;
  ChassisControllerConfig config = {
    .kinematics = {
      .wheel_circumference_mm = 250,
      .track_width_mm = 200
    },
    .wheel_controller = {
      .pid = {
        {
          .kp = 1000,
          .ki = 0,
          .kd = 0,
          .output_min = -10000,
          .output_max = 10000
        },
        {
          .kp = 1000,
          .ki = 0,
          .kd = 0,
          .output_min = -10000,
          .output_max = 10000
        }
      },
      .feedback_timeout_ms = 100U
    },
    .command_timeout_ms = 100U
  };

  assert(ChassisController_Init(&controller, &config));
  return controller;
}

static WheelSpeedFeedbackSnapshot NewFeedback(uint32_t sample_time_ms)
{
  WheelSpeedFeedbackSnapshot feedback = {
    .sequence = 1U,
    .sample_time_ms = sample_time_ms,
    .valid_mask = WHEEL_ID_ALL_MASK,
    .source = {
      WHEEL_SPEED_FEEDBACK_SOURCE_AB_HALL,
      WHEEL_SPEED_FEEDBACK_SOURCE_AB_HALL
    },
    .rpm_milli = { 0, 0 },
    .position_count = { 0, 0 }
  };

  return feedback;
}

static ChassisCommand NewCommand(uint32_t sample_time_ms,
                                 bool enabled,
                                 int32_t linear_mm_per_s,
                                 int32_t angular_mrad_per_s)
{
  ChassisCommand command = {
    .sample_time_ms = sample_time_ms,
    .enabled = enabled,
    .twist = {
      .linear_mm_per_s = linear_mm_per_s,
      .angular_mrad_per_s = angular_mrad_per_s
    }
  };

  return command;
}

static void Test_ValidMotion(void)
{
  ChassisController controller = NewController();
  ChassisCommand command = NewCommand(20U, true, 250, 1000);
  WheelSpeedFeedbackSnapshot feedback = NewFeedback(20U);
  ChassisControllerOutput output;

  assert(ChassisController_Update(&controller, &command, &feedback, 25U,
                                  &output));
  assert(output.command_valid);
  assert(output.feedback_valid);
  assert(output.wheel_setpoint.rpm_milli[WHEEL_ID_LEFT] == 36000);
  assert(output.wheel_setpoint.rpm_milli[WHEEL_ID_RIGHT] == 84000);
  assert(output.wheel_output.duty[WHEEL_ID_LEFT] == 3600);
  assert(output.wheel_output.duty[WHEEL_ID_RIGHT] == 8400);
}

static void Test_StaleCommand(void)
{
  ChassisController controller = NewController();
  ChassisCommand command = NewCommand(0U, true, 250, 0);
  WheelSpeedFeedbackSnapshot feedback = NewFeedback(10U);
  ChassisControllerOutput output;

  assert(!ChassisController_Update(&controller, &command, &feedback, 101U,
                                   &output));
  assert(!output.command_valid);
  assert(!output.feedback_valid);
  assert(output.wheel_output.duty[WHEEL_ID_LEFT] == 0);
  assert(output.wheel_output.duty[WHEEL_ID_RIGHT] == 0);
}

static void Test_StaleFeedback(void)
{
  ChassisController controller = NewController();
  ChassisCommand command = NewCommand(20U, true, 250, 0);
  WheelSpeedFeedbackSnapshot feedback = NewFeedback(0U);
  ChassisControllerOutput output;

  assert(!ChassisController_Update(&controller, &command, &feedback, 101U,
                                   &output));
  assert(output.command_valid);
  assert(!output.feedback_valid);
  assert(output.wheel_setpoint.rpm_milli[WHEEL_ID_LEFT] == 60000);
  assert(output.wheel_output.duty[WHEEL_ID_LEFT] == 0);
  assert(output.wheel_output.duty[WHEEL_ID_RIGHT] == 0);
}

static void Test_DisabledCommand(void)
{
  ChassisController controller = NewController();
  ChassisCommand command = NewCommand(20U, false, 250, 0);
  WheelSpeedFeedbackSnapshot feedback = NewFeedback(20U);
  ChassisControllerOutput output;

  assert(!ChassisController_Update(&controller, &command, &feedback, 25U,
                                   &output));
  assert(!output.command_valid);
  assert(!output.feedback_valid);
  assert(output.wheel_setpoint.rpm_milli[WHEEL_ID_LEFT] == 0);
  assert(output.wheel_output.duty[WHEEL_ID_LEFT] == 0);
}

int main(void)
{
  Test_ValidMotion();
  Test_StaleCommand();
  Test_StaleFeedback();
  Test_DisabledCommand();
  puts("chassis_controller_test: ok");
  return 0;
}

