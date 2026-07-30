#include "wheel_speed_controller.h"

#include <assert.h>
#include <stdint.h>
#include <stdio.h>

static WheelSpeedController NewController(void)
{
  WheelSpeedController controller;
  WheelSpeedControllerConfig config = {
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
  };

  assert(WheelSpeedController_Init(&controller, &config));
  return controller;
}

static WheelSpeedFeedbackSnapshot NewFeedback(WheelSpeedFeedbackSource source,
                                              uint32_t sample_time_ms)
{
  WheelSpeedFeedbackSnapshot feedback = {
    .sequence = 1U,
    .sample_time_ms = sample_time_ms,
    .valid_mask = WHEEL_ID_ALL_MASK,
    .source = { source, source },
    .rpm_milli = { 0, 0 },
    .position_count = { 123, 456 }
  };

  return feedback;
}

static void Test_MagneticFeedback(void)
{
  WheelSpeedController controller = NewController();
  WheelSpeedSetpoint setpoint = {
    .rpm_milli = { 1000, -2000 }
  };
  WheelSpeedFeedbackSnapshot feedback =
    NewFeedback(WHEEL_SPEED_FEEDBACK_SOURCE_MAGNETIC, 50U);
  WheelSpeedControllerOutput output;

  assert(WheelSpeedController_Update(&controller, &setpoint, &feedback,
                                     60U, &output));
  assert(output.feedback_valid);
  assert(output.duty[0] == 100);
  assert(output.duty[1] == -200);
  assert(output.source[0] == WHEEL_SPEED_FEEDBACK_SOURCE_MAGNETIC);
  assert(output.source[1] == WHEEL_SPEED_FEEDBACK_SOURCE_MAGNETIC);
}

static void Test_AbHallFeedback(void)
{
  WheelSpeedController controller = NewController();
  WheelSpeedSetpoint setpoint = {
    .rpm_milli = { 1000, 1000 }
  };
  WheelSpeedFeedbackSnapshot feedback =
    NewFeedback(WHEEL_SPEED_FEEDBACK_SOURCE_AB_HALL, 10U);
  WheelSpeedControllerOutput output;

  feedback.rpm_milli[0] = 500;
  feedback.rpm_milli[1] = 500;

  assert(WheelSpeedController_Update(&controller, &setpoint, &feedback,
                                     20U, &output));
  assert(output.duty[0] == 50);
  assert(output.duty[1] == 50);
}

static void Test_StaleFeedbackResets(void)
{
  WheelSpeedController controller = NewController();
  WheelSpeedSetpoint setpoint = {
    .rpm_milli = { 1000, 1000 }
  };
  WheelSpeedFeedbackSnapshot feedback =
    NewFeedback(WHEEL_SPEED_FEEDBACK_SOURCE_AB_HALL, 0U);
  WheelSpeedControllerOutput output;

  assert(!WheelSpeedController_Update(&controller, &setpoint, &feedback,
                                      101U, &output));
  assert(!output.feedback_valid);
  assert(output.duty[0] == 0);
  assert(output.duty[1] == 0);
}

static void Test_MissingWheelIsRejected(void)
{
  WheelSpeedController controller = NewController();
  WheelSpeedSetpoint setpoint = {
    .rpm_milli = { 1000, 1000 }
  };
  WheelSpeedFeedbackSnapshot feedback =
    NewFeedback(WHEEL_SPEED_FEEDBACK_SOURCE_AB_HALL, 0U);
  WheelSpeedControllerOutput output;

  feedback.valid_mask = WHEEL_ID_MASK(WHEEL_ID_LEFT);
  assert(!WheelSpeedController_Update(&controller, &setpoint, &feedback,
                                      10U, &output));
}

int main(void)
{
  Test_MagneticFeedback();
  Test_AbHallFeedback();
  Test_StaleFeedbackResets();
  Test_MissingWheelIsRejected();
  puts("wheel_speed_controller_test: ok");
  return 0;
}
