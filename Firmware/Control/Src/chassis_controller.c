#include "chassis_controller.h"

#include <limits.h>
#include <string.h>

static void ChassisController_ZeroOutput(ChassisControllerOutput *output)
{
  if (output == NULL)
  {
    return;
  }

  memset(output, 0, sizeof(*output));
}

static int32_t Chassis_ClampInt32(int32_t value,
                                  int32_t minimum,
                                  int32_t maximum)
{
  if (value < minimum)
  {
    return minimum;
  }

  if (value > maximum)
  {
    return maximum;
  }

  return value;
}

static int32_t Chassis_AbsInt32(int32_t value)
{
  return (value < 0) ? -value : value;
}

static ChassisTwist ChassisController_ClampTwist(
    const ChassisController *controller,
    const ChassisTwist *requested)
{
  ChassisTwist clamped;

  clamped = *requested;
  clamped.linear_mm_per_s = Chassis_ClampInt32(
      clamped.linear_mm_per_s,
      -controller->config.max_linear_mm_per_s,
      controller->config.max_linear_mm_per_s);
  clamped.angular_mrad_per_s = Chassis_ClampInt32(
      clamped.angular_mrad_per_s,
      -controller->config.max_angular_mrad_per_s,
      controller->config.max_angular_mrad_per_s);
  return clamped;
}

static int32_t ChassisController_ApplySlew(int32_t previous,
                                           int32_t target,
                                           uint32_t elapsed_ms,
                                           uint32_t max_rate_per_s)
{
  int64_t max_step;
  int64_t delta;

  max_step = ((int64_t)max_rate_per_s * (int64_t)elapsed_ms) / 1000;
  delta = (int64_t)target - (int64_t)previous;
  if (delta > max_step)
  {
    delta = max_step;
  }
  else if (delta < -max_step)
  {
    delta = -max_step;
  }

  return previous + (int32_t)delta;
}

static ChassisTwist ChassisController_LimitTwist(
    ChassisController *controller,
    const ChassisTwist *requested,
    uint32_t now_ms)
{
  ChassisTwist clamped;
  ChassisTwist limited;
  uint32_t elapsed_ms;

  clamped = ChassisController_ClampTwist(controller, requested);
  if (!controller->limited_twist_valid)
  {
    controller->last_limited_twist = clamped;
    controller->last_limited_twist_ms = now_ms;
    controller->limited_twist_valid = true;
    return clamped;
  }

  elapsed_ms = (uint32_t)(now_ms - controller->last_limited_twist_ms);
  limited.linear_mm_per_s = ChassisController_ApplySlew(
      controller->last_limited_twist.linear_mm_per_s,
      clamped.linear_mm_per_s,
      elapsed_ms,
      controller->config.max_linear_accel_mm_per_s2);
  limited.angular_mrad_per_s = ChassisController_ApplySlew(
      controller->last_limited_twist.angular_mrad_per_s,
      clamped.angular_mrad_per_s,
      elapsed_ms,
      controller->config.max_angular_accel_mrad_per_s2);
  limited = ChassisController_ClampTwist(controller, &limited);
  controller->last_limited_twist = limited;
  controller->last_limited_twist_ms = now_ms;
  controller->limited_twist_valid = true;
  return limited;
}

static bool ChassisController_HeadingFeedbackFresh(
    const ChassisController *controller,
    const ChassisHeadingFeedback *heading_feedback,
    uint32_t now_ms)
{
  if ((controller == NULL) || (heading_feedback == NULL) ||
      !heading_feedback->valid ||
      (controller->config.heading_feedback_timeout_ms == 0U))
  {
    return false;
  }

  return ((uint32_t)(now_ms - heading_feedback->sample_time_ms) <
          controller->config.heading_feedback_timeout_ms);
}

static bool ChassisController_ShouldHoldHeading(
    const ChassisController *controller,
    const ChassisCommand *command)
{
  if ((controller == NULL) || (command == NULL) ||
      !controller->config.heading_hold_enabled)
  {
    return false;
  }

  if (command->twist.linear_mm_per_s <=
      controller->config.heading_hold_linear_threshold_mm_per_s)
  {
    return false;
  }

  if (Chassis_AbsInt32(command->twist.angular_mrad_per_s) >
      controller->config.heading_hold_angular_deadband_mrad_per_s)
  {
    return false;
  }

  return true;
}

static ChassisTwist ChassisController_ApplyHeadingHold(
    ChassisController *controller,
    const ChassisCommand *command,
    const ChassisHeadingFeedback *heading_feedback,
    uint32_t now_ms,
    ChassisControllerOutput *output)
{
  ChassisTwist corrected_twist;
  int32_t correction;

  corrected_twist = command->twist;
  output->heading_correction_mrad_per_s = 0;
  output->heading_hold_active = false;

  if (!ChassisController_ShouldHoldHeading(controller, command) ||
      !ChassisController_HeadingFeedbackFresh(controller, heading_feedback,
                                              now_ms))
  {
    controller->heading_target_valid = false;
    controller->heading_hold_active = false;
    IncrementalPid_Reset(&controller->heading_pid, 0);
    return corrected_twist;
  }

  if (!controller->heading_hold_active || !controller->heading_target_valid)
  {
    controller->heading_target_yaw_mdeg = heading_feedback->yaw_mdeg;
    controller->heading_target_valid = true;
    IncrementalPid_Reset(&controller->heading_pid, 0);
  }

  correction = 0;
  if (!IncrementalPid_Update(&controller->heading_pid,
                             controller->heading_target_yaw_mdeg,
                             heading_feedback->yaw_mdeg,
                             &correction))
  {
    controller->heading_target_valid = false;
    controller->heading_hold_active = false;
    IncrementalPid_Reset(&controller->heading_pid, 0);
    return corrected_twist;
  }

  controller->heading_hold_active = true;
  output->heading_correction_mrad_per_s = correction;
  output->heading_hold_active = true;
  corrected_twist.angular_mrad_per_s += correction;
  return corrected_twist;
}

static bool ChassisController_CommandFresh(const ChassisController *controller,
                                           const ChassisCommand *command,
                                           uint32_t now_ms)
{
  if ((controller == NULL) || (command == NULL))
  {
    return false;
  }

  if (!command->enabled)
  {
    return false;
  }

  return ((uint32_t)(now_ms - command->sample_time_ms) <
          controller->config.command_timeout_ms);
}

bool ChassisController_Init(ChassisController *controller,
                            const ChassisControllerConfig *config)
{
  if ((controller == NULL) || (config == NULL) ||
      !ChassisKinematics_IsValid(&config->kinematics) ||
      (config->command_timeout_ms == 0U) ||
      (config->max_linear_mm_per_s <= 0) ||
      (config->max_angular_mrad_per_s <= 0) ||
      (config->max_linear_accel_mm_per_s2 == 0U) ||
      (config->max_angular_accel_mrad_per_s2 == 0U) ||
      (config->heading_feedback_timeout_ms == 0U) ||
      (config->heading_hold_linear_threshold_mm_per_s < 0) ||
      (config->heading_hold_angular_deadband_mrad_per_s < 0))
  {
    return false;
  }

  controller->config = *config;
  if (!WheelSpeedController_Init(&controller->wheel_controller,
                                &config->wheel_controller))
  {
    return false;
  }

  if (!IncrementalPid_Init(&controller->heading_pid, &config->heading_pid))
  {
    return false;
  }

  controller->last_limited_twist.linear_mm_per_s = 0;
  controller->last_limited_twist.angular_mrad_per_s = 0;
  controller->last_limited_twist_ms = 0U;
  controller->limited_twist_valid = false;
  controller->heading_target_yaw_mdeg = 0;
  controller->heading_target_valid = false;
  controller->heading_hold_active = false;
  controller->initialized = true;
  return true;
}

void ChassisController_Reset(ChassisController *controller)
{
  if (controller == NULL)
  {
    return;
  }

  WheelSpeedController_Reset(&controller->wheel_controller);
  IncrementalPid_Reset(&controller->heading_pid, 0);
  controller->last_limited_twist.linear_mm_per_s = 0;
  controller->last_limited_twist.angular_mrad_per_s = 0;
  controller->last_limited_twist_ms = 0U;
  controller->limited_twist_valid = false;
  controller->heading_target_yaw_mdeg = 0;
  controller->heading_target_valid = false;
  controller->heading_hold_active = false;
}

bool ChassisController_Update(ChassisController *controller,
                              const ChassisCommand *command,
                              const WheelSpeedFeedbackSnapshot *feedback,
                              const ChassisHeadingFeedback *heading_feedback,
                              uint32_t now_ms,
                              ChassisControllerOutput *output)
{
  WheelSpeedSetpoint wheel_setpoint;
  ChassisTwist corrected_twist;

  if ((controller == NULL) || (command == NULL) || (feedback == NULL) ||
      (output == NULL) || !controller->initialized)
  {
    return false;
  }

  ChassisController_ZeroOutput(output);
  output->command = *command;
  if (!ChassisController_CommandFresh(controller, command, now_ms))
  {
    ChassisController_Reset(controller);
    return false;
  }

  corrected_twist = ChassisController_ApplyHeadingHold(controller, command,
                                                       heading_feedback,
                                                       now_ms, output);
  output->limited_twist = ChassisController_LimitTwist(controller,
                                                       &corrected_twist,
                                                       now_ms);
  if (!ChassisKinematics_TwistToWheelSetpoint(&controller->config.kinematics,
                                              &output->limited_twist,
                                              &wheel_setpoint))
  {
    ChassisController_Reset(controller);
    return false;
  }

  output->command_valid = true;
  output->wheel_setpoint = wheel_setpoint;
  if (!WheelSpeedController_Update(&controller->wheel_controller,
                                   &wheel_setpoint, feedback, now_ms,
                                   &output->wheel_output))
  {
    output->feedback_valid = false;
    ChassisController_Reset(controller);
    return false;
  }

  output->feedback_valid = output->wheel_output.feedback_valid;
  return true;
}
