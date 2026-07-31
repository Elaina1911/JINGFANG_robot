#include "chassis_controller.h"

#include <string.h>

static void ChassisController_ZeroOutput(ChassisControllerOutput *output)
{
  if (output == NULL)
  {
    return;
  }

  memset(output, 0, sizeof(*output));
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
      (config->command_timeout_ms == 0U))
  {
    return false;
  }

  controller->config = *config;
  if (!WheelSpeedController_Init(&controller->wheel_controller,
                                &config->wheel_controller))
  {
    return false;
  }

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
}

bool ChassisController_Update(ChassisController *controller,
                              const ChassisCommand *command,
                              const WheelSpeedFeedbackSnapshot *feedback,
                              uint32_t now_ms,
                              ChassisControllerOutput *output)
{
  WheelSpeedSetpoint wheel_setpoint;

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

  if (!ChassisKinematics_TwistToWheelSetpoint(&controller->config.kinematics,
                                              &command->twist,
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
    return false;
  }

  output->feedback_valid = output->wheel_output.feedback_valid;
  return true;
}

