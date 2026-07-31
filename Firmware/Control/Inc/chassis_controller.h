#ifndef CHASSIS_CONTROLLER_H
#define CHASSIS_CONTROLLER_H

#include <stdbool.h>
#include <stdint.h>

#include "chassis_command.h"
#include "chassis_kinematics.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct
{
  ChassisKinematicsConfig kinematics;
  WheelSpeedControllerConfig wheel_controller;
  uint32_t command_timeout_ms;
  int32_t max_linear_mm_per_s;
  int32_t max_angular_mrad_per_s;
  uint32_t max_linear_accel_mm_per_s2;
  uint32_t max_angular_accel_mrad_per_s2;
} ChassisControllerConfig;

typedef struct
{
  ChassisCommand command;
  ChassisTwist limited_twist;
  WheelSpeedSetpoint wheel_setpoint;
  WheelSpeedControllerOutput wheel_output;
  bool command_valid;
  bool feedback_valid;
} ChassisControllerOutput;

typedef struct
{
  ChassisControllerConfig config;
  WheelSpeedController wheel_controller;
  ChassisTwist last_limited_twist;
  uint32_t last_limited_twist_ms;
  bool limited_twist_valid;
  bool initialized;
} ChassisController;

bool ChassisController_Init(ChassisController *controller,
                            const ChassisControllerConfig *config);
void ChassisController_Reset(ChassisController *controller);
bool ChassisController_Update(ChassisController *controller,
                              const ChassisCommand *command,
                              const WheelSpeedFeedbackSnapshot *feedback,
                              uint32_t now_ms,
                              ChassisControllerOutput *output);

#ifdef __cplusplus
}
#endif

#endif /* CHASSIS_CONTROLLER_H */
