#ifndef CHASSIS_CONTROLLER_H
#define CHASSIS_CONTROLLER_H

#include <stdbool.h>
#include <stdint.h>

#include "chassis_command.h"
#include "chassis_kinematics.h"
#include "incremental_pid.h"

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
  bool heading_hold_enabled;
  uint32_t heading_feedback_timeout_ms;
  int32_t heading_hold_linear_threshold_mm_per_s;
  int32_t heading_hold_angular_deadband_mrad_per_s;
  IncrementalPidConfig heading_pid;
} ChassisControllerConfig;

typedef struct
{
  uint32_t sample_time_ms;
  bool valid;
  int32_t yaw_mdeg;
  int32_t yaw_rate_mdps;
} ChassisHeadingFeedback;

typedef struct
{
  ChassisCommand command;
  ChassisTwist limited_twist;
  int32_t heading_correction_mrad_per_s;
  bool heading_hold_active;
  WheelSpeedSetpoint wheel_setpoint;
  WheelSpeedControllerOutput wheel_output;
  bool command_valid;
  bool feedback_valid;
} ChassisControllerOutput;

typedef struct
{
  ChassisControllerConfig config;
  WheelSpeedController wheel_controller;
  IncrementalPid heading_pid;
  ChassisTwist last_limited_twist;
  uint32_t last_limited_twist_ms;
  bool limited_twist_valid;
  int32_t heading_target_yaw_mdeg;
  bool heading_target_valid;
  bool heading_hold_active;
  bool initialized;
} ChassisController;

bool ChassisController_Init(ChassisController *controller,
                            const ChassisControllerConfig *config);
void ChassisController_Reset(ChassisController *controller);
bool ChassisController_Update(ChassisController *controller,
                              const ChassisCommand *command,
                              const WheelSpeedFeedbackSnapshot *feedback,
                              const ChassisHeadingFeedback *heading_feedback,
                              uint32_t now_ms,
                              ChassisControllerOutput *output);

#ifdef __cplusplus
}
#endif

#endif /* CHASSIS_CONTROLLER_H */
