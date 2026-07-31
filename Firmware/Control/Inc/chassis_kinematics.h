#ifndef CHASSIS_KINEMATICS_H
#define CHASSIS_KINEMATICS_H

#include <stdbool.h>
#include <stdint.h>

#include "wheel_speed_controller.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief 底盘几何参数。
 *
 * 这里直接使用轮周长和轮距，避免把机械尺寸和 π 绑定在一起，
 * 也方便后续按实测值微调。
 */
typedef struct
{
  int32_t wheel_circumference_mm;
  int32_t track_width_mm;
} ChassisKinematicsConfig;

/**
 * @brief 底盘速度指令。
 *
 * 线速度单位为 mm/s，角速度单位为 mrad/s。
 */
typedef struct
{
  int32_t linear_mm_per_s;
  int32_t angular_mrad_per_s;
} ChassisTwist;

bool ChassisKinematics_IsValid(const ChassisKinematicsConfig *config);
bool ChassisKinematics_TwistToWheelSetpoint(const ChassisKinematicsConfig *config,
                                            const ChassisTwist *twist,
                                            WheelSpeedSetpoint *setpoint);
bool ChassisKinematics_WheelFeedbackToTwist(const ChassisKinematicsConfig *config,
                                            const WheelSpeedFeedbackSnapshot *feedback,
                                            ChassisTwist *twist);

#ifdef __cplusplus
}
#endif

#endif /* CHASSIS_KINEMATICS_H */

