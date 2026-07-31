/**
 * @file chassis_kinematics.h
 * @brief 130 mm 轮径、300 mm 轮距差速底盘运动学接口。
 *
 * 本文件使用 UTF-8 中文 Doxygen 注释，描述本模块的接口、数据结构和实现边界。
 */
#ifndef CHASSIS_KINEMATICS_H
#define CHASSIS_KINEMATICS_H

#include <stdbool.h>
#include <stdint.h>

#include "chassis_command.h"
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
  /** 轮周长，单位 mm；由轮径 130 mm 换算并可按实测标定。 */
  int32_t wheel_circumference_mm;
  /** 左右动力轮接触点间距，单位 mm，当前为 300 mm。 */
  int32_t track_width_mm;
} ChassisKinematicsConfig;

/** @brief 检查轮周长和轮距均为正。 */
bool ChassisKinematics_IsValid(const ChassisKinematicsConfig *config);
/** @brief 底盘 twist 正解为左右轮 milli-rpm 目标。 */
bool ChassisKinematics_TwistToWheelSetpoint(const ChassisKinematicsConfig *config,
                                            const ChassisTwist *twist,
                                            WheelSpeedSetpoint *setpoint);
/** @brief 左右轮 milli-rpm 反馈逆解为底盘 twist。 */
bool ChassisKinematics_WheelFeedbackToTwist(const ChassisKinematicsConfig *config,
                                            const WheelSpeedFeedbackSnapshot *feedback,
                                            ChassisTwist *twist);

#ifdef __cplusplus
}
#endif

#endif /* CHASSIS_KINEMATICS_H */
