/**
 * @file robot_state.h
 * @brief 底盘状态机、故障锁存和运动安全闸门接口。
 *
 * 本文件使用 UTF-8 中文 Doxygen 注释，描述本模块的接口、数据结构和实现边界。
 */
#ifndef ROBOT_STATE_H
#define ROBOT_STATE_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum
{
  ROBOT_STATE_BOOT = 0,
  ROBOT_STATE_STANDBY,
  ROBOT_STATE_ACTIVE,
  ROBOT_STATE_FAULT,
  ROBOT_STATE_ESTOP
} RobotState;

typedef uint32_t RobotFaultMask;

#define ROBOT_FAULT_NONE             UINT32_C(0x00000000)
#define ROBOT_FAULT_COMMAND_TIMEOUT  UINT32_C(0x00000001)
#define ROBOT_FAULT_SCHEDULER        UINT32_C(0x00000002)
#define ROBOT_FAULT_CONTROL_OVERRUN  UINT32_C(0x00000004)
#define ROBOT_FAULT_HARDWARE         UINT32_C(0x00000008)
#define ROBOT_FAULT_COMMUNICATION    UINT32_C(0x00000010)
#define ROBOT_FAULT_OBSTACLE_SENSOR  UINT32_C(0x00000020)
#define ROBOT_FAULT_IMU_SENSOR       UINT32_C(0x00000040)
#define ROBOT_FAULT_ESTOP            UINT32_C(0x00000080)
#define ROBOT_FAULT_INTERNAL         UINT32_C(0x80000000)

#define ROBOT_FAULT_CLEARABLE_MASK (ROBOT_FAULT_COMMAND_TIMEOUT | \
                                    ROBOT_FAULT_SCHEDULER | \
                                    ROBOT_FAULT_CONTROL_OVERRUN | \
                                    ROBOT_FAULT_HARDWARE | \
                                    ROBOT_FAULT_COMMUNICATION | \
                                    ROBOT_FAULT_OBSTACLE_SENSOR | \
                                    ROBOT_FAULT_IMU_SENSOR | \
                                    ROBOT_FAULT_INTERNAL)

typedef uint32_t RobotMotionInhibitMask;

#define ROBOT_MOTION_INHIBIT_NONE                UINT32_C(0x00000000)
#define ROBOT_MOTION_INHIBIT_OBSTACLE_FRONT      UINT32_C(0x00000001)
#define ROBOT_MOTION_INHIBIT_OBSTACLE_SENSOR     UINT32_C(0x00000002)

/**
 * @brief 可选传感器安全项对运动闸门的阻断策略。
 *
 * 该策略只能放宽 IMU/ToF 这类可选传感器条件，不能绕过急停、命令超时、
 * 调度、控制、通信、硬件或内部故障。传感器故障和禁止位仍保留在诊断快照中。
 */
typedef struct
{
  /** IMU 离线或数据超时是否阻止底盘运动。 */
  bool imu_health_blocks_motion;
  /** 任一路 ToF 离线或数据超时是否阻止底盘运动。 */
  bool obstacle_health_blocks_motion;
  /** 前方 ToF 检测到障碍物是否阻止底盘运动。 */
  bool obstacle_front_blocks_motion;
} RobotMotionSafetyPolicy;

typedef struct
{
  /** 当前状态机状态。 */
  RobotState state;
  /** 已锁存故障位图。 */
  RobotFaultMask active_faults;
  /** 传感器/安全策略运动禁止位图。 */
  RobotMotionInhibitMask motion_inhibits;
  /** 最近一次有效命令的本地毫秒时间戳。 */
  uint32_t last_command_ms;
  /** 是否曾经收到过有效命令。 */
  bool command_seen;
  /** 当前时刻是否满足最终运动闸门。 */
  bool motion_allowed;
  /** ESTOP 故障是否仍锁存。 */
  bool estop_latched;
} RobotStateSnapshot;

/** @brief 复位状态机并进入 STANDBY。 */
bool RobotState_Init(uint32_t command_timeout_ms);
/** @brief 在服务启动前配置可选传感器对运动闸门的阻断策略。 */
bool RobotState_ConfigureMotionSafety(const RobotMotionSafetyPolicy *policy);
/** @brief 更新命令超时。 */
bool RobotState_SetCommandTimeout(uint32_t command_timeout_ms);
/** @brief 读取命令超时毫秒数。 */
uint32_t RobotState_GetCommandTimeout(void);
/** @brief 周期检查 ACTIVE 命令是否超时。 */
void RobotState_Update(uint32_t now_ms);
/** @brief 发布一条有效命令的时间戳。 */
void RobotState_NotifyCommand(uint32_t now_ms);
/** @brief 在无阻断型故障/禁止且命令新鲜时请求进入 ACTIVE。 */
bool RobotState_RequestEnable(uint32_t now_ms);
/** @brief 撤销运动使能并按故障进入 STANDBY/FAULT/ESTOP。 */
void RobotState_RequestDisable(void);
/** @brief 锁存故障；仅阻断型故障会推进到 FAULT/ESTOP。 */
void RobotState_RaiseFault(RobotFaultMask faults);
/** @brief 清除指定故障并根据剩余故障重算状态。 */
void RobotState_ClearFaults(RobotFaultMask faults);
/** @brief 锁存急停。 */
void RobotState_AssertEstop(void);
/** @brief 清除急停位，但不自动重新使能。 */
void RobotState_ReleaseEstop(void);
/** @brief 设置或清除指定运动禁止位。 */
void RobotState_SetMotionInhibit(RobotMotionInhibitMask inhibits,
                                 bool active);
/** @brief 计算当前时刻是否允许向电机输出运动目标。 */
bool RobotState_IsMotionAllowed(uint32_t now_ms);
/** @brief 获取状态机诊断快照。 */
RobotStateSnapshot RobotState_GetSnapshot(uint32_t now_ms);

#ifdef __cplusplus
}
#endif

#endif /* ROBOT_STATE_H */
