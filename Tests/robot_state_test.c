/**
 * @file robot_state_test.c
 * @brief JINGFANG 巡检机器人 robot_state_test.c 主机测试。
 *
 * 本文件使用 UTF-8 中文 Doxygen 注释，说明测试夹具、输入边界和回归目标。
 */
#include "robot_state.h"

#include <assert.h>
#include <stdint.h>
#include <stdio.h>

/** @brief 验证安全状态启用条件和命令超时自动禁止运动。 */
static void Test_EnableAndCommandTimeout(void)
{
  RobotStateSnapshot snapshot;

  assert(RobotState_Init(250U));
  snapshot = RobotState_GetSnapshot(0U);
  assert(snapshot.state == ROBOT_STATE_STANDBY);
  assert(!snapshot.motion_allowed);

  RobotState_NotifyCommand(100U);
  assert(RobotState_RequestEnable(100U));
  assert(RobotState_IsMotionAllowed(349U));

  RobotState_Update(350U);
  snapshot = RobotState_GetSnapshot(350U);
  assert(snapshot.state == ROBOT_STATE_FAULT);
  assert((snapshot.active_faults & ROBOT_FAULT_COMMAND_TIMEOUT) != 0U);
  assert(!snapshot.motion_allowed);

  RobotState_ClearFaults(ROBOT_FAULT_COMMAND_TIMEOUT);
  snapshot = RobotState_GetSnapshot(350U);
  assert(snapshot.state == ROBOT_STATE_STANDBY);
}

/** @brief 验证锁存故障阻止重新进入 ACTIVE。 */
static void Test_FaultBlocksEnable(void)
{
  assert(RobotState_Init(250U));
  RobotState_NotifyCommand(10U);
  RobotState_RaiseFault(ROBOT_FAULT_HARDWARE);
  assert(!RobotState_RequestEnable(10U));
  assert(!RobotState_IsMotionAllowed(10U));
}

/** @brief 验证毫秒 tick 回绕不破坏样本年龄判断。 */
static void Test_TimeWraparound(void)
{
  const uint32_t command_time = UINT32_MAX - 10U;

  assert(RobotState_Init(250U));
  RobotState_NotifyCommand(command_time);
  assert(RobotState_RequestEnable(command_time));
  assert(RobotState_IsMotionAllowed(5U));
}

/** @brief 验证并发任务刚发布的略新时间戳不会被无符号下溢误判为超时。 */
static void Test_SlightlyFutureCommandTimestamp(void)
{
  assert(RobotState_Init(250U));
  RobotState_NotifyCommand(102U);
  assert(RobotState_RequestEnable(100U));
  assert(RobotState_IsMotionAllowed(100U));
}

/** @brief 验证瞬时运动禁止不会被误记为锁存故障。 */
static void Test_MotionInhibitIsNotLatchedFault(void)
{
  RobotStateSnapshot snapshot;

  assert(RobotState_Init(250U));
  RobotState_NotifyCommand(10U);
  RobotState_SetMotionInhibit(ROBOT_MOTION_INHIBIT_OBSTACLE_FRONT, true);
  assert(!RobotState_RequestEnable(10U));
  RobotState_SetMotionInhibit(ROBOT_MOTION_INHIBIT_OBSTACLE_FRONT, false);
  assert(RobotState_RequestEnable(10U));

  RobotState_SetMotionInhibit(ROBOT_MOTION_INHIBIT_OBSTACLE_FRONT, true);
  snapshot = RobotState_GetSnapshot(10U);
  assert(snapshot.state == ROBOT_STATE_ACTIVE);
  assert(snapshot.active_faults == ROBOT_FAULT_NONE);
  assert((snapshot.motion_inhibits &
          ROBOT_MOTION_INHIBIT_OBSTACLE_FRONT) != 0U);
  assert(!snapshot.motion_allowed);

  RobotState_SetMotionInhibit(ROBOT_MOTION_INHIBIT_OBSTACLE_FRONT, false);
  snapshot = RobotState_GetSnapshot(10U);
  assert(snapshot.state == ROBOT_STATE_ACTIVE);
  assert(snapshot.motion_inhibits == ROBOT_MOTION_INHIBIT_NONE);
  assert(snapshot.motion_allowed);
}

/** @brief 验证清除一个禁止位不会清掉其他禁止原因。 */
static void Test_MotionInhibitBitsDoNotClearEachOther(void)
{
  RobotStateSnapshot snapshot;

  assert(RobotState_Init(250U));
  RobotState_NotifyCommand(10U);
  RobotState_SetMotionInhibit(ROBOT_MOTION_INHIBIT_OBSTACLE_FRONT, true);
  RobotState_SetMotionInhibit(ROBOT_MOTION_INHIBIT_OBSTACLE_SENSOR, true);

  RobotState_SetMotionInhibit(ROBOT_MOTION_INHIBIT_OBSTACLE_FRONT, false);
  snapshot = RobotState_GetSnapshot(10U);
  assert((snapshot.motion_inhibits &
          ROBOT_MOTION_INHIBIT_OBSTACLE_FRONT) == 0U);
  assert((snapshot.motion_inhibits &
          ROBOT_MOTION_INHIBIT_OBSTACLE_SENSOR) != 0U);
  assert(!RobotState_RequestEnable(10U));

  RobotState_SetMotionInhibit(ROBOT_MOTION_INHIBIT_OBSTACLE_SENSOR, false);
  assert(RobotState_RequestEnable(10U));
}

/** @brief 验证避障故障恢复后仍需显式重新使能。 */
static void Test_RecoveredObstacleFaultDoesNotAutoEnable(void)
{
  RobotStateSnapshot snapshot;

  assert(RobotState_Init(250U));
  RobotState_NotifyCommand(10U);
  assert(RobotState_RequestEnable(10U));

  RobotState_RaiseFault(ROBOT_FAULT_OBSTACLE_SENSOR);
  RobotState_ClearFaults(ROBOT_FAULT_OBSTACLE_SENSOR);
  snapshot = RobotState_GetSnapshot(10U);
  assert(snapshot.state == ROBOT_STATE_STANDBY);
  assert(snapshot.active_faults == ROBOT_FAULT_NONE);
  assert(!snapshot.motion_allowed);
}

/** @brief 验证 ACTIVE 状态下清除不存在的故障不会被健康回调改回 STANDBY。 */
static void Test_ClearAbsentFaultKeepsActive(void)
{
  RobotStateSnapshot snapshot;

  assert(RobotState_Init(250U));
  RobotState_NotifyCommand(10U);
  assert(RobotState_RequestEnable(10U));

  RobotState_ClearFaults(ROBOT_FAULT_IMU_SENSOR);
  snapshot = RobotState_GetSnapshot(10U);
  assert(snapshot.state == ROBOT_STATE_ACTIVE);
  assert(snapshot.active_faults == ROBOT_FAULT_NONE);
  assert(snapshot.motion_allowed);
}

/** @brief 建图策略允许 IMU/ToF 离线，但不能放过硬件故障和急停。 */
static void Test_MappingPolicyOnlyBypassesOptionalSensors(void)
{
  const RobotMotionSafetyPolicy policy = {
    .imu_health_blocks_motion = false,
    .obstacle_health_blocks_motion = false,
    .obstacle_front_blocks_motion = false
  };
  const RobotMotionSafetyPolicy strict_policy = {
    .imu_health_blocks_motion = true,
    .obstacle_health_blocks_motion = true,
    .obstacle_front_blocks_motion = true
  };
  RobotStateSnapshot snapshot;

  assert(RobotState_Init(250U));
  assert(RobotState_ConfigureMotionSafety(&policy));
  RobotState_RaiseFault(ROBOT_FAULT_IMU_SENSOR |
                        ROBOT_FAULT_OBSTACLE_SENSOR);
  RobotState_SetMotionInhibit(ROBOT_MOTION_INHIBIT_OBSTACLE_SENSOR |
                              ROBOT_MOTION_INHIBIT_OBSTACLE_FRONT,
                              true);
  snapshot = RobotState_GetSnapshot(100U);
  assert(snapshot.state == ROBOT_STATE_STANDBY);
  assert((snapshot.active_faults & ROBOT_FAULT_IMU_SENSOR) != 0U);
  assert((snapshot.active_faults & ROBOT_FAULT_OBSTACLE_SENSOR) != 0U);

  RobotState_NotifyCommand(100U);
  /* 收到命令后禁止运行时改写安全策略，且失败不能破坏已提交策略。 */
  assert(!RobotState_ConfigureMotionSafety(&strict_policy));
  assert(RobotState_RequestEnable(100U));
  assert(RobotState_IsMotionAllowed(100U));

  /* 传感器在 ACTIVE 期间掉线也只保留诊断，不得把状态推回 FAULT。 */
  RobotState_ClearFaults(ROBOT_FAULT_IMU_SENSOR |
                         ROBOT_FAULT_OBSTACLE_SENSOR);
  RobotState_SetMotionInhibit(ROBOT_MOTION_INHIBIT_OBSTACLE_SENSOR |
                              ROBOT_MOTION_INHIBIT_OBSTACLE_FRONT,
                              false);
  RobotState_RaiseFault(ROBOT_FAULT_IMU_SENSOR |
                        ROBOT_FAULT_OBSTACLE_SENSOR);
  RobotState_SetMotionInhibit(ROBOT_MOTION_INHIBIT_OBSTACLE_SENSOR |
                              ROBOT_MOTION_INHIBIT_OBSTACLE_FRONT,
                              true);
  snapshot = RobotState_GetSnapshot(105U);
  assert(snapshot.state == ROBOT_STATE_ACTIVE);
  assert(snapshot.motion_allowed);

  RobotState_RaiseFault(ROBOT_FAULT_HARDWARE);
  snapshot = RobotState_GetSnapshot(110U);
  assert(snapshot.state == ROBOT_STATE_FAULT);
  assert(!snapshot.motion_allowed);

  RobotState_ClearFaults(ROBOT_FAULT_HARDWARE);
  RobotState_AssertEstop();
  snapshot = RobotState_GetSnapshot(120U);
  assert(snapshot.state == ROBOT_STATE_ESTOP);
  assert(!snapshot.motion_allowed);
}

/** @brief 复现通信恢复后仍被锁存故障阻断，证明普通零速清超时并不能恢复使能。 */
static void Test_CommunicationFaultNeedsExplicitRecovery(void)
{
  assert(RobotState_Init(250U));
  RobotState_RaiseFault(ROBOT_FAULT_COMMUNICATION);
  /* 模拟接收到零速帧：刷新命令并只清超时。 */
  RobotState_NotifyCommand(100U);
  RobotState_ClearFaults(ROBOT_FAULT_COMMAND_TIMEOUT);
  assert(!RobotState_RequestEnable(100U));
  RobotStateSnapshot snapshot = RobotState_GetSnapshot(100U);
  assert(snapshot.state == ROBOT_STATE_FAULT);
  assert(snapshot.active_faults == ROBOT_FAULT_COMMUNICATION);
  RobotState_ClearFaults(ROBOT_FAULT_COMMUNICATION);
  assert(RobotState_GetSnapshot(100U).state == ROBOT_STATE_STANDBY);
  assert(!RobotState_IsMotionAllowed(100U)); /* 故障清除不能自动恢复旧输出 */
  assert(RobotState_RequestEnable(100U));
  /* 同时存在硬件故障时，通信故障的清除不得越过其他安全条件。 */
  RobotState_RaiseFault(ROBOT_FAULT_COMMUNICATION | ROBOT_FAULT_HARDWARE);
  RobotState_ClearFaults(ROBOT_FAULT_COMMUNICATION);
  assert(!RobotState_RequestEnable(100U));
}

/** @brief 运行本文件的全部回归用例；任一 assert 失败都会返回非零结果。 */
int main(void)
{
  Test_EnableAndCommandTimeout();
  Test_FaultBlocksEnable();
  Test_TimeWraparound();
  Test_SlightlyFutureCommandTimestamp();
  Test_MotionInhibitIsNotLatchedFault();
  Test_MotionInhibitBitsDoNotClearEachOther();
  Test_RecoveredObstacleFaultDoesNotAutoEnable();
  Test_ClearAbsentFaultKeepsActive();
  Test_MappingPolicyOnlyBypassesOptionalSensors();
  Test_CommunicationFaultNeedsExplicitRecovery();
  puts("robot_state_test: PASS");
  return 0;
}
