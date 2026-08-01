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

/** @brief 运行本文件的全部回归用例；任一 assert 失败都会返回非零结果。 */
int main(void)
{
  Test_EnableAndCommandTimeout();
  Test_FaultBlocksEnable();
  Test_TimeWraparound();
  Test_MotionInhibitIsNotLatchedFault();
  Test_MotionInhibitBitsDoNotClearEachOther();
  Test_RecoveredObstacleFaultDoesNotAutoEnable();
  Test_ClearAbsentFaultKeepsActive();
  puts("robot_state_test: PASS");
  return 0;
}
