#include "robot_state.h"

#include <assert.h>
#include <stdint.h>
#include <stdio.h>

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

static void Test_FaultBlocksEnable(void)
{
  assert(RobotState_Init(250U));
  RobotState_NotifyCommand(10U);
  RobotState_RaiseFault(ROBOT_FAULT_HARDWARE);
  assert(!RobotState_RequestEnable(10U));
  assert(!RobotState_IsMotionAllowed(10U));
}

static void Test_TimeWraparound(void)
{
  const uint32_t command_time = UINT32_MAX - 10U;

  assert(RobotState_Init(250U));
  RobotState_NotifyCommand(command_time);
  assert(RobotState_RequestEnable(command_time));
  assert(RobotState_IsMotionAllowed(5U));
}

int main(void)
{
  Test_EnableAndCommandTimeout();
  Test_FaultBlocksEnable();
  Test_TimeWraparound();
  puts("robot_state_test: PASS");
  return 0;
}
