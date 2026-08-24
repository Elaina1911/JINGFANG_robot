/**
 * @file lift_actuator_board_stub.c
 * @brief 升降杆服务主机测试使用的无硬件板级替身。
 */
#include "lift_board.h"

#include <stdint.h>

extern LiftBoardAction test_lift_board_action;
extern uint32_t test_lift_board_write_count;
extern bool test_lift_board_fail_write;

bool LiftBoard_Init(void)
{
  test_lift_board_action = LIFT_BOARD_ACTION_STOP;
  return true;
}

bool LiftBoard_SetAction(LiftBoardAction action)
{
  test_lift_board_write_count++;
  if (test_lift_board_fail_write)
  {
    test_lift_board_action = LIFT_BOARD_ACTION_STOP;
    return false;
  }
  test_lift_board_action = action;
  return true;
}

void LiftBoard_EmergencyStop(void)
{
  test_lift_board_action = LIFT_BOARD_ACTION_STOP;
}
