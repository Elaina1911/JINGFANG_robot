/**
 * @file motor_output_test.c
 * @brief JINGFANG 巡检机器人 motor_output_test.c 主机测试。
 *
 * 本文件使用 UTF-8 中文 Doxygen 注释，说明测试夹具、输入边界和回归目标。
 */
#include "motor_output.h"

#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>

#include "motor_board.h"
#include "robot_state.h"

static bool board_init_result = true;
static bool board_write_result = true;
static bool board_stop_result = true;
static bool board_left_inverted;
static bool board_right_inverted;
static int16_t board_left_duty;
static int16_t board_right_duty;
static unsigned int board_write_calls;
static unsigned int board_stop_calls;
static Rz7889StopMode board_last_stop_mode;
static bool motion_allowed_values[4];
static unsigned int motion_allowed_count;
static unsigned int motion_allowed_index;
static RobotFaultMask raised_faults;

/** @brief 提供电机板级测试桩，记录控制器对硬件输出接口的调用。 */
bool MotorBoard_Init(const MotorBoardConfig *config)
{
  assert(config != NULL);
  board_left_inverted = config->left_direction_inverted;
  board_right_inverted = config->right_direction_inverted;
  return board_init_result;
}

/** @brief 提供电机板级测试桩，记录控制器对硬件输出接口的调用。 */
bool MotorBoard_SetDuty(int16_t left_duty, int16_t right_duty)
{
  board_left_duty = left_duty;
  board_right_duty = right_duty;
  board_write_calls++;
  return board_write_result;
}

/** @brief 提供电机板级测试桩，记录控制器对硬件输出接口的调用。 */
bool MotorBoard_StopAll(Rz7889StopMode mode)
{
  board_last_stop_mode = mode;
  board_stop_calls++;
  return board_stop_result;
}

/** @brief 提供机器人安全状态测试桩，控制并记录运动闸门或故障上报。 */
bool RobotState_IsMotionAllowed(uint32_t now_ms)
{
  (void)now_ms;
  assert(motion_allowed_index < motion_allowed_count);
  return motion_allowed_values[motion_allowed_index++];
}

/** @brief 提供机器人安全状态测试桩，控制并记录运动闸门或故障上报。 */
void RobotState_RaiseFault(RobotFaultMask faults)
{
  raised_faults |= faults;
}

/** @brief 设置安全闸门桩的返回序列，覆盖先允许后拒绝等路径。 */
static void SetMotionAllowed(bool first, bool second, unsigned int count)
{
  motion_allowed_values[0] = first;
  motion_allowed_values[1] = second;
  motion_allowed_count = count;
  motion_allowed_index = 0U;
}

/** @brief 清零电机板和安全状态桩的调用记录。 */
static void ResetCalls(void)
{
  board_write_result = true;
  board_stop_result = true;
  board_write_calls = 0U;
  board_stop_calls = 0U;
  raised_faults = ROBOT_FAULT_NONE;
}

/** @brief 运行本文件的全部回归用例；任一 assert 失败都会返回非零结果。 */
int main(void)
{
  assert(MotorOutput_Init(true, false));
  assert(board_left_inverted);
  assert(!board_right_inverted);
  assert(!MotorOutput_Init(false, false));

  ResetCalls();
  SetMotionAllowed(false, false, 1U);
  assert(!MotorOutput_SetDuty(1000, 2000, 10U));
  assert(board_write_calls == 0U);
  assert(board_stop_calls == 1U);
  assert(board_last_stop_mode == RZ7889_STOP_COAST);

  ResetCalls();
  SetMotionAllowed(true, true, 2U);
  assert(MotorOutput_SetDuty(-3000, 4000, 20U));
  assert(board_write_calls == 1U);
  assert(board_left_duty == -3000);
  assert(board_right_duty == 4000);
  assert(board_stop_calls == 0U);

  ResetCalls();
  SetMotionAllowed(true, false, 2U);
  assert(!MotorOutput_SetDuty(5000, 5000, 30U));
  assert(board_write_calls == 1U);
  assert(board_stop_calls == 1U);
  assert(board_last_stop_mode == RZ7889_STOP_COAST);

  ResetCalls();
  board_write_result = false;
  SetMotionAllowed(true, true, 1U);
  assert(!MotorOutput_SetDuty(6000, 6000, 40U));
  assert(board_write_calls == 1U);
  assert(board_stop_calls == 1U);
  assert((raised_faults & ROBOT_FAULT_HARDWARE) != 0U);

  ResetCalls();
  SetMotionAllowed(false, false, 1U);
  MotorOutput_EnforceSafety(50U);
  assert(board_stop_calls == 1U);
  assert(raised_faults == ROBOT_FAULT_NONE);

  ResetCalls();
  MotorOutput_Coast();
  assert(board_stop_calls == 1U);
  assert(board_last_stop_mode == RZ7889_STOP_COAST);
  MotorOutput_Brake();
  assert(board_stop_calls == 2U);
  assert(board_last_stop_mode == RZ7889_STOP_BRAKE);

  puts("motor_output_test: ok");
  return 0;
}
