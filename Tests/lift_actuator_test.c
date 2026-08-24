/**
 * @file lift_actuator_test.c
 * @brief 升降杆非阻塞服务的主机状态机测试。
 */
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>

#include "lift_actuator.h"
#include "lift_board.h"

/** @brief 板级替身最近一次实际动作。 */
LiftBoardAction test_lift_board_action;
/** @brief 板级写动作次数，用于验证换向跨周期双低。 */
uint32_t test_lift_board_write_count;
/** @brief 强制板级写失败，覆盖驱动故障停机路径。 */
bool test_lift_board_fail_write;

#define CHECK(condition)                                                        \
  do                                                                            \
  {                                                                             \
    if (!(condition))                                                           \
    {                                                                           \
      fprintf(stderr, "CHECK failed: %s (%s:%d)\n", #condition,              \
              __FILE__, __LINE__);                                              \
      return 1;                                                                 \
    }                                                                           \
  } while (0)

/** @brief 验证上电默认 STOP，且未收到命令时周期更新不会产生运动。 */
static int TestStartupStopped(void)
{
  LiftActuatorSnapshot snapshot;

  test_lift_board_action = LIFT_BOARD_ACTION_STOP;
  test_lift_board_write_count = 0U;
  test_lift_board_fail_write = false;
  CHECK(LiftActuator_Init());
  LiftActuator_Update(10U, false);
  CHECK(test_lift_board_action == LIFT_BOARD_ACTION_STOP);
  CHECK(LiftActuator_GetSnapshot(10U, &snapshot));
  CHECK(snapshot.actual_action == LIFT_ACTUATOR_ACTION_STOP);
  CHECK((snapshot.status_flags & LIFT_ACTUATOR_STATUS_INITIALIZED) != 0U);
  CHECK((snapshot.status_flags & LIFT_ACTUATOR_STATUS_COMMAND_SEEN) == 0U);
  return 0;
}

/** @brief 验证 UP 在 TTL 内生效，并在边界到期时自动双低。 */
static int TestCommandTimeout(void)
{
  LiftActuatorSnapshot snapshot;

  CHECK(LiftActuator_Init());
  CHECK(LiftActuator_SubmitCommand(LIFT_ACTUATOR_ACTION_UP, 6U, 100U, 1000U));
  LiftActuator_Update(1000U, false);
  CHECK(test_lift_board_action == LIFT_BOARD_ACTION_UP);
  LiftActuator_Update(1099U, false);
  CHECK(test_lift_board_action == LIFT_BOARD_ACTION_UP);
  LiftActuator_Update(1100U, false);
  CHECK(test_lift_board_action == LIFT_BOARD_ACTION_STOP);
  CHECK(LiftActuator_GetSnapshot(1100U, &snapshot));
  CHECK(snapshot.requested_action == LIFT_ACTUATOR_ACTION_UP);
  CHECK(snapshot.actual_action == LIFT_ACTUATOR_ACTION_STOP);
  CHECK(snapshot.source == 6U);
  CHECK(snapshot.command_age_ms == 100U);
  CHECK((snapshot.status_flags & LIFT_ACTUATOR_STATUS_TIMEOUT_STOP) != 0U);
  return 0;
}

/** @brief 验证 UP 到 DOWN 必须先保持一个 App 周期的 STOP。 */
static int TestDirectionDeadTime(void)
{
  CHECK(LiftActuator_Init());
  CHECK(LiftActuator_SubmitCommand(LIFT_ACTUATOR_ACTION_UP, 1U, 500U, 2000U));
  LiftActuator_Update(2000U, false);
  CHECK(test_lift_board_action == LIFT_BOARD_ACTION_UP);

  CHECK(LiftActuator_SubmitCommand(LIFT_ACTUATOR_ACTION_DOWN, 1U, 500U, 2010U));
  LiftActuator_Update(2010U, false);
  CHECK(test_lift_board_action == LIFT_BOARD_ACTION_STOP);
  LiftActuator_Update(2020U, false);
  CHECK(test_lift_board_action == LIFT_BOARD_ACTION_DOWN);
  return 0;
}

/** @brief 验证安全条件优先于仍然新鲜的运行命令。 */
static int TestSafetyStop(void)
{
  LiftActuatorSnapshot snapshot;

  CHECK(LiftActuator_Init());
  CHECK(LiftActuator_SubmitCommand(LIFT_ACTUATOR_ACTION_DOWN, 2U, 500U, 3000U));
  LiftActuator_Update(3000U, false);
  CHECK(test_lift_board_action == LIFT_BOARD_ACTION_DOWN);
  LiftActuator_Update(3010U, true);
  CHECK(test_lift_board_action == LIFT_BOARD_ACTION_STOP);
  /* 解除安全条件也不能恢复同一条旧命令。 */
  LiftActuator_Update(3020U, false);
  CHECK(test_lift_board_action == LIFT_BOARD_ACTION_STOP);
  CHECK(LiftActuator_GetSnapshot(3010U, &snapshot));
  CHECK((snapshot.status_flags & LIFT_ACTUATOR_STATUS_SAFETY_STOP) != 0U);

  CHECK(LiftActuator_SubmitCommand(LIFT_ACTUATOR_ACTION_DOWN, 2U, 500U, 3030U));
  LiftActuator_Update(3030U, false);
  CHECK(test_lift_board_action == LIFT_BOARD_ACTION_DOWN);
  return 0;
}

/** @brief 验证非法动作、STOP 非零 TTL 和运行零 TTL 不进入邮箱。 */
static int TestInputValidation(void)
{
  CHECK(LiftActuator_Init());
  CHECK(!LiftActuator_SubmitCommand((LiftActuatorAction)3U, 0U, 100U, 0U));
  CHECK(!LiftActuator_SubmitCommand(LIFT_ACTUATOR_ACTION_STOP, 0U, 1U, 0U));
  CHECK(!LiftActuator_SubmitCommand(LIFT_ACTUATOR_ACTION_UP, 0U, 0U, 0U));
  CHECK(LiftActuator_SubmitCommand(LIFT_ACTUATOR_ACTION_STOP, 0U, 0U, 0U));
  return 0;
}

/** @brief 验证板级写失败会双低并作废当前命令，不能自动重试启动。 */
static int TestDriverFailureStopsAndCancels(void)
{
  LiftActuatorSnapshot snapshot;

  CHECK(LiftActuator_Init());
  CHECK(LiftActuator_SubmitCommand(LIFT_ACTUATOR_ACTION_UP, 1U, 500U, 4000U));
  test_lift_board_fail_write = true;
  LiftActuator_Update(4000U, false);
  CHECK(test_lift_board_action == LIFT_BOARD_ACTION_STOP);
  CHECK(LiftActuator_GetSnapshot(4000U, &snapshot));
  CHECK((snapshot.status_flags & LIFT_ACTUATOR_STATUS_DRIVER_ERROR) != 0U);

  test_lift_board_fail_write = false;
  LiftActuator_Update(4010U, false);
  CHECK(test_lift_board_action == LIFT_BOARD_ACTION_STOP);
  return 0;
}

int main(void)
{
  CHECK(TestStartupStopped() == 0);
  CHECK(TestCommandTimeout() == 0);
  CHECK(TestDirectionDeadTime() == 0);
  CHECK(TestSafetyStop() == 0);
  CHECK(TestInputValidation() == 0);
  CHECK(TestDriverFailureStopsAndCancels() == 0);
  puts("lift_actuator_test: PASS");
  return 0;
}
