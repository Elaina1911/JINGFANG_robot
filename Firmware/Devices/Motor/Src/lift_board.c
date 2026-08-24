/**
 * @file lift_board.c
 * @brief 新板 DRV3 升降杆 PA1/PA0 高低电平驱动实现。
 */
#include "lift_board.h"

#include "main.h"

/** @brief 板级驱动是否已完成上电双低初始化。 */
static bool lift_board_initialized;

/** @brief 同时清零 FI/BI，作为上电、停机和换向的不可绕过基础动作。 */
void LiftBoard_EmergencyStop(void)
{
  /* 当前原理图两脚同属 GPIOA，一次 BSRR 写入可同步清零。 */
  HAL_GPIO_WritePin(DRV3_FI_GPIO_Port,
                    DRV3_FI_Pin | DRV3_BI_Pin,
                    GPIO_PIN_RESET);
}

/** @brief 确认 CubeMX 已配置的 GPIO 处于安全双低状态。 */
bool LiftBoard_Init(void)
{
  LiftBoard_EmergencyStop();
  lift_board_initialized = true;
  return true;
}

/** @brief 将 STOP/UP/DOWN 映射为双低、FI 高或 BI 高。 */
bool LiftBoard_SetAction(LiftBoardAction action)
{
  if (!lift_board_initialized || (action > LIFT_BOARD_ACTION_DOWN))
  {
    LiftBoard_EmergencyStop();
    return false;
  }

  /* 任何目标都从双低开始，绝不允许 FI/BI 同时为高。 */
  LiftBoard_EmergencyStop();
  if (action == LIFT_BOARD_ACTION_UP)
  {
    HAL_GPIO_WritePin(DRV3_FI_GPIO_Port, DRV3_FI_Pin, GPIO_PIN_SET);
  }
  else if (action == LIFT_BOARD_ACTION_DOWN)
  {
    HAL_GPIO_WritePin(DRV3_BI_GPIO_Port, DRV3_BI_Pin, GPIO_PIN_SET);
  }

  return true;
}
