/**
 * @file lift_board.h
 * @brief DRV3 升降杆双 GPIO 板级驱动接口。
 *
 * 正式硬件使用 PA1/DRV3_FI 和 PA0/DRV3_BI。该层只负责安全写入两根方向线，
 * 不处理串口协议、命令超时或机器人状态。
 */
#ifndef LIFT_BOARD_H
#define LIFT_BOARD_H

#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/** @brief DRV3 两根输入线对应的实际输出动作。 */
typedef enum
{
  LIFT_BOARD_ACTION_STOP = 0,
  LIFT_BOARD_ACTION_UP,
  LIFT_BOARD_ACTION_DOWN
} LiftBoardAction;

/** @brief 初始化升降杆输出并无条件写入 FI=0、BI=0。 */
bool LiftBoard_Init(void);

/**
 * @brief 写入升降杆动作。
 * @note 每次切换都先写双低；方向反转的完整死区由上层跨控制周期保证。
 */
bool LiftBoard_SetAction(LiftBoardAction action);

/** @brief 不依赖初始化状态，立即把 PA1/PA0 写为双低。 */
void LiftBoard_EmergencyStop(void);

#ifdef __cplusplus
}
#endif

#endif /* LIFT_BOARD_H */
