/**
 * @file motor_output.c
 * @brief 电机输出安全闸门和硬件写失败处理。
 *
 * 本文件使用 UTF-8 中文 Doxygen 注释，说明控制计算、限幅和安全边界。
 */
#include "motor_output.h"

#include "motor_board.h"
#include "robot_state.h"

static bool motor_output_initialized = false;

/** @brief 发生 PWM/驱动写失败时先 coast 停止双轮并锁存 HARDWARE 故障。 */
static void MotorOutput_HandleWriteFailure(void)
{
  (void)MotorBoard_StopAll(RZ7889_STOP_COAST);
  RobotState_RaiseFault(ROBOT_FAULT_HARDWARE);
}

/** @brief 绑定两路方向配置并启动 PWM；重复初始化被拒绝。 */
bool MotorOutput_Init(bool left_direction_inverted,
                      bool right_direction_inverted)
{
  MotorBoardConfig config = {
    .left_direction_inverted = left_direction_inverted,
    .right_direction_inverted = right_direction_inverted
  };

  if (motor_output_initialized || !MotorBoard_Init(&config))
  {
    return false;
  }

  motor_output_initialized = true;
  return true;
}

/**
 * @brief 在写 PWM 前后各检查一次 RobotState 安全闸门，再设置左右轮占空比。
 *
 * 第二次检查用于收窄“检查通过但并发任务刚置故障”的竞态窗口；发现不允许运动
 * 时立即 coast，且不把失败当作可继续沿用上一周期输出。
 */
bool MotorOutput_SetDuty(int16_t left_duty,
                         int16_t right_duty,
                         uint32_t now_ms)
{
  if (!motor_output_initialized)
  {
    return false;
  }

  if (!RobotState_IsMotionAllowed(now_ms))
  {
    (void)MotorBoard_StopAll(RZ7889_STOP_COAST);
    return false;
  }

  if (!MotorBoard_SetDuty(left_duty, right_duty))
  {
    MotorOutput_HandleWriteFailure();
    return false;
  }

  /* 关闭并发故障/禁止位在首次检查后刚被置上的竞态窗口。 */
  if (!RobotState_IsMotionAllowed(now_ms))
  {
    (void)MotorBoard_StopAll(RZ7889_STOP_COAST);
    return false;
  }

  return true;
}

/** @brief 周期性强制检查闸门；不允许运动时重复写 coast 停止。 */
void MotorOutput_EnforceSafety(uint32_t now_ms)
{
  if (motor_output_initialized && !RobotState_IsMotionAllowed(now_ms) &&
      !MotorBoard_StopAll(RZ7889_STOP_COAST))
  {
    MotorOutput_HandleWriteFailure();
  }
}

/** @brief 无动力滑行停止双轮。 */
void MotorOutput_Coast(void)
{
  if (motor_output_initialized &&
      !MotorBoard_StopAll(RZ7889_STOP_COAST))
  {
    MotorOutput_HandleWriteFailure();
  }
}

/** @brief FI/BI 同时置高形成 RZ7889 电气刹车。 */
void MotorOutput_Brake(void)
{
  if (motor_output_initialized &&
      !MotorBoard_StopAll(RZ7889_STOP_BRAKE))
  {
    MotorOutput_HandleWriteFailure();
  }
}
