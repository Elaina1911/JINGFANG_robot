#include "motor_output.h"

#include "motor_board.h"
#include "robot_state.h"

static bool motor_output_initialized = false;

static void MotorOutput_HandleWriteFailure(void)
{
  (void)MotorBoard_StopAll(RZ7889_STOP_COAST);
  RobotState_RaiseFault(ROBOT_FAULT_HARDWARE);
}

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

  /* Close the race with a concurrently raised fault or motion inhibit. */
  if (!RobotState_IsMotionAllowed(now_ms))
  {
    (void)MotorBoard_StopAll(RZ7889_STOP_COAST);
    return false;
  }

  return true;
}

void MotorOutput_EnforceSafety(uint32_t now_ms)
{
  if (motor_output_initialized && !RobotState_IsMotionAllowed(now_ms) &&
      !MotorBoard_StopAll(RZ7889_STOP_COAST))
  {
    MotorOutput_HandleWriteFailure();
  }
}

void MotorOutput_Coast(void)
{
  if (motor_output_initialized &&
      !MotorBoard_StopAll(RZ7889_STOP_COAST))
  {
    MotorOutput_HandleWriteFailure();
  }
}

void MotorOutput_Brake(void)
{
  if (motor_output_initialized &&
      !MotorBoard_StopAll(RZ7889_STOP_BRAKE))
  {
    MotorOutput_HandleWriteFailure();
  }
}
