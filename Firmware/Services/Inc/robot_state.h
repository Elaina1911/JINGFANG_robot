#ifndef ROBOT_STATE_H
#define ROBOT_STATE_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum
{
  ROBOT_STATE_BOOT = 0,
  ROBOT_STATE_STANDBY,
  ROBOT_STATE_ACTIVE,
  ROBOT_STATE_FAULT
} RobotState;

typedef uint32_t RobotFaultMask;

#define ROBOT_FAULT_NONE             UINT32_C(0x00000000)
#define ROBOT_FAULT_COMMAND_TIMEOUT  UINT32_C(0x00000001)
#define ROBOT_FAULT_SCHEDULER        UINT32_C(0x00000002)
#define ROBOT_FAULT_CONTROL_OVERRUN  UINT32_C(0x00000004)
#define ROBOT_FAULT_HARDWARE         UINT32_C(0x00000008)
#define ROBOT_FAULT_COMMUNICATION    UINT32_C(0x00000010)
#define ROBOT_FAULT_OBSTACLE_SENSOR  UINT32_C(0x00000020)
#define ROBOT_FAULT_IMU_SENSOR       UINT32_C(0x00000040)
#define ROBOT_FAULT_INTERNAL         UINT32_C(0x80000000)

typedef uint32_t RobotMotionInhibitMask;

#define ROBOT_MOTION_INHIBIT_NONE                UINT32_C(0x00000000)
#define ROBOT_MOTION_INHIBIT_OBSTACLE_FRONT      UINT32_C(0x00000001)
#define ROBOT_MOTION_INHIBIT_OBSTACLE_SENSOR     UINT32_C(0x00000002)

typedef struct
{
  RobotState state;
  RobotFaultMask active_faults;
  RobotMotionInhibitMask motion_inhibits;
  uint32_t last_command_ms;
  bool command_seen;
  bool motion_allowed;
} RobotStateSnapshot;

bool RobotState_Init(uint32_t command_timeout_ms);
void RobotState_Update(uint32_t now_ms);
void RobotState_NotifyCommand(uint32_t now_ms);
bool RobotState_RequestEnable(uint32_t now_ms);
void RobotState_RequestDisable(void);
void RobotState_RaiseFault(RobotFaultMask faults);
void RobotState_ClearFaults(RobotFaultMask faults);
void RobotState_SetMotionInhibit(RobotMotionInhibitMask inhibits,
                                 bool active);
bool RobotState_IsMotionAllowed(uint32_t now_ms);
RobotStateSnapshot RobotState_GetSnapshot(uint32_t now_ms);

#ifdef __cplusplus
}
#endif

#endif /* ROBOT_STATE_H */
