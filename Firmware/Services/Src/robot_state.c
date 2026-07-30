#include "robot_state.h"

#include <stdatomic.h>

static _Atomic uint32_t state_value = ROBOT_STATE_BOOT;
static _Atomic uint32_t active_faults = ROBOT_FAULT_NONE;
static _Atomic uint32_t motion_inhibits = ROBOT_MOTION_INHIBIT_NONE;
static _Atomic uint32_t last_command_ms = 0U;
static _Atomic uint32_t command_timeout_ms = 0U;
static _Atomic bool command_seen = false;

static bool RobotState_IsCommandFresh(uint32_t now_ms)
{
  uint32_t last_command;
  uint32_t timeout;

  if (!atomic_load_explicit(&command_seen, memory_order_acquire))
  {
    return false;
  }

  last_command = atomic_load_explicit(&last_command_ms, memory_order_relaxed);
  timeout = atomic_load_explicit(&command_timeout_ms, memory_order_relaxed);
  return ((uint32_t)(now_ms - last_command) < timeout);
}

bool RobotState_Init(uint32_t timeout_ms)
{
  if (timeout_ms == 0U)
  {
    return false;
  }

  atomic_store(&active_faults, ROBOT_FAULT_NONE);
  atomic_store(&motion_inhibits, ROBOT_MOTION_INHIBIT_NONE);
  atomic_store(&last_command_ms, 0U);
  atomic_store(&command_timeout_ms, timeout_ms);
  atomic_store(&command_seen, false);
  atomic_store(&state_value, ROBOT_STATE_STANDBY);
  return true;
}

void RobotState_Update(uint32_t now_ms)
{
  if ((RobotState)atomic_load(&state_value) != ROBOT_STATE_ACTIVE)
  {
    return;
  }

  if (!RobotState_IsCommandFresh(now_ms))
  {
    RobotState_RaiseFault(ROBOT_FAULT_COMMAND_TIMEOUT);
  }
}

void RobotState_NotifyCommand(uint32_t now_ms)
{
  atomic_store_explicit(&last_command_ms, now_ms, memory_order_relaxed);
  atomic_store_explicit(&command_seen, true, memory_order_release);
}

bool RobotState_RequestEnable(uint32_t now_ms)
{
  uint32_t expected_state = ROBOT_STATE_STANDBY;

  if (atomic_load(&active_faults) != ROBOT_FAULT_NONE)
  {
    return false;
  }

  if (atomic_load(&motion_inhibits) != ROBOT_MOTION_INHIBIT_NONE)
  {
    return false;
  }

  if (!RobotState_IsCommandFresh(now_ms))
  {
    RobotState_RaiseFault(ROBOT_FAULT_COMMAND_TIMEOUT);
    return false;
  }

  return atomic_compare_exchange_strong(&state_value,
                                         &expected_state,
                                         ROBOT_STATE_ACTIVE);
}

void RobotState_RequestDisable(void)
{
  RobotState next_state = (atomic_load(&active_faults) == ROBOT_FAULT_NONE)
                            ? ROBOT_STATE_STANDBY
                            : ROBOT_STATE_FAULT;
  atomic_store(&state_value, (uint32_t)next_state);
}

void RobotState_RaiseFault(RobotFaultMask faults)
{
  if (faults == ROBOT_FAULT_NONE)
  {
    return;
  }

  atomic_fetch_or(&active_faults, faults);
  atomic_store(&state_value, ROBOT_STATE_FAULT);
}

void RobotState_ClearFaults(RobotFaultMask faults)
{
  uint32_t remaining_faults;
  uint32_t expected_state;

  if (faults == ROBOT_FAULT_NONE)
  {
    return;
  }

  remaining_faults = atomic_fetch_and(&active_faults, ~faults) & ~faults;
  if (remaining_faults != ROBOT_FAULT_NONE)
  {
    return;
  }

  expected_state = ROBOT_STATE_FAULT;
  (void)atomic_compare_exchange_strong(&state_value,
                                        &expected_state,
                                        ROBOT_STATE_STANDBY);

  if (atomic_load(&active_faults) != ROBOT_FAULT_NONE)
  {
    atomic_store(&state_value, ROBOT_STATE_FAULT);
  }
}

void RobotState_SetMotionInhibit(RobotMotionInhibitMask inhibits,
                                 bool active)
{
  if (inhibits == ROBOT_MOTION_INHIBIT_NONE)
  {
    return;
  }

  if (active)
  {
    atomic_fetch_or(&motion_inhibits, inhibits);
  }
  else
  {
    atomic_fetch_and(&motion_inhibits, ~inhibits);
  }
}

bool RobotState_IsMotionAllowed(uint32_t now_ms)
{
  if ((RobotState)atomic_load(&state_value) != ROBOT_STATE_ACTIVE)
  {
    return false;
  }

  if (atomic_load(&active_faults) != ROBOT_FAULT_NONE)
  {
    return false;
  }

  if (atomic_load(&motion_inhibits) != ROBOT_MOTION_INHIBIT_NONE)
  {
    return false;
  }

  return RobotState_IsCommandFresh(now_ms);
}

RobotStateSnapshot RobotState_GetSnapshot(uint32_t now_ms)
{
  RobotStateSnapshot snapshot;

  snapshot.state = (RobotState)atomic_load(&state_value);
  snapshot.active_faults = atomic_load(&active_faults);
  snapshot.motion_inhibits = atomic_load(&motion_inhibits);
  snapshot.last_command_ms = atomic_load(&last_command_ms);
  snapshot.command_seen = atomic_load(&command_seen);
  snapshot.motion_allowed = RobotState_IsMotionAllowed(now_ms);
  return snapshot;
}
