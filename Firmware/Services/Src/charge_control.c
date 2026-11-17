#include "charge_control.h"
#include <stddef.h>
#include <stdatomic.h>
#include "platform_charge.h"
#include "robot_state.h"

static ChargeControlConfig config;
static bool initialized;
static bool qualifying;
static bool cycle_seen;
static bool gpio_fault;
static uint32_t qualify_start_ms;
static uint32_t previous_cycle_ms;
static uint32_t last_disable_ms;
static bool previously_enabled;
static bool voltage_stopped;
static bool voltage_confirming;
static bool removal_confirming;
static uint32_t voltage_start_ms;
static uint32_t removal_start_ms;
static _Atomic uint32_t published_status;
static _Atomic uint32_t published_time_ms;

bool ChargeControl_Init(const ChargeControlConfig *settings, uint32_t now_ms)
{
  if (initialized || (settings == NULL) || (settings->qualify_ms == 0U) ||
      (settings->qualify_ms > INT32_MAX) || (settings->update_timeout_ms == 0U) ||
      (settings->update_timeout_ms > INT32_MAX) || (settings->off_settle_ms == 0U) ||
      (settings->off_settle_ms > INT32_MAX) || (settings->voltage_stop_mv == 0U) ||
      (settings->voltage_confirm_ms == 0U) || (settings->voltage_confirm_ms > INT32_MAX) ||
      (settings->input_removal_reset_ms == 0U) || (settings->input_removal_reset_ms > INT32_MAX))
  { return false; }
  if (!PlatformCharge_SetEnabled(false)) { return false; }
  config = *settings;
  qualifying = cycle_seen = gpio_fault = false;
  last_disable_ms = now_ms;
  previously_enabled = false;
  voltage_stopped = voltage_confirming = removal_confirming = false;
  atomic_store(&published_status, CHARGE_STATUS_INITIALIZED | CHARGE_STATUS_SAMPLE_INVALID |
                                  CHARGE_STATUS_OFF_SETTLING);
  atomic_store(&published_time_ms, now_ms);
  initialized = true;
  return true;
}

void ChargeControl_Update(const ChargeControlInput *input, uint32_t now_ms)
{
  uint16_t status = CHARGE_STATUS_INITIALIZED;
  bool desired = false;
  if (!initialized) { return; }
  if (input == NULL) { status |= CHARGE_STATUS_SAMPLE_INVALID; }
  else
  {
    if (!input->samples_valid) { status |= CHARGE_STATUS_SAMPLE_INVALID; }
    if (!input->input_present) { status |= CHARGE_STATUS_NO_INPUT; }
    if (!input->standby) { status |= CHARGE_STATUS_NOT_STANDBY; }
    if (!input->command_idle) { status |= CHARGE_STATUS_MOTION_REQUEST; }
    if (!input->wheels_stopped) { status |= CHARGE_STATUS_WHEELS_MOVING; }
    if (!input->lift_idle) { status |= CHARGE_STATUS_LIFT_ACTIVE; }
  }
  if (cycle_seen && ((uint32_t)(now_ms - previous_cycle_ms) >= config.update_timeout_ms))
  { status |= CHARGE_STATUS_CONTROL_STALE; }
  previous_cycle_ms = now_ms;
  cycle_seen = true;
  if (gpio_fault) { status |= CHARGE_STATUS_GPIO_ERROR; }
  const bool eligible = status == CHARGE_STATUS_INITIALIZED;
  /* A dropped sample or motion request breaks the continuous high-voltage interval. */
  if (!voltage_stopped && eligible && previously_enabled &&
      input->battery_voltage_mv >= config.voltage_stop_mv)
  {
    if (!voltage_confirming) { voltage_start_ms = now_ms; voltage_confirming = true; }
    if ((uint32_t)(now_ms - voltage_start_ms) >= config.voltage_confirm_ms)
    { voltage_stopped = true; voltage_confirming = false; }
  }
  else { voltage_confirming = false; }
  if (voltage_stopped && input != NULL && input->samples_valid && !input->input_present && input->input_removed &&
      !(status & CHARGE_STATUS_CONTROL_STALE))
  {
    if (!removal_confirming) { removal_start_ms = now_ms; removal_confirming = true; }
    if ((uint32_t)(now_ms - removal_start_ms) >= config.input_removal_reset_ms)
    { voltage_stopped = false; removal_confirming = false; }
  }
  else { removal_confirming = false; }
  if (voltage_stopped) { status |= CHARGE_STATUS_VOLTAGE_STOP; }
  if (status == CHARGE_STATUS_INITIALIZED)
  {
    if (!qualifying) { qualify_start_ms = now_ms; qualifying = true; }
    desired = (uint32_t)(now_ms - qualify_start_ms) >= config.qualify_ms;
    if (!desired) { status |= CHARGE_STATUS_QUALIFYING; }
  }
  else { qualifying = false; }
  if (voltage_confirming) { status |= CHARGE_STATUS_VOLTAGE_CONFIRM; }

  /* 每周期写入并校验 GPIO，关断失败必须阻止后续运动，不能仅更新软件状态。 */
  if (!PlatformCharge_SetEnabled(desired))
  {
    (void)PlatformCharge_SetEnabled(false);
    desired = false;
    qualifying = false;
    gpio_fault = true;
    status |= CHARGE_STATUS_GPIO_ERROR;
    last_disable_ms = now_ms;
  }
  if (previously_enabled && !desired) { last_disable_ms = now_ms; }
  previously_enabled = desired;
  if (!desired && ((uint32_t)(now_ms - last_disable_ms) < config.off_settle_ms))
  { status |= CHARGE_STATUS_OFF_SETTLING; }
  if (gpio_fault) { RobotState_RaiseFault(ROBOT_FAULT_HARDWARE); }
  if (desired) { status |= CHARGE_STATUS_ENABLED; }
  atomic_store(&published_status, status);
  atomic_store(&published_time_ms, now_ms);
}

uint16_t ChargeControl_GetStatus(uint32_t now_ms)
{
  uint16_t status = (uint16_t)atomic_load(&published_status);
  const int32_t elapsed = (int32_t)(now_ms - atomic_load(&published_time_ms));
  if ((status & CHARGE_STATUS_INITIALIZED) && (elapsed >= 0) &&
      ((uint32_t)elapsed >= config.update_timeout_ms))
  {
    /* 不能抹掉最后一次使能指令，控制任务停顿时 GPIO 可能仍是高电平。 */
    status |= CHARGE_STATUS_CONTROL_STALE;
  }
  return status;
}

bool ChargeControl_IsMotionReady(uint32_t now_ms)
{
  const uint16_t mask = CHARGE_STATUS_INITIALIZED | CHARGE_STATUS_ENABLED |
      CHARGE_STATUS_GPIO_ERROR | CHARGE_STATUS_CONTROL_STALE | CHARGE_STATUS_OFF_SETTLING;
  return (ChargeControl_GetStatus(now_ms) & mask) == CHARGE_STATUS_INITIALIZED;
}
