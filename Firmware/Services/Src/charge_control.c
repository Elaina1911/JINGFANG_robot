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
static bool measuring;
static bool measurement_fault;
static bool baseline_valid;
static uint32_t measure_wait_ms;
static uint32_t charge_elapsed_ms;
/* Publish blocked BEFORE enabling, and unblocked only AFTER verified disable.
 * Epoch changes reject an ADC conversion straddling any MOS transition. */
static _Atomic uint32_t sampling_token = 1U;
static _Atomic uint32_t published_status;
static _Atomic uint32_t published_time_ms;

static void ChargeControl_BlockSampling(bool blocked)
{
  const uint32_t old = atomic_load(&sampling_token);
  if ((old & 1U) != (uint32_t)blocked)
  { atomic_store(&sampling_token, ((old + 2U) & ~UINT32_C(1)) | (uint32_t)blocked); }
}

bool ChargeControl_Init(const ChargeControlConfig *settings, uint32_t now_ms)
{
  if (initialized || (settings == NULL) || (settings->qualify_ms == 0U) ||
      (settings->qualify_ms > INT32_MAX) || (settings->update_timeout_ms == 0U) ||
      (settings->update_timeout_ms > INT32_MAX) || (settings->off_settle_ms == 0U) ||
      (settings->off_settle_ms > INT32_MAX) || (settings->voltage_stop_mv == 0U) ||
      (settings->voltage_confirm_ms == 0U) || (settings->voltage_confirm_ms > INT32_MAX) ||
      (settings->input_removal_reset_ms == 0U) || (settings->input_removal_reset_ms > INT32_MAX) ||
      (settings->measure_interval_ms == 0U) || (settings->measure_interval_ms > INT32_MAX) ||
      (settings->measure_timeout_ms == 0U) || (settings->measure_timeout_ms > INT32_MAX) ||
      (settings->voltage_sample_timeout_ms == 0U) || (settings->voltage_sample_timeout_ms > INT32_MAX))
  { return false; }
  if (!PlatformCharge_SetEnabled(false)) { return false; }
  config = *settings;
  qualifying = cycle_seen = gpio_fault = false;
  last_disable_ms = now_ms;
  previously_enabled = false;
  voltage_stopped = voltage_confirming = removal_confirming = false;
  measuring = measurement_fault = baseline_valid = false;
  charge_elapsed_ms = 0U;
  ChargeControl_BlockSampling(false);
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
  const uint32_t elapsed = cycle_seen ? (uint32_t)(now_ms - previous_cycle_ms) : 0U;
  if (cycle_seen && elapsed >= config.update_timeout_ms)
  { status |= CHARGE_STATUS_CONTROL_STALE; }
  previous_cycle_ms = now_ms;
  cycle_seen = true;
  if (gpio_fault) { status |= CHARGE_STATUS_GPIO_ERROR; }
  const bool eligible = status == CHARGE_STATUS_INITIALIZED;
  if (!eligible || voltage_stopped)
  {
    measuring = voltage_confirming = baseline_valid = false;
    charge_elapsed_ms = 0U;
  }
  else
  {
    if (previously_enabled)
    {
      charge_elapsed_ms += elapsed;
      if (charge_elapsed_ms >= config.measure_interval_ms)
      { baseline_valid = false; }
    }
    if (!baseline_valid && !measuring)
    {
      measuring = true;
      measure_wait_ms = now_ms;
      charge_elapsed_ms = 0U;
    }
    const uint32_t token = atomic_load(&sampling_token);
    const bool fresh_voltage = input->voltage_valid && !(token & 1U) &&
        input->voltage_token == token &&
        (uint32_t)(now_ms - input->voltage_time_ms) < config.voltage_sample_timeout_ms;
    if (baseline_valid && !previously_enabled && !fresh_voltage)
    {
      baseline_valid = false;
      measuring = true;
      measure_wait_ms = now_ms;
    }
    if (measuring && fresh_voltage)
    {
      measure_wait_ms = now_ms;
      measurement_fault = false;
      if (input->battery_voltage_mv < config.voltage_stop_mv)
      {
        measuring = voltage_confirming = false;
        baseline_valid = true;
      }
      else
      {
        if (!voltage_confirming) { voltage_start_ms = now_ms; voltage_confirming = true; }
        if ((uint32_t)(now_ms - voltage_start_ms) >= config.voltage_confirm_ms)
        { voltage_stopped = true; voltage_confirming = measuring = false; }
      }
    }
    else if (measuring)
    {
      voltage_confirming = false;
      if ((uint32_t)(now_ms - measure_wait_ms) >= config.measure_timeout_ms)
      { measurement_fault = true; }
    }
  }
  if (voltage_stopped && input != NULL && input->samples_valid && !input->input_present && input->input_removed &&
      !(status & CHARGE_STATUS_CONTROL_STALE))
  {
    if (!removal_confirming) { removal_start_ms = now_ms; removal_confirming = true; }
    if ((uint32_t)(now_ms - removal_start_ms) >= config.input_removal_reset_ms)
    { voltage_stopped = false; removal_confirming = false; measurement_fault = false; }
  }
  else { removal_confirming = false; }
  if (voltage_stopped) { status |= CHARGE_STATUS_VOLTAGE_STOP; }
  if (measuring) { status |= CHARGE_STATUS_QUALIFYING; }
  if (measurement_fault) { status |= CHARGE_STATUS_SAMPLE_INVALID; }
  if (status == CHARGE_STATUS_INITIALIZED)
  {
    if (!qualifying) { qualify_start_ms = now_ms; qualifying = true; }
    desired = (uint32_t)(now_ms - qualify_start_ms) >= config.qualify_ms;
    if (!desired) { status |= CHARGE_STATUS_QUALIFYING; }
  }
  else { qualifying = false; }
  if (voltage_confirming) { status |= CHARGE_STATUS_VOLTAGE_CONFIRM; }

  /* 每周期写入并校验 GPIO，关断失败必须阻止后续运动，不能仅更新软件状态。 */
  if (desired) { ChargeControl_BlockSampling(true); }
  if (!PlatformCharge_SetEnabled(desired))
  {
    (void)PlatformCharge_SetEnabled(false);
    desired = false;
    qualifying = false;
    gpio_fault = true;
    status |= CHARGE_STATUS_GPIO_ERROR;
    last_disable_ms = now_ms;
  }
  ChargeControl_BlockSampling(desired || gpio_fault);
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

uint32_t ChargeControl_GetSamplingToken(uint32_t now_ms)
{
  const uint32_t token = atomic_load(&sampling_token);
  const uint16_t status = ChargeControl_GetStatus(now_ms);
  return ((status & (CHARGE_STATUS_INITIALIZED | CHARGE_STATUS_GPIO_ERROR |
                    CHARGE_STATUS_CONTROL_STALE)) == CHARGE_STATUS_INITIALIZED) ? token : token | 1U;
}
