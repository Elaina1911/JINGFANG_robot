/** Real charge controller + real ADC monitor, 10/20 ms virtual clock and coupled-voltage plant. */
#include <assert.h>
#include <stdio.h>
#include "app_config.h"
#include "battery_monitor.h"
#include "charge_control.h"
#include "robot_state.h"

static BatteryMonitor monitor;
static bool pin, motion, adc_failed;
static uint32_t now = UINT32_MAX - 2000U, last_on, last_off;
static uint16_t battery_mv = 12000U;
static unsigned transitions;
static uint32_t sample_phase_ms;

bool PlatformCharge_SetEnabled(bool enabled)
{
  if (enabled) { assert(ChargeControl_GetSamplingToken(now) & 1U); }
  if (pin != enabled)
  {
    ++transitions;
    if (enabled) { last_on = now; } else { last_off = now; }
  }
  pin = enabled;
  return true;
}
void RobotState_RaiseFault(RobotFaultMask fault) { (void)fault; assert(!"unexpected GPIO fault"); }

static uint32_t Raw(uint32_t mv, unsigned channel)
{
  return (uint32_t)((uint64_t)mv * 33U * (channel ? 4095U : 65535U) /
      (3300U * (channel ? 183U : 133U)));
}
static void RunFor(uint32_t duration)
{
  for (uint32_t t = 0; t < duration; t += 10U)
  {
    now += 10U;
    sample_phase_ms += 10U;
    if (sample_phase_ms >= 20U)
    {
      sample_phase_ms=0U;
      /* Charging raises the apparent battery voltage; it decays for 2 s after disable. */
      const uint16_t apparent = pin || (transitions && (uint32_t)(now-last_off) < 2000U)
          ? 13000U : battery_mv;
      BatteryRawSample raw = {.raw={Raw(apparent,0), Raw(15000,1)},
          .valid_mask=adc_failed ? 2U : 3U,
          .sampling_token=ChargeControl_GetSamplingToken(now)};
      BatteryMonitor_Update(&monitor, &raw, now);
    }
    BatterySnapshot s = monitor.snapshot;
    BatterySnapshot_Expire(&s, now, APP_BATTERY_SAMPLE_TIMEOUT_MS);
    ChargeControlInput input = {.samples_valid=s.valid_mask==3U,
      .input_present=true, .standby=!motion, .command_idle=!motion,
      .wheels_stopped=true, .lift_idle=true, .battery_voltage_mv=s.voltage_mv[0],
      .voltage_valid=s.rest_valid, .voltage_time_ms=s.rest_time_ms, .voltage_token=s.rest_token};
    ChargeControl_Update(&input, now);
  }
}
static void WaitForPin(bool target, uint32_t maximum)
{
  uint32_t elapsed=0;
  while (pin != target && elapsed < maximum) { RunFor(10U); elapsed+=10U; }
  assert(pin == target);
}

int main(void)
{
  const BatteryConfig b = {3300,10800,10200,300,11500,11000,3,
    APP_CHARGE_MEASURE_SETTLE_MS, APP_BATTERY_STABLE_DELTA_MV,
    APP_BATTERY_STABLE_SPREAD_MV, APP_BATTERY_REPORT_TIMEOUT_MS};
  const ChargeControlConfig c = {APP_CHARGE_QUALIFY_MS, 100, APP_CHARGE_MOS_OFF_SETTLE_MS,
    APP_CHARGE_VOLTAGE_STOP_MV, APP_CHARGE_VOLTAGE_CONFIRM_MS,
    APP_CHARGE_INPUT_REMOVAL_RESET_MS, APP_CHARGE_MEASURE_INTERVAL_MS,
    APP_CHARGE_MEASURE_TIMEOUT_MS, APP_CHARGE_VOLTAGE_SAMPLE_TIMEOUT_MS};
  assert(BatteryMonitor_Init(&monitor,&b));
  assert(ChargeControl_Init(&c,now));
  RunFor(3200U);
  assert(!pin && !monitor.snapshot.rest_valid); /* Two complete post-settle batches required. */
  WaitForPin(true,1000U);
  assert(monitor.snapshot.voltage_mv[0] >=11998U && monitor.snapshot.voltage_mv[0]<=12002U);
  assert(monitor.snapshot.soc_x10==800U);
  uint32_t stamp=monitor.snapshot.rest_time_ms;
  RunFor(APP_CHARGE_MEASURE_INTERVAL_MS - 1000U);
  assert(pin && monitor.snapshot.rest_time_ms==stamp && monitor.snapshot.soc_x10==800U);
  WaitForPin(false,1100U);
  assert((uint32_t)(last_off-last_on)==APP_CHARGE_MEASURE_INTERVAL_MS);
  assert(!(ChargeControl_GetStatus(now)&CHARGE_STATUS_VOLTAGE_STOP));
  RunFor(3200U);
  assert(!pin && monitor.snapshot.rest_time_ms==stamp); /* Old/live/mixed batches cannot qualify. */
  WaitForPin(true,1100U);
  assert(monitor.snapshot.rest_time_ms!=stamp && monitor.snapshot.soc_x10==800U);

  /* Sampling failure in a periodic pause stays off beyond the 10 s deadline. */
  WaitForPin(false,APP_CHARGE_MEASURE_INTERVAL_MS + 1000U);
  adc_failed=true;
  RunFor(11000U);
  assert(!pin && !monitor.snapshot.rest_valid);
  assert(ChargeControl_GetStatus(now)&CHARGE_STATUS_SAMPLE_INVALID);
  adc_failed=false;
  WaitForPin(true,5000U);

  /* A motion request cancels measurement and cannot resume charging behind the caller. */
  WaitForPin(false,APP_CHARGE_MEASURE_INTERVAL_MS + 1000U);
  motion=true;
  RunFor(100U);
  assert(!pin && ChargeControl_IsMotionReady(now));
  RunFor(5000U);
  assert(!pin);
  motion=false;
  WaitForPin(true,1000U);

  /* Only a stable, fresh OFF voltage starts full-charge confirmation. */
  battery_mv=12560U;
  WaitForPin(false,APP_CHARGE_MEASURE_INTERVAL_MS + 1000U);
  RunFor(3500U);
  assert(!pin && (ChargeControl_GetStatus(now)&CHARGE_STATUS_VOLTAGE_CONFIRM));
  RunFor(29000U);
  assert(!(ChargeControl_GetStatus(now)&CHARGE_STATUS_VOLTAGE_STOP));
  RunFor(1500U);
  assert(!pin && (ChargeControl_GetStatus(now)&CHARGE_STATUS_VOLTAGE_STOP));
  battery_mv=12000U;
  RunFor(5000U);
  assert(!pin && (ChargeControl_GetStatus(now)&CHARGE_STATUS_VOLTAGE_STOP));
  puts("charge_sampling_test: PASS (coupled ADC, rest windows, stale/error recovery, motion, tick wrap)");
  return 0;
}
