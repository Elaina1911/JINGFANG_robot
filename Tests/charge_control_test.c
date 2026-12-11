#include <assert.h>
#include <stdio.h>
#include "charge_control.h"
#include "platform_charge.h"
#include "robot_state.h"

static bool pin;
static bool fail_disable;
static bool init_gpio_ok;
static RobotFaultMask faults;
static uint32_t now;
static ChargeControlInput good = {.samples_valid=true, .input_present=true, .standby=true,
  .command_idle=true, .wheels_stopped=true, .lift_idle=true,
  .battery_voltage_mv=12000U, .voltage_valid=true};

bool PlatformCharge_SetEnabled(bool enabled)
{
  if (!init_gpio_ok || (fail_disable && !enabled)) { return false; }
  pin = enabled;
  return true;
}
void RobotState_RaiseFault(RobotFaultMask raised) { faults |= raised; }

static void Advance(uint32_t elapsed, const ChargeControlInput *input)
{
  for (uint32_t t = 0; t < elapsed; t += 10U)
  {
    now += 10U;
    if (input == NULL) { ChargeControl_Update(NULL, now); continue; }
    ChargeControlInput fresh = *input;
    fresh.voltage_token = ChargeControl_GetSamplingToken(now);
    fresh.voltage_time_ms = now;
    ChargeControl_Update(&fresh, now);
  }
}

int main(void)
{
  ChargeControlConfig c = {500, 100, 50, 12550U, 30000U, 500U, 30000U, 10000U, 1000U};
  ChargeControlConfig invalid = c;
  invalid.voltage_confirm_ms = 0U;
  assert(!ChargeControl_Init(&invalid, 0U));
  assert(!ChargeControl_IsMotionReady(0));
  assert(!ChargeControl_Init(NULL, 0));
  assert(!ChargeControl_Init(&c, 0)); /* 初次 GPIO 关闭失败，不能启动 */
  init_gpio_ok = true;
  assert(ChargeControl_Init(&c, 0));
  assert(!pin && !ChargeControl_IsMotionReady(0));
  good.voltage_token = ChargeControl_GetSamplingToken(now);
  ChargeControl_Update(&good, now);
  Advance(490, &good);
  assert(!pin && (ChargeControl_GetStatus(now) & CHARGE_STATUS_QUALIFYING));
  Advance(10, &good);
  assert(pin && !ChargeControl_IsMotionReady(now));
  ChargeControlInput inflated = good;
  inflated.battery_voltage_mv = 13000U;
  Advance(31000U, &inflated);
  assert(!(ChargeControl_GetStatus(now) & CHARGE_STATUS_VOLTAGE_STOP));
  assert(!pin); /* Periodic measurement, not a full-charge decision from the raised live ADC. */
  Advance(510U, &good);
  assert(pin);

  ChargeControlInput motion = good;
  motion.command_idle = false;
  Advance(10, &motion);
  assert(!pin && !ChargeControl_IsMotionReady(now));
  assert(ChargeControl_GetStatus(now) & CHARGE_STATUS_MOTION_REQUEST);
  Advance(40, &motion);
  assert(!ChargeControl_IsMotionReady(now));
  Advance(10, &motion);
  assert(ChargeControl_IsMotionReady(now));

  /* 任一退出条件均在同周期关断；恢复后必须重新连续确认。 */
  bool *fields[] = {&good.samples_valid, &good.input_present, &good.standby,
                    &good.command_idle, &good.wheels_stopped, &good.lift_idle};
  const uint16_t reason[] = {CHARGE_STATUS_SAMPLE_INVALID, CHARGE_STATUS_NO_INPUT,
      CHARGE_STATUS_NOT_STANDBY, CHARGE_STATUS_MOTION_REQUEST,
      CHARGE_STATUS_WHEELS_MOVING, CHARGE_STATUS_LIFT_ACTIVE};
  for (unsigned i = 0; i < 6; ++i)
  {
    Advance(510, &good);
    assert(pin);
    *fields[i] = false;
    Advance(10, &good);
    assert(!pin && (ChargeControl_GetStatus(now) & reason[i]));
    *fields[i] = true;
    Advance(10, &good);
    assert(!pin);
  }
  Advance(500, &good);
  assert(pin);
  assert(ChargeControl_GetStatus(now + 100U) & CHARGE_STATUS_CONTROL_STALE);
  assert(ChargeControl_GetStatus(now + 100U) & CHARGE_STATUS_ENABLED);
  now += 100U;
  ChargeControl_Update(&good, now);
  assert(!pin); /* 控制恢复不能跳过确认直接重新开启 */
  Advance(520, &good); /* stale status must clear before fresh gate evidence */
  assert(pin);
  ChargeControl_Update(NULL, now += 10);
  assert(!pin);

  /* 待机确认跨 uint32 毫秒回绕仍正确。 */
  now = UINT32_MAX - 250U;
  ChargeControl_Update(&good, now);
  Advance(520, &good);
  assert(pin);
  /* A high voltage only qualifies during an OFF measurement window. */
  ChargeControlInput high = good;
  high.battery_voltage_mv = 12550U;
  Advance(30000U, &high);
  assert(!pin && !(ChargeControl_GetStatus(now) & CHARGE_STATUS_VOLTAGE_STOP));
  Advance(30000U, &high);
  assert(!pin && !(ChargeControl_GetStatus(now) & CHARGE_STATUS_VOLTAGE_STOP));
  Advance(10U, &high);
  assert(!pin && (ChargeControl_GetStatus(now) & CHARGE_STATUS_VOLTAGE_STOP));
  Advance(50U, &good);
  assert(ChargeControl_IsMotionReady(now));
  Advance(1000U, &good);
  assert(!pin && (ChargeControl_GetStatus(now) & CHARGE_STATUS_VOLTAGE_STOP));
  ChargeControlInput missing = good;
  missing.samples_valid = false;
  missing.input_removed = true;
  Advance(600U, &missing);
  assert(ChargeControl_GetStatus(now) & CHARGE_STATUS_VOLTAGE_STOP);
  ChargeControlInput removed = good;
  removed.input_removed = true;
  removed.input_present = false;
  Advance(300U, &removed);
  Advance(10U, &good);
  assert(ChargeControl_GetStatus(now) & CHARGE_STATUS_VOLTAGE_STOP);
  Advance(500U, &removed);
  assert(ChargeControl_GetStatus(now) & CHARGE_STATUS_VOLTAGE_STOP);
  Advance(10U, &removed);
  assert(!(ChargeControl_GetStatus(now) & CHARGE_STATUS_VOLTAGE_STOP));
  Advance(510U, &good);
  assert(pin);
  /* Lost/incorrect generation cannot complete a window; timeout stays OFF. */
  ChargeControlInput unmeasured = good;
  unmeasured.voltage_valid = false;
  Advance(41000U, &unmeasured);
  assert(!pin && (ChargeControl_GetStatus(now) & CHARGE_STATUS_SAMPLE_INVALID));
  assert(!(ChargeControl_GetStatus(now) & CHARGE_STATUS_VOLTAGE_STOP));
  Advance(510U, &good); /* Recovery requires a valid current OFF-window sample. */
  assert(pin);
  ChargeControlInput wrong = good;
  wrong.voltage_token = UINT32_C(0x12345678);
  for (unsigned i=0; i<4100; ++i)
  {
    now+=10U;
    wrong.voltage_time_ms=now;
    ChargeControl_Update(&wrong,now);
  }
  assert(!pin && (ChargeControl_GetStatus(now)&CHARGE_STATUS_SAMPLE_INVALID));
  Advance(10U,&high);
  assert(ChargeControl_GetStatus(now)&CHARGE_STATUS_VOLTAGE_CONFIRM);
  ChargeControlInput frozen = high;
  frozen.voltage_token=ChargeControl_GetSamplingToken(now);
  frozen.voltage_time_ms=now;
  for (unsigned i=0; i<3100; ++i) { now+=10U; ChargeControl_Update(&frozen,now); }
  assert(!pin && !(ChargeControl_GetStatus(now)&CHARGE_STATUS_VOLTAGE_STOP));
  assert(ChargeControl_GetStatus(now)&CHARGE_STATUS_SAMPLE_INVALID);
  Advance(510U,&good);
  assert(pin);
  fail_disable = true;
  Advance(10, &motion);
  assert(pin); /* 模拟硬件卡高，软件必须报故障并阻止运动 */
  assert(ChargeControl_GetStatus(now) & CHARGE_STATUS_GPIO_ERROR);
  assert(faults & ROBOT_FAULT_HARDWARE);
  assert(!ChargeControl_IsMotionReady(now));
  fail_disable = false;
  Advance(600, &good);
  assert(!pin && !ChargeControl_IsMotionReady(now)); /* GPIO 故障锁存到重启 */
  puts("charge_control_test: PASS");
  return 0;
}
