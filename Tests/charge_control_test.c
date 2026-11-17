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
static ChargeControlInput good = {true, true, true, true, true, true, 12000U, false};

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
  { now += 10U; ChargeControl_Update(input, now); }
}

int main(void)
{
  ChargeControlConfig c = {500, 100, 50, 12550U, 30000U, 500U};
  ChargeControlConfig invalid = c;
  invalid.voltage_confirm_ms = 0U;
  assert(!ChargeControl_Init(&invalid, 0U));
  assert(!ChargeControl_IsMotionReady(0));
  assert(!ChargeControl_Init(NULL, 0));
  assert(!ChargeControl_Init(&c, 0)); /* 初次 GPIO 关闭失败，不能启动 */
  init_gpio_ok = true;
  assert(ChargeControl_Init(&c, 0));
  assert(!pin && !ChargeControl_IsMotionReady(0));
  ChargeControl_Update(&good, now);
  Advance(490, &good);
  assert(!pin && (ChargeControl_GetStatus(now) & CHARGE_STATUS_QUALIFYING));
  Advance(10, &good);
  assert(pin && !ChargeControl_IsMotionReady(now));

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
  Advance(510, &good);
  assert(pin);
  ChargeControl_Update(NULL, now += 10);
  assert(!pin);

  /* 待机确认跨 uint32 毫秒回绕仍正确。 */
  now = UINT32_MAX - 250U;
  ChargeControl_Update(&good, now);
  Advance(510, &good);
  assert(pin);
  /* Voltage cutoff: continuous 30 s, input-independent latch, no chatter on relaxation. */
  ChargeControlInput high = good;
  high.battery_voltage_mv = 12550U;
  ChargeControlInput below = high;
  below.battery_voltage_mv = 12549U;
  Advance(30100U, &below);
  assert(pin && !(ChargeControl_GetStatus(now) & CHARGE_STATUS_VOLTAGE_CONFIRM));
  Advance(15000U, &high);
  Advance(10U, &below); /* Interrupt a partial high-voltage confirmation. */
  assert(pin && !(ChargeControl_GetStatus(now) & CHARGE_STATUS_VOLTAGE_CONFIRM));
  Advance(10000U, &high);
  ChargeControlInput invalid_sample = high;
  invalid_sample.samples_valid = false;
  Advance(10U, &invalid_sample);
  assert(!pin && !(ChargeControl_GetStatus(now) & CHARGE_STATUS_VOLTAGE_STOP));
  Advance(510U, &good);
  assert(pin);
  now = UINT32_MAX - 1000U;
  ChargeControl_Update(&good, now); /* Re-establish after a stale control interval. */
  Advance(510U, &good);
  assert(pin); /* The 30 s confirmation below crosses tick wrap. */
  Advance(30000U, &high); /* Starts on first update, so 29990 ms elapsed. */
  assert(pin && (ChargeControl_GetStatus(now) & CHARGE_STATUS_VOLTAGE_CONFIRM));
  Advance(10U, &high);
  assert(!pin && (ChargeControl_GetStatus(now) & CHARGE_STATUS_VOLTAGE_STOP));
  assert(!ChargeControl_IsMotionReady(now));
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
  Advance(10U, &good); /* A short input dip must not release the latch. */
  assert(ChargeControl_GetStatus(now) & CHARGE_STATUS_VOLTAGE_STOP);
  Advance(500U, &removed);
  assert(ChargeControl_GetStatus(now) & CHARGE_STATUS_VOLTAGE_STOP);
  Advance(10U, &removed);
  assert(!(ChargeControl_GetStatus(now) & CHARGE_STATUS_VOLTAGE_STOP));
  Advance(510U, &good);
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
