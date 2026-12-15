/** @brief 运行真实 App_Run/充电状态机/RobotState，验证关 MOS/RC 等待先于 PWM 和升降。 */
#include <assert.h>
#include <setjmp.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "app.h"
#include "app_config.h"
#include "battery.h"
#include "charge_control.h"
#include "chassis_command_mailbox.h"
#include "chassis_controller.h"
#include "cmsis_os2.h"
#include "communication.h"
#include "encoder.h"
#include "imu.h"
#include "lift_actuator.h"
#include "motor_diagnostic.h"
#include "motor_output.h"
#include "obstacle.h"
#include "platform.h"
#include "platform_charge.h"
#include "robot_state.h"

static uint32_t clock_ms;
static bool pin;
static bool input_present = true;
static uint16_t input_mv = 15000U;
static uint16_t battery_mv = 12000U;
static unsigned powered_pwm_cycles;
static unsigned lift_started;
static LiftActuatorAction lift_actual;
static LiftActuatorAction lift_requested;
static jmp_buf done;

void Platform_Init(void) {}
void Platform_Panic(void) { assert(!"unexpected startup failure"); abort(); }
uint32_t Platform_TimeMilliseconds(void) { return clock_ms; }
uint32_t Platform_MillisecondsToKernelTicks(uint32_t ms) { return ms; }
uint32_t osKernelGetTickCount(void) { return clock_ms; }
bool PlatformCharge_SetEnabled(bool enabled) { pin = enabled; return true; }
bool Battery_Start(const BatteryConfig *config) { return config != NULL; }
bool Battery_GetSnapshot(uint32_t now, BatterySnapshot *s)
{
  *s = (BatterySnapshot){.valid_mask = 3U,
    .sample_time_ms = {now, now}, .latest_sample_time_ms = {now, now},
    .voltage_mv = {battery_mv, 15000}, .latest_voltage_mv = {battery_mv, input_mv},
    .rest_valid = !pin, .rest_time_ms = now, .rest_token = ChargeControl_GetSamplingToken(now),
    .flags = input_present ? 0xa8U : 0x88U};
  return true;
}
bool Encoder_Start(const EncoderConfig *c) { return c != NULL; }
void Encoder_Update(uint32_t now) { (void)now; }
bool Encoder_GetWheelSpeedFeedback(WheelSpeedFeedbackSnapshot *s)
{
  *s = (WheelSpeedFeedbackSnapshot){.valid_mask = WHEEL_ID_ALL_MASK,
                                     .sample_time_ms = clock_ms};
  if (clock_ms >= 590U && clock_ms < 650U) { s->rpm_milli[0] = 2000; }
  return true;
}
bool Imu_Start(const ImuConfig *c) { return c != NULL; }
bool Imu_GetSnapshot(ImuSnapshot *s) { memset(s, 0, sizeof(*s)); return false; }
bool Obstacle_Start(const ObstacleConfig *c) { return c != NULL; }
bool Communication_Start(uint16_t n) { (void)n; ChassisCommandMailbox_Reset(); return true; }
bool MotorOutput_Init(bool l, bool r) { (void)l; (void)r; return true; }
void MotorOutput_Coast(void) {}
void MotorOutput_EnforceSafety(uint32_t t) { (void)t; }
bool MotorOutput_SetDuty(int16_t l, int16_t r, uint32_t now)
{
  if ((l != 0 || r != 0) && RobotState_IsMotionAllowed(now))
  {
    assert(!pin);
    assert(now >= 510U + APP_CHARGE_MOS_OFF_SETTLE_MS);
    ++powered_pwm_cycles;
  }
  return true;
}
void MotorDiagnostic_Reset(void) {}
void MotorDiagnostic_Publish(const MotorDiagnosticSnapshot *s) { (void)s; }
bool LiftActuator_Init(void) { return true; }
bool LiftActuator_GetSnapshot(uint32_t now, LiftActuatorSnapshot *s)
{
  *s = (LiftActuatorSnapshot){.actual_action = lift_actual,
    .requested_action = lift_requested, .hold_ms = 300U,
    .command_age_ms = now >= 1160U ? now - 1160U : UINT32_MAX};
  return true;
}
void LiftActuator_Update(uint32_t now, bool safety_stop)
{
  if (!safety_stop && lift_requested == LIFT_ACTUATOR_ACTION_UP)
  {
    assert(!pin && now >= 1160U + APP_CHARGE_MOS_OFF_SETTLE_MS);
    lift_actual = LIFT_ACTUATOR_ACTION_UP;
    ++lift_started;
  }
  else { lift_actual = LIFT_ACTUATOR_ACTION_STOP; }
}
bool ChassisController_Init(ChassisController *c, const ChassisControllerConfig *config)
{
  (void)c;
  assert(config->wheel_controller.pid[0].kp == 1000);
  assert(config->wheel_controller.pid[1].ki == 20);
  assert(config->wheel_controller.pid[0].kd == 0);
  return true;
}
void ChassisController_Reset(ChassisController *c) { (void)c; }
bool ChassisController_Update(ChassisController *c, const ChassisCommand *cmd,
    const WheelSpeedFeedbackSnapshot *f, const ChassisHeadingFeedback *h,
    uint32_t now, ChassisControllerOutput *out)
{
  (void)c; (void)f; (void)h;
  memset(out, 0, sizeof(*out));
  if (cmd->enabled && RobotState_IsMotionAllowed(now))
  { out->wheel_output.duty[0] = out->wheel_output.duty[1] = 4500; }
  return true;
}
osStatus_t osDelayUntil(uint32_t ticks)
{
  clock_ms = ticks;
  if (clock_ms == 510U)
  {
    assert(pin); /* 上一周期已经自动导通 */
    ChassisCommand command = {.enabled = true, .sample_time_ms = clock_ms};
    command.twist.linear_mm_per_s = 100;
    assert(ChassisCommandMailbox_Publish(&command));
    RobotState_NotifyCommand(clock_ms);
    assert(RobotState_RequestEnable(clock_ms));
  }
  if (clock_ms == 590U)
  {
    ChassisCommand zero = {.sample_time_ms = clock_ms};
    assert(ChassisCommandMailbox_Publish(&zero));
    RobotState_RequestDisable();
  }
  if (clock_ms == 700U) { assert(!pin); } /* 车轮惯性滑行之后仍需连续确认 */
  if (clock_ms == 1160U) { assert(pin); lift_requested = LIFT_ACTUATOR_ACTION_UP; }
  if (clock_ms == 1240U)
  { lift_requested = LIFT_ACTUATOR_ACTION_STOP; input_mv = 12000U; }
  if (clock_ms == 1800U) { assert(!pin); input_mv = 15000U; }
  if (clock_ms == 2320U)
  {
    assert(pin);
    input_mv = 12500U; /* 即使显示仍为 15V，本次输入欠压也必须立即关闭 */
  }
  if (clock_ms == 2330U) { assert(!pin); input_present = false; }
  if (clock_ms == 2340U) { input_present = true; input_mv = 15000U; battery_mv = 12549U; }
  if (clock_ms == 2850U) { assert(pin); battery_mv = 12550U; }
  const uint32_t periodic_off_ms = 2850U + APP_CHARGE_MEASURE_INTERVAL_MS;
  if (clock_ms == periodic_off_ms) { assert(!pin); assert(!(ChargeControl_GetStatus(clock_ms) & CHARGE_STATUS_VOLTAGE_STOP)); }
  if (clock_ms == periodic_off_ms + APP_CHARGE_VOLTAGE_CONFIRM_MS + 10U)
  { assert(!pin && (ChargeControl_GetStatus(clock_ms) & CHARGE_STATUS_VOLTAGE_STOP)); }
  if (clock_ms == periodic_off_ms + APP_CHARGE_VOLTAGE_CONFIRM_MS + 50U) { battery_mv = 12000U; }
  if (clock_ms == periodic_off_ms + APP_CHARGE_VOLTAGE_CONFIRM_MS + 1150U)
  { assert(!pin); input_present = false; input_mv = 0U; }
  if (clock_ms == periodic_off_ms + APP_CHARGE_VOLTAGE_CONFIRM_MS + 1660U)
  {
    assert(!(ChargeControl_GetStatus(clock_ms) & CHARGE_STATUS_VOLTAGE_STOP));
    input_present = true; input_mv = 15000U;
  }
  if (clock_ms == periodic_off_ms + APP_CHARGE_VOLTAGE_CONFIRM_MS + 2170U) { assert(pin); input_present = false; input_mv = 0U; }
  if (clock_ms == periodic_off_ms + APP_CHARGE_VOLTAGE_CONFIRM_MS + 2180U) { assert(!pin); longjmp(done, 1); }
  return osOK;
}
int main(void)
{
  if (setjmp(done) == 0) { App_Run(NULL); }
  assert(powered_pwm_cycles > 0 && lift_started > 0 && !pin);
  puts("app_charge_interlock_test: PASS");
  return 0;
}
