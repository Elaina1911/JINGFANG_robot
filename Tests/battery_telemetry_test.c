/** @brief 真实遥测组包/调度测试，捕获线上的 payload 而非复制组包逻辑。 */
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "app_config.h"
#include "battery.h"
#include "charge_control.h"
#include "communication_internal.h"
#include "encoder.h"
#include "imu.h"
#include "lift_actuator.h"
#include "motor_diagnostic.h"
#include "obstacle.h"
#include "robot_state.h"

CommunicationContext communication_context;
const ChassisKinematicsConfig communication_kinematics = {408, 300};
static BatterySnapshot battery;
static bool readable;
static uint8_t captured[256][64];
static uint16_t lengths[256];
static uint32_t counts[256];
static uint16_t charge_status;
uint16_t ChargeControl_GetStatus(uint32_t now_ms)
{ (void)now_ms; return charge_status; }

bool Battery_GetSnapshot(uint32_t now, BatterySnapshot *s)
{ (void)now; *s = battery; return readable; }
bool Encoder_GetWheelSpeedFeedback(WheelSpeedFeedbackSnapshot *s)
{ memset(s, 0, sizeof(*s)); return false; }
bool Imu_GetSnapshot(ImuSnapshot *s)
{ memset(s, 0, sizeof(*s)); return false; }
bool Obstacle_GetSnapshot(ObstacleSnapshot *s)
{ memset(s, 0, sizeof(*s)); return false; }
bool MotorDiagnostic_GetSnapshot(MotorDiagnosticSnapshot *s)
{ memset(s, 0, sizeof(*s)); return false; }
bool LiftActuator_GetSnapshot(uint32_t now, LiftActuatorSnapshot *s)
{ (void)now; memset(s, 0, sizeof(*s)); return false; }
RobotStateSnapshot RobotState_GetSnapshot(uint32_t now)
{ (void)now; return (RobotStateSnapshot){0}; }

void Communication_WriteU16Le(uint8_t *p, uint16_t v)
{ p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); }
void Communication_WriteI16Le(uint8_t *p, int16_t v)
{ Communication_WriteU16Le(p, (uint16_t)v); }
void Communication_WriteU32Le(uint8_t *p, uint32_t v)
{ for (unsigned i = 0; i < 4; ++i) { p[i] = (uint8_t)(v >> (8 * i)); } }
void Communication_WriteI32Le(uint8_t *p, int32_t v)
{ Communication_WriteU32Le(p, (uint32_t)v); }
uint32_t Communication_ClampElapsedToU16(uint32_t v)
{ return v > UINT16_MAX ? UINT16_MAX : v; }
uint16_t Communication_ComputeSampleAgeMs(uint32_t now, uint32_t stamp)
{ return (uint16_t)Communication_ClampElapsedToU16(now - stamp); }
int16_t Communication_ClampInt32ToI16(int32_t v)
{ return (v < INT16_MIN) ? INT16_MIN : (v > INT16_MAX ? INT16_MAX : (int16_t)v); }
int32_t Communication_RoundFloatToI32(float v, float scale)
{ return (int32_t)roundf(v * scale); }
bool Communication_SendFrame(uint8_t type, uint8_t flags, const uint8_t *p, uint16_t n)
{
  assert(flags == CHASSIS_PROTOCOL_FLAG_RESPONSE && n <= 64U);
  memcpy(captured[type], p, n); lengths[type] = n; ++counts[type]; return true;
}
static uint16_t U16(unsigned offset)
{ return captured[0x84][offset] | (uint16_t)captured[0x84][offset + 1] << 8; }

static void TestChargingSocPrediction(void)
{
  const uint32_t period = APP_CHARGE_MEASURE_INTERVAL_MS;
  const uint32_t span = period + 4000U;
  uint32_t stamp = UINT32_MAX - period / 2U; /* First cycle crosses tick wrap. */
  uint32_t token = UINT32_MAX - 5U;
  const uint16_t active = CHARGE_STATUS_INITIALIZED | CHARGE_STATUS_ENABLED;
  const uint16_t pause = CHARGE_STATUS_INITIALIZED | CHARGE_STATUS_QUALIFYING;
  readable = true;
  battery = (BatterySnapshot){.rest_valid = true,
    .voltage_mv = {12000, 15000}, .soc_x10 = 800,
    .flags = BATTERY_FLAG_ONLINE | BATTERY_FLAG_SOC_ESTIMATED | BATTERY_FLAG_INPUT_PRESENT,
    .rest_time_ms = stamp, .rest_token = token};
  charge_status = active;
  assert(Communication_SendBattery(stamp + period / 2U));
  assert(U16(8) == 800U); /* First window: no history. */
  charge_status = pause;
  assert(Communication_SendBattery(stamp + period));
  stamp += span; token += 4U;
  battery.rest_time_ms = stamp; battery.rest_token = token;
  battery.soc_x10 = 820U; battery.voltage_mv[0] = 12060U;
  assert(Communication_SendBattery(stamp));
  assert(U16(8) == 820U); /* Pause: measured SOC. */
  charge_status = active;
  assert(Communication_SendBattery(stamp + span / 2U));
  assert(U16(8) == 830U && U16(4) == 12060U && U16(0) == (uint16_t)stamp);
  assert(battery.soc_x10 == 820U); /* Never mutate the actual sample. */
  assert(Communication_SendBattery(stamp + period + 1000U));
  assert(U16(8) == 820U + 20U * period / span); /* At most one period. */
  charge_status = pause;
  assert(Communication_SendBattery(stamp + period + 2000U));
  assert(U16(8) == 820U);
  stamp += span; token += 4U;
  battery.rest_time_ms = stamp; battery.rest_token = token;
  battery.soc_x10 = 998U;
  charge_status = active;
  assert(Communication_SendBattery(stamp + period / 2U));
  assert(U16(8) == 999U); /* Extrapolation never reaches 100%. */
  charge_status = CHARGE_STATUS_INITIALIZED | CHARGE_STATUS_MOTION_REQUEST;
  assert(Communication_SendBattery(stamp + period / 2U));
  assert(U16(8) == 998U);
  charge_status = active;
  assert(Communication_SendBattery(stamp + period / 2U));
  assert(U16(8) == 998U); /* Restart does not reuse old slope. */

  stamp += span; token += 4U;
  battery.rest_time_ms = stamp; battery.rest_token = token; battery.soc_x10 = 997U;
  assert(Communication_SendBattery(stamp + period / 2U));
  assert(U16(8) == 997U); /* No positive trend. */
  stamp += span; token += 4U;
  battery.rest_time_ms = stamp; battery.rest_token = token; battery.soc_x10 = 998U;
  assert(Communication_SendBattery(stamp + period / 2U));
  battery.flags |= BATTERY_FLAG_SAMPLE_FAULT;
  assert(Communication_SendBattery(stamp + period / 2U));
  assert(U16(8) == 998U);
  battery.flags &= (uint8_t)~BATTERY_FLAG_SAMPLE_FAULT;
  assert(Communication_SendBattery(stamp + period / 2U));
  assert(U16(8) == 998U); /* Fault cleared: no stale slope. */
  readable = false;
  assert(Communication_SendBattery(stamp + period));
  assert(U16(8) == UINT16_MAX && U16(4) == 0U);
}

int main(void)
{
  assert(Communication_SendBattery(1000U));
  assert(lengths[0x84] == 16U);
  assert(U16(4) == 0 && U16(6) == 0x8000 && U16(8) == 0xffff);
  assert(U16(12) == 0x8000 && U16(14) == 0U);
  assert(captured[0x84][10] == 0 && captured[0x84][11] == BATTERY_FLAG_SAMPLE_FAULT);
  readable = true;
  battery = (BatterySnapshot){.sample_time_ms = {900U, 900U}, .rest_time_ms = 640U,
    .voltage_mv = {12000, 12600}, .soc_x10 = 800,
    .flags = BATTERY_FLAG_ONLINE | BATTERY_FLAG_SOC_ESTIMATED | BATTERY_FLAG_INPUT_PRESENT};
  assert(Communication_SendBattery(1000U));
  assert(U16(0) == 640U && U16(4) == 12000U && U16(8) == 800U);
  assert(captured[0x84][11] == 0xa8U);
  charge_status = CHARGE_STATUS_INITIALIZED | CHARGE_STATUS_ENABLED;
  assert(Communication_SendBattery(1000U));
  assert(captured[0x84][10] == 2U);
  assert(captured[0x84][11] == 0xacU);
  battery.sample_time_ms[0] = 1000U; /* Raw ADC keeps updating while cached rest voltage does not. */
  assert(Communication_SendBattery(1000U));
  assert(U16(0) == 640U && U16(4) == 12000U && U16(8) == 800U);
  assert(U16(6) == 0x8000 && U16(12) == 0x8000); /* 不伪造电流/温度 */
  charge_status = CHARGE_STATUS_INITIALIZED | CHARGE_STATUS_VOLTAGE_STOP;
  assert(Communication_SendBattery(1000U));
  assert(captured[0x84][10] == 3U && !(captured[0x84][11] & BATTERY_FLAG_CHARGE_ENABLED));
  assert(U16(8) == 800U); /* 停充锁存不会伪造100%电量。 */
  assert(U16(6) == 0x8000 && U16(12) == 0x8000 && U16(14) == 0U);
  charge_status = CHARGE_STATUS_INITIALIZED;
  charge_status |= CHARGE_STATUS_GPIO_ERROR;
  assert(Communication_SendBattery(1000U));
  assert(captured[0x84][10] == 4U);
  assert((captured[0x84][11] & 0x10U) == 0U); /* 不把 GPIO 故障伪装成 BMS 故障 */
  charge_status = CHARGE_STATUS_INITIALIZED;
  assert(Communication_SendBaseState(1000U));
  assert(captured[0x80][22] & 0x40U);
  readable = false;
  assert(Communication_SendBaseState(1000U));
  assert(!(captured[0x80][22] & 0x40U));
  const uint32_t period = APP_TELEMETRY_BATTERY_PERIOD_MS;
  const uint32_t later = 3U * period + 9000U;
  communication_context = (CommunicationContext){
    .next_base_state_ms = later, .next_wheel_odom_ms = later,
    .next_imu_ms = later, .next_tof_ms = later, .next_battery_ms = 1000};
  assert(Communication_NextTelemetryWaitMs(990) == 10U);
  uint32_t before = counts[0x84];
  Communication_SendDueTelemetry(1000);
  assert(counts[0x84] == before + 1);
  Communication_SendDueTelemetry(1001);
  assert(counts[0x84] == before + 1);
  Communication_SendDueTelemetry(1000U + period - 1U);
  assert(counts[0x84] == before + 1);
  Communication_SendDueTelemetry(1000U + period);
  assert(counts[0x84] == before + 2);
  Communication_SendDueTelemetry(1000U + 3U * period); /* 跳过历史周期，仅发送一帧 */
  assert(counts[0x84] == before + 3);
  assert(communication_context.next_battery_ms == 1000U + 4U * period);
  communication_context.next_battery_ms = 10;
  assert(Communication_NextTelemetryWaitMs(UINT32_MAX - 9) == 20U);
  TestChargingSocPrediction();
  puts("battery_telemetry_test: PASS");
  return 0;
}
