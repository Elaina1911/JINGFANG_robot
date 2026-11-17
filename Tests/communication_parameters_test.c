/**
 * @file communication_parameters_test.c
 * @brief PARAM_SET 8 字节 payload 和运行时参数应用主机测试。
 *
 * 测试直接调用参数服务，不经过 UART，确保协议定义的
 * `param_id(2)+value_type(1)+flags(1)+value_raw(4)` 恰好 8 字节即可生效。
 */
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "communication_internal.h"
#include "app_config.h"
#include "battery.h"
#include "charge_control.h"
#include "obstacle.h"
static bool tof_readable = true;
bool Obstacle_GetSnapshot(ObstacleSnapshot *s)
{
  *s = (ObstacleSnapshot){0};
  s->initialized_mask = s->valid_mask = 4U;
  s->front_center_trace.observed_stream_count = 7U;
  s->front_center_trace.accepted_stream_count = 6U;
  s->front_center_trace.ready = true;
  s->front_center_trace.has_accepted_count = true;
  s->front_center_trace.ready_rearmed = true;
  s->front_center_trace.api_error = -13;
  s->front_center_trace.result_count = 19U;
  s->front_center_trace.duplicate_count = 18U;
  s->front_center_start_count = 10U;
  s->front_center_max_poll_gap_ms = 12U;
  s->front_center_last_measurement_ms = 500U;
  s->published_time_ms = 900U;
  return tof_readable;
}

#define CHECK(condition)                                                        \
  do                                                                            \
  {                                                                             \
    if (!(condition))                                                           \
    {                                                                           \
      fprintf(stderr, "CHECK failed: %s (%s:%d)\n", #condition,              \
              __FILE__, __LINE__);                                             \
      return 1;                                                                 \
    }                                                                           \
  } while (0)

CommunicationContext communication_context;

static uint32_t test_param_value_count;
static uint16_t test_param_value_id;
static uint32_t test_param_value_raw;
static uint8_t test_param_value_type, test_param_value_flags;
static BatterySnapshot battery_snapshot;
static bool battery_readable;
uint16_t ChargeControl_GetStatus(uint32_t now_ms)
{ (void)now_ms; return CHARGE_STATUS_INITIALIZED | CHARGE_STATUS_ENABLED; }

bool Battery_GetSnapshot(uint32_t now_ms, BatterySnapshot *snapshot)
{
  (void)now_ms;
  *snapshot = battery_snapshot;
  return battery_readable;
}

uint16_t Communication_ComputeSampleAgeMs(uint32_t now, uint32_t stamp)
{
  int32_t age = (int32_t)(now - stamp);
  return age <= 0 ? 0U : (age > UINT16_MAX ? UINT16_MAX : (uint16_t)age);
}

static bool TestReadBytes(const ChassisProtocolFrameView *frame,
                          size_t offset, uint8_t *destination, size_t length)
{
  if ((frame == NULL) || (destination == NULL) ||
      (frame->payload_span_count != 1U) ||
      (offset > frame->payload[0].length) ||
      (length > (frame->payload[0].length - offset)))
  {
    return false;
  }

  memcpy(destination, &frame->payload[0].data[offset], length);
  return true;
}

bool Communication_ReadU8(const ChassisProtocolFrameView *frame,
                          size_t offset, uint8_t *value)
{
  return TestReadBytes(frame, offset, value, sizeof(*value));
}

bool Communication_ReadU16(const ChassisProtocolFrameView *frame,
                           size_t offset, uint16_t *value)
{
  uint8_t bytes[2];

  if (!TestReadBytes(frame, offset, bytes, sizeof(bytes)))
  {
    return false;
  }

  *value = (uint16_t)bytes[0] | ((uint16_t)bytes[1] << 8U);
  return true;
}

bool Communication_ReadU32(const ChassisProtocolFrameView *frame,
                           size_t offset, uint32_t *value)
{
  uint8_t bytes[4];

  if (!TestReadBytes(frame, offset, bytes, sizeof(bytes)))
  {
    return false;
  }

  *value = (uint32_t)bytes[0] |
           ((uint32_t)bytes[1] << 8U) |
           ((uint32_t)bytes[2] << 16U) |
           ((uint32_t)bytes[3] << 24U);
  return true;
}

bool Communication_SetCommandTimeout(uint32_t command_timeout_ms)
{
  communication_context.command_timeout_ms = command_timeout_ms;
  return command_timeout_ms != 0U;
}

void Communication_SetPeriod(uint32_t *period_ms, uint32_t *next_due_ms,
                             uint32_t now_ms, uint32_t new_period_ms)
{
  *period_ms = new_period_ms;
  *next_due_ms = now_ms + new_period_ms;
}

bool Communication_SendParamValue(uint16_t param_id, uint8_t value_type,
                                  uint8_t flags, uint32_t value_raw)
{
  test_param_value_type = value_type;
  test_param_value_flags = flags;
  test_param_value_count++;
  test_param_value_id = param_id;
  test_param_value_raw = value_raw;
  return true;
}

static void WriteU16Le(uint8_t *buffer, uint16_t value)
{
  buffer[0] = (uint8_t)value;
  buffer[1] = (uint8_t)(value >> 8U);
}

static void WriteU32Le(uint8_t *buffer, uint32_t value)
{
  buffer[0] = (uint8_t)value;
  buffer[1] = (uint8_t)(value >> 8U);
  buffer[2] = (uint8_t)(value >> 16U);
  buffer[3] = (uint8_t)(value >> 24U);
}

static int TestEightByteParamSet(void)
{
  uint8_t payload[8] = {0};
  ChassisProtocolEvent event = {0};
  uint8_t status = CHASSIS_PROTOCOL_STATUS_INTERNAL;

  WriteU16Le(&payload[0], COMMUNICATION_PARAM_COMMAND_TIMEOUT);
  payload[2] = 2U; /* U16 */
  payload[3] = 0U;
  WriteU32Le(&payload[4], 500U);
  event.frame.known_type = true;
  event.frame.payload[0].data = payload;
  event.frame.payload[0].length = sizeof(payload);
  event.frame.payload_span_count = 1U;

  CHECK(Communication_HandleParamSet(&event, 100U, &status));
  CHECK(status == CHASSIS_PROTOCOL_STATUS_OK);
  CHECK(communication_context.command_timeout_ms == 500U);
  return 0;
}

static int TestVerifyAndLength(void)
{
  uint8_t payload[8] = {0};
  uint8_t short_payload[7] = {0};
  ChassisProtocolEvent event = {0};
  uint8_t status = CHASSIS_PROTOCOL_STATUS_INTERNAL;

  test_param_value_count = 0U;
  WriteU16Le(&payload[0], COMMUNICATION_PARAM_TELEMETRY_PERIOD);
  payload[2] = 2U;
  payload[3] = COMMUNICATION_PARAM_SET_FLAG_VERIFY;
  WriteU32Le(&payload[4], 100U);
  event.frame.payload[0].data = payload;
  event.frame.payload[0].length = sizeof(payload);
  event.frame.payload_span_count = 1U;

  CHECK(Communication_HandleParamSet(&event, 100U, &status));
  CHECK(status == CHASSIS_PROTOCOL_STATUS_OK);
  CHECK(test_param_value_count == 1U);
  CHECK(test_param_value_id == COMMUNICATION_PARAM_TELEMETRY_PERIOD);
  CHECK(test_param_value_raw == 100U);

  event.frame.payload[0].data = short_payload;
  event.frame.payload[0].length = sizeof(short_payload);
  status = CHASSIS_PROTOCOL_STATUS_OK;
  CHECK(!Communication_HandleParamSet(&event, 100U, &status));
  CHECK(status == CHASSIS_PROTOCOL_STATUS_BAD_LENGTH);
  return 0;
}

static int TestBatteryThresholdsReadOnly(void)
{
  uint8_t payload[8] = {0};
  ChassisProtocolEvent event = {0};
  uint8_t status;
  event.frame.payload[0].data = payload;
  event.frame.payload_span_count = 1U;
  for (unsigned i = 0U; i < 2U; ++i)
  {
    const uint16_t id = i ? COMMUNICATION_PARAM_BATTERY_CRITICAL : COMMUNICATION_PARAM_BATTERY_LOW;
    WriteU16Le(payload, id);
    payload[2] = 2U;
    event.frame.payload[0].length = 4U;
    CHECK(Communication_HandleParamGet(&event, 0, &status));
    CHECK(test_param_value_id == id);
    CHECK(test_param_value_raw == (i ? APP_BATTERY_CRITICAL_MV : APP_BATTERY_LOW_MV));
    event.frame.payload[0].length = 8U;
    WriteU32Le(payload + 4, 9000U);
    CHECK(!Communication_HandleParamSet(&event, 0, &status));
    CHECK(status == CHASSIS_PROTOCOL_STATUS_DENIED);
  }
  return 0;
}

static int TestBatteryAdcReadOnlyDiagnostics(void)
{
  uint8_t payload[8] = {0};
  ChassisProtocolEvent event = {0};
  uint8_t status;
  const uint16_t expected[] = {38434, 2200, APP_BATTERY_REFERENCE_MV,
                               0x0388, 360, 12000, 3};
  event.frame.payload[0].data = payload;
  event.frame.payload_span_count = 1U;
  battery_readable = true;
  battery_snapshot = (BatterySnapshot){.raw = {38434, 2200}, .valid_mask = 3,
    .flags = 0x88, .sample_time_ms = {640, 640}, .voltage_mv = {7800, 12000}};
  for (unsigned i = 0U; i < 7U; ++i)
  {
    WriteU16Le(payload, (uint16_t)(COMMUNICATION_PARAM_BATTERY_ADC_RAW + i));
    payload[2] = 2U;
    event.frame.payload[0].length = 4U;
    CHECK(Communication_HandleParamGet(&event, 1000U, &status));
    CHECK(test_param_value_raw == expected[i]);
    event.frame.payload[0].length = 8U;
    CHECK(!Communication_HandleParamSet(&event, 1000U, &status));
    CHECK(status == CHASSIS_PROTOCOL_STATUS_DENIED);
  }
  battery_readable = false;
  WriteU16Le(payload, COMMUNICATION_PARAM_BATTERY_ADC_RAW);
  event.frame.payload[0].length = 4U;
  CHECK(Communication_HandleParamGet(&event, 1000U, &status));
  CHECK(test_param_value_raw == UINT16_MAX);
  WriteU16Le(payload, COMMUNICATION_PARAM_BATTERY_ADC_STATUS);
  CHECK(Communication_HandleParamGet(&event, 1000U, &status));
  CHECK(test_param_value_raw == BATTERY_FLAG_SAMPLE_FAULT);
  battery_readable = true;
  battery_snapshot.valid_mask = 1U;
  WriteU16Le(payload, COMMUNICATION_PARAM_CHARGE_ADC_RAW);
  CHECK(Communication_HandleParamGet(&event, 1000U, &status));
  CHECK(test_param_value_raw == UINT16_MAX);
  return 0;
}

static int TestTofReadOnlyDiagnostics(void)
{
  uint8_t payload[8] = {0};
  ChassisProtocolEvent event = {0};
  /* Same frame construction used by the other parameter tests. */
  event.frame.payload_span_count = 1U;
  event.frame.payload[0].data = payload;
  event.frame.payload[0].length = 4U;
  uint8_t status = 0U;
  const uint32_t expected[] = {0x30000U, 0xF3070607U, 19U, 18U, 10U, 12U, 500U, 900U};
  for (uint16_t i = 0; i < 8U; ++i)
  {
    WriteU16Le(payload, COMMUNICATION_PARAM_TOF_DIAG_FIRST + i);
    payload[2] = 4U;
    event.frame.payload[0].length = 4U;
    CHECK(Communication_HandleParamGet(&event, 1000U, &status));
    CHECK(test_param_value_raw == expected[i]);
    event.frame.payload[0].length = 8U;
    CHECK(!Communication_HandleParamSet(&event, 1000U, &status));
    CHECK(status == CHASSIS_PROTOCOL_STATUS_DENIED);
  }
  tof_readable = false;
  WriteU16Le(payload, COMMUNICATION_PARAM_TOF_DIAG_FIRST);
  event.frame.payload[0].length = 4U;
  CHECK(Communication_HandleParamGet(&event, 1000U, &status));
  CHECK(test_param_value_raw == UINT32_MAX);
  tof_readable = true;
  return 0;
}

static int TestChargeVoltageConfigReadOnly(void)
{
  uint8_t payload[8] = {0};
  ChassisProtocolEvent event = {0};
  event.frame.payload_span_count = 1U;
  event.frame.payload[0].data = payload;
  uint8_t status = 0U;
  const uint32_t expected[] = {12550U, 30000U, 500U};
  for (uint16_t i = 0; i < 3U; ++i)
  {
    WriteU16Le(payload, COMMUNICATION_PARAM_CHARGE_VOLTAGE_STOP + i);
    payload[2] = i == 0 ? 2U : 4U;
    event.frame.payload[0].length = 4U;
    CHECK(Communication_HandleParamGet(&event, 0U, &status));
    CHECK(test_param_value_raw == expected[i]);
    CHECK(test_param_value_type == payload[2]);
    CHECK(test_param_value_flags & COMMUNICATION_PARAM_VALUE_FLAG_READ_ONLY);
    event.frame.payload[0].length = 8U;
    CHECK(!Communication_HandleParamSet(&event, 0U, &status));
    CHECK(status == CHASSIS_PROTOCOL_STATUS_DENIED);
  }
  event.frame.payload[0].length = 4U;
  payload[2] = 2U; /* Duration is U32, not silently truncated to U16. */
  CHECK(!Communication_HandleParamGet(&event, 0U, &status));
  CHECK(status == CHASSIS_PROTOCOL_STATUS_BAD_RANGE);
  return 0;
}

int main(void)
{
  memset(&communication_context, 0, sizeof(communication_context));
  CHECK(TestEightByteParamSet() == 0);
  CHECK(TestVerifyAndLength() == 0);
  CHECK(TestBatteryThresholdsReadOnly() == 0);
  CHECK(TestBatteryAdcReadOnlyDiagnostics() == 0);
  CHECK(TestTofReadOnlyDiagnostics() == 0);
  CHECK(TestChargeVoltageConfigReadOnly() == 0);
  puts("communication_parameters_test: PASS");
  return 0;
}
