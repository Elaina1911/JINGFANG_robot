#include "communication_internal.h"

#include <stdint.h>

#include "app_config.h"
#include "battery.h"
#include "charge_control.h"
#include "obstacle.h"

static uint32_t Communication_ReadTofDiagnostic(uint16_t index, uint32_t now_ms)
{
  ObstacleSnapshot s;
  if (!Obstacle_GetSnapshot(&s)) { return UINT32_MAX; }
  const uint32_t center = TOF_BOARD_SENSOR_MASK(TOF_BOARD_SENSOR_FRONT_CENTER);
  switch (index)
  {
    case 0: return s.status[TOF_BOARD_SENSOR_FRONT_CENTER] |
        ((uint32_t)s.front_center_error_count << 8) |
        ((s.initialized_mask & center) ? (1UL << 16) : 0U) |
        ((s.valid_mask & center) ? (1UL << 17) : 0U) |
        ((uint32_t)s.front_center_recovery_reason << 18);
    case 1: return s.front_center_trace.observed_stream_count |
        ((uint32_t)s.front_center_trace.accepted_stream_count << 8) |
        ((uint32_t)s.front_center_trace.ready << 16) |
        ((uint32_t)s.front_center_trace.has_accepted_count << 17) |
        ((uint32_t)s.front_center_trace.ready_rearmed << 18) |
        ((uint32_t)(uint8_t)s.front_center_trace.api_error << 24);
    case 2: return s.front_center_trace.result_count;
    case 3: return s.front_center_trace.duplicate_count;
    case 4: return s.front_center_start_count;
    case 5: return s.front_center_max_poll_gap_ms;
    case 6: return (int32_t)(now_ms - s.front_center_last_measurement_ms) <= 0 ?
        0U : now_ms - s.front_center_last_measurement_ms;
    case 7: return s.published_time_ms;
    default: return UINT32_MAX;
  }
}

/**
 * @file communication_parameters.c
 * @brief 运行时参数查询与写入服务。
 *
 * 当前只注册已经实现的运行时参数，几何和传感器阈值保持只读；持久化
 * 后端尚未接入，因此 SAVE 请求会被明确拒绝。
 */

/**
 * @brief 将协议中的整型/BOOL 原始值归一化为非负 uint32_t。
 * @return 类型受支持且有符号值不为负、窄类型未越界时返回 true。
 */
static bool Communication_ReadNonNegativeScalar(uint8_t value_type,
                                                uint32_t value_raw,
                                                uint32_t *value)
{
  if (value == NULL)
  {
    return false;
  }

  switch (value_type)
  {
    case 0U: /* U8 */
      if (value_raw > UINT8_MAX)
      {
        return false;
      }
      *value = value_raw;
      return true;

    case 1U: /* I8 */
      if ((int8_t)value_raw < 0)
      {
        return false;
      }
      *value = (uint8_t)value_raw;
      return true;

    case 2U: /* U16 */
      if (value_raw > UINT16_MAX)
      {
        return false;
      }
      *value = value_raw;
      return true;

    case 3U: /* I16 */
      if ((int16_t)value_raw < 0)
      {
        return false;
      }
      *value = (uint16_t)value_raw;
      return true;

    case 4U: /* U32 */
      *value = value_raw;
      return true;

    case 5U: /* I32 */
      if ((int32_t)value_raw < 0)
      {
        return false;
      }
      *value = value_raw;
      return true;

    case 7U: /* BOOL */
      *value = (value_raw != 0U) ? 1U : 0U;
      return true;

    default:
      return false;
  }
}


/**
 * @brief 查询一个已注册参数并返回 PARAM_VALUE。
 *
 * 轮距、轮径、电机方向和 ToF 阈值来自编译期硬件配置，仅允许读取；可写的
 * 运行时参数为命令超时和三类遥测周期。value_type_hint 为 0 表示不约束，
 * 非 0 时必须与实际类型一致。
 */
bool Communication_HandleParamGet(const ChassisProtocolEvent *event,
                                         uint32_t now_ms,
                                         uint8_t *response_status)
{
  uint16_t param_id = 0U;
  uint8_t value_type_hint = 0U;
  uint8_t reserved = 0U;
  uint8_t value_type = 0U;
  uint8_t value_flags = COMMUNICATION_PARAM_VALUE_FLAG_APPLIED;
  uint32_t value_raw = 0U;

  if ((event == NULL) || (response_status == NULL))
  {
    return false;
  }

  if (!Communication_ReadU16(&event->frame, 0U, &param_id) ||
      !Communication_ReadU8(&event->frame, 2U, &value_type_hint) ||
      !Communication_ReadU8(&event->frame, 3U, &reserved) ||
      (reserved != 0U))
  {
    *response_status = CHASSIS_PROTOCOL_STATUS_BAD_LENGTH;
    return false;
  }

  switch (param_id)
  {
    case 0x0060: case 0x0061: case 0x0062: case 0x0063:
    case 0x0064: case 0x0065: case 0x0066: case 0x0067:
      value_type = 4U; /* U32, published evidence, no I2C in communication task. */
      value_raw = Communication_ReadTofDiagnostic(param_id - COMMUNICATION_PARAM_TOF_DIAG_FIRST, now_ms);
      value_flags |= COMMUNICATION_PARAM_VALUE_FLAG_READ_ONLY;
      break;
    case COMMUNICATION_PARAM_WHEEL_BASE_MM:
      value_type = 2U;
      value_raw = APP_TRACK_WIDTH_MM;
      value_flags |= COMMUNICATION_PARAM_VALUE_FLAG_READ_ONLY;
      break;

    case COMMUNICATION_PARAM_WHEEL_RADIUS_MM:
      value_type = 2U;
      value_raw = APP_WHEEL_DIAMETER_MM / 2U;
      value_flags |= COMMUNICATION_PARAM_VALUE_FLAG_READ_ONLY;
      break;

    case COMMUNICATION_PARAM_LEFT_INVERT:
      value_type = 7U;
      value_raw = APP_MOTOR_LEFT_DIRECTION_INVERTED ? 1U : 0U;
      value_flags |= COMMUNICATION_PARAM_VALUE_FLAG_READ_ONLY;
      break;

    case COMMUNICATION_PARAM_RIGHT_INVERT:
      value_type = 7U;
      value_raw = APP_MOTOR_RIGHT_DIRECTION_INVERTED ? 1U : 0U;
      value_flags |= COMMUNICATION_PARAM_VALUE_FLAG_READ_ONLY;
      break;

    case COMMUNICATION_PARAM_TOF_FRONT_STOP:
      value_type = 2U;
      value_raw = APP_OBSTACLE_FRONT_STOP_DISTANCE_MM;
      value_flags |= COMMUNICATION_PARAM_VALUE_FLAG_READ_ONLY;
      break;

    case COMMUNICATION_PARAM_TOF_FRONT_RELEASE:
      value_type = 2U;
      value_raw = APP_OBSTACLE_FRONT_RELEASE_DISTANCE_MM;
      value_flags |= COMMUNICATION_PARAM_VALUE_FLAG_READ_ONLY;
      break;

    case COMMUNICATION_PARAM_TOF_SIDE_STOP:
      value_type = 2U;
      value_raw = APP_OBSTACLE_SIDE_STOP_DISTANCE_MM;
      value_flags |= COMMUNICATION_PARAM_VALUE_FLAG_READ_ONLY;
      break;

    case COMMUNICATION_PARAM_TOF_SIDE_RELEASE:
      value_type = 2U;
      value_raw = APP_OBSTACLE_SIDE_RELEASE_DISTANCE_MM;
      value_flags |= COMMUNICATION_PARAM_VALUE_FLAG_READ_ONLY;
      break;

    case COMMUNICATION_PARAM_BATTERY_LOW:
      value_type = 2U;
      value_raw = APP_BATTERY_LOW_MV;
      value_flags |= COMMUNICATION_PARAM_VALUE_FLAG_READ_ONLY;
      break;

    case COMMUNICATION_PARAM_BATTERY_CRITICAL:
      value_type = 2U;
      value_raw = APP_BATTERY_CRITICAL_MV;
      value_flags |= COMMUNICATION_PARAM_VALUE_FLAG_READ_ONLY;
      break;

    case COMMUNICATION_PARAM_CHARGE_CONTROL_STATUS:
      value_type = 2U;
      value_raw = ChargeControl_GetStatus(now_ms);
      value_flags |= COMMUNICATION_PARAM_VALUE_FLAG_READ_ONLY;
      break;

    case COMMUNICATION_PARAM_CHARGE_VOLTAGE_STOP:
      value_type = 2U;
      value_raw = APP_CHARGE_VOLTAGE_STOP_MV;
      value_flags |= COMMUNICATION_PARAM_VALUE_FLAG_READ_ONLY;
      break;
    case COMMUNICATION_PARAM_CHARGE_VOLTAGE_CONFIRM:
      value_type = 4U;
      value_raw = APP_CHARGE_VOLTAGE_CONFIRM_MS;
      value_flags |= COMMUNICATION_PARAM_VALUE_FLAG_READ_ONLY;
      break;
    case COMMUNICATION_PARAM_CHARGE_REMOVAL_RESET:
      value_type = 4U;
      value_raw = APP_CHARGE_INPUT_REMOVAL_RESET_MS;
      value_flags |= COMMUNICATION_PARAM_VALUE_FLAG_READ_ONLY;
      break;

    case COMMUNICATION_PARAM_ADC_REFERENCE_MV:
      value_type = 2U;
      value_raw = APP_BATTERY_REFERENCE_MV;
      value_flags |= COMMUNICATION_PARAM_VALUE_FLAG_READ_ONLY;
      break;

    case COMMUNICATION_PARAM_BATTERY_ADC_RAW:
    case COMMUNICATION_PARAM_CHARGE_ADC_RAW:
    case COMMUNICATION_PARAM_BATTERY_ADC_STATUS:
    case COMMUNICATION_PARAM_BATTERY_SAMPLE_AGE:
    case COMMUNICATION_PARAM_CHARGE_VOLTAGE_MV:
    {
      BatterySnapshot snapshot = {.soc_x10 = UINT16_MAX,
                                   .flags = BATTERY_FLAG_SAMPLE_FAULT};
      const bool readable = Battery_GetSnapshot(now_ms, &snapshot);
      value_type = 2U;
      value_flags |= COMMUNICATION_PARAM_VALUE_FLAG_READ_ONLY;
      /* 无效 raw/电压/年龄使用 65535，不能用旧值冒充当前采样。 */
      value_raw = UINT16_MAX;
      if (param_id == COMMUNICATION_PARAM_BATTERY_ADC_STATUS)
      {
        value_raw = readable ? ((uint16_t)snapshot.valid_mask << 8U) | snapshot.flags :
                               BATTERY_FLAG_SAMPLE_FAULT;
      }
      else if (readable)
      {
        if ((param_id == COMMUNICATION_PARAM_BATTERY_ADC_RAW) &&
            ((snapshot.valid_mask & 1U) != 0U))
        { value_raw = snapshot.raw[BATTERY_CHANNEL_PACK]; }
        else if ((param_id == COMMUNICATION_PARAM_CHARGE_ADC_RAW) &&
                 ((snapshot.valid_mask & 2U) != 0U))
        { value_raw = snapshot.raw[BATTERY_CHANNEL_CHARGE]; }
        else if ((param_id == COMMUNICATION_PARAM_BATTERY_SAMPLE_AGE) &&
                 ((snapshot.valid_mask & 1U) != 0U))
        { value_raw = Communication_ComputeSampleAgeMs(now_ms, snapshot.sample_time_ms[0]); }
        else if ((param_id == COMMUNICATION_PARAM_CHARGE_VOLTAGE_MV) &&
                 ((snapshot.valid_mask & 2U) != 0U))
        { value_raw = snapshot.voltage_mv[BATTERY_CHANNEL_CHARGE]; }
      }
      break;
    }

    case COMMUNICATION_PARAM_COMMAND_TIMEOUT:
      value_type = 2U;
      value_raw = communication_context.command_timeout_ms;
      break;

    case COMMUNICATION_PARAM_TELEMETRY_PERIOD:
      value_type = 2U;
      value_raw = communication_context.telemetry_base_period_ms;
      break;

    case COMMUNICATION_PARAM_WHEEL_ODOM_PERIOD:
      value_type = 2U;
      value_raw = communication_context.telemetry_wheel_period_ms;
      break;

    case COMMUNICATION_PARAM_IMU_PERIOD:
      value_type = 2U;
      value_raw = communication_context.telemetry_imu_period_ms;
      break;

    default:
      *response_status = CHASSIS_PROTOCOL_STATUS_UNKNOWN_TYPE;
      return false;
  }

  if ((value_type_hint != 0U) && (value_type_hint != value_type))
  {
    *response_status = CHASSIS_PROTOCOL_STATUS_BAD_RANGE;
    return false;
  }

  if (!Communication_SendParamValue(param_id, value_type, value_flags, value_raw))
  {
    *response_status = CHASSIS_PROTOCOL_STATUS_INTERNAL;
    return false;
  }

  *response_status = CHASSIS_PROTOCOL_STATUS_OK;
  return true;
}

/**
 * @brief 校验并立即应用运行时参数写入。
 *
 * 当前没有暂存区和非易失存储，因此仅接受 U16 的 0x0050~0x0053；SAVE 明确
 * 返回 DENIED，几何/方向/ToF 参数返回 DENIED。只有请求 VERIFY 时才回读
 * PARAM_VALUE，普通成功由命令分发层按 ACK_REQ 返回 ACK。
 */
bool Communication_HandleParamSet(const ChassisProtocolEvent *event,
                                         uint32_t now_ms,
                                         uint8_t *response_status)
{
  uint16_t param_id = 0U;
  uint8_t value_type = 0U;
  uint8_t flags = 0U;
  uint32_t value_raw = 0U;
  uint32_t scalar = 0U;
  uint8_t value_flags = COMMUNICATION_PARAM_VALUE_FLAG_APPLIED;
  uint8_t response_value_type = 2U;
  bool writable = true;

  if ((event == NULL) || (response_status == NULL))
  {
    return false;
  }

  if (!Communication_ReadU16(&event->frame, 0U, &param_id) ||
      !Communication_ReadU8(&event->frame, 2U, &value_type) ||
      !Communication_ReadU8(&event->frame, 3U, &flags) ||
      !Communication_ReadU32(&event->frame, 4U, &value_raw))
  {
    *response_status = CHASSIS_PROTOCOL_STATUS_BAD_LENGTH;
    return false;
  }

  /* 当前固件只有运行时参数，没有暂存区或非易失存储。所有写入均立即应用。 */
  if ((flags & COMMUNICATION_PARAM_SET_FLAG_RESERVED) != 0U)
  {
    *response_status = CHASSIS_PROTOCOL_STATUS_BAD_RANGE;
    return false;
  }

  if ((flags & COMMUNICATION_PARAM_SET_FLAG_SAVE) != 0U)
  {
    *response_status = CHASSIS_PROTOCOL_STATUS_DENIED;
    return false;
  }

  if ((param_id >= COMMUNICATION_PARAM_TOF_DIAG_FIRST && param_id <= COMMUNICATION_PARAM_TOF_DIAG_LAST) ||
      (param_id >= COMMUNICATION_PARAM_CHARGE_VOLTAGE_STOP && param_id <= COMMUNICATION_PARAM_CHARGE_REMOVAL_RESET))
  {
    *response_status = CHASSIS_PROTOCOL_STATUS_DENIED;
    return false;
  }
  /* 目前注册的运行时参数统一使用 U16，避免“接受 U32、回报 U16”的歧义。 */
  if (value_type != 2U)
  {
    *response_status = CHASSIS_PROTOCOL_STATUS_BAD_RANGE;
    return false;
  }

  switch (param_id)
  {
    case COMMUNICATION_PARAM_COMMAND_TIMEOUT:
      if (!Communication_ReadNonNegativeScalar(value_type, value_raw, &scalar) ||
          (scalar == 0U) || !Communication_SetCommandTimeout(scalar))
      {
        *response_status = CHASSIS_PROTOCOL_STATUS_BAD_RANGE;
        return false;
      }
      value_raw = scalar;
      break;

    case COMMUNICATION_PARAM_TELEMETRY_PERIOD:
      if (!Communication_ReadNonNegativeScalar(value_type, value_raw, &scalar) ||
          (scalar == 0U))
      {
        *response_status = CHASSIS_PROTOCOL_STATUS_BAD_RANGE;
        return false;
      }
      Communication_SetPeriod(&communication_context.telemetry_base_period_ms,
                              &communication_context.next_base_state_ms,
                              now_ms, scalar);
      value_raw = scalar;
      break;

    case COMMUNICATION_PARAM_WHEEL_ODOM_PERIOD:
      if (!Communication_ReadNonNegativeScalar(value_type, value_raw, &scalar) ||
          (scalar == 0U))
      {
        *response_status = CHASSIS_PROTOCOL_STATUS_BAD_RANGE;
        return false;
      }
      Communication_SetPeriod(&communication_context.telemetry_wheel_period_ms,
                              &communication_context.next_wheel_odom_ms,
                              now_ms, scalar);
      value_raw = scalar;
      break;

    case COMMUNICATION_PARAM_IMU_PERIOD:
      if (!Communication_ReadNonNegativeScalar(value_type, value_raw, &scalar) ||
          (scalar == 0U))
      {
        *response_status = CHASSIS_PROTOCOL_STATUS_BAD_RANGE;
        return false;
      }
      Communication_SetPeriod(&communication_context.telemetry_imu_period_ms,
                              &communication_context.next_imu_ms,
                              now_ms, scalar);
      value_raw = scalar;
      break;

    case COMMUNICATION_PARAM_WHEEL_BASE_MM:
    case COMMUNICATION_PARAM_WHEEL_RADIUS_MM:
    case COMMUNICATION_PARAM_LEFT_INVERT:
    case COMMUNICATION_PARAM_RIGHT_INVERT:
    case COMMUNICATION_PARAM_TOF_FRONT_STOP:
    case COMMUNICATION_PARAM_TOF_FRONT_RELEASE:
    case COMMUNICATION_PARAM_TOF_SIDE_STOP:
    case COMMUNICATION_PARAM_TOF_SIDE_RELEASE:
    case COMMUNICATION_PARAM_BATTERY_LOW:
    case COMMUNICATION_PARAM_BATTERY_CRITICAL:
    case COMMUNICATION_PARAM_BATTERY_ADC_RAW:
    case COMMUNICATION_PARAM_CHARGE_ADC_RAW:
    case COMMUNICATION_PARAM_ADC_REFERENCE_MV:
    case COMMUNICATION_PARAM_BATTERY_ADC_STATUS:
    case COMMUNICATION_PARAM_BATTERY_SAMPLE_AGE:
    case COMMUNICATION_PARAM_CHARGE_VOLTAGE_MV:
    case COMMUNICATION_PARAM_CHARGE_CONTROL_STATUS:
      writable = false;
      break;

    default:
      *response_status = CHASSIS_PROTOCOL_STATUS_UNKNOWN_TYPE;
      return false;
  }

  if (!writable)
  {
    *response_status = CHASSIS_PROTOCOL_STATUS_DENIED;
    return false;
  }

  /* VERIFY 是显式回读事务；未置位时不额外发送 PARAM_VALUE。 */
  if ((flags & COMMUNICATION_PARAM_SET_FLAG_VERIFY) != 0U)
  {
    if (!Communication_SendParamValue(param_id, response_value_type,
                                      value_flags, value_raw))
    {
      *response_status = CHASSIS_PROTOCOL_STATUS_INTERNAL;
      return false;
    }
  }

  *response_status = CHASSIS_PROTOCOL_STATUS_OK;
  return true;
}
