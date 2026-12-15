#include "communication_internal.h"

#include <stdint.h>

#include "app_config.h"
#include "battery.h"
#include "charge_control.h"
#include "chassis_kinematics.h"
#include "encoder.h"
#include "imu.h"
#include "lift_actuator.h"
#include "magnetic_encoder.h"
#include "motor_diagnostic.h"
#include "obstacle.h"
#include "robot_state.h"

/**
 * @file communication_telemetry.c
 * @brief 底盘状态、里程计、IMU、ToF 和升降杆遥测组包与调度。
 *
 * 该模块只读取各服务的 latest snapshot 并编码发送，不改变控制状态。
 */

/**
 * @brief 编码左右轮反馈来源和方向反相状态。
 *
 * bit0/1 表示左右轮使用 AB 霍尔，bit2/3 表示左右轮使用 MT6701，bit4/5
 * 表示编译期方向反相。霍尔与磁编码器由 APP_WHEEL_FEEDBACK_SOURCE 二选一。
 */
static uint8_t Communication_BuildWheelSourceFlags(const WheelSpeedFeedbackSnapshot *feedback)
{
  uint8_t flags = 0U;

  if (feedback == NULL)
  {
    return 0U;
  }

  if ((feedback->valid_mask & WHEEL_ID_MASK(WHEEL_ID_LEFT)) != 0U)
  {
    if (feedback->source[WHEEL_ID_LEFT] == WHEEL_SPEED_FEEDBACK_SOURCE_AB_HALL)
    {
      flags |= UINT8_C(0x01);
    }
    else if (feedback->source[WHEEL_ID_LEFT] ==
             WHEEL_SPEED_FEEDBACK_SOURCE_MAGNETIC)
    {
      flags |= UINT8_C(0x04);
    }
  }

  if ((feedback->valid_mask & WHEEL_ID_MASK(WHEEL_ID_RIGHT)) != 0U)
  {
    if (feedback->source[WHEEL_ID_RIGHT] == WHEEL_SPEED_FEEDBACK_SOURCE_AB_HALL)
    {
      flags |= UINT8_C(0x02);
    }
    else if (feedback->source[WHEEL_ID_RIGHT] ==
             WHEEL_SPEED_FEEDBACK_SOURCE_MAGNETIC)
    {
      flags |= UINT8_C(0x08);
    }
  }

  if (APP_ENCODER_LEFT_DIRECTION_INVERTED)
  {
    flags |= UINT8_C(0x10);
  }
  if (APP_ENCODER_RIGHT_DIRECTION_INVERTED)
  {
    flags |= UINT8_C(0x20);
  }

  return flags;
}

/** @brief 按编译期编码器选择读取统一的左右轮速度/位置快照。 */
static bool Communication_GetWheelFeedback(WheelSpeedFeedbackSnapshot *feedback)
{
#if (APP_WHEEL_FEEDBACK_SOURCE == APP_WHEEL_FEEDBACK_MT6701)
  return MagneticEncoder_GetWheelSpeedFeedback(feedback);
#else
  return Encoder_GetWheelSpeedFeedback(feedback);
#endif
}

/** @brief 读取 1 路中前 VL53L1X 和 4 路 VL53L0X 的合并快照。 */
static bool Communication_GetTofSnapshot(ObstacleSnapshot *snapshot)
{
  return Obstacle_GetSnapshot(snapshot);
}

/** @brief 读取 IMU 服务已经完成单位换算的 latest snapshot。 */
static bool Communication_GetImuSnapshot(ImuSnapshot *snapshot)
{
  return Imu_GetSnapshot(snapshot);
}

/**
 * @brief 发送底盘安全状态、模式、故障、最后命令年龄和传感器在线位图。
 *
 * motion_allowed 来自 RobotState 的最终安全判定，motion_armed 来自通信模式；
 * 两者同时为真才在 payload 中报告电机已使能。命令年龄超过 uint16_t 范围时
 * 钳位为 65535 ms，未收到过命令同样使用 65535。
 */
bool Communication_SendBaseState(uint32_t now_ms)
{
  uint8_t payload[24];
  RobotStateSnapshot robot_snapshot;
  WheelSpeedFeedbackSnapshot wheel_feedback = {0};
  ImuSnapshot imu_snapshot = {0};
  ObstacleSnapshot obstacle_snapshot = {0};
  BatterySnapshot battery_snapshot = {0};
  uint32_t last_cmd_age_ms;
  uint16_t last_cmd_age_u16;
  uint16_t last_cmd_seq_u16;
  uint8_t link_status;

  robot_snapshot = RobotState_GetSnapshot(now_ms);
  (void)Communication_GetWheelFeedback(&wheel_feedback);
  (void)Communication_GetImuSnapshot(&imu_snapshot);
  (void)Communication_GetTofSnapshot(&obstacle_snapshot);

  last_cmd_age_ms = communication_context.last_command_frame_valid ?
      Communication_ClampElapsedToU16(now_ms -
                                      communication_context.last_command_frame_ms) :
      UINT16_MAX;
  last_cmd_age_u16 = (uint16_t)last_cmd_age_ms;
  last_cmd_seq_u16 = communication_context.last_command_frame_valid ?
      (uint16_t)communication_context.last_command_frame_seq : 0U;

  link_status = 0U;
  if (communication_context.last_command_frame_valid &&
      (last_cmd_age_ms < communication_context.command_timeout_ms))
  {
    link_status |= UINT8_C(0x01);
  }
  link_status |= UINT8_C(0x02);
  if (communication_context.time_sync_valid &&
      ((int32_t)(now_ms - communication_context.time_sync_valid_until_ms) < 0))
  {
    link_status |= UINT8_C(0x04);
  }
  if ((imu_snapshot.sample_time_ms != 0U) &&
      (Communication_ComputeSampleAgeMs(now_ms,
                                        imu_snapshot.sample_time_ms) <
       APP_IMU_SAMPLE_TIMEOUT_MS))
  {
    link_status |= UINT8_C(0x08);
  }
  if ((wheel_feedback.sample_time_ms != 0U) &&
      (Communication_ComputeSampleAgeMs(now_ms,
                                        wheel_feedback.sample_time_ms) <
       APP_WHEEL_SPEED_CONTROLLER_FEEDBACK_TIMEOUT_MS))
  {
    link_status |= UINT8_C(0x10);
  }
  if ((obstacle_snapshot.published_time_ms != 0U) &&
      (Communication_ComputeSampleAgeMs(now_ms,
                                        obstacle_snapshot.published_time_ms) <
       APP_OBSTACLE_SAMPLE_TIMEOUT_MS))
  {
    link_status |= UINT8_C(0x20);
  }
  if (Battery_GetSnapshot(now_ms, &battery_snapshot) &&
      ((battery_snapshot.flags & BATTERY_FLAG_ONLINE) != 0U))
  {
    link_status |= UINT8_C(0x40);
  }

  Communication_WriteU32Le(&payload[0], now_ms);
  payload[4] = (uint8_t)robot_snapshot.state;
  payload[5] = communication_context.current_mode;
  payload[6] = communication_context.current_source;
  payload[7] = (uint8_t)((robot_snapshot.motion_allowed &&
                          communication_context.motion_armed) ? 1U : 0U);
  Communication_WriteU16Le(&payload[8], (uint16_t)robot_snapshot.motion_inhibits);
  Communication_WriteU16Le(&payload[10], 0U);
  Communication_WriteU32Le(&payload[12], robot_snapshot.active_faults);
  Communication_WriteU16Le(&payload[16], last_cmd_seq_u16);
  Communication_WriteU16Le(&payload[18], last_cmd_age_u16);
  payload[20] = robot_snapshot.estop_latched ? 1U : 0U;
  payload[21] = (uint8_t)((communication_context.motion_armed &&
                           robot_snapshot.motion_allowed) ? 1U : 0U);
  payload[22] = link_status;
  payload[23] = 0U;
  return Communication_SendFrame(CHASSIS_PROTOCOL_TELEM_BASE_STATE,
                                 CHASSIS_PROTOCOL_FLAG_RESPONSE,
                                 payload, sizeof(payload));
}

/**
 * @brief 发送左右轮累计计数、轮速和差速底盘速度估计。
 *
 * 轮速单位为 milli-rpm，底盘线速度为 mm/s、角速度为 mrad/s。status_flags
 * 区分快照存在、双轮有效、运动学换算成功和数据新鲜，不能用零值代替有效性。
 */
bool Communication_SendWheelOdom(uint32_t now_ms)
{
  uint8_t payload[36];
  WheelSpeedFeedbackSnapshot feedback = {0};
  ChassisTwist twist = {0};
  uint8_t status_flags = 0U;
  uint8_t source_flags = 0U;
  uint32_t sample_period_us;
  bool feedback_ok;

  feedback_ok = Communication_GetWheelFeedback(&feedback);
  if (feedback_ok)
  {
    status_flags |= UINT8_C(0x01);
    if ((feedback.valid_mask &
         (WHEEL_ID_MASK(WHEEL_ID_LEFT) | WHEEL_ID_MASK(WHEEL_ID_RIGHT))) ==
        (WHEEL_ID_MASK(WHEEL_ID_LEFT) | WHEEL_ID_MASK(WHEEL_ID_RIGHT)))
    {
      status_flags |= UINT8_C(0x02);
    }
    if (ChassisKinematics_WheelFeedbackToTwist(&communication_kinematics,
                                               &feedback, &twist))
    {
      status_flags |= UINT8_C(0x04);
    }
    if (Communication_ComputeSampleAgeMs(now_ms, feedback.sample_time_ms) <
        communication_context.telemetry_wheel_period_ms)
    {
      status_flags |= UINT8_C(0x08);
    }
    source_flags = Communication_BuildWheelSourceFlags(&feedback);
  }

  /* 这里报告的是遥测发布周期，不是编码器底层采样窗口。 */
  sample_period_us = communication_context.telemetry_wheel_period_ms * 1000U;
  Communication_WriteU32Le(&payload[0], feedback_ok ? feedback.sample_time_ms : now_ms);
  Communication_WriteI32Le(&payload[4], feedback_ok ? feedback.position_count[WHEEL_ID_LEFT] : 0);
  Communication_WriteI32Le(&payload[8], feedback_ok ? feedback.position_count[WHEEL_ID_RIGHT] : 0);
  Communication_WriteI32Le(&payload[12], feedback_ok ? feedback.rpm_milli[WHEEL_ID_LEFT] : 0);
  Communication_WriteI32Le(&payload[16], feedback_ok ? feedback.rpm_milli[WHEEL_ID_RIGHT] : 0);
  Communication_WriteI32Le(&payload[20], twist.linear_mm_per_s);
  Communication_WriteI32Le(&payload[24], twist.angular_mrad_per_s);
  Communication_WriteU32Le(&payload[28], sample_period_us);
  Communication_WriteU16Le(&payload[32], status_flags);
  Communication_WriteU16Le(&payload[34], source_flags);
  return Communication_SendFrame(CHASSIS_PROTOCOL_TELEM_WHEEL_ODOM,
                                 CHASSIS_PROTOCOL_FLAG_RESPONSE,
                                 payload, sizeof(payload));
}

/**
 * @brief 发送轮速目标、反馈、PID 请求和电机输出层接受结果。
 *
 * accepted_duty 表示 MotorOutput/MotorBoard 软件调用成功，不是 PWM 引脚的硬件
 * 回读。快照尚未建立时发送全零并将 sample_age_ms 置 65535。
 */
bool Communication_SendMotorDiagnostic(uint32_t now_ms)
{
  uint8_t payload[CHASSIS_PROTOCOL_TELEM_MOTOR_DIAG_PAYLOAD_LENGTH] = {0};
  MotorDiagnosticSnapshot snapshot = {0};
  bool snapshot_ok = MotorDiagnostic_GetSnapshot(&snapshot);
  uint16_t sample_age_ms = snapshot_ok ?
      Communication_ComputeSampleAgeMs(now_ms, snapshot.sample_time_ms) :
      UINT16_MAX;

  Communication_WriteU32Le(&payload[0],
                           snapshot_ok ? snapshot.sample_time_ms : 0U);
  Communication_WriteI32Le(&payload[4], snapshot.target_mrpm[0]);
  Communication_WriteI32Le(&payload[8], snapshot.target_mrpm[1]);
  Communication_WriteI32Le(&payload[12], snapshot.measured_mrpm[0]);
  Communication_WriteI32Le(&payload[16], snapshot.measured_mrpm[1]);
  Communication_WriteI16Le(&payload[20], snapshot.controller_duty[0]);
  Communication_WriteI16Le(&payload[22], snapshot.controller_duty[1]);
  Communication_WriteI16Le(&payload[24], snapshot.accepted_duty[0]);
  Communication_WriteI16Le(&payload[26], snapshot.accepted_duty[1]);
  Communication_WriteU16Le(&payload[28], snapshot.status_flags);
  Communication_WriteU16Le(&payload[30], sample_age_ms);
  return Communication_SendFrame(CHASSIS_PROTOCOL_TELEM_MOTOR_DIAG,
                                 CHASSIS_PROTOCOL_FLAG_RESPONSE,
                                 payload, sizeof(payload));
}

/**
 * @brief 将 IMU latest snapshot 定点化后发送给上位机。
 *
 * 四元数使用 Q14；角速度为 mdps；加速度为 mg；温度为 0.01 摄氏度；磁场
 * 保留模块原始计数。status_flags 分别标识姿态、加速度/陀螺、磁场、温度、
 * 完整 10 轴组合和 100 ms 内的新鲜度。
 */
bool Communication_SendImu(uint32_t now_ms)
{
  uint8_t payload[46];
  ImuSnapshot snapshot = {0};
  uint16_t qw_q14;
  uint16_t qx_q14;
  uint16_t qy_q14;
  uint16_t qz_q14;
  int16_t mx;
  int16_t my;
  int16_t mz;
  int16_t temp_cdeg;
  uint16_t status_flags = 0U;
  bool snapshot_ok;

  snapshot_ok = Communication_GetImuSnapshot(&snapshot);
  if (snapshot_ok)
  {
    if ((snapshot.frame_mask & (HIWONDER_IMU_FRAME_MASK_ATTITUDE |
                                HIWONDER_IMU_FRAME_MASK_QUATERNION)) != 0U)
    {
      status_flags |= UINT16_C(0x0001);
    }
    if ((snapshot.frame_mask & HIWONDER_IMU_FRAME_MASK_ACC_GYRO) != 0U)
    {
      status_flags |= UINT16_C(0x0002) | UINT16_C(0x0004) | UINT16_C(0x0010);
    }
    if ((snapshot.frame_mask & HIWONDER_IMU_FRAME_MASK_MAG) != 0U)
    {
      status_flags |= UINT16_C(0x0008);
    }
    if ((snapshot.frame_mask & HIWONDER_IMU_FRAME_MASK_BARO) != 0U)
    {
      status_flags |= UINT16_C(0x0010);
    }
    if (Communication_ComputeSampleAgeMs(now_ms, snapshot.sample_time_ms) <
        APP_IMU_SAMPLE_TIMEOUT_MS)
    {
      status_flags |= UINT16_C(0x0040);
    }
    if ((snapshot.frame_mask & (HIWONDER_IMU_FRAME_MASK_ATTITUDE |
                                HIWONDER_IMU_FRAME_MASK_QUATERNION |
                                HIWONDER_IMU_FRAME_MASK_ACC_GYRO |
                                HIWONDER_IMU_FRAME_MASK_MAG)) ==
        (HIWONDER_IMU_FRAME_MASK_ATTITUDE |
         HIWONDER_IMU_FRAME_MASK_QUATERNION |
         HIWONDER_IMU_FRAME_MASK_ACC_GYRO |
         HIWONDER_IMU_FRAME_MASK_MAG))
    {
      status_flags |= UINT16_C(0x0020);
    }
  }

  qw_q14 = (uint16_t)Communication_ClampInt32ToI16(
      Communication_RoundFloatToI32(snapshot.q0, 16384.0f));
  qx_q14 = (uint16_t)Communication_ClampInt32ToI16(
      Communication_RoundFloatToI32(snapshot.q1, 16384.0f));
  qy_q14 = (uint16_t)Communication_ClampInt32ToI16(
      Communication_RoundFloatToI32(snapshot.q2, 16384.0f));
  qz_q14 = (uint16_t)Communication_ClampInt32ToI16(
      Communication_RoundFloatToI32(snapshot.q3, 16384.0f));
  mx = snapshot_ok ? snapshot.mx_raw : 0;
  my = snapshot_ok ? snapshot.my_raw : 0;
  mz = snapshot_ok ? snapshot.mz_raw : 0;
  temp_cdeg = (int16_t)Communication_ClampInt32ToI16(
      Communication_RoundFloatToI32(snapshot.gyro_temperature_c, 100.0f));

  Communication_WriteU32Le(&payload[0], snapshot_ok ? snapshot.sample_time_ms : now_ms);
  Communication_WriteI16Le(&payload[4], (int16_t)qw_q14);
  Communication_WriteI16Le(&payload[6], (int16_t)qx_q14);
  Communication_WriteI16Le(&payload[8], (int16_t)qy_q14);
  Communication_WriteI16Le(&payload[10], (int16_t)qz_q14);
  Communication_WriteI32Le(&payload[12], Communication_RoundFloatToI32(snapshot.gx_dps, 1000.0f));
  Communication_WriteI32Le(&payload[16], Communication_RoundFloatToI32(snapshot.gy_dps, 1000.0f));
  Communication_WriteI32Le(&payload[20], Communication_RoundFloatToI32(snapshot.gz_dps, 1000.0f));
  Communication_WriteI32Le(&payload[24], Communication_RoundFloatToI32(snapshot.ax_g, 1000.0f));
  Communication_WriteI32Le(&payload[28], Communication_RoundFloatToI32(snapshot.ay_g, 1000.0f));
  Communication_WriteI32Le(&payload[32], Communication_RoundFloatToI32(snapshot.az_g, 1000.0f));
  Communication_WriteI16Le(&payload[36], mx);
  Communication_WriteI16Le(&payload[38], my);
  Communication_WriteI16Le(&payload[40], mz);
  Communication_WriteI16Le(&payload[42], temp_cdeg);
  Communication_WriteU16Le(&payload[44], status_flags);
  return Communication_SendFrame(CHASSIS_PROTOCOL_TELEM_IMU,
                                 CHASSIS_PROTOCOL_FLAG_RESPONSE,
                                 payload, sizeof(payload));
}

/**
 * @brief 发送五路 ToF 距离、range status、有效/阻挡/不可用/健康位图。
 *
 * 传感器顺序固定为左侧、左前、中前、右前、右侧，距离单位为 mm。前方三路
 * 阻挡参与全局停车；左右正侧向阻挡用于方向信息，不在通信层改变控制状态。
 */
bool Communication_SendTof(uint32_t now_ms)
{
  uint8_t payload[CHASSIS_PROTOCOL_TELEM_TOF_PAYLOAD_LENGTH] = {0};
  ObstacleSnapshot snapshot = {0};
  uint8_t valid_mask = 0U;
  uint8_t blocked_mask = 0U;
  uint8_t unavailable_mask = 0U;
  uint8_t health_mask = 0U;
  uint8_t flags = 0U;
  uint8_t front_blocked_mask = 0U;
  bool snapshot_ok;

  _Static_assert(TOF_BOARD_SENSOR_COUNT ==
                 CHASSIS_PROTOCOL_TELEM_TOF_SENSOR_COUNT,
                 "ToF board/protocol sensor counts must match");
  _Static_assert((int)TOF_BOARD_SENSOR_LEFT_SIDE ==
                 (int)CHASSIS_PROTOCOL_TOF_SLOT_LEFT_SIDE &&
                 (int)TOF_BOARD_SENSOR_LEFT_FRONT ==
                 (int)CHASSIS_PROTOCOL_TOF_SLOT_LEFT_FRONT &&
                 (int)TOF_BOARD_SENSOR_FRONT_CENTER ==
                 (int)CHASSIS_PROTOCOL_TOF_SLOT_FRONT_CENTER &&
                 (int)TOF_BOARD_SENSOR_RIGHT_FRONT ==
                 (int)CHASSIS_PROTOCOL_TOF_SLOT_RIGHT_FRONT &&
                 (int)TOF_BOARD_SENSOR_RIGHT_SIDE ==
                 (int)CHASSIS_PROTOCOL_TOF_SLOT_RIGHT_SIDE,
                 "ToF board/protocol slot order must match");

  snapshot_ok = Communication_GetTofSnapshot(&snapshot);
  if (snapshot_ok)
  {
    valid_mask = (uint8_t)(snapshot.valid_mask & TOF_BOARD_ALL_SENSORS_MASK);
    blocked_mask = (uint8_t)(snapshot.blocked_mask & TOF_BOARD_ALL_SENSORS_MASK);
    unavailable_mask = (uint8_t)(snapshot.unavailable_mask & TOF_BOARD_ALL_SENSORS_MASK);
    health_mask = (uint8_t)(snapshot.initialized_mask &
                            ~snapshot.unavailable_mask &
                            TOF_BOARD_ALL_SENSORS_MASK);
    front_blocked_mask = (uint8_t)(blocked_mask & TOF_BOARD_FRONT_SECTOR_MASK);
    if (front_blocked_mask != 0U)
    {
      flags |= UINT8_C(0x01);
    }
    if ((blocked_mask &
         TOF_BOARD_SENSOR_MASK(TOF_BOARD_SENSOR_LEFT_SIDE)) != 0U)
    {
      flags |= UINT8_C(0x02);
    }
    if ((blocked_mask &
         TOF_BOARD_SENSOR_MASK(TOF_BOARD_SENSOR_RIGHT_SIDE)) != 0U)
    {
      flags |= UINT8_C(0x04);
    }
    if ((front_blocked_mask != 0U) || (unavailable_mask != 0U))
    {
      flags |= UINT8_C(0x08);
    }
  }
  else
  {
    /* 快照互斥失败时明确报告全路不可用，不能用全零位图伪装成健康。 */
    unavailable_mask = (uint8_t)TOF_BOARD_ALL_SENSORS_MASK;
    flags |= UINT8_C(0x08);
  }

  Communication_WriteU32Le(
    &payload[CHASSIS_PROTOCOL_TELEM_TOF_STAMP_OFFSET],
    snapshot_ok ? snapshot.published_time_ms : now_ms);
  for (uint32_t index = 0U; index < (uint32_t)TOF_BOARD_SENSOR_COUNT; ++index)
  {
    Communication_WriteU16Le(
      &payload[CHASSIS_PROTOCOL_TELEM_TOF_DISTANCE_OFFSET + (index * 2U)],
      snapshot_ok ? snapshot.distance_mm[index] : 0U);
    payload[CHASSIS_PROTOCOL_TELEM_TOF_STATUS_OFFSET + index] =
      snapshot_ok ? snapshot.range_status[index] : 0U;
  }
  payload[CHASSIS_PROTOCOL_TELEM_TOF_VALID_MASK_OFFSET] = valid_mask;
  payload[CHASSIS_PROTOCOL_TELEM_TOF_BLOCKED_MASK_OFFSET] = blocked_mask;
  payload[CHASSIS_PROTOCOL_TELEM_TOF_UNAVAILABLE_MASK_OFFSET] = unavailable_mask;
  payload[CHASSIS_PROTOCOL_TELEM_TOF_HEALTH_MASK_OFFSET] = health_mask;
  payload[CHASSIS_PROTOCOL_TELEM_TOF_FLAGS_OFFSET] = flags;
  Communication_WriteU16Le(
    &payload[CHASSIS_PROTOCOL_TELEM_TOF_RESERVED_OFFSET], 0U);
  return Communication_SendFrame(CHASSIS_PROTOCOL_TELEM_TOF,
                                 CHASSIS_PROTOCOL_FLAG_RESPONSE,
                                 payload, sizeof(payload));
}

/**
 * @brief 发送升降杆指令、实际输出、命令年龄和停机原因。
 *
 * 升降杆没有位置或限位反馈，因此 actual_action 只表示 MCU 当前写入 DRV3 的
 * 方向，不代表杆体已经到达目标高度。命令年龄未建立时编码为 65535 ms。
 */
bool Communication_SendLiftState(uint32_t now_ms)
{
  uint8_t payload[CHASSIS_PROTOCOL_TELEM_LIFT_PAYLOAD_LENGTH] = {0};
  LiftActuatorSnapshot snapshot = {0};
  uint16_t command_age_ms = UINT16_MAX;

  if (LiftActuator_GetSnapshot(now_ms, &snapshot))
  {
    command_age_ms = (uint16_t)Communication_ClampElapsedToU16(
        snapshot.command_age_ms);
  }

  Communication_WriteU32Le(&payload[0], now_ms);
  payload[4] = (uint8_t)snapshot.actual_action;
  payload[5] = (uint8_t)snapshot.requested_action;
  payload[6] = snapshot.source;
  payload[7] = snapshot.status_flags;
  Communication_WriteU16Le(&payload[8], command_age_ms);
  Communication_WriteU16Le(&payload[10], snapshot.hold_ms);
  return Communication_SendFrame(CHASSIS_PROTOCOL_TELEM_LIFT_STATE,
                                  CHASSIS_PROTOCOL_FLAG_RESPONSE,
                                  payload, sizeof(payload));
}

/** @brief 固定 16B 电池帧；无测量能力的字段使用明确的未知哨兵。 */
/** @brief 仅用于遥测的充电 SOC 外推；不回写 BatterySnapshot 或参与控制。
 *  只使用两次连续充电窗口的断充基线；每个窗口仅更新一次斜率。
 */
static uint16_t Communication_EstimateChargingSoc(const BatterySnapshot *s,
                                                  uint16_t status, uint32_t now_ms)
{
  static struct {
    uint32_t stamp_ms, token, span_ms;
    uint16_t soc, rise;
    bool valid;
  } anchor;
  const uint16_t active = CHARGE_STATUS_INITIALIZED | CHARGE_STATUS_ENABLED;
  const uint16_t pause = CHARGE_STATUS_INITIALIZED | CHARGE_STATUS_QUALIFYING;
  const uint8_t required = BATTERY_FLAG_ONLINE | BATTERY_FLAG_INPUT_PRESENT |
                           BATTERY_FLAG_SOC_ESTIMATED;
  const uint16_t soc = s->soc_x10;
  if ((s->flags & (required | BATTERY_FLAG_SAMPLE_FAULT)) != required ||
      soc > 1000U ||
      (status != active &&
       (status & (uint16_t)~CHARGE_STATUS_OFF_SETTLING) != pause))
  {
    anchor.valid = false;
    return soc;
  }
  /* 正常断充窗口保留历史，但只上报实测值；其它退出条件清历史。 */
  if (status != active) { return soc; }

  if (!anchor.valid || anchor.token != s->rest_token ||
      anchor.stamp_ms != s->rest_time_ms)
  {
    const uint32_t span = s->rest_time_ms - anchor.stamp_ms;
    /* 连续正常窗口的两次关断代号相差两个 MOS 边沿。
     * 每个边沿使代号增加 2（见 ChargeControl_BlockSampling）。
     * 时间范围同时拒绝漏测、短周期重启和陈旧历史。 */
    const bool consecutive = anchor.valid &&
        (uint32_t)(s->rest_token - anchor.token) == 4U &&
        span >= APP_CHARGE_MEASURE_INTERVAL_MS &&
        span <= APP_CHARGE_MEASURE_INTERVAL_MS + APP_CHARGE_MEASURE_TIMEOUT_MS +
                APP_CHARGE_QUALIFY_MS + APP_CHARGE_VOLTAGE_SAMPLE_TIMEOUT_MS;
    anchor.rise = consecutive && soc > anchor.soc ? (uint16_t)(soc - anchor.soc) : 0U;
    anchor.span_ms = span;
    anchor.stamp_ms = s->rest_time_ms;
    anchor.token = s->rest_token;
    anchor.soc = soc;
    anchor.valid = true;
  }

  const int32_t age = (int32_t)(now_ms - anchor.stamp_ms);
  if (!anchor.rise || age <= 0 || (uint32_t)age >= APP_BATTERY_REPORT_TIMEOUT_MS ||
      soc >= 999U) { return soc; }
  const uint32_t elapsed = (uint32_t)age < APP_CHARGE_MEASURE_INTERVAL_MS ?
      (uint32_t)age : APP_CHARGE_MEASURE_INTERVAL_MS;
  /* 0.1% 定点，最多外推一个测量周期；100% 只能来自断充实测估算。 */
  const uint32_t predicted = soc + (uint32_t)anchor.rise * elapsed / anchor.span_ms;
  return (uint16_t)(predicted < 999U ? predicted : 999U);
}

bool Communication_SendBattery(uint32_t now_ms)
{
  uint8_t payload[16] = {0};
  BatterySnapshot snapshot = {.soc_x10 = UINT16_MAX,
                               .flags = BATTERY_FLAG_SAMPLE_FAULT};
  if (!Battery_GetSnapshot(now_ms, &snapshot))
  {
    snapshot = (BatterySnapshot){.soc_x10 = UINT16_MAX,
                                  .flags = BATTERY_FLAG_SAMPLE_FAULT};
  }
  Communication_WriteU32Le(&payload[0], snapshot.rest_time_ms);
  const uint16_t charge_status = ChargeControl_GetStatus(now_ms);
  const bool charge_enabled = (charge_status & CHARGE_STATUS_ENABLED) != 0U;
  if (charge_enabled) { snapshot.flags |= BATTERY_FLAG_CHARGE_ENABLED; }
  Communication_WriteU16Le(&payload[4],
      (snapshot.flags & BATTERY_FLAG_ONLINE) ? snapshot.voltage_mv[0] : 0U);
  Communication_WriteI16Le(&payload[6], INT16_MIN); /* 电流未测量 */
  Communication_WriteU16Le(&payload[8],
      Communication_EstimateChargingSoc(&snapshot, charge_status, now_ms));
  payload[10] = charge_enabled ? 2U :
      ((charge_status & CHARGE_STATUS_VOLTAGE_STOP) ? 3U : 0U); /* 3=电压达标停充（估算） */
  if ((charge_status & (CHARGE_STATUS_GPIO_ERROR | CHARGE_STATUS_CONTROL_STALE)) != 0U)
  { payload[10] = 4U; }
  payload[11] = snapshot.flags;
  Communication_WriteI16Le(&payload[12], INT16_MIN); /* 温度未测量 */
  return Communication_SendFrame(CHASSIS_PROTOCOL_TELEM_BATTERY,
      CHASSIS_PROTOCOL_FLAG_RESPONSE, payload, sizeof(payload));
}

/** @brief 按 uint32_t tick 回绕安全地计算距离截止时间的剩余毫秒数。 */
static uint32_t Communication_TimeUntil(uint32_t now_ms, uint32_t deadline_ms)
{
  int32_t delta = (int32_t)(deadline_ms - now_ms);

  return (delta > 0) ? (uint32_t)delta : 0U;
}

/** @brief 返回两个无符号等待时间中的较小值。 */
static uint32_t Communication_MinWait(uint32_t first, uint32_t second)
{
  return (second < first) ? second : first;
}

/**
 * @brief 发送所有已经到期的遥测类型并更新各自下一截止时间。
 * @note 采用 `now + period` 跳过积压周期，链路阻塞恢复后不会突发补发历史遥测。
 */
void Communication_SendDueTelemetry(uint32_t now_ms)
{
  if ((int32_t)(now_ms - communication_context.next_base_state_ms) >= 0)
  {
    (void)Communication_SendBaseState(now_ms);
    /* 升降状态是低频执行器诊断，沿用基础状态周期，不增加独立 deadline。 */
    (void)Communication_SendLiftState(now_ms);
    communication_context.next_base_state_ms = now_ms +
        communication_context.telemetry_base_period_ms;
  }

  if ((int32_t)(now_ms - communication_context.next_wheel_odom_ms) >= 0)
  {
    (void)Communication_SendWheelOdom(now_ms);
    (void)Communication_SendMotorDiagnostic(now_ms);
    communication_context.next_wheel_odom_ms = now_ms +
        communication_context.telemetry_wheel_period_ms;
  }

  if ((int32_t)(now_ms - communication_context.next_imu_ms) >= 0)
  {
    (void)Communication_SendImu(now_ms);
    communication_context.next_imu_ms = now_ms +
        communication_context.telemetry_imu_period_ms;
  }

  if ((int32_t)(now_ms - communication_context.next_tof_ms) >= 0)
  {
    (void)Communication_SendTof(now_ms);
    communication_context.next_tof_ms = now_ms +
        communication_context.telemetry_tof_period_ms;
  }
  if ((int32_t)(now_ms - communication_context.next_battery_ms) >= 0)
  {
    (void)Communication_SendBattery(now_ms);
    communication_context.next_battery_ms = now_ms + APP_TELEMETRY_BATTERY_PERIOD_MS;
  }

}

/**
 * @brief 计算距离最近遥测截止时间的等待毫秒数。
 * @return 任一类型已到期时返回 0，否则返回四类遥测截止时间中的最小正差值。
 */
uint32_t Communication_NextTelemetryWaitMs(uint32_t now_ms)
{
  uint32_t wait_ms = Communication_TimeUntil(
      now_ms, communication_context.next_base_state_ms);

  wait_ms = Communication_MinWait(
      wait_ms,
      Communication_TimeUntil(now_ms, communication_context.next_wheel_odom_ms));
  wait_ms = Communication_MinWait(
      wait_ms,
      Communication_TimeUntil(now_ms, communication_context.next_imu_ms));
  wait_ms = Communication_MinWait(
      wait_ms,
      Communication_TimeUntil(now_ms, communication_context.next_tof_ms));
  return Communication_MinWait(wait_ms,
      Communication_TimeUntil(now_ms, communication_context.next_battery_ms));
}
