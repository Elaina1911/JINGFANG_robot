/**
 * @file app.c
 * @brief 应用启动编排和固定周期安全维护任务。
 *
 * 本文件使用 UTF-8 中文 Doxygen 注释，说明模块边界、状态流转和错误处理。
 */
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
#include "magnetic_encoder.h"
#include "motor_diagnostic.h"
#include "motor_output.h"
#include "obstacle.h"
#include "platform.h"
#include "robot_state.h"

/** @brief 当前底盘唯一控制链使用的固定机械和 PID 配置。 */
static const ChassisControllerConfig app_chassis_controller_config = {
  .kinematics = {
    .wheel_circumference_mm = APP_WHEEL_CIRCUMFERENCE_MM,
    .track_width_mm = APP_TRACK_WIDTH_MM
  },
  .wheel_controller = {
    .pid = {
      {
        .kp = APP_WHEEL_SPEED_CONTROLLER_KP,
        .ki = APP_WHEEL_SPEED_CONTROLLER_KI,
        .kd = APP_WHEEL_SPEED_CONTROLLER_KD,
        .output_min = APP_WHEEL_SPEED_CONTROLLER_OUTPUT_MIN,
        .output_max = APP_WHEEL_SPEED_CONTROLLER_OUTPUT_MAX
      },
      {
        .kp = APP_WHEEL_SPEED_CONTROLLER_KP,
        .ki = APP_WHEEL_SPEED_CONTROLLER_KI,
        .kd = APP_WHEEL_SPEED_CONTROLLER_KD,
        .output_min = APP_WHEEL_SPEED_CONTROLLER_OUTPUT_MIN,
        .output_max = APP_WHEEL_SPEED_CONTROLLER_OUTPUT_MAX
      }
    },
    .feedback_timeout_ms = APP_WHEEL_SPEED_CONTROLLER_FEEDBACK_TIMEOUT_MS,
    .start_duty = APP_WHEEL_SPEED_CONTROLLER_START_DUTY
  },
  .command_timeout_ms = APP_COMMAND_TIMEOUT_MS,
  .max_linear_mm_per_s = APP_MAX_LINEAR_MM_PER_S,
  .max_angular_mrad_per_s = APP_MAX_ANGULAR_MRAD_PER_S,
  .max_wheel_rpm_milli = APP_MAX_WHEEL_RPM_MILLI,
  .max_linear_accel_mm_per_s2 = APP_MAX_LINEAR_ACCEL_MM_PER_S2,
  .max_angular_accel_mrad_per_s2 = APP_MAX_ANGULAR_ACCEL_MRAD_PER_S2,
  .heading_hold_enabled = APP_HEADING_HOLD_ENABLED,
  .heading_feedback_timeout_ms = APP_IMU_SAMPLE_TIMEOUT_MS,
  .heading_hold_linear_threshold_mm_per_s =
    APP_HEADING_HOLD_LINEAR_THRESHOLD_MM_PER_S,
  .heading_hold_angular_deadband_mrad_per_s =
    APP_HEADING_HOLD_ANGULAR_DEADBAND_MRAD_PER_S,
  .heading_pid = {
    .kp = APP_HEADING_PID_KP,
    .ki = APP_HEADING_PID_KI,
    .kd = APP_HEADING_PID_KD,
    .output_min = APP_HEADING_PID_OUTPUT_MIN,
    .output_max = APP_HEADING_PID_OUTPUT_MAX
  }
};

/**
 * @brief 判断哪些全局故障必须立即停止升降杆。
 *
 * IMU/ToF 与底盘命令超时不参与升降杆 TTL；升降杆有独立刷新超时。急停、调度、
 * 控制、硬件、通信和内部故障仍然阻断，避免关键系统异常时保持 DRV3 输出。
 */
static bool App_LiftSafetyStopRequired(uint32_t now_ms)
{
  const RobotFaultMask blocking_faults =
      ROBOT_FAULT_SCHEDULER |
      ROBOT_FAULT_CONTROL_OVERRUN |
      ROBOT_FAULT_HARDWARE |
      ROBOT_FAULT_COMMUNICATION |
      ROBOT_FAULT_INTERNAL;
  RobotStateSnapshot snapshot = RobotState_GetSnapshot(now_ms);

  return snapshot.estop_latched ||
         ((snapshot.active_faults & blocking_faults) != 0U);
}

/** @brief 读取当前二选一轮速服务的统一快照。 */
static bool App_GetWheelFeedback(WheelSpeedFeedbackSnapshot *feedback)
{
#if (APP_WHEEL_FEEDBACK_SOURCE == APP_WHEEL_FEEDBACK_MT6701)
  return MagneticEncoder_GetWheelSpeedFeedback(feedback);
#else
  return Encoder_GetWheelSpeedFeedback(feedback);
#endif
}

static bool App_SampleFresh(uint32_t now_ms, uint32_t sample_ms, uint32_t timeout_ms)
{
  const int32_t age = (int32_t)(now_ms - sample_ms);
  return (age <= 0) || ((uint32_t)age < timeout_ms);
}

/** @brief 充电通路维护先于底盘/升降输出；本任务是唯一普通 GPIO 写入者。 */
static void App_UpdateCharging(uint32_t now_ms)
{
  BatterySnapshot battery = {0};
  ChassisCommandSnapshot command = {0};
  WheelSpeedFeedbackSnapshot wheels = {0};
  LiftActuatorSnapshot lift = {0};
  const RobotStateSnapshot robot = RobotState_GetSnapshot(now_ms);
  ChargeControlInput input = {0};
  if (Battery_GetSnapshot(now_ms, &battery))
  {
    input.samples_valid = (battery.valid_mask == 3U) &&
        App_SampleFresh(now_ms, battery.latest_sample_time_ms[0], APP_CHARGE_SAMPLE_TIMEOUT_MS) &&
        App_SampleFresh(now_ms, battery.latest_sample_time_ms[1], APP_CHARGE_SAMPLE_TIMEOUT_MS);
    const bool was_enabled = (ChargeControl_GetStatus(now_ms) & CHARGE_STATUS_ENABLED) != 0U;
    const uint16_t threshold = was_enabled ? APP_CHARGE_INPUT_RELEASE_MV : APP_CHARGE_INPUT_ENABLE_MV;
    input.input_present = (battery.flags & BATTERY_FLAG_INPUT_PRESENT) != 0U &&
        battery.latest_voltage_mv[BATTERY_CHANNEL_CHARGE] >= threshold;
    input.battery_voltage_mv = battery.voltage_mv[BATTERY_CHANNEL_PACK];
    input.voltage_valid = battery.rest_valid;
    input.voltage_time_ms = battery.rest_time_ms;
    input.voltage_token = battery.rest_token;
    input.input_removed = battery.latest_voltage_mv[BATTERY_CHANNEL_CHARGE] <=
        APP_BATTERY_CHARGE_RELEASE_MV;
  }
  if (ChassisCommandMailbox_Read(&command))
  {
    const bool fresh = App_SampleFresh(now_ms, command.command.sample_time_ms,
                                       RobotState_GetCommandTimeout());
    const bool nonzero = command.command.twist.linear_mm_per_s != 0 ||
                         command.command.twist.angular_mrad_per_s != 0;
    input.command_idle = !(fresh && nonzero);
  }
  if (App_GetWheelFeedback(&wheels))
  {
    input.wheels_stopped = wheels.valid_mask == WHEEL_ID_ALL_MASK &&
        App_SampleFresh(now_ms, wheels.sample_time_ms, APP_WHEEL_SPEED_CONTROLLER_FEEDBACK_TIMEOUT_MS);
    for (uint32_t i = 0U; i < WHEEL_ID_COUNT; ++i)
    {
      if (wheels.rpm_milli[i] > APP_CHARGE_STOPPED_RPM_MILLI ||
          wheels.rpm_milli[i] < -APP_CHARGE_STOPPED_RPM_MILLI)
      { input.wheels_stopped = false; }
    }
  }
  if (LiftActuator_GetSnapshot(now_ms, &lift))
  {
    input.lift_idle = lift.actual_action == LIFT_ACTUATOR_ACTION_STOP &&
        (lift.requested_action == LIFT_ACTUATOR_ACTION_STOP ||
         lift.command_age_ms >= lift.hold_ms);
  }
  input.standby = robot.state == ROBOT_STATE_STANDBY && !robot.estop_latched;
  ChargeControl_Update(&input, now_ms);
}

/**
 * @brief 将 IMU 最新姿态转换为控制器需要的 mdeg 航向反馈。
 * @note 只有包含姿态帧且样本时间非零时才标记有效；控制器仍会再次检查年龄。
 */
static void App_GetHeadingFeedback(ChassisHeadingFeedback *feedback)
{
  ImuSnapshot snapshot;

  if (feedback == NULL)
  {
    return;
  }

  *feedback = (ChassisHeadingFeedback){0};
  if (!Imu_GetSnapshot(&snapshot))
  {
    return;
  }

  feedback->sample_time_ms = snapshot.sample_time_ms;
  feedback->valid = (snapshot.sample_time_ms != 0U) &&
                    ((snapshot.frame_mask & HIWONDER_IMU_FRAME_MASK_ATTITUDE) != 0U);
  if (feedback->valid)
  {
    feedback->yaw_mdeg = (int32_t)(snapshot.yaw_deg * 1000.0f);
  }
}

/**
 * @brief 执行一次“命令→反馈→控制器→电机”的唯一主链。
 * @note 任一快照不一致、过期或控制器失败都会复位控制器并 coast，绝不沿用旧 PWM。
 */
static void App_RunControlCycle(ChassisController *controller,
                                uint32_t now_ms)
{
  /** 邮箱读出的 latest-value 命令；读取失败时不允许沿用上一条命令。 */
  ChassisCommandSnapshot command_snapshot;
  /** 当前选中的 AB 霍尔或 MT6701 统一轮速反馈快照。 */
  WheelSpeedFeedbackSnapshot wheel_feedback = {0};
  /** IMU 转换出的航向反馈；无有效姿态帧时 valid 保持 false。 */
  ChassisHeadingFeedback heading_feedback = {0};
  /** 控制器本周期生成的轮速目标、PWM 和诊断状态。 */
  ChassisControllerOutput output = {0};
  /** 发布给通信任务的只读诊断快照，不参与本周期控制计算。 */
  MotorDiagnosticSnapshot diagnostic = {.sample_time_ms = now_ms};
  bool command_ok;
  bool feedback_ok;
  bool output_accepted;

  command_ok = ChassisCommandMailbox_Read(&command_snapshot);
  feedback_ok = App_GetWheelFeedback(&wheel_feedback);
  if (command_ok)
  {
    diagnostic.status_flags |= MOTOR_DIAGNOSTIC_STATUS_COMMAND_READ;
  }
  if (feedback_ok)
  {
    diagnostic.status_flags |= MOTOR_DIAGNOSTIC_STATUS_FEEDBACK_READ;
    diagnostic.measured_mrpm[WHEEL_ID_LEFT] =
        wheel_feedback.rpm_milli[WHEEL_ID_LEFT];
    diagnostic.measured_mrpm[WHEEL_ID_RIGHT] =
        wheel_feedback.rpm_milli[WHEEL_ID_RIGHT];
    if ((wheel_feedback.valid_mask & WHEEL_ID_ALL_MASK) == WHEEL_ID_ALL_MASK)
    {
      diagnostic.status_flags |=
          MOTOR_DIAGNOSTIC_STATUS_FEEDBACK_BOTH_VALID;
    }
  }

  if ((controller == NULL) ||
      !command_ok || !feedback_ok || !ChargeControl_IsMotionReady(now_ms))
  {
    if (controller != NULL)
    {
      ChassisController_Reset(controller);
    }
    MotorOutput_Coast();
    diagnostic.status_flags |= MOTOR_DIAGNOSTIC_STATUS_COAST_REQUESTED;
    MotorDiagnostic_Publish(&diagnostic);
    return;
  }

  App_GetHeadingFeedback(&heading_feedback);
  if (!ChassisController_Update(controller, &command_snapshot.command,
                                &wheel_feedback, &heading_feedback, now_ms,
                                &output))
  {
    MotorOutput_Coast();
    diagnostic.status_flags |= MOTOR_DIAGNOSTIC_STATUS_COAST_REQUESTED;
    MotorDiagnostic_Publish(&diagnostic);
    return;
  }

  diagnostic.status_flags |= MOTOR_DIAGNOSTIC_STATUS_CONTROLLER_OK;
  diagnostic.target_mrpm[WHEEL_ID_LEFT] =
      output.wheel_setpoint.rpm_milli[WHEEL_ID_LEFT];
  diagnostic.target_mrpm[WHEEL_ID_RIGHT] =
      output.wheel_setpoint.rpm_milli[WHEEL_ID_RIGHT];
  diagnostic.controller_duty[WHEEL_ID_LEFT] =
      output.wheel_output.duty[WHEEL_ID_LEFT];
  diagnostic.controller_duty[WHEEL_ID_RIGHT] =
      output.wheel_output.duty[WHEEL_ID_RIGHT];
  if (RobotState_IsMotionAllowed(now_ms))
  {
    diagnostic.status_flags |= MOTOR_DIAGNOSTIC_STATUS_MOTION_ALLOWED;
  }

  output_accepted = MotorOutput_SetDuty(
      output.wheel_output.duty[WHEEL_ID_LEFT],
      output.wheel_output.duty[WHEEL_ID_RIGHT], now_ms);
  if (output_accepted)
  {
    diagnostic.status_flags |= MOTOR_DIAGNOSTIC_STATUS_OUTPUT_ACCEPTED;
    diagnostic.accepted_duty[WHEEL_ID_LEFT] =
        output.wheel_output.duty[WHEEL_ID_LEFT];
    diagnostic.accepted_duty[WHEEL_ID_RIGHT] =
        output.wheel_output.duty[WHEEL_ID_RIGHT];
  }
  else
  {
    diagnostic.status_flags |= MOTOR_DIAGNOSTIC_STATUS_COAST_REQUESTED;
  }
  MotorDiagnostic_Publish(&diagnostic);
}

/**
 * @brief 初始化平台、状态机、两路电机反馈、通信、IMU、ToF 并运行安全维护循环。
 *
 * 编码器选择由 APP_WHEEL_FEEDBACK_SOURCE 二选一；无论使用 AB 霍尔还是 MT6701，
 * 上层都得到统一轮速反馈。每个 APP_SYSTEM_PERIOD_MS 周期执行一次命令邮箱、
 * 轮速/IMU 快照、底盘控制器和 MotorOutput 的唯一主链，任何失败都输出 coast。
 * 初始化失败进入 Platform_Panic，不带故障继续运行。
 */
void App_Run(void *argument)
{
  static const RobotMotionSafetyPolicy motion_safety_policy = {
    .imu_health_blocks_motion = APP_IMU_HEALTH_BLOCKS_MOTION,
    .obstacle_health_blocks_motion = APP_TOF_HEALTH_BLOCKS_MOTION,
    .obstacle_front_blocks_motion = APP_TOF_OBSTACLE_BLOCKS_MOTION
  };
  static const ChargeControlConfig charge_config = {
    .qualify_ms = APP_CHARGE_QUALIFY_MS,
    .update_timeout_ms = APP_CHARGE_CONTROL_TIMEOUT_MS,
    .off_settle_ms = APP_CHARGE_MOS_OFF_SETTLE_MS,
    .voltage_stop_mv = APP_CHARGE_VOLTAGE_STOP_MV,
    .voltage_confirm_ms = APP_CHARGE_VOLTAGE_CONFIRM_MS,
    .input_removal_reset_ms = APP_CHARGE_INPUT_REMOVAL_RESET_MS,
    .measure_interval_ms = APP_CHARGE_MEASURE_INTERVAL_MS,
    .measure_timeout_ms = APP_CHARGE_MEASURE_TIMEOUT_MS,
    .voltage_sample_timeout_ms = APP_CHARGE_VOLTAGE_SAMPLE_TIMEOUT_MS
  };
  static const ObstacleConfig obstacle_config = {
    .poll_period_ms = APP_OBSTACLE_POLL_PERIOD_MS,
    .sample_timeout_ms = APP_OBSTACLE_SAMPLE_TIMEOUT_MS,
    .recovery_initial_delay_ms = APP_OBSTACLE_RECOVERY_INITIAL_DELAY_MS,
    .recovery_max_delay_ms = APP_OBSTACLE_RECOVERY_MAX_DELAY_MS,
    .stop_distance_mm = {
      [TOF_BOARD_SENSOR_LEFT_SIDE] = APP_OBSTACLE_SIDE_STOP_DISTANCE_MM,
      [TOF_BOARD_SENSOR_LEFT_FRONT] = APP_OBSTACLE_FRONT_STOP_DISTANCE_MM,
      [TOF_BOARD_SENSOR_FRONT_CENTER] = APP_OBSTACLE_FRONT_STOP_DISTANCE_MM,
      [TOF_BOARD_SENSOR_RIGHT_FRONT] = APP_OBSTACLE_FRONT_STOP_DISTANCE_MM,
      [TOF_BOARD_SENSOR_RIGHT_SIDE] = APP_OBSTACLE_SIDE_STOP_DISTANCE_MM
    },
    .release_distance_mm = {
      [TOF_BOARD_SENSOR_LEFT_SIDE] = APP_OBSTACLE_SIDE_RELEASE_DISTANCE_MM,
      [TOF_BOARD_SENSOR_LEFT_FRONT] = APP_OBSTACLE_FRONT_RELEASE_DISTANCE_MM,
      [TOF_BOARD_SENSOR_FRONT_CENTER] = APP_OBSTACLE_FRONT_RELEASE_DISTANCE_MM,
      [TOF_BOARD_SENSOR_RIGHT_FRONT] = APP_OBSTACLE_FRONT_RELEASE_DISTANCE_MM,
      [TOF_BOARD_SENSOR_RIGHT_SIDE] = APP_OBSTACLE_SIDE_RELEASE_DISTANCE_MM
    }
  };
#if (APP_WHEEL_FEEDBACK_SOURCE == APP_WHEEL_FEEDBACK_MT6701)
  static const MagneticEncoderConfig wheel_feedback_config = {
    .left_direction_inverted = APP_ENCODER_LEFT_DIRECTION_INVERTED,
    .right_direction_inverted = APP_ENCODER_RIGHT_DIRECTION_INVERTED
  };
#else
  static const EncoderConfig wheel_feedback_config = {
    .counts_per_revolution = APP_ENCODER_COUNTS_PER_REVOLUTION,
    .stop_timeout_ms = APP_ENCODER_STOP_TIMEOUT_MS,
    .window_min_counts = APP_ENCODER_SPEED_WINDOW_MIN_COUNTS,
    .left_direction_inverted = APP_ENCODER_LEFT_DIRECTION_INVERTED,
    .right_direction_inverted = APP_ENCODER_RIGHT_DIRECTION_INVERTED
  };
#endif
  static const ImuConfig imu_config = {
    .target_baudrate = APP_IMU_TARGET_BAUDRATE,
    .boot_probe_ms = APP_IMU_BOOT_PROBE_MS,
    .retry_delay_ms = APP_IMU_RETRY_DELAY_MS,
    .sample_timeout_ms = APP_IMU_SAMPLE_TIMEOUT_MS,
    .command_timeout_ms = APP_IMU_COMMAND_TIMEOUT_MS,
    .report_flags = APP_IMU_REPORT_FLAGS,
    .return_rate_code = APP_IMU_RETURN_RATE_CODE
  };
  static const BatteryConfig battery_config = {
    .reference_mv = APP_BATTERY_REFERENCE_MV,
    .low_mv = APP_BATTERY_LOW_MV,
    .critical_mv = APP_BATTERY_CRITICAL_MV,
    .recovery_mv = APP_BATTERY_RECOVERY_MV,
    .charge_present_mv = APP_BATTERY_CHARGE_PRESENT_MV,
    .charge_release_mv = APP_BATTERY_CHARGE_RELEASE_MV,
    .alarm_confirm_batches = APP_BATTERY_ALARM_CONFIRM_BATCHES,
    .off_settle_ms = APP_CHARGE_MEASURE_SETTLE_MS,
    .stable_delta_mv = APP_BATTERY_STABLE_DELTA_MV,
    .stable_spread_mv = APP_BATTERY_STABLE_SPREAD_MV,
    .report_timeout_ms = APP_BATTERY_REPORT_TIMEOUT_MS
  };
  /** 下一次唤醒的内核 tick，用于保持固定周期而避免相对延时漂移。 */
  uint32_t next_wakeup;
  /** 本次循环采样的本地毫秒时间戳。 */
  uint32_t now_ms;
  /** APP_SYSTEM_PERIOD_MS 换算后的 RTOS tick 周期。 */
  uint32_t period_ticks;
  /** 应用层唯一的底盘控制器实例。 */
  ChassisController chassis_controller;

  (void)argument;

  Platform_Init();
  if (!RobotState_Init(APP_COMMAND_TIMEOUT_MS))
  {
    Platform_Panic();
  }
  if (!RobotState_ConfigureMotionSafety(&motion_safety_policy))
  {
    Platform_Panic();
  }
  if (!ChargeControl_Init(&charge_config, Platform_TimeMilliseconds()))
  {
    RobotState_RaiseFault(ROBOT_FAULT_HARDWARE);
    Platform_Panic();
  }
  if (!MotorOutput_Init(APP_MOTOR_LEFT_DIRECTION_INVERTED,
                        APP_MOTOR_RIGHT_DIRECTION_INVERTED))
  {
    RobotState_RaiseFault(ROBOT_FAULT_HARDWARE);
    Platform_Panic();
  }
  MotorDiagnostic_Reset();
  if (!LiftActuator_Init())
  {
    RobotState_RaiseFault(ROBOT_FAULT_HARDWARE);
    Platform_Panic();
  }
  if (!ChassisController_Init(&chassis_controller,
                              &app_chassis_controller_config))
  {
    RobotState_RaiseFault(ROBOT_FAULT_CONTROL_OVERRUN);
    Platform_Panic();
  }
#if (APP_WHEEL_FEEDBACK_SOURCE == APP_WHEEL_FEEDBACK_MT6701)
  if (!MagneticEncoder_Start(&wheel_feedback_config))
  {
    RobotState_RaiseFault(ROBOT_FAULT_HARDWARE);
    Platform_Panic();
  }
#else
  if (!Encoder_Start(&wheel_feedback_config))
  {
    RobotState_RaiseFault(ROBOT_FAULT_HARDWARE);
    Platform_Panic();
  }
#endif
  if (!Battery_Start(&battery_config))
  {
    RobotState_RaiseFault(ROBOT_FAULT_INTERNAL);
    Platform_Panic();
  }
  if (!Communication_Start(APP_PROTOCOL_MAX_FRAGMENT_SIZE))
  {
    RobotState_RaiseFault(ROBOT_FAULT_COMMUNICATION);
    Platform_Panic();
  }
  if (!Imu_Start(&imu_config))
  {
    RobotState_RaiseFault(ROBOT_FAULT_IMU_SENSOR);
    Platform_Panic();
  }
  if (!Obstacle_Start(&obstacle_config))
  {
    RobotState_RaiseFault(ROBOT_FAULT_INTERNAL);
    Platform_Panic();
  }

  period_ticks = Platform_MillisecondsToKernelTicks(APP_SYSTEM_PERIOD_MS);
  next_wakeup = osKernelGetTickCount();

  for (;;)
  {
    now_ms = Platform_TimeMilliseconds();
    /* 先推进故障状态，再采样反馈，执行唯一控制主链，最后复核安全闸门。 */
    RobotState_Update(now_ms);
#if (APP_WHEEL_FEEDBACK_SOURCE == APP_WHEEL_FEEDBACK_MT6701)
    MagneticEncoder_Update(now_ms);
#else
    Encoder_Update(now_ms);
#endif
    App_UpdateCharging(now_ms);
    const bool lift_safety_stop = App_LiftSafetyStopRequired(now_ms);
    if (lift_safety_stop || ChargeControl_IsMotionReady(now_ms))
    {
      LiftActuator_Update(now_ms, lift_safety_stop);
    }
    else
    {
      LiftActuatorSnapshot lift = {0};
      /* RC 等待期间保留尚未执行的请求，TTL 仍正常流逝，不恢复旧方向。 */
      if (!LiftActuator_GetSnapshot(now_ms, &lift) ||
          lift.actual_action != LIFT_ACTUATOR_ACTION_STOP)
      { LiftActuator_Update(now_ms, true); }
    }
    App_RunControlCycle(&chassis_controller, now_ms);
    MotorOutput_EnforceSafety(now_ms);

    next_wakeup += period_ticks;
    if (osDelayUntil(next_wakeup) != osOK)
    {
      RobotState_RaiseFault(ROBOT_FAULT_SCHEDULER);
      next_wakeup = osKernelGetTickCount();
    }
  }
}
