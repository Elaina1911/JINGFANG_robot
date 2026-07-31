/**
 * @file app.c
 * @brief 应用启动编排和固定周期安全维护任务。
 *
 * 本文件使用 UTF-8 中文 Doxygen 注释，说明模块边界、状态流转和错误处理。
 */
#include "app.h"

#include "app_config.h"
#include "cmsis_os2.h"
#include "communication.h"
#include "encoder.h"
#include "imu.h"
#include "magnetic_encoder.h"
#include "motor_output.h"
#include "obstacle.h"
#include "platform.h"
#include "robot_state.h"

/**
 * @brief 初始化平台、状态机、两路电机反馈、通信、IMU、ToF 并运行安全维护循环。
 *
 * 编码器选择由 APP_USE_MAGNETIC_ENCODER 二选一；无论使用 AB 霍尔还是 MT6701，
 * 上层都得到统一轮速反馈。每个 APP_SYSTEM_PERIOD_MS 周期先更新命令超时和轮速
 * 快照，再调用 MotorOutput_EnforceSafety，确保急停/故障/ToF/IMU 禁止位都能
 * 在 PWM 输出前生效。初始化失败进入 Platform_Panic，不带故障继续运行。
 */
void App_Run(void *argument)
{
  static const ObstacleConfig obstacle_config = {
    .poll_period_ms = APP_OBSTACLE_POLL_PERIOD_MS,
    .sample_timeout_ms = APP_OBSTACLE_SAMPLE_TIMEOUT_MS,
    .recovery_initial_delay_ms = APP_OBSTACLE_RECOVERY_INITIAL_DELAY_MS,
    .recovery_max_delay_ms = APP_OBSTACLE_RECOVERY_MAX_DELAY_MS,
    .stop_distance_mm = {
      APP_OBSTACLE_FRONT_STOP_DISTANCE_MM,
      APP_OBSTACLE_SIDE_STOP_DISTANCE_MM,
      APP_OBSTACLE_SIDE_STOP_DISTANCE_MM
    },
    .release_distance_mm = {
      APP_OBSTACLE_FRONT_RELEASE_DISTANCE_MM,
      APP_OBSTACLE_SIDE_RELEASE_DISTANCE_MM,
      APP_OBSTACLE_SIDE_RELEASE_DISTANCE_MM
    }
  };
#if APP_USE_MAGNETIC_ENCODER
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
    .fallback_baudrate = APP_IMU_FALLBACK_BAUDRATE,
    .boot_probe_ms = APP_IMU_BOOT_PROBE_MS,
    .retry_delay_ms = APP_IMU_RETRY_DELAY_MS,
    .sample_timeout_ms = APP_IMU_SAMPLE_TIMEOUT_MS,
    .command_timeout_ms = APP_IMU_COMMAND_TIMEOUT_MS,
    .report_flags = APP_IMU_REPORT_FLAGS,
    .return_rate_code = APP_IMU_RETURN_RATE_CODE,
    .save_after_provision = true
  };
  uint32_t next_wakeup;
  uint32_t now_ms;
  uint32_t period_ticks;

  (void)argument;

  Platform_Init();
  if (!RobotState_Init(APP_COMMAND_TIMEOUT_MS))
  {
    Platform_Panic();
  }
  if (!MotorOutput_Init(APP_MOTOR_LEFT_DIRECTION_INVERTED,
                        APP_MOTOR_RIGHT_DIRECTION_INVERTED))
  {
    RobotState_RaiseFault(ROBOT_FAULT_HARDWARE);
    Platform_Panic();
  }
#if APP_USE_MAGNETIC_ENCODER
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
    /* 先推进故障状态，再采样反馈，最后执行一次硬件安全闸门。 */
    RobotState_Update(now_ms);
#if APP_USE_MAGNETIC_ENCODER
    MagneticEncoder_Update(now_ms);
#else
    Encoder_Update(now_ms);
#endif
    MotorOutput_EnforceSafety(now_ms);

    next_wakeup += period_ticks;
    if (osDelayUntil(next_wakeup) != osOK)
    {
      RobotState_RaiseFault(ROBOT_FAULT_SCHEDULER);
      next_wakeup = osKernelGetTickCount();
    }
  }
}
