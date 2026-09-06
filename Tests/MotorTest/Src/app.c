/**
 * @file app.c
 * @brief 独立电机测试固件的启动编排与启动阶段串口诊断。
 *
 * 该应用不启动正式底盘通信、IMU、ToF，也不执行与电机测试无关的 I2C/CRC
 * 平台初始化。当前 RZ7889 主线使用两路 AB 霍尔轮速反馈和 PID 持续驱动双轮，
 * USART3 会逐级报告 RobotState、编码器、PWM 和 MotorOutput 初始化结果。
 */
#include "app.h"

#include <stdarg.h>
#include <stdio.h>

#include "cmsis_os2.h"
#include "encoder.h"
#if defined(MOTOR_TEST_RZ7889)
#include "lift_board.h"
#endif
#include "main.h"
#include "motor_output.h"
#include "motor_test.h"
#include "motor_test_config.h"
#include "platform.h"
#include "robot_state.h"
#include "tim.h"
#include "usart.h"
#if defined(MOTOR_TEST_RZ7889) && !MOTOR_TEST_RZ7889_SKIP_LIFT
#include "lift_test.h"
#endif

#define MOTOR_TEST_APP_LOG_BUFFER_SIZE 320U
#define MOTOR_TEST_APP_UART_TIMEOUT_MS 50U

/** @brief USART3 启动阶段诊断输出；任何失败进入 Panic 前都先打印最后成功阶段。 */
static void MotorTestApp_Log(const char *format, ...)
{
  char buffer[MOTOR_TEST_APP_LOG_BUFFER_SIZE];
  va_list arguments;
  int length;

  if (format == NULL)
  {
    return;
  }

  va_start(arguments, format);
  length = vsnprintf(buffer, sizeof(buffer), format, arguments);
  va_end(arguments);
  if (length <= 0)
  {
    return;
  }
  if (length >= (int)sizeof(buffer))
  {
    length = (int)sizeof(buffer) - 1;
  }

  (void)HAL_UART_Transmit(&huart3,
                          (uint8_t *)buffer,
                          (uint16_t)length,
                          MOTOR_TEST_APP_UART_TIMEOUT_MS);
}

/** @brief 读取当前左右 AB 霍尔 GPIO 电平，bit0=A、bit1=B。 */
static uint8_t MotorTestApp_ReadHallState(GPIO_TypeDef *a_port,
                                          uint16_t a_pin,
                                          GPIO_TypeDef *b_port,
                                          uint16_t b_pin)
{
  uint8_t state = 0U;

  if (HAL_GPIO_ReadPin(a_port, a_pin) == GPIO_PIN_SET)
  {
    state |= 0x01U;
  }
  if (HAL_GPIO_ReadPin(b_port, b_pin) == GPIO_PIN_SET)
  {
    state |= 0x02U;
  }
  return state;
}

#if defined(MOTOR_TEST_RZ7889)
/** @brief 输出 RZ7889 两组 PWM 定时器的真实寄存器状态。 */
static void MotorTestApp_LogPwmRegisters(const char *tag)
{
  MotorTestApp_Log(
    "%s PWM L/TIM3 state=%u cen=%lu ccer=0x%08lX arr=%lu "
    "FI_PA7_CH2=%lu BI_PA6_CH1=%lu | "
    "R/TIM2 state=%u cen=%lu ccer=0x%08lX arr=%lu "
    "FI_PA3_CH4=%lu BI_PA2_CH3=%lu\r\n",
    (tag != NULL) ? tag : "PWM",
    (unsigned int)htim3.State,
    (unsigned long)((TIM3->CR1 & TIM_CR1_CEN) != 0U),
    (unsigned long)TIM3->CCER,
    (unsigned long)__HAL_TIM_GET_AUTORELOAD(&htim3),
    (unsigned long)__HAL_TIM_GET_COMPARE(&htim3, TIM_CHANNEL_2),
    (unsigned long)__HAL_TIM_GET_COMPARE(&htim3, TIM_CHANNEL_1),
    (unsigned int)htim2.State,
    (unsigned long)((TIM2->CR1 & TIM_CR1_CEN) != 0U),
    (unsigned long)TIM2->CCER,
    (unsigned long)__HAL_TIM_GET_AUTORELOAD(&htim2),
    (unsigned long)__HAL_TIM_GET_COMPARE(&htim2, TIM_CHANNEL_4),
    (unsigned long)__HAL_TIM_GET_COMPARE(&htim2, TIM_CHANNEL_3));
}
#endif

/** @brief 输出故障前 RobotState 快照，确认是否被状态机/故障闸门挡住。 */
static void MotorTestApp_LogRobotState(const char *tag)
{
  uint32_t now_ms = Platform_TimeMilliseconds();
  RobotStateSnapshot state = RobotState_GetSnapshot(now_ms);
  uint32_t command_age_ms =
    state.command_seen ? (now_ms - state.last_command_ms) : 0U;

  MotorTestApp_Log(
    "%s STATE state=%u allow=%u faults=0x%08lX inhibit=0x%08lX "
    "cmd_seen=%u cmd_age=%lu ms\r\n",
    (tag != NULL) ? tag : "STATE",
    (unsigned int)state.state,
    state.motion_allowed ? 1U : 0U,
    (unsigned long)state.active_faults,
    (unsigned long)state.motion_inhibits,
    state.command_seen ? 1U : 0U,
    (unsigned long)command_age_ms);
}

/** @brief 初始化独立 MotorTest 所需的最小资源并执行当前测试目标。 */
void App_Run(void *argument)
{
  static const MotorTestConfig config = {
    .duty = MOTOR_TEST_DUTY,
    .target_rpm_milli = MOTOR_TEST_TARGET_RPM_MILLI,
    .segment_ms = MOTOR_TEST_SEGMENT_MS,
    .settle_ms = MOTOR_TEST_SETTLE_MS
  };
  static const EncoderConfig encoder_config = {
    .counts_per_revolution = MOTOR_TEST_ENCODER_COUNTS_PER_REVOLUTION,
    .stop_timeout_ms = MOTOR_TEST_ENCODER_STOP_TIMEOUT_MS,
    .window_min_counts = MOTOR_TEST_ENCODER_WINDOW_MIN_COUNTS,
    .left_direction_inverted = MOTOR_TEST_ENCODER_LEFT_DIRECTION_INVERTED,
    .right_direction_inverted = MOTOR_TEST_ENCODER_RIGHT_DIRECTION_INVERTED
  };
  uint8_t left_hall;
  uint8_t right_hall;

  (void)argument;

  MotorTestApp_Log("\r\n[JINGFANG MotorTest boot]\r\n");
#if defined(MOTOR_TEST_RZ7889)
  MotorTestApp_Log(
    "MODE RZ7889 + AB Hall closed-loop, target=%ld milli-rpm, "
    "duty_limit=%u/10000, start_duty=%u/10000\r\n",
    (long)MOTOR_TEST_TARGET_RPM_MILLI,
    (unsigned int)MOTOR_TEST_DUTY,
    (unsigned int)MOTOR_TEST_PID_START_DUTY);
#else
  MotorTestApp_Log(
    "MODE TB6612 compatibility open-loop, duty=%u/10000\r\n",
    (unsigned int)MOTOR_TEST_DUTY);
#endif
  MotorTestApp_Log(
    "UART USART3 PB10_TX/PB11_RX 921600 8N1\r\n"
    "HALL L:PC5=A PC4=B, R:PC7=A PC6=B, CPR=%u\r\n",
    (unsigned int)MOTOR_TEST_ENCODER_COUNTS_PER_REVOLUTION);
  MotorTestApp_Log(
    "[INFO] isolated MotorTest skips unrelated Platform_Init I2C/CRC setup\r\n");

  if (!RobotState_Init(MOTOR_TEST_COMMAND_TIMEOUT_MS))
  {
    MotorTestApp_Log("[FATAL] RobotState_Init failed\r\n");
    Platform_Panic();
  }
  MotorTestApp_Log("[OK] RobotState initialized, command_timeout=%u ms\r\n",
                   (unsigned int)MOTOR_TEST_COMMAND_TIMEOUT_MS);

  left_hall = MotorTestApp_ReadHallState(DRV1_A_GPIO_Port, DRV1_A_Pin,
                                         DRV1_B_GPIO_Port, DRV1_B_Pin);
  right_hall = MotorTestApp_ReadHallState(DRV2_A_GPIO_Port, DRV2_A_Pin,
                                          DRV2_B_GPIO_Port, DRV2_B_Pin);
  MotorTestApp_Log("[STEP] Hall GPIO before start L_AB=%u R_AB=%u\r\n",
                   (unsigned int)left_hall,
                   (unsigned int)right_hall);

  if (!Encoder_Start(&encoder_config))
  {
    MotorTestApp_Log(
      "[FATAL] Encoder_Start failed: TIM7 state=%u CR1=0x%08lX "
      "DIER=0x%08lX CNT=%lu\r\n",
      (unsigned int)htim7.State,
      (unsigned long)TIM7->CR1,
      (unsigned long)TIM7->DIER,
      (unsigned long)TIM7->CNT);
    Platform_Panic();
  }
  MotorTestApp_Log(
    "[OK] Encoder started: TIM7 cen=%lu dier=0x%08lX\r\n",
    (unsigned long)((TIM7->CR1 & TIM_CR1_CEN) != 0U),
    (unsigned long)TIM7->DIER);

  if (!MotorOutput_Init(MOTOR_TEST_LEFT_DIRECTION_INVERTED,
                        MOTOR_TEST_RIGHT_DIRECTION_INVERTED))
  {
    MotorTestApp_Log("[FATAL] MotorOutput_Init failed\r\n");
#if defined(MOTOR_TEST_RZ7889)
    MotorTestApp_LogPwmRegisters("[FAIL]");
#endif
    Platform_Panic();
  }
  MotorTestApp_Log("[OK] MotorOutput initialized\r\n");
#if defined(MOTOR_TEST_RZ7889)
  MotorTestApp_LogPwmRegisters("[INIT]");
#endif

#if defined(MOTOR_TEST_RZ7889) && MOTOR_TEST_RZ7889_SKIP_LIFT
  LiftBoard_EmergencyStop();
  MotorTestApp_Log("[OK] DRV3 lift skipped and forced FI/BI low\r\n");
#elif defined(MOTOR_TEST_RZ7889)
  MotorTestApp_Log("[STEP] starting lift sequence\r\n");
  if (!LiftTest_RunBlocking())
  {
    MotorOutput_Coast();
    MotorTestApp_Log("[FATAL] lift sequence failed\r\n");
    Platform_Panic();
  }
  MotorTestApp_Log("[OK] lift sequence finished\r\n");
#endif

  MotorTestApp_Log("[STEP] entering motor test; runtime DIAG follows\r\n");
  if (!MotorTest_RunBlocking(&config))
  {
    MotorTestApp_Log("[FATAL] MotorTest_RunBlocking failed\r\n");
    MotorTestApp_LogRobotState("[FAIL]");
#if defined(MOTOR_TEST_RZ7889)
    MotorTestApp_LogPwmRegisters("[FAIL]");
#endif
    Platform_Panic();
  }

  MotorTestApp_Log("[OK] motor test sequence finished\r\n");
  for (;;)
  {
#if defined(MOTOR_TEST_RZ7889) && !MOTOR_TEST_RZ7889_SKIP_LIFT
    LiftTest_EmergencyCoast();
#endif
    MotorOutput_EnforceSafety(Platform_TimeMilliseconds());
    (void)osDelay(Platform_MillisecondsToKernelTicks(100U));
  }
}
