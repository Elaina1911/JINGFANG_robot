/**
 * @file app.c
 * @brief 独立 MotorTest 的启动编排和启动阶段串口诊断。
 *
 * 这不是正式产品 App。它只初始化 MotorTest 真正需要的资源，然后把每一步结果
 * 通过 USART3 输出，方便现场人员按日志顺序定位问题。
 *
 * 当前 RZ7889 主线强调“持续诊断”：Encoder 启动失败不会阻止电机/PWM 测试；
 * 运行期霍尔方向、反馈超速、疑似堵转等也只报警。只有 RobotState/MotorOutput
 * 等基础资源根本无法建立，或测试任务自身已经无法继续时，才进入 Panic。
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

#define MOTOR_TEST_APP_LOG_BUFFER_SIZE 384U
#define MOTOR_TEST_APP_UART_TIMEOUT_MS 50U

/**
 * @brief USART3 启动日志统一出口。
 *
 * 串口固定为 USART3 / PB10 TX / PB11 RX / 921600 / 8N1。
 */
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

/**
 * @brief 直接读一组 AB 霍尔 GPIO 当前电平。
 * @return 0~3，bit0=A，bit1=B。
 *
 * 上电瞬间一个 AB 值不能判断霍尔好坏；真正判断要看运行后 AB 是否变化、edge
 * 是否增加、cnt/rpm 是否跟着变化。
 */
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
/**
 * @brief 打印 TIM2/TIM3 真正的 PWM 寄存器状态。
 *
 * 左轮 DRV1：PA7=FI=TIM3_CH2，PA6=BI=TIM3_CH1。
 * 右轮 DRV2：PA3=FI=TIM2_CH4，PA2=BI=TIM2_CH3。
 */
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

/** @brief 打印当前 RobotState，主要用于 FATAL 前保留最后现场。 */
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

/** @brief 初始化最小资源并进入 MotorTest 持续诊断循环。 */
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
  bool encoder_started;

  (void)argument;

  /* 1. 先打印固件身份和关键参数，避免现场烧错固件后继续排查。 */
  MotorTestApp_Log("\r\n[JINGFANG MotorTest boot]\r\n");
#if defined(MOTOR_TEST_RZ7889)
  MotorTestApp_Log(
    "MODE RZ7889 + AB Hall closed-loop diagnostic, target=%ld milli-rpm, "
    "limit=%u/10000, pid_start=%u/10000, fallback=%u/10000\r\n",
    (long)MOTOR_TEST_TARGET_RPM_MILLI,
    (unsigned int)MOTOR_TEST_DUTY,
    (unsigned int)MOTOR_TEST_PID_START_DUTY,
    (unsigned int)MOTOR_TEST_DIAGNOSTIC_FALLBACK_DUTY);
#else
  MotorTestApp_Log(
    "MODE TB6612 compatibility open-loop, duty=%u/10000\r\n",
    (unsigned int)MOTOR_TEST_DUTY);
#endif

  MotorTestApp_Log(
    "UART USART3 PB10_TX/PB11_RX 921600 8N1\r\n"
    "HALL L:PD12=A PD13=B, R:PC6=A PC7=B, CPR=%u\r\n",
    (unsigned int)MOTOR_TEST_ENCODER_COUNTS_PER_REVOLUTION);
  MotorTestApp_Log(
    "[INFO] runtime feedback/direction/overspeed/stall WARN does NOT auto stop\r\n");
#if defined(MOTOR_TEST_RZ7889)
  MotorTestApp_Log(
    "[INFO] PID start=%u/10000, feedback-fault fallback=%u/10000, limit=%u/10000\r\n",
    (unsigned int)MOTOR_TEST_PID_START_DUTY,
    (unsigned int)MOTOR_TEST_DIAGNOSTIC_FALLBACK_DUTY,
    (unsigned int)MOTOR_TEST_DUTY);
#endif
  MotorTestApp_Log(
    "[INFO] MotorTest skips unrelated Platform_Init I2C/CRC setup\r\n");

  /* 2. RobotState 是 MotorOutput 的最终运动闸门，必须能够建立。 */
  if (!RobotState_Init(MOTOR_TEST_COMMAND_TIMEOUT_MS))
  {
    MotorTestApp_Log("[FATAL] RobotState_Init failed; cannot build motion gate\r\n");
    Platform_Panic();
  }
  MotorTestApp_Log("[OK] RobotState initialized, command_timeout=%u ms\r\n",
                   (unsigned int)MOTOR_TEST_COMMAND_TIMEOUT_MS);

  /* 3. 先读原始 AB 电平，再尝试启动 TIM4/TIM8 硬件编码器。 */
  left_hall = MotorTestApp_ReadHallState(DRV1_A_GPIO_Port, DRV1_A_Pin,
                                         DRV1_B_GPIO_Port, DRV1_B_Pin);
  right_hall = MotorTestApp_ReadHallState(DRV2_A_GPIO_Port, DRV2_A_Pin,
                                          DRV2_B_GPIO_Port, DRV2_B_Pin);
  MotorTestApp_Log("[STEP] Hall GPIO before start L_AB=%u R_AB=%u\r\n",
                   (unsigned int)left_hall,
                   (unsigned int)right_hall);

  encoder_started = Encoder_Start(&encoder_config);
  if (encoder_started)
  {
    MotorTestApp_Log(
      "[OK] Encoder started: TIM4 cen=%lu cnt=%lu, TIM8 cen=%lu cnt=%lu\r\n",
      (unsigned long)((TIM4->CR1 & TIM_CR1_CEN) != 0U),
      (unsigned long)TIM4->CNT,
      (unsigned long)((TIM8->CR1 & TIM_CR1_CEN) != 0U),
      (unsigned long)TIM8->CNT);
  }
  else
  {
    /*
     * 故意不 Panic：编码器失败时继续输出诊断，但反馈异常策略保持零输出，
     * 不允许调参固件脱离闭环驱动电机。
     */
    MotorTestApp_Log(
      "[WARN] Encoder_Start failed: TIM4 state=%u CR1=0x%08lX, TIM8 state=%u CR1=0x%08lX\r\n",
      (unsigned int)htim4.State,
      (unsigned long)TIM4->CR1,
      (unsigned int)htim8.State,
      (unsigned long)TIM8->CR1);
    MotorTestApp_Log(
      "[WARN] continue without closed-loop feedback; fallback output remains zero\r\n");
  }

  /* 4. MotorOutput/RZ7889/PWM 是电机动作诊断的必要资源。 */
  if (!MotorOutput_Init(MOTOR_TEST_LEFT_DIRECTION_INVERTED,
                        MOTOR_TEST_RIGHT_DIRECTION_INVERTED))
  {
    MotorTestApp_Log("[FATAL] MotorOutput_Init failed; PWM path cannot be built\r\n");
#if defined(MOTOR_TEST_RZ7889)
    MotorTestApp_LogPwmRegisters("[FAIL]");
#endif
    Platform_Panic();
  }
  MotorTestApp_Log("[OK] MotorOutput initialized\r\n");
#if defined(MOTOR_TEST_RZ7889)
  MotorTestApp_LogPwmRegisters("[INIT]");
#endif

  /* 5. 默认跳过升降杆，并明确把 DRV3 保持安全双低。 */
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

  /* 6. 默认 segment=0，持续运行并接受 USART3 在线调速/PID 命令。 */
  MotorTestApp_Log(
    "[STEP] entering motor test; compact PID/HALL telemetry and command console ready\r\n");
  if (!MotorTest_RunBlocking(&config))
  {
    MotorTestApp_Log(
      "[FATAL] MotorTest task itself cannot continue; runtime WARN is not the cause\r\n");
    MotorTestApp_LogRobotState("[FAIL]");
#if defined(MOTOR_TEST_RZ7889)
    MotorTestApp_LogPwmRegisters("[FAIL]");
#endif
    Platform_Panic();
  }

  /* 只有设置了有限时长测试，才会正常走到这里。 */
  MotorTestApp_Log("[OK] configured motor test duration finished\r\n");
  for (;;)
  {
#if defined(MOTOR_TEST_RZ7889) && !MOTOR_TEST_RZ7889_SKIP_LIFT
    LiftTest_EmergencyCoast();
#endif
    MotorOutput_EnforceSafety(Platform_TimeMilliseconds());
    (void)osDelay(Platform_MillisecondsToKernelTicks(100U));
  }
}
