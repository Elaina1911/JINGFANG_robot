/**
 * @file lift_test.c
 * @brief DRV3 升降杆 GPIO 高低电平单向实机测试。
 *
 * CubeMX 把 DRV3_FI/BI 配置为默认双低的推挽 GPIO；本独立固件只切换 PA1/PA0
 * 的输出电平，不启动 PWM，也不接入左右轮 MotorOutput 或正式 App。
 */
#include "lift_test.h"

#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "cmsis_os2.h"
#include "lift_test_config.h"
#include "main.h"
#include "usart.h"

/** @brief 将毫秒向上换算为 RTOS tick，避免非 1 kHz tick 配置造成时长错误。 */
static uint32_t LiftTest_MillisecondsToTicks(uint32_t milliseconds)
{
  uint32_t frequency = osKernelGetTickFreq();
  uint64_t ticks;

  if ((milliseconds == 0U) || (frequency == 0U))
  {
    return 1U;
  }

  ticks = (((uint64_t)milliseconds * frequency) + 999U) / 1000U;
  return (ticks == 0U) ? 1U : (uint32_t)ticks;
}

/** @brief 通过 USART3 输出阶段文本；串口异常不影响硬件安全停止。 */
static void LiftTest_Log(const char *message)
{
  size_t length;

  if (message == NULL)
  {
    return;
  }

  length = strlen(message);
  if (length > UINT16_MAX)
  {
    length = UINT16_MAX;
  }
  (void)HAL_UART_Transmit(&huart3,
                          (uint8_t *)message,
                          (uint16_t)length,
                          20U);
}

/**
 * @brief 按“先拉低两路、再拉高目标方向”写入 FI/BI。
 * @param fi_high 为 true 时把 PA1/DRV3_FI 拉高。
 * @param bi_high 为 true 时把 PA0/DRV3_BI 拉高。
 * @return 请求两路同时拉高时拒绝执行并返回 false。
 */
static bool LiftTest_WriteInputs(bool fi_high, bool bi_high)
{
  if (fi_high && bi_high)
  {
    return false;
  }

  /* 先双低再使能目标方向，换向瞬间不会出现 FI/BI 同时为高。 */
  HAL_GPIO_WritePin(GPIOA, DRV3_FI_Pin | DRV3_BI_Pin, GPIO_PIN_RESET);
  if (fi_high)
  {
    HAL_GPIO_WritePin(DRV3_FI_GPIO_Port, DRV3_FI_Pin, GPIO_PIN_SET);
  }
  if (bi_high)
  {
    HAL_GPIO_WritePin(DRV3_BI_GPIO_Port, DRV3_BI_Pin, GPIO_PIN_SET);
  }
  return true;
}

/** @brief 直接通过 GPIO BSRR 拉低 FI/BI；初始化失败路径也可调用。 */
void LiftTest_EmergencyCoast(void)
{
  HAL_GPIO_WritePin(GPIOA, DRV3_FI_Pin | DRV3_BI_Pin, GPIO_PIN_RESET);
}

/** @brief 重新确认低速推挽 GPIO 配置，并建立双低安全初态。 */
static void LiftTest_InitGpio(void)
{
  GPIO_InitTypeDef gpio = {0};

  __HAL_RCC_GPIOA_CLK_ENABLE();
  LiftTest_EmergencyCoast();
  HAL_GPIO_DeInit(GPIOA, DRV3_FI_Pin | DRV3_BI_Pin);
  gpio.Pin = DRV3_FI_Pin | DRV3_BI_Pin;
  gpio.Mode = GPIO_MODE_OUTPUT_PP;
  gpio.Pull = GPIO_PULLDOWN;
  gpio.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &gpio);
  LiftTest_EmergencyCoast();
}

/** @brief 保持指定时长的 coast，并检查 RTOS 延时是否成功。 */
static bool LiftTest_CoastDelay(uint32_t duration_ms)
{
  LiftTest_EmergencyCoast();
  return osDelay(LiftTest_MillisecondsToTicks(duration_ms)) == osOK;
}

/** @brief 以指定 FI/BI 高低组合点动，超时后无条件恢复双低。 */
static bool LiftTest_Pulse(bool fi_high, bool bi_high, uint32_t duration_ms)
{
  bool delay_ok;

  if (!LiftTest_WriteInputs(fi_high, bi_high))
  {
    LiftTest_EmergencyCoast();
    return false;
  }

  delay_ok = osDelay(LiftTest_MillisecondsToTicks(duration_ms)) == osOK;
  LiftTest_EmergencyCoast();
  return delay_ok;
}

/** @brief 执行“准备、FI 上升运行 32 秒、永久停止”测试序列。 */
bool LiftTest_RunBlocking(void)
{
  bool ok;

  if (LIFT_TEST_RUN_MS == 0U)
  {
    LiftTest_EmergencyCoast();
    return false;
  }

  LiftTest_InitGpio();

  LiftTest_Log("LIFT READY: GPIO FI=PA1 BI=PA0, start in 3s\r\n");
  ok = LiftTest_CoastDelay(LIFT_TEST_STARTUP_DELAY_MS);
  if (ok)
  {
    LiftTest_Log("LIFT UP: PA1=HIGH PA0=LOW for 32s\r\n");
    ok = LiftTest_Pulse(true, false, LIFT_TEST_RUN_MS);
  }

  LiftTest_EmergencyCoast();
  LiftTest_Log(ok ? "LIFT DONE: coast forever\r\n"
                  : "LIFT ERR: coast forever\r\n");
  return ok;
}
