/**
 * @file adc_voltage_app.c
 * @brief PF13 电池电压 + PF10 充电输入电压独立实机测试。
 *
 * 硬件定义：
 *   - PF13 = ADC2_INP2，电池电压采样，分压按 100k / 33k。
 *   - PF10 = ADC3_INP6，充电输入电压采样，分压按 150k / 33k。
 *   - PG6 = CHARGE_MOS_EN，高电平导通充电 MOS。
 *
 * 注意 STM32H723 的 ADC1/ADC2 是 16 位 ADC，而 ADC3 最高只有 12 位。
 * 因此 PF13 原始满量程是 65535，PF10 原始满量程是 4095；两路 raw 数值
 * 不能直接比较大小，必须分别按各自满量程换算成电压。
 *
 * PG6 上电默认保持低电平；仅当 ADC2/ADC3 初始化且校准成功后才拉高，
 * 随后在测试运行期间持续保持高电平。本测试不启动正式底盘、电机或上位机业务。
 */
#include "app.h"

#include <stdarg.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>

#include "adc.h"
#include "cmsis_os2.h"
#include "main.h"
#include "usart.h"

#define ADC_TEST_UART_TIMEOUT_MS              30U
#define ADC_TEST_REPORT_PERIOD_MS            500U
#define ADC_TEST_POLL_TIMEOUT_MS              20U
#define ADC_TEST_FILTER_SAMPLE_COUNT          32U
#define ADC_TEST_SAMPLE_INTERVAL_MS            2U
#define ADC_TEST_IIR_SHIFT                     3U
#define ADC_TEST_REFERENCE_MV               3300U

/* PF13：ADC2 16 bit，电池分压 Vbat--100k--PF13--33k--GND。 */
#define ADC_TEST_BATTERY_HIGH_KOHM           100U
#define ADC_TEST_BATTERY_LOW_KOHM             33U
#define ADC_TEST_BATTERY_FULL_SCALE        65535U

/* PF10：ADC3 12 bit，充电分压 VCC--150k--PF10--33k--GND。 */
#define ADC_TEST_CHARGE_HIGH_KOHM            150U
#define ADC_TEST_CHARGE_LOW_KOHM              33U
#define ADC_TEST_CHARGE_FULL_SCALE          4095U

typedef struct
{
  uint32_t latest_raw;
  uint32_t average_raw;
  uint32_t spread_raw;
} AdcTestBatch;

typedef struct
{
  uint32_t value;
  bool initialized;
} AdcTestIir;

static void AdcTest_Log(const char *format, ...)
{
  char buffer[320];
  va_list arguments;
  int length;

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
                          ADC_TEST_UART_TIMEOUT_MS);
}

/** @brief 对一个已经配置好的 ADC 单通道执行一次启动、等待、读取、停止。 */
static bool AdcTest_ReadRaw(ADC_HandleTypeDef *adc, uint32_t *raw)
{
  bool success = true;

  if ((adc == NULL) || (raw == NULL))
  {
    return false;
  }

  if (HAL_ADC_Start(adc) != HAL_OK)
  {
    return false;
  }

  if (HAL_ADC_PollForConversion(adc, ADC_TEST_POLL_TIMEOUT_MS) != HAL_OK)
  {
    success = false;
  }
  else
  {
    *raw = HAL_ADC_GetValue(adc);
  }

  if (HAL_ADC_Stop(adc) != HAL_OK)
  {
    success = false;
  }

  return success;
}

/**
 * @brief 连续采样 32 次，去掉一个最大值和一个最小值后求平均。
 *
 * 最前面额外读取一次并丢弃，目的是让采样保持电容和模拟通道先稳定下来。
 */
static bool AdcTest_ReadFiltered(ADC_HandleTypeDef *adc, AdcTestBatch *result)
{
  uint64_t sum = 0ULL;
  uint32_t maximum = 0U;
  uint32_t minimum = UINT32_MAX;
  uint32_t sample = 0U;
  uint32_t index;
  const uint32_t retained = ADC_TEST_FILTER_SAMPLE_COUNT - 2U;

  if ((adc == NULL) || (result == NULL))
  {
    return false;
  }

  if (!AdcTest_ReadRaw(adc, &sample))
  {
    return false;
  }

  for (index = 0U; index < ADC_TEST_FILTER_SAMPLE_COUNT; ++index)
  {
    if (!AdcTest_ReadRaw(adc, &sample))
    {
      return false;
    }

    sum += sample;
    if (sample < minimum)
    {
      minimum = sample;
    }
    if (sample > maximum)
    {
      maximum = sample;
    }

    if ((index + 1U) < ADC_TEST_FILTER_SAMPLE_COUNT)
    {
      (void)osDelay(ADC_TEST_SAMPLE_INTERVAL_MS);
    }
  }

  result->latest_raw = sample;
  result->spread_raw = maximum - minimum;
  result->average_raw = (uint32_t)(
    (sum - minimum - maximum + (retained / 2U)) / retained);
  return true;
}

/** @brief 跨日志周期的一阶 IIR，N=3 时新数据权重为 1/8。 */
static uint32_t AdcTest_ApplyIir(uint32_t sample, AdcTestIir *state)
{
  int32_t difference;

  if (!state->initialized)
  {
    state->value = sample;
    state->initialized = true;
    return state->value;
  }

  difference = (int32_t)sample - (int32_t)state->value;
  state->value = (uint32_t)((int32_t)state->value +
    (difference / (int32_t)(1UL << ADC_TEST_IIR_SHIFT)));
  return state->value;
}

/**
 * @brief 根据原始值、ADC 位宽和真实分压拓扑反算分压前的输入电压。
 *
 * 分压拓扑必须是：Vin -- Rhigh -- ADC采样点 -- Rlow -- GND
 * 因而 Vin = Vadc * (Rhigh + Rlow) / Rlow。
 */
static uint32_t AdcTest_ConvertToInputMillivolts(uint32_t raw,
                                                 uint32_t full_scale,
                                                 uint32_t high_kohm,
                                                 uint32_t low_kohm)
{
  uint64_t numerator;
  uint64_t denominator;

  denominator = (uint64_t)full_scale * low_kohm;
  numerator = (uint64_t)raw * ADC_TEST_REFERENCE_MV *
              (high_kohm + low_kohm);

  return (uint32_t)((numerator + denominator / 2ULL) / denominator);
}

void App_Run(void *argument)
{
  AdcTestBatch battery_batch;
  AdcTestBatch charge_batch;
  AdcTestIir battery_iir = {0};
  AdcTestIir charge_iir = {0};
  uint32_t battery_raw;
  uint32_t charge_raw;
  uint32_t battery_mv;
  uint32_t charge_mv;
  uint32_t cycle_start;
  uint32_t elapsed;

  (void)argument;

  AdcTest_Log("\r\n[JINGFANG ADC voltage hardware test]\r\n");
  AdcTest_Log("BAT: PF13=ADC2_INP2 16-bit divider=100k/33k\r\n");
  AdcTest_Log("CHG: PF10=ADC3_INP6 12-bit divider=150k/33k\r\n");
  AdcTest_Log("MOS: PG6=CHARGE_MOS_EN active-high (default LOW)\r\n");
  AdcTest_Log("USART3 PB10_TX/PB11_RX 921600 8N1, VDDA assumed 3.300V\r\n");
  AdcTest_Log("ADC2/ADC3 pin and channel init are generated from CubeMX .ioc\r\n");

  if (HAL_ADCEx_Calibration_Start(&hadc2, ADC_CALIB_OFFSET,
                                  ADC_SINGLE_ENDED) != HAL_OK)
  {
    AdcTest_Log("[ERR] ADC2 calibration failed\r\n");
    for (;;)
    {
      (void)osDelay(1000U);
    }
  }

  if (HAL_ADCEx_Calibration_Start(&hadc3, ADC_CALIB_OFFSET,
                                  ADC_SINGLE_ENDED) != HAL_OK)
  {
    AdcTest_Log("[ERR] ADC3 calibration failed\r\n");
    for (;;)
    {
      (void)osDelay(1000U);
    }
  }

  HAL_GPIO_WritePin(CHARGE_MOS_EN_GPIO_Port,
                    CHARGE_MOS_EN_Pin,
                    GPIO_PIN_SET);
  AdcTest_Log("[OK] PG6 CHARGE_MOS_EN=HIGH, charge MOS enabled\r\n");
  AdcTest_Log("[OK] ADC2/ADC3 calibrated, start sampling\r\n");

  for (;;)
  {
    cycle_start = HAL_GetTick();

    if (!AdcTest_ReadFiltered(&hadc2, &battery_batch))
    {
      AdcTest_Log("[ERR] BAT PF13 ADC2 read failed\r\n");
    }
    else if (!AdcTest_ReadFiltered(&hadc3, &charge_batch))
    {
      AdcTest_Log("[ERR] CHG PF10 ADC3 read failed\r\n");
    }
    else
    {
      battery_raw = AdcTest_ApplyIir(battery_batch.average_raw, &battery_iir);
      charge_raw = AdcTest_ApplyIir(charge_batch.average_raw, &charge_iir);

      battery_mv = AdcTest_ConvertToInputMillivolts(
        battery_raw,
        ADC_TEST_BATTERY_FULL_SCALE,
        ADC_TEST_BATTERY_HIGH_KOHM,
        ADC_TEST_BATTERY_LOW_KOHM);
      charge_mv = AdcTest_ConvertToInputMillivolts(
        charge_raw,
        ADC_TEST_CHARGE_FULL_SCALE,
        ADC_TEST_CHARGE_HIGH_KOHM,
        ADC_TEST_CHARGE_LOW_KOHM);

      AdcTest_Log(
        "ADC BAT PF13 raw=%lu avg=%lu iir=%lu spread=%lu V=%lu.%03lu | "
        "CHG PF10 raw=%lu avg=%lu iir=%lu spread=%lu V=%lu.%03lu\r\n",
        (unsigned long)battery_batch.latest_raw,
        (unsigned long)battery_batch.average_raw,
        (unsigned long)battery_raw,
        (unsigned long)battery_batch.spread_raw,
        (unsigned long)(battery_mv / 1000U),
        (unsigned long)(battery_mv % 1000U),
        (unsigned long)charge_batch.latest_raw,
        (unsigned long)charge_batch.average_raw,
        (unsigned long)charge_raw,
        (unsigned long)charge_batch.spread_raw,
        (unsigned long)(charge_mv / 1000U),
        (unsigned long)(charge_mv % 1000U));
    }

    elapsed = HAL_GetTick() - cycle_start;
    if (elapsed < ADC_TEST_REPORT_PERIOD_MS)
    {
      (void)osDelay(ADC_TEST_REPORT_PERIOD_MS - elapsed);
    }
  }
}
