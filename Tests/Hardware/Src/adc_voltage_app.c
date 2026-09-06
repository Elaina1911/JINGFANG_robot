/**
 * @file adc_voltage_app.c
 * @brief PF13 电池电压 + PF10 充电输入电压独立实机测试。
 *
 * 硬件定义：
 *   - PF13 = ADC2_INP2，电池电压采样，分压按 100k / 33k。
 *   - PF10 = ADC3_INP6，充电输入电压采样，分压按 150k / 33k。
 *
 * 注意 STM32H723 的 ADC1/ADC2 是 16 位 ADC，而 ADC3 最高只有 12 位。
 * 因此 PF13 原始满量程是 65535，PF10 原始满量程是 4095；两路 raw 数值
 * 不能直接比较大小，必须分别按各自满量程换算成电压。
 *
 * 本测试只做电压采集和 UART8 日志，不启动正式底盘、电机或上位机业务。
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

/**
 * @brief ADC3 仅用于本独立测试，因此不修改正式产品初始化流程。
 *
 * main.c 已经初始化 ADC2/PF13；当前 CubeMX 工程还没有启用 ADC3/PF10，
 * 所以这里单独把 PF10 配成模拟输入并初始化 ADC3_INP6。后续正式充电检测
 * 接入产品固件时，再把 ADC3 配置正式迁入 CubeMX/Platform 层。
 */
static ADC_HandleTypeDef s_adc3;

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

  (void)HAL_UART_Transmit(&huart8,
                          (uint8_t *)buffer,
                          (uint16_t)length,
                          ADC_TEST_UART_TIMEOUT_MS);
}

/**
 * @brief 把 ADC2/PF13 的采样时间改长。
 *
 * 100k/33k 分压的等效源阻抗约 24.8kΩ。电池电压变化很慢，没有必要追求
 * 微秒级吞吐量，因此使用 ADC2 的最长 810.5 cycles 采样档，让采样保持
 * 电容有充分建立时间，优先保证 16 位电压采样稳定性。
 */
static bool AdcTest_ConfigureBatteryChannel(void)
{
  ADC_ChannelConfTypeDef channel = {0};

  channel.Channel = ADC_CHANNEL_2;
  channel.Rank = ADC_REGULAR_RANK_1;
  channel.SamplingTime = ADC_SAMPLETIME_810CYCLES_5;
  channel.SingleDiff = ADC_SINGLE_ENDED;
  channel.OffsetNumber = ADC_OFFSET_NONE;
  channel.Offset = 0;
  channel.OffsetSignedSaturation = DISABLE;

  return HAL_ADC_ConfigChannel(&hadc2, &channel) == HAL_OK;
}

/**
 * @brief 初始化 PF10 = ADC3_INP6，ADC3 使用 12 位单通道软件触发模式。
 *
 * H723 的 ADC3 和 ADC1/ADC2 采样时间枚举不同，不能把
 * ADC_SAMPLETIME_xxx 直接套给 ADC3；这里使用 ADC3 自己的最长
 * ADC3_SAMPLETIME_640CYCLES_5，适合 150k/33k 这类高阻慢信号。
 */
static bool AdcTest_InitChargeAdc(void)
{
  GPIO_InitTypeDef gpio = {0};
  ADC_ChannelConfTypeDef channel = {0};

  __HAL_RCC_GPIOF_CLK_ENABLE();
  __HAL_RCC_ADC3_CLK_ENABLE();

  gpio.Pin = GPIO_PIN_10;
  gpio.Mode = GPIO_MODE_ANALOG;
  gpio.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOF, &gpio);

  s_adc3.Instance = ADC3;
  s_adc3.Init.ClockPrescaler = ADC_CLOCK_ASYNC_DIV1;
  s_adc3.Init.Resolution = ADC_RESOLUTION_12B;
  s_adc3.Init.DataAlign = ADC3_DATAALIGN_RIGHT;
  s_adc3.Init.ScanConvMode = ADC_SCAN_DISABLE;
  s_adc3.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
  s_adc3.Init.LowPowerAutoWait = DISABLE;
  s_adc3.Init.ContinuousConvMode = DISABLE;
  s_adc3.Init.NbrOfConversion = 1;
  s_adc3.Init.DiscontinuousConvMode = DISABLE;
  s_adc3.Init.ExternalTrigConv = ADC_SOFTWARE_START;
  s_adc3.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_NONE;
  s_adc3.Init.ConversionDataManagement = ADC_CONVERSIONDATA_DR;
  s_adc3.Init.SamplingMode = ADC_SAMPLING_MODE_NORMAL;
  s_adc3.Init.DMAContinuousRequests = DISABLE;
  s_adc3.Init.Overrun = ADC_OVR_DATA_PRESERVED;
  s_adc3.Init.LeftBitShift = ADC_LEFTBITSHIFT_NONE;
  s_adc3.Init.OversamplingMode = DISABLE;
  s_adc3.Init.Oversampling.Ratio = 1;

  if (HAL_ADC_Init(&s_adc3) != HAL_OK)
  {
    return false;
  }

  channel.Channel = ADC_CHANNEL_6;
  channel.Rank = ADC_REGULAR_RANK_1;
  channel.SamplingTime = ADC3_SAMPLETIME_640CYCLES_5;
  channel.SingleDiff = ADC_SINGLE_ENDED;
  channel.OffsetNumber = ADC_OFFSET_NONE;
  channel.Offset = 0;
  channel.OffsetSignedSaturation = DISABLE;

  return HAL_ADC_ConfigChannel(&s_adc3, &channel) == HAL_OK;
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
  AdcTest_Log("UART8 PE1_TX/PE0_RX 921600 8N1, VDDA assumed 3.300V\r\n");

  if (!AdcTest_ConfigureBatteryChannel())
  {
    AdcTest_Log("[ERR] ADC2 PF13 channel configure failed\r\n");
    for (;;)
    {
      (void)osDelay(1000U);
    }
  }

  if (!AdcTest_InitChargeAdc())
  {
    AdcTest_Log("[ERR] ADC3 PF10 init/configure failed\r\n");
    for (;;)
    {
      (void)osDelay(1000U);
    }
  }

  if (HAL_ADCEx_Calibration_Start(&hadc2, ADC_CALIB_OFFSET,
                                  ADC_SINGLE_ENDED) != HAL_OK)
  {
    AdcTest_Log("[ERR] ADC2 calibration failed\r\n");
    for (;;)
    {
      (void)osDelay(1000U);
    }
  }

  if (HAL_ADCEx_Calibration_Start(&s_adc3, ADC_CALIB_OFFSET,
                                  ADC_SINGLE_ENDED) != HAL_OK)
  {
    AdcTest_Log("[ERR] ADC3 calibration failed\r\n");
    for (;;)
    {
      (void)osDelay(1000U);
    }
  }

  AdcTest_Log("[OK] ADC2/ADC3 calibrated, start sampling\r\n");

  for (;;)
  {
    cycle_start = HAL_GetTick();

    if (!AdcTest_ReadFiltered(&hadc2, &battery_batch))
    {
      AdcTest_Log("[ERR] BAT PF13 ADC2 read failed\r\n");
    }
    else if (!AdcTest_ReadFiltered(&s_adc3, &charge_batch))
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
