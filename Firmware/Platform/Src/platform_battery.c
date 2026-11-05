#include "platform_battery.h"
#include <stddef.h>
#include "adc.h"

static ADC_HandleTypeDef *PlatformBattery_Adc(uint32_t channel)
{
  return (channel == 0U) ? &hadc2 : ((channel == 1U) ? &hadc3 : NULL);
}

bool PlatformBattery_Calibrate(uint32_t channel)
{
  ADC_HandleTypeDef *adc = PlatformBattery_Adc(channel);
  return (adc != NULL) &&
      (HAL_ADCEx_Calibration_Start(adc, ADC_CALIB_OFFSET, ADC_SINGLE_ENDED) == HAL_OK);
}

bool PlatformBattery_Read(uint32_t channel, uint32_t *raw)
{
  ADC_HandleTypeDef *adc = PlatformBattery_Adc(channel);
  bool ok;
  if ((adc == NULL) || (raw == NULL)) { return false; }
  if (HAL_ADC_Start(adc) != HAL_OK)
  {
    (void)HAL_ADC_Stop(adc);
    return false;
  }
  ok = HAL_ADC_PollForConversion(adc, 2U) == HAL_OK;
  if (ok) { *raw = HAL_ADC_GetValue(adc); }
  return (HAL_ADC_Stop(adc) == HAL_OK) && ok;
}
