#include "platform_charge.h"
#include "gpio.h"

bool PlatformCharge_SetEnabled(bool enabled)
{
  const GPIO_PinState level = enabled ? GPIO_PIN_SET : GPIO_PIN_RESET;
  HAL_GPIO_WritePin(CHARGE_MOS_EN_GPIO_Port, CHARGE_MOS_EN_Pin, level);
  return HAL_GPIO_ReadPin(CHARGE_MOS_EN_GPIO_Port, CHARGE_MOS_EN_Pin) == level;
}
