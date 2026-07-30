#include "tof_board.h"

#include <stddef.h>
#include <string.h>

#include "cmsis_os2.h"
#include "i2c.h"
#include "main.h"
#include "platform.h"

#define TOF_BOARD_L0_LEFT_ADDRESS_7BIT  0x30U
#define TOF_BOARD_L0_RIGHT_ADDRESS_7BIT 0x31U
#define TOF_BOARD_BOOT_DELAY_MS            5U
#define TOF_BOARD_RESET_DELAY_MS           2U
#define TOF_BOARD_L0_TIMING_BUDGET_US  33000U
#define TOF_BOARD_L1_TIMING_BUDGET_MS     33U
#define TOF_BOARD_L1_INTERMEASUREMENT_MS  40U

static bool TofBoard_SensorValid(TofBoardSensor sensor)
{
  return (uint32_t)sensor < (uint32_t)TOF_BOARD_SENSOR_COUNT;
}

static bool TofBoard_Delay(uint32_t milliseconds)
{
  if ((osKernelGetState() != osKernelRunning) || (__get_IPSR() != 0U))
  {
    return false;
  }

  return osDelay(Platform_MillisecondsToKernelTicks(milliseconds)) == osOK;
}

static void TofBoard_SetEnabled(TofBoardSensor sensor, bool enabled)
{
  GPIO_TypeDef *port = NULL;
  uint16_t pin = 0U;

  switch (sensor)
  {
    case TOF_BOARD_SENSOR_FRONT:
      port = TOF_L1_FRONT_XSHUT_GPIO_Port;
      pin = TOF_L1_FRONT_XSHUT_Pin;
      break;

    case TOF_BOARD_SENSOR_LEFT:
      port = TOF_L0_LEFT_XSHUT_GPIO_Port;
      pin = TOF_L0_LEFT_XSHUT_Pin;
      break;

    case TOF_BOARD_SENSOR_RIGHT:
      port = TOF_L0_RIGHT_XSHUT_GPIO_Port;
      pin = TOF_L0_RIGHT_XSHUT_Pin;
      break;

    default:
      return;
  }

  HAL_GPIO_WritePin(port, pin, enabled ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

bool TofBoard_Init(TofBoard *board)
{
  if (board == NULL)
  {
    return false;
  }

  (void)memset(board, 0, sizeof(*board));
  TofBoard_ShutdownAll(board);
  return TofBoard_Delay(TOF_BOARD_RESET_DELAY_MS);
}

void TofBoard_ShutdownAll(TofBoard *board)
{
  if (board == NULL)
  {
    return;
  }

  for (uint32_t index = 0U;
       index < (uint32_t)TOF_BOARD_SENSOR_COUNT;
       ++index)
  {
    TofBoard_SetEnabled((TofBoardSensor)index, false);
    board->initialized[index] = false;
  }
}

void TofBoard_ShutdownSensor(TofBoard *board, TofBoardSensor sensor)
{
  if ((board == NULL) || !TofBoard_SensorValid(sensor))
  {
    return;
  }

  TofBoard_SetEnabled(sensor, false);
  board->initialized[sensor] = false;
}

TofStatus TofBoard_StartSensor(TofBoard *board, TofBoardSensor sensor)
{
  TofStatus status;

  if ((board == NULL) || !TofBoard_SensorValid(sensor))
  {
    return TOF_STATUS_INVALID_ARGUMENT;
  }

  TofBoard_ShutdownSensor(board, sensor);
  if (!TofBoard_Delay(TOF_BOARD_RESET_DELAY_MS))
  {
    return TOF_STATUS_API_ERROR;
  }
  TofBoard_SetEnabled(sensor, true);
  if (!TofBoard_Delay(TOF_BOARD_BOOT_DELAY_MS))
  {
    TofBoard_ShutdownSensor(board, sensor);
    return TOF_STATUS_API_ERROR;
  }

  switch (sensor)
  {
    case TOF_BOARD_SENSOR_FRONT:
      status = TofVl53l1x_Init(&board->front,
                               &hi2c2,
                               TOF_VL53L1X_DEFAULT_ADDRESS_7BIT,
                               TOF_VL53L1X_DISTANCE_LONG,
                               TOF_BOARD_L1_TIMING_BUDGET_MS,
                               TOF_BOARD_L1_INTERMEASUREMENT_MS);
      break;

    case TOF_BOARD_SENSOR_LEFT:
      status = TofVl53l0x_AssignAddress(
        &hi2c1,
        TOF_VL53L0X_DEFAULT_ADDRESS_7BIT,
        TOF_BOARD_L0_LEFT_ADDRESS_7BIT);
      if (status == TOF_STATUS_OK)
      {
        status = TofVl53l0x_Init(&board->left,
                                 &hi2c1,
                                 TOF_BOARD_L0_LEFT_ADDRESS_7BIT,
                                 TOF_BOARD_L0_TIMING_BUDGET_US);
      }
      break;

    case TOF_BOARD_SENSOR_RIGHT:
      status = TofVl53l0x_AssignAddress(
        &hi2c1,
        TOF_VL53L0X_DEFAULT_ADDRESS_7BIT,
        TOF_BOARD_L0_RIGHT_ADDRESS_7BIT);
      if (status == TOF_STATUS_OK)
      {
        status = TofVl53l0x_Init(&board->right,
                                 &hi2c1,
                                 TOF_BOARD_L0_RIGHT_ADDRESS_7BIT,
                                 TOF_BOARD_L0_TIMING_BUDGET_US);
      }
      break;

    default:
      status = TOF_STATUS_INVALID_ARGUMENT;
      break;
  }

  if (status == TOF_STATUS_OK)
  {
    board->initialized[sensor] = true;
  }
  else
  {
    TofBoard_ShutdownSensor(board, sensor);
  }
  return status;
}

TofStatus TofBoard_Read(TofBoard *board, TofBoardSensor sensor,
                        TofSample *sample)
{
  if ((board == NULL) || (sample == NULL) ||
      !TofBoard_SensorValid(sensor))
  {
    return TOF_STATUS_INVALID_ARGUMENT;
  }
  if (!board->initialized[sensor])
  {
    return TOF_STATUS_NOT_INITIALIZED;
  }

  switch (sensor)
  {
    case TOF_BOARD_SENSOR_FRONT:
      return TofVl53l1x_Read(&board->front, sample);

    case TOF_BOARD_SENSOR_LEFT:
      return TofVl53l0x_Read(&board->left, sample);

    case TOF_BOARD_SENSOR_RIGHT:
      return TofVl53l0x_Read(&board->right, sample);

    default:
      return TOF_STATUS_INVALID_ARGUMENT;
  }
}

bool TofBoard_IsInitialized(const TofBoard *board, TofBoardSensor sensor)
{
  return (board != NULL) && TofBoard_SensorValid(sensor) &&
         board->initialized[sensor];
}
