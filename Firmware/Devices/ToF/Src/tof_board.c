/**
 * @file tof_board.c
 * @brief 三路 ToF 板级编排：I2C2 上 1 路 VL53L1X，I2C1 上 2 路 VL53L0X。
 *
 * 通过 XSHUT 逐路上电，利用 VL53L0X 默认地址为左右传感器分配 0x30/0x31；
 * L1X 独占 I2C2 的默认地址。底层型号驱动负责 ST API 调用，本文件只管理
 * 引脚、总线、地址和初始化状态，不把三路设备误当作单一传感器。
 */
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

/** @brief 检查枚举值是否为 FRONT/LEFT/RIGHT 三路之一。 */
static bool TofBoard_SensorValid(TofBoardSensor sensor)
{
  return (uint32_t)sensor < (uint32_t)TOF_BOARD_SENSOR_COUNT;
}

/** @brief 在任务上下文执行毫秒延时；ISR 或内核未启动时拒绝调用。 */
static bool TofBoard_Delay(uint32_t milliseconds)
{
  if ((osKernelGetState() != osKernelRunning) || (__get_IPSR() != 0U))
  {
    return false;
  }

  return osDelay(Platform_MillisecondsToKernelTicks(milliseconds)) == osOK;
}

/** @brief 操作对应 XSHUT 引脚，控制一颗传感器上下电/复位。 */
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

/**
 * @brief 清零三路状态并拉低全部 XSHUT，等待传感器复位完成。
 * @note 该函数只做硬件安全初态，不在此处启动 I2C 地址分配；由 StartSensor 逐路执行。
 */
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

/** @brief 关闭三路 XSHUT 并清除所有 initialized 标志。 */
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

/** @brief 关闭指定传感器并使其地址状态失效。 */
void TofBoard_ShutdownSensor(TofBoard *board, TofBoardSensor sensor)
{
  if ((board == NULL) || !TofBoard_SensorValid(sensor))
  {
    return;
  }

  TofBoard_SetEnabled(sensor, false);
  board->initialized[sensor] = false;
}

/**
 * @brief 按 XSHUT -> 上电等待 -> 默认地址 -> 新地址顺序启动一路传感器。
 *
 * LEFT/RIGHT 共用 I2C1，因此每次改地址前必须保证另一颗 L0 仍处于 XSHUT 关闭；
 * FRONT 使用 I2C2 上的 L1X 长距离模式。任一步 HAL/ST API 失败都会立即关闭该路，
 * 不留下“initialized=true 但设备不可读”的假在线状态。
 */
TofStatus TofBoard_StartSensor(TofBoard *board, TofBoardSensor sensor)
{
  TofStatus status;

  if ((board == NULL) || !TofBoard_SensorValid(sensor))
  {
    return TOF_STATUS_INVALID_ARGUMENT;
  }

  /* 先关再开，确保地址分配从 VL53 默认地址开始。 */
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

/**
 * @brief 读取指定路的毫米距离和 range status。
 * @return 未初始化返回 NOT_INITIALIZED，底层超时/无效测量由型号驱动映射状态码。
 */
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

/** @brief 查询指定传感器是否已完成最近一次成功初始化。 */
bool TofBoard_IsInitialized(const TofBoard *board, TofBoardSensor sensor)
{
  return (board != NULL) && TofBoard_SensorValid(sensor) &&
         board->initialized[sensor];
}
