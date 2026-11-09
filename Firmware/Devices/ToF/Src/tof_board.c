/**
 * @file tof_board.c
 * @brief 五路 ToF 板级编排：每颗传感器分别使用一条独立 I2C 总线。
 *
 * 五颗器件都保留默认 7 位地址 0x29，不执行同总线地址重分配。空间方向、
 * 器件型号、I2C 和 XSHUT 的对应关系集中在 tof_bindings，装配方向调整时只
 * 修改该表，不把板级编号泄漏到避障服务或串口协议层。
 */
#include "tof_board.h"

#include <stddef.h>
#include <string.h>

#include "cmsis_os2.h"
#include "i2c.h"
#include "main.h"
#include "platform.h"

#define TOF_BOARD_BOOT_DELAY_MS            5U
bool TofBoard_GetFrontCenterTrace(const TofBoard *board, TofReadTrace *trace)
{
  if (board == NULL || trace == NULL) { return false; }
  *trace = board->front_center.trace;
  return true;
}

#define TOF_BOARD_RESET_DELAY_MS           2U
#define TOF_BOARD_L0_TIMING_BUDGET_US  33000U
#define TOF_BOARD_L1_TIMING_BUDGET_MS     33U
#define TOF_BOARD_L1_INTERMEASUREMENT_MS  40U

/** @brief 板级绑定使用的器件型号。 */
typedef enum
{
  TOF_BOARD_MODEL_L0 = 0,
  TOF_BOARD_MODEL_L1
} TofBoardModel;

/** @brief 一路空间方向对应的总线、XSHUT、型号和 L0 实例索引。 */
typedef struct
{
  I2C_HandleTypeDef *i2c;
  GPIO_TypeDef *xshut_port;
  uint16_t xshut_pin;
  TofBoardModel model;
  uint8_t l0_index;
} TofBoardBinding;

/**
 * @brief 五路传感器的唯一板级资源表。
 * @note 当前假定连接器顺序为 TOF2 左前、TOF3 右前、TOF4 左侧、TOF5 右侧。
 */
static const TofBoardBinding tof_bindings[TOF_BOARD_SENSOR_COUNT] = {
  [TOF_BOARD_SENSOR_LEFT_SIDE] = {
    &hi2c5, TOF4_XSHUT_GPIO_Port, TOF4_XSHUT_Pin, TOF_BOARD_MODEL_L0, 0U
  },
  [TOF_BOARD_SENSOR_LEFT_FRONT] = {
    &hi2c2, TOF2_XSHUT_GPIO_Port, TOF2_XSHUT_Pin, TOF_BOARD_MODEL_L0, 1U
  },
  [TOF_BOARD_SENSOR_FRONT_CENTER] = {
    &hi2c4, TOF1_XSHUT_GPIO_Port, TOF1_XSHUT_Pin, TOF_BOARD_MODEL_L1, 0U
  },
  [TOF_BOARD_SENSOR_RIGHT_FRONT] = {
    &hi2c1, TOF3_XSHUT_GPIO_Port, TOF3_XSHUT_Pin, TOF_BOARD_MODEL_L0, 2U
  },
  [TOF_BOARD_SENSOR_RIGHT_SIDE] = {
    &hi2c3, TOF5_XSHUT_GPIO_Port, TOF5_XSHUT_Pin, TOF_BOARD_MODEL_L0, 3U
  }
};

/** @brief 检查枚举值是否为五路空间方向之一。 */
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

/** @brief 操作资源表中对应的 XSHUT，控制一颗传感器上下电或复位。 */
static void TofBoard_SetEnabled(TofBoardSensor sensor, bool enabled)
{
  const TofBoardBinding *binding;

  if (!TofBoard_SensorValid(sensor))
  {
    return;
  }

  binding = &tof_bindings[sensor];
  HAL_GPIO_WritePin(binding->xshut_port,
                   binding->xshut_pin,
                   enabled ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

/** @brief 返回指定空间方向对应的 L0 实例；中前 L1X 或非法输入返回 NULL。 */
static TofVl53l0x *TofBoard_GetL0(TofBoard *board, TofBoardSensor sensor)
{
  const TofBoardBinding *binding;

  if ((board == NULL) || !TofBoard_SensorValid(sensor))
  {
    return NULL;
  }

  binding = &tof_bindings[sensor];
  if ((binding->model != TOF_BOARD_MODEL_L0) ||
      (binding->l0_index >= TOF_BOARD_L0_SENSOR_COUNT))
  {
    return NULL;
  }
  return &board->l0[binding->l0_index];
}

/**
 * @brief 清零五路状态并拉低全部 XSHUT，等待传感器复位完成。
 * @note 这里只建立硬件安全初态，各路由 StartSensor 独立启动。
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

/** @brief 关闭五路 XSHUT 并清除所有 initialized 标志。 */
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

/** @brief 关闭指定传感器并使其初始化状态失效。 */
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
 * @brief 按 XSHUT 复位、启动等待、对应型号初始化的顺序启动一路传感器。
 *
 * 中前使用 I2C4 上的 L1X，其余四路按 tof_bindings 使用 L0X。任一步失败都会
 * 关闭该路，避免留下 initialized=true 但设备不可读的假在线状态。
 */
TofStatus TofBoard_StartSensor(TofBoard *board, TofBoardSensor sensor)
{
  const TofBoardBinding *binding;
  TofStatus status;

  if ((board == NULL) || !TofBoard_SensorValid(sensor))
  {
    return TOF_STATUS_INVALID_ARGUMENT;
  }

  binding = &tof_bindings[sensor];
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

  if (binding->model == TOF_BOARD_MODEL_L1)
  {
    status = TofVl53l1x_Init(&board->front_center,
                             binding->i2c,
                             TOF_VL53L1X_DEFAULT_ADDRESS_7BIT,
                             TOF_VL53L1X_DISTANCE_LONG,
                             TOF_BOARD_L1_TIMING_BUDGET_MS,
                             TOF_BOARD_L1_INTERMEASUREMENT_MS);
  }
  else
  {
    TofVl53l0x *device = TofBoard_GetL0(board, sensor);

    status = (device == NULL) ? TOF_STATUS_INVALID_ARGUMENT :
      TofVl53l0x_Init(device,
                      binding->i2c,
                      TOF_VL53L0X_DEFAULT_ADDRESS_7BIT,
                      TOF_BOARD_L0_TIMING_BUDGET_US);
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
 * @brief 读取指定空间方向的一条毫米距离和 range status。
 * @return 未初始化返回 NOT_INITIALIZED，底层错误由型号驱动映射状态码。
 */
TofStatus TofBoard_Read(TofBoard *board, TofBoardSensor sensor,
                        TofSample *sample)
{
  const TofBoardBinding *binding;

  if ((board == NULL) || (sample == NULL) ||
      !TofBoard_SensorValid(sensor))
  {
    return TOF_STATUS_INVALID_ARGUMENT;
  }
  if (!board->initialized[sensor])
  {
    return TOF_STATUS_NOT_INITIALIZED;
  }

  binding = &tof_bindings[sensor];
  if (binding->model == TOF_BOARD_MODEL_L1)
  {
    return TofVl53l1x_Read(&board->front_center, sample);
  }

  TofVl53l0x *device = TofBoard_GetL0(board, sensor);
  return (device == NULL) ? TOF_STATUS_INVALID_ARGUMENT :
    TofVl53l0x_Read(device, sample);
}

/** @brief 查询指定传感器是否已完成最近一次成功初始化。 */
bool TofBoard_IsInitialized(const TofBoard *board, TofBoardSensor sensor)
{
  return (board != NULL) && TofBoard_SensorValid(sensor) &&
         board->initialized[sensor];
}
