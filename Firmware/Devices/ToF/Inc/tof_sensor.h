/**
 * @file tof_sensor.h
 * @brief 不同 ST ToF 型号向避障服务统一暴露的状态码和测量样本。
 *
 * 本文件使用 UTF-8 中文 Doxygen 注释，描述本模块的接口、数据结构和实现边界。
 */
#ifndef TOF_SENSOR_H
#define TOF_SENSOR_H

#include <stdbool.h>
#include <stdint.h>

/**
 * @brief ToF 型号驱动向避障服务返回的统一状态码。
 *
 * `TOF_STATUS_OK` 只表示本次读取完成；距离是否可以参与避障还要同时检查
 * `TofSample.valid`。未就绪不算总线故障，便于服务层按采样周期重试。
 */
typedef enum
{
  TOF_STATUS_OK = 0,
  TOF_STATUS_NOT_READY,
  TOF_STATUS_INVALID_ARGUMENT,
  TOF_STATUS_NOT_INITIALIZED,
  TOF_STATUS_NOT_PRESENT,
  TOF_STATUS_TIMEOUT,
  TOF_STATUS_BUS_ERROR,
  TOF_STATUS_API_ERROR
} TofStatus;

/**
 * @brief 一次 ToF 测量的统一表示。
 * @param distance_mm 原始距离，单位 mm；无效样本时仅供诊断参考。
 * @param range_status ST API 的 range status 原值，0 通常表示有效目标。
 * @param valid 只有 range status 合法且读数完成时才为 true。
 */
typedef struct
{
  /** 测距值，单位 mm；valid=false 时只作诊断参考。 */
  uint16_t distance_mm;
  /** ST API 原始范围状态码，0 通常表示有效目标。 */
  uint8_t range_status;
  /** 本次读数是否可参与避障策略。 */
  bool valid;
} TofSample;

#endif /* TOF_SENSOR_H */
