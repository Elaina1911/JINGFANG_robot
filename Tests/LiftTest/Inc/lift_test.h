/**
 * @file lift_test.h
 * @brief DRV3 升降杆 GPIO 高低电平单向测试接口。
 */
#ifndef LIFT_TEST_H
#define LIFT_TEST_H

#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief 将 PA1/PA0 配置为 GPIO 输出，并执行一次 FI 单向动作。
 *
 * 测试只运行一轮，PA1/FI 拉高、PA0/BI 保持低电平。任一步失败都会立即
 * 将 FI/BI 置零，完成后保持 coast，不会反向或周期性重复运动。
 *
 * @return 完成全部点动并安全停止返回 true，否则返回 false。
 */
bool LiftTest_RunBlocking(void);

/** @brief 无条件把 DRV3 FI/BI 拉低，使升降杆进入 coast。 */
void LiftTest_EmergencyCoast(void);

#ifdef __cplusplus
}
#endif

#endif /* LIFT_TEST_H */
