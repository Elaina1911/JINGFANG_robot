/**
 * @file app.h
 * @brief 独立电机测试固件的应用入口。
 */
#ifndef MOTOR_TEST_APP_H
#define MOTOR_TEST_APP_H

#ifdef __cplusplus
extern "C" {
#endif

/** @brief 初始化平台、AB 编码器和 PWM 后运行底盘动作点动测试。 */
void App_Run(void *argument);

#ifdef __cplusplus
}
#endif

#endif /* MOTOR_TEST_APP_H */
