/**
 * @file app.h
 * @brief 独立传感器实机测试固件入口。
 */
#ifndef HARDWARE_TEST_APP_H
#define HARDWARE_TEST_APP_H

#ifdef __cplusplus
extern "C" {
#endif

/** @brief 初始化平台与指定传感器测试，并持续输出诊断快照。 */
void App_Run(void *argument);

#ifdef __cplusplus
}
#endif

#endif /* HARDWARE_TEST_APP_H */
