/**
 * @file app.h
 * @brief 独立升降杆实机测试固件的应用入口。
 */
#ifndef LIFT_TEST_APP_H
#define LIFT_TEST_APP_H

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief 初始化 DRV3 并执行一次 32 秒 FI 上升运行测试。
 * @param argument CMSIS-RTOS2 任务参数，本测试不使用。
 */
void App_Run(void *argument);

#ifdef __cplusplus
}
#endif

#endif /* LIFT_TEST_APP_H */
