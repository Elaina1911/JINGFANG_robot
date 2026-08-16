/**
 * @file lift_test_config.h
 * @brief 独立升降杆点动测试的保守参数。
 */
#ifndef LIFT_TEST_CONFIG_H
#define LIFT_TEST_CONFIG_H

/** @brief 上电后留给操作人员准备断电和观察机构的时间，单位 ms。 */
#define LIFT_TEST_STARTUP_DELAY_MS  3000U
/** @brief 上升方向运行 32 秒，结束后双低停止且不再自动反向。 */
#define LIFT_TEST_RUN_MS           32000U

#endif /* LIFT_TEST_CONFIG_H */
