# 电机实机点动测试

该例程只验证两路 PWM、RZ7889 FI/BI 方向和电机接线，不读取编码器，也不启动 IMU、ToF 或上位机通信。

## 使用前安全条件

1. 拆下轮子负载，或把底盘可靠抬高，使两个驱动轮完全离地。
2. 准备可以立即断开电机电源的开关，并确认急停链路有效。
3. 初次测试保持 `MOTOR_TEST_DUTY = 1000`（10%），不要直接提高占空比。
4. 确认 CubeMX/原理图中的 PWM 绑定：左轮 DRV1 使用 TIM3 CH2/CH1，右轮 DRV2 使用 TIM2 CH4/CH3。

## 单独编译

测试固件不属于正式 `JINGFANG_robot` 目标。使用独立构建目录：

```powershell
cmake -S . -B build-motor-test -G Ninja -DBUILD_MOTOR_TEST_FIRMWARE=ON
cmake --build build-motor-test --target JINGFANG_motor_test -j 8
```

该目标需要 `arm-none-eabi-gcc` 工具链在 `PATH` 中；如果使用工程附带的工具链，先将其 `bin` 目录加入当前 PowerShell 会话的 `PATH`，再执行上面的命令。构建目录与正式固件相互独立，关闭 `BUILD_MOTOR_TEST_FIRMWARE`（默认值）时不会生成该目标。

测试参数位于 `Tests/MotorTest/Inc/motor_test_config.h`：

```c
#define MOTOR_TEST_DUTY                    1000U
#define MOTOR_TEST_SEGMENT_MS              1000U
#define MOTOR_TEST_SETTLE_MS                500U
```

重新编译并下载 `JINGFANG_motor_test` 后，测试固件只初始化平台、RobotState
和 MotorOutput，然后按以下顺序点动；正式 `JINGFANG_robot` 不会链接测试代码：

```text
coast -> 左正 -> coast -> 左反 -> coast -> 右正 -> coast -> 右反 -> coast
```

每个方向段默认 1 s，段间默认 coast 500 ms；每 10 ms 刷新一次安全命令。任一 PWM 写入、RTOS 延时或状态闸门失败都会立即 coast，并锁存硬件故障。

## 观察结果

- 正方向与预期相反：只修改 `MOTOR_TEST_LEFT_DIRECTION_INVERTED` 或 `MOTOR_TEST_RIGHT_DIRECTION_INVERTED`，不要交换 RZ7889 的 FI/BI 逻辑。
- 某一路不转：先检查对应定时器通道、RZ7889 供电、STBY/使能脚和电机电源，再提高占空比。
- 两个方向同时有动作或换向异常：立即断电，检查 FI/BI 是否互斥以及 PWM 通道是否与原理图一致。
