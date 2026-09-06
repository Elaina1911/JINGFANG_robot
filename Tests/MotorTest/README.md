# MotorTest：RZ7889 + AB 霍尔闭环主线测试

> 当前 `main` 的 MotorTest **以 RZ7889 为主线**。默认目标是 `JINGFANG_motor_test`，反馈源是左右两路 **AB 相霍尔编码器**，执行轮速 PID 闭环。
>
> `JINGFANG_tb6612_motor_test` 仅保留为独立兼容/历史硬件测试目标，不代表当前产品主线，也不要拿它判断当前 RZ7889 底盘行为。

## 1. 当前主线到底是什么

当前默认组合固定为：

```text
RZ7889 电机驱动
    +
左右 AB 相霍尔编码器
    +
轮速 PID 闭环
    +
40 rpm 双轮持续前进测试
```

对应目标：

```text
JINGFANG_motor_test
```

当前 RZ7889 目标 **不使用 MT6701 做闭环反馈**。构建目标链接的是 `Encoder` / `quadrature_decoder` / `wheel_speed_estimator`，不链接 MT6701 驱动。

## 2. 当前默认测试行为

`Tests/MotorTest/Inc/motor_test_config.h` 当前默认：

```c
#define MOTOR_TEST_RZ7889_SKIP_LIFT 1U
#define MOTOR_TEST_TARGET_RPM_MILLI 40000
#define MOTOR_TEST_DUTY             7000U
#define MOTOR_TEST_SEGMENT_MS       0U
```

含义：

1. 跳过升降杆动作，DRV3 保持双低；
2. 左右轮目标速度均为 40 rpm；
3. 使用 AB 霍尔反馈做增量式 PID；
4. PID 输出最大限制为 70%；
5. `MOTOR_TEST_SEGMENT_MS = 0` 表示持续运行；
6. 直到复位、断电或方向/超速/反馈超时/堵转等保护触发才停止。

## 3. RZ7889 主线硬件资源

### 电机驱动

```text
左轮 RZ7889：PA7 = DRV1_FI，PA6 = DRV1_BI
右轮 RZ7889：PA3 = DRV2_FI，PA2 = DRV2_BI
PWM：5 kHz
```

当前方向配置：

```text
左电机方向反相：true
右电机方向反相：false
```

### AB 霍尔反馈

```text
左轮：PC5 = A，PC4 = B
右轮：PC7 = A，PC6 = B
```

当前测试标定：

```text
12 极对
30:1 减速比
四倍频计数
12 × 4 × 30 = 1440 count / 车轮机械圈
```

当前编码器方向：

```text
左编码器方向反相：true
右编码器方向反相：false
```

电机方向和编码器反馈符号必须匹配。不要通过关闭方向保护来掩盖接线或方向配置错误。

## 4. 编译 RZ7889 主线 MotorTest

建议先清理旧构建目录：

```powershell
if (Test-Path .\build\Debug) { Remove-Item -Recurse -Force .\build\Debug }
```

然后：

```powershell
cmake --preset Debug -DBUILD_MOTOR_TEST_FIRMWARE=ON
cmake --build --preset Debug --target JINGFANG_motor_test --parallel
```

输出通常位于：

```text
build/Debug/Tests/MotorTest/JINGFANG_motor_test.elf
build/Debug/Tests/MotorTest/JINGFANG_motor_test.hex
```

现场测试优先烧：

```text
JINGFANG_motor_test.hex
```

## 5. 上电前必须确认

必须做到：

- 左右轮悬空；
- RZ7889 电机动力电源已正确连接；
- 两路 AB 霍尔编码器均已连接；
- PC5/PC4、PC7/PC6 接线正确；
- 准备可以立即断开电机动力电源；
- 不要把 `JINGFANG_tb6612_motor_test` 当成当前产品测试固件。

如果霍尔没有反馈、高输出持续无转速、反馈方向错误或速度超过保护阈值，测试会停止输出。

## 6. 升降杆组合流程只是备用

当前默认：

```c
MOTOR_TEST_RZ7889_SKIP_LIFT = 1U
```

所以 **MotorTest 主线只测 RZ7889 底盘 + AB 霍尔闭环，不先运行升降杆**。

只有明确需要恢复旧的组合机械测试时，才修改：

```c
#define MOTOR_TEST_RZ7889_SKIP_LIFT 0U
#define MOTOR_TEST_SEGMENT_MS       7000U
```

此时流程变成：

```text
DRV3 上升 32 s
→ DRV3 双低
→ RZ7889 + AB 霍尔 PID 直行 7 s
→ 停止
```

这不是当前默认主线。

## 7. TB6612 的定位

仓库仍保留：

```text
JINGFANG_tb6612_motor_test
```

它只用于 TB6612 独立硬件验证，属于兼容/历史测试入口。

当前产品和当前 `JINGFANG_motor_test` 的判断基线统一为：

```text
RZ7889 为驱动主线
AB 霍尔为当前 MotorTest 闭环反馈
```
