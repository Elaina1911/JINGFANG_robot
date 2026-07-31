# 电机实机点动测试

该目录提供两个完全独立的固件目标：原理图 RZ7889 和外接
L298N 模块。两者都只验证两路 PWM、方向和电机接线，不读取
编码器，也不启动 IMU、ToF 或上位机通信。L298N 驱动和板级
适配仅由 `JINGFANG_l298n_motor_test` 链接，正式 `JINGFANG_robot`
仍使用 RZ7889，不包含 L298N 代码。

## 使用前安全条件

1. 拆下轮子负载，或把底盘可靠抬高，使两个驱动轮完全离地。
2. 准备可以立即断开电机电源的开关，并确认急停链路有效。
3. 初次测试保持 `MOTOR_TEST_DUTY = 1000`（10%），不要直接提高占空比。
4. 确认 CubeMX/原理图中的 PWM 绑定：左轮使用 TIM3 CH2/CH1，
   右轮使用 TIM2 CH4/CH3。
5. L298N 高边管压降和发热均较大；先限流、架空车轮并确认模块
   额定电压/电流，不能将电机电源接入 STM32 供电脚。

## L298N 接线

L298N 目标复用现有四路 20 kHz PWM，不额外占用正式固件引脚：

| L298N | STM32H723 | 用途 |
| --- | --- | --- |
| `IN1` | `PA7 / TIM3_CH2` | 左轮正向 PWM |
| `IN2` | `PA6 / TIM3_CH1` | 左轮反向 PWM |
| `IN3` | `PA3 / TIM2_CH4` | 右轮正向 PWM |
| `IN4` | `PA2 / TIM2_CH3` | 右轮反向 PWM |
| `ENA` | `PC0` | 左桥使能，coast 时拉低 |
| `ENB` | `PC1` | 右桥使能，coast 时拉低 |
| `GND` | 板上 `GND` | 逻辑与电机电源共地 |
| `OUT1/OUT2` | 左电机 | 左轮输出 |
| `OUT3/OUT4` | 右电机 | 右轮输出 |

- **接 PC0/PC1 前必须拆掉 `ENA`/`ENB` 跳帽**，否则模块 5 V 与
  MCU 输出可能硬冲突。速度 PWM 施加在 `IN1..IN4`，ENA/ENB 只管
  桥臂使能。
- PC0/PC1 在正式板级设计中是两路 VL53L0X XSHUT。烧录 L298N 测试
  固件前必须断开这两路 ToF；前方 L1X 的 PC2 不受影响。
- `5V_EN` 是模块逻辑供电选择，不是电机使能。必须按具体模块手册
  选择板载稳压或外部 5 V，禁止板载 5 V 输出与外部 5 V 对接。
- STM32 只连逻辑输入和共地；电机电源接 L298N `Vs/+12V`，不接 MCU。
- 该方案的 coast 会先拉低 EN 再清零两路 PWM，brake 会将两输入拉高
  并保持 EN；正反转任何时刻只允许其中一路输出 PWM。
- 调速 PWM 施加在方向输入，因此 PWM 低电平期间是快衰减/制动，不是
  coast。这是为复用已有四路 PWM 的实机测试方案，不作为正式产品驱动架构。

## 单独编译

测试固件不属于正式 `JINGFANG_robot` 目标。使用独立构建目录：

```powershell
cmake -S . -B build-motor-test -G Ninja -DBUILD_MOTOR_TEST_FIRMWARE=ON
cmake --build build-motor-test `
  --target JINGFANG_motor_test JINGFANG_l298n_motor_test -j 8
```

该目标需要 `arm-none-eabi-gcc` 工具链在 `PATH` 中；如果使用工程附带的工具链，先将其 `bin` 目录加入当前 PowerShell 会话的 `PATH`，再执行上面的命令。构建目录与正式固件相互独立，关闭 `BUILD_MOTOR_TEST_FIRMWARE`（默认值）时不会生成该目标。

测试参数位于 `Tests/MotorTest/Inc/motor_test_config.h`：

```c
#define MOTOR_TEST_DUTY                    1000U
#define MOTOR_TEST_SEGMENT_MS              1000U
#define MOTOR_TEST_SETTLE_MS                500U
```

生成的固件位于：

```text
build-motor-test/Tests/MotorTest/JINGFANG_motor_test.elf
build-motor-test/Tests/MotorTest/JINGFANG_l298n_motor_test.elf
```

下载对应驱动的 ELF 后，测试固件只初始化平台、RobotState 和
MotorOutput，然后按以下顺序点动；正式 `JINGFANG_robot` 不会链接
测试代码：

```text
coast -> 左正 -> coast -> 左反 -> coast -> 右正 -> coast -> 右反 -> coast
```

每个方向段默认 1 s，段间默认 coast 500 ms；每 10 ms 刷新一次安全命令。任一 PWM 写入、RTOS 延时或状态闸门失败都会立即 coast，并锁存硬件故障。

## 观察结果

- 正方向与预期相反：只修改 `MOTOR_TEST_LEFT_DIRECTION_INVERTED` 或
  `MOTOR_TEST_RIGHT_DIRECTION_INVERTED`，不必交换定时器通道。
- 某一路不转：先检查对应定时器通道、驱动供电、ENA/ENB 或
  STBY 和电机电源，再逐步提高占空比。L298N 压降较大，10% 时
  电机不转不代表逻辑错误；先用示波器确认 PWM，再在 15% 上限内增加。
- 两个方向同时有动作或换向异常：立即断电，检查 IN1/IN2 或
  IN3/IN4 是否互斥，以及 PWM 通道是否与接线表一致。
