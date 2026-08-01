# 电机实机点动测试

该目录提供两个完全独立的固件目标：原理图 RZ7889 和外接
L298N 模块。两者都只验证两路 PWM、方向和电机接线，不读取
编码器，也不启动 IMU、ToF 或上位机通信。L298N 驱动和板级
适配仅由 `JINGFANG_l298n_motor_test` 链接，正式 `JINGFANG_robot`
仍使用 RZ7889，不包含 L298N 代码。

## 使用前安全条件

1. 拆下轮子负载，或把底盘可靠抬高，使两个驱动轮完全离地。
2. 准备可以立即断开电机电源的开关，并确认急停链路有效。
3. 当前联调配置为 `MOTOR_TEST_DUTY = 5000`（50%）；烧录前必须架空车轮，
   并准备随时切断 L298N 电机电源。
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
| `ENA` | 保留跳帽 | 左桥始终使能，不连接 STM32 |
| `ENB` | 保留跳帽 | 右桥始终使能，不连接 STM32 |
| `GND` | 板上 `GND` | 逻辑与电机电源共地 |
| `OUT1/OUT2` | 左电机 | 左轮输出 |
| `OUT3/OUT4` | 右电机 | 右轮输出 |

- **保留 `ENA`/`ENB` 跳帽，不要把这两个端子再接到 STM32**。速度 PWM
  直接施加在 `IN1..IN4`，只需要四根控制线和一根共地线。
- PC0/PC1 不再被测试固件占用，两路 VL53L0X XSHUT 不与 L298N 冲突；
  但电机测试固件本身不会启动 ToF 服务。
- `5V_EN` 是模块逻辑供电选择，不是电机使能。必须按具体模块手册
  选择板载稳压或外部 5 V，禁止板载 5 V 输出与外部 5 V 对接。
- STM32 只连逻辑输入和共地；电机电源接 L298N `Vs/+12V`，不接 MCU。
- EN 被跳帽固定为高，软件不能实现真正的 coast。所有 coast/安全停止
  请求都会把该电机的两个方向输入同时拉低，表现为快速停止；brake 请求
  则把两输入同时拉高。正反转任何时刻只允许其中一路输出 PWM。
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
#define MOTOR_TEST_DUTY                    5000U
#define MOTOR_TEST_SEGMENT_MS              1000U
#define MOTOR_TEST_SETTLE_MS               2500U
```

生成的固件位于：

```text
build-motor-test/Tests/MotorTest/JINGFANG_motor_test.elf
build-motor-test/Tests/MotorTest/JINGFANG_motor_test.hex
build-motor-test/Tests/MotorTest/JINGFANG_l298n_motor_test.elf
build-motor-test/Tests/MotorTest/JINGFANG_l298n_motor_test.hex
```

HEX 会在对应 ELF 链接完成后由 `arm-none-eabi-objcopy` 自动生成，
不需要再执行单独的格式转换命令。

下载对应驱动的 ELF 后，测试固件只初始化平台、RobotState 和
MotorOutput，然后按以下顺序点动；正式 `JINGFANG_robot` 不会链接
测试代码：

```text
双输入低 -> 左正 -> 双输入低 -> 左反 -> 双输入低
         -> 右正 -> 双输入低 -> 右反 -> 双输入低
```

每个方向段默认 1 s，启动前及各方向之间默认双输入低 2.5 s；每 10 ms 刷新一次安全命令。任一 PWM 写入、RTOS 延时或状态闸门失败都会立即清零四个方向输入，并锁存硬件故障。完整测试约 14 s，结束后保持停止。

## 观察结果

- 正方向与预期相反：只修改 `MOTOR_TEST_LEFT_DIRECTION_INVERTED` 或
  `MOTOR_TEST_RIGHT_DIRECTION_INVERTED`，不必交换定时器通道。
- 某一路不转：先检查对应定时器通道、驱动供电、ENA/ENB 或
  STBY 和电机电源。当前 50% 配置下仍不转时不要继续提高占空比，
  应先用示波器确认 PWM，并检查 L298N 压降、供电限流和电机接线。
- 两个方向同时有动作或换向异常：立即断电，检查 IN1/IN2 或
  IN3/IN4 是否互斥，以及 PWM 通道是否与接线表一致。
