# 电机实机点动测试

> [!IMPORTANT]
> 测试入口、通用编译方法、串口命令和当前默认参数统一见
> [《实机测试与编译手册》](实机测试与编译手册.md)。本文只保留电机专项原理和
> 历史兼容说明；若两者不一致，以统一手册和
> `Tests/MotorTest/Inc/motor_test_config.h` 为准。

该目录提供两个完全独立的固件目标：原理图 RZ7889 和外接 TB6612 模块。
RZ7889 默认目标使用两路 AB 相霍尔编码器和轮速 PID，TB6612 目标也保留 AB
编码器诊断。两个目标都不启动 IMU、ToF 或上位机协议业务。
诊断文本通过 USART3 PB10/PB11 输出。TB6612 驱动和板级适配仅由
`JINGFANG_tb6612_motor_test`
链接，正式 `JINGFANG_robot` 不包含测试代码。

## RZ7889 底盘持续 PID 前进测试

当前 `JINGFANG_motor_test` 默认启用
`MOTOR_TEST_RZ7889_SKIP_LIFT=1`：不启动升降杆，DRV3 的 PA1/PA0 保持
双低；两路 AB 相霍尔编码器提供轮速反馈，左右轮以 40 rpm 目标持续执行增量式 PID，
直到串口停止命令、复位或断电。当前总输出上限为 90%，正常闭环起步前馈为 45%。

将该宏改为 0，并将 `MOTOR_TEST_SEGMENT_MS` 改为 7000 后，恢复下面
保留的组合测试流程。

## RZ7889 升降杆与底盘组合测试（备用）

`JINGFANG_motor_test` 当前用于完整机械动作验证，序列固定为：

```text
上电双低等待 3 s
-> DRV3 上升 32 s（PA1/FI=1，PA0/BI=0）
-> DRV3 双低停止
-> 两轮以 40 rpm 目标进入 AB 霍尔轮速 PID
-> 直行 7 s
-> 双轮和 DRV3 全部停止且不重复
```

升降杆自带行程端点保护，但软件仍保证 FI/BI 不会同时为高。底盘总输出上限
为 90%。霍尔反馈超时、方向、超速和堵转状态会进入串口诊断；为便于没有完整
负载和反馈的台架排查，当前测试目标不会因这些诊断项自动停止电机。该策略仅限
独立测试固件，正式固件仍保留安全闸门。

当前电机测试目标使用 AB 霍尔反馈：左轮 A/B 为 PD12/PD13，右轮 A/B 为
PC6/PC7。MT6701 的 SPI1/SPI2 接线只用于独立磁编码器测试和正式固件的可选
反馈源，不是本电机测试目标的默认反馈。
测试串口使用 USART3：PB10/TX 接串口模块 RX，PB11/RX 接串口模块 TX，
921600-8-N-1。首次运行必须架空车轮；若日志报告反馈方向错误，只调整
`MOTOR_TEST_ENCODER_*_DIRECTION_INVERTED`，不要绕过方向保护。

## 使用前安全条件

1. 拆下轮子负载，或把底盘可靠抬高，使两个驱动轮完全离地。
2. 准备可以立即断开电机电源的开关，并确认急停链路有效。
3. RZ7889 组合目标的总输出上限为 90%，TB6612 目标为 50%；烧录前必须
   架空车轮，并准备随时切断电机电源。
4. TB6612 的 `STBY` 默认外部接 5 V。必须与 STM32 共地，并确认模块的逻辑
   输入高电平阈值能够识别 STM32 的 3.3 V；若模块 VCC=5 V 且 VIH 不兼容，
   需要电平转换，不能直接强行连接。
5. 电机电源接 TB6612 的 VM，不能接入 STM32 3.3 V/5 V 供电脚；逻辑电源按
   模块手册连接，并在首次测试时限制电流。

## TB6612 接线

测试固件使用两个已有定时器 PWM 输出作为 PWMA/PWMB，并把四个方向输入
配置为独立 GPIO。STBY 不占用 MCU 引脚，外部固定为高电平。

| TB6612      | STM32H723          | 用途                 |
| ----------- | ------------------ | -------------------- |
| `PWMA`    | `PA7 / TIM3_CH2` | 左轮速度 PWM         |
| `AIN1`    | `PA6`            | 左轮方向输入 1       |
| `AIN2`    | `PA0`            | 左轮方向输入 2       |
| `PWMB`    | `PA3 / TIM2_CH4` | 右轮速度 PWM         |
| `BIN1`    | `PA2`            | 右轮方向输入 1       |
| `BIN2`    | `PA1`            | 右轮方向输入 2       |
| `STBY`    | 外部`5 V`        | 默认使能，不连接 MCU |
| `GND`     | 板上`GND`        | 逻辑与电机电源共地   |
| `AO1/AO2` | 左电机             | 左轮输出             |
| `BO1/BO2` | 右电机             | 右轮输出             |

注意：独立测试固件启动后会把 `PA6/PA2`（CubeMX 原先的 PWM 复用脚）和
`PA0/PA1` 重新配置为方向 GPIO；`PD12/PD13` 必须保留给左轮 AB 编码器。
这些改动只影响测试固件，不会修改正式固件的 CubeMX 配置。

## AB 编码器接线

RZ7889 和 TB6612 测试目标都使用以下 AB 输入；测试固件会启动 TIM4/TIM8
硬件编码器模式并进行四倍频计数：

| 编码器信号 | STM32H723          | 用途                  |
| ---------- | ------------------ | --------------------- |
| 左轮 A     | `PD12`           | `DRV1_A`            |
| 左轮 B     | `PD13`           | `DRV1_B`            |
| 右轮 A     | `PC6`            | `DRV2_A`            |
| 右轮 B     | `PC7`            | `DRV2_B`            |
| 编码器 VCC | 传感器额定逻辑电源 | 不能超过 MCU 输入耐压 |
| 编码器 GND | STM32`GND`       | 必须共地              |

霍尔位于电机轴时，12 极对按四倍频并计入 30:1 减速比，车轮侧为
1440 count/rev。USART3 每 100 ms 输出一行，例如：

```text
ENC t=1234 Lcnt=52 Lrpm_milli=12000 Rcnt=51 Rrpm_milli=11800 invalid=0/0
```

其中 `Lrpm_milli/Rrpm_milli` 的单位是 1/1000 wheel-rpm，`invalid` 是两路
AB 非法跳变累计计数。手动转轮时应观察计数方向、每车轮一圈约 1440 个
计数以及左右转速符号是否符合实际；若霍尔实际位于减速器后，则不能乘减速比。

TB6612 逻辑如下：

- 正向：`IN1/IN2 = 1/0`，PWM 占空比为正值绝对值；
- 反向：`IN1/IN2 = 0/1`，PWM 占空比为正值绝对值；
- 滑行：PWM=0，方向输入清零；
- 刹车：PWM=100%，方向输入=1/1。

换向时软件先清零 PWM，再改变方向 GPIO，最后恢复 PWM，避免换向瞬间产生
重叠驱动。`STBY` 若没有稳定高电平，两个通道都会保持高阻，软件输出不会
表现为电机转动。

## 单独编译

测试固件不属于正式 `JINGFANG_robot` 目标。使用独立构建目录：

```powershell
cmake -S . -B build-motor-test -G Ninja -DBUILD_MOTOR_TEST_FIRMWARE=ON
cmake --build build-motor-test `
  --target JINGFANG_motor_test JINGFANG_tb6612_motor_test -j 8
```

该目标需要 `arm-none-eabi-gcc` 工具链在 `PATH` 中；如果使用工程附带的工具链，
先将其 `bin` 目录加入当前 PowerShell 会话的 `PATH`。构建目录与正式固件相互
独立，关闭 `BUILD_MOTOR_TEST_FIRMWARE`（默认值）时不会生成这些目标。

测试参数位于 `Tests/MotorTest/Inc/motor_test_config.h`：

```c
#define MOTOR_TEST_DUTY                    9000U
#define MOTOR_TEST_TARGET_RPM_MILLI       40000
#define MOTOR_TEST_SEGMENT_MS              7000U
#define MOTOR_TEST_SETTLE_MS                  0U
```

生成的固件位于：

```text
build-motor-test/Tests/MotorTest/JINGFANG_motor_test.elf
build-motor-test/Tests/MotorTest/JINGFANG_motor_test.hex
build-motor-test/Tests/MotorTest/JINGFANG_tb6612_motor_test.elf
build-motor-test/Tests/MotorTest/JINGFANG_tb6612_motor_test.hex
```

HEX 会在对应 ELF 链接完成后由 `arm-none-eabi-objcopy` 自动生成。

下载 TB6612 固件后，测试顺序为：

```text
滑行 -> 前进 -> 滑行 -> 后退 -> 滑行
     -> 左转 -> 滑行 -> 右转 -> 滑行
```

每个动作段默认 1 s，启动前及各动作之间默认停止 2.5 s；每 10 ms 刷新一次
安全命令和编码器测速。任一 PWM 写入、RTOS 延时或状态闸门失败都会立即清零
PWM 和方向输入，并锁存硬件故障。完整测试约 14 s，结束后保持停止。

## 观察结果

- 正方向与预期相反：只修改 `MOTOR_TEST_LEFT_DIRECTION_INVERTED` 或
  `MOTOR_TEST_RIGHT_DIRECTION_INVERTED`，不必交换定时器通道。
- 某一路不转：先检查 `STBY=5 V`、逻辑/电机共地、VM 电源、电流限流和对应
  PWM 波形，再检查 AIN/BIN 接线。不要直接提高占空比掩盖供电或阈值问题。
- 方向异常或换向有冲击：立即断电，检查每路 AIN/BIN 是否接到同一电机通道，
  并确认 PWM 没有误接到方向脚。
- 若 STM32 3.3 V 不能满足 TB6612 的 VIH，需要增加电平转换；STBY 接 5 V
  不等于所有 MCU 逻辑输入都自动兼容 3.3 V。

## 验证清单

| 项目                         | 状态         | 说明                                                                          |
| ---------------------------- | ------------ | ----------------------------------------------------------------------------- |
| TB6612 纯 C 状态转换主机测试 | 完成         | 覆盖正反转、方向反相、滑行、刹车和越界拒绝                                    |
| TB6612 独立实机测试固件      | 已编译待实板 | PWMA/PWMB=PA7/PA3，AIN/BIN=PA6/PA0/PA2/PA1；AB=PD12/PD13/PC6/PC7；STBY 外部 5 V |
| RZ7889 底盘测试固件          | 已编译待新板 | 默认跳过升降杆，以 AB 霍尔反馈执行 40 rpm 持续 PID 直行                      |
