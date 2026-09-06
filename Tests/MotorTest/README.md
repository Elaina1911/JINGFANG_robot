# MotorTest 使用手册：RZ7889 + AB 霍尔持续诊断

> 当前主线：`JINGFANG_motor_test` = **RZ7889 + 左右 AB 霍尔 + 轮速 PID + USART3 持续诊断**。
>
> `JINGFANG_tb6612_motor_test` 只是旧硬件兼容目标，不代表当前产品主线。

这份手册按“测试人员不需要懂 PID、不需要懂 STM32 寄存器，也能照着做”的标准编写。

---

# 1. 一分钟开始测试

## 1.1 编译哪个目标

只测试当前 RZ7889 主线时，目标固定是：

```text
JINGFANG_motor_test
```

生成文件：

```text
build/Debug/Tests/MotorTest/JINGFANG_motor_test.elf
build/Debug/Tests/MotorTest/JINGFANG_motor_test.hex
```

现场烧录推荐：

```text
JINGFANG_motor_test.hex
```

不要误烧：

```text
JINGFANG_tb6612_motor_test.hex
```

## 1.2 串口怎么接

MotorTest 日志固定从 USART3 输出：

```text
STM32 PB10 = TX
STM32 PB11 = RX
921600 baud
8 data bits
1 stop bit
No parity
```

只看日志时最少接：

```text
STM32 PB10/TX -> CH340/CH343 RX
STM32 GND     -> CH340/CH343 GND
```

如果还需要 PC 发数据给 STM32，再接：

```text
CH340/CH343 TX -> STM32 PB11/RX
```

TX/RX 要交叉接，不是 TX 对 TX。

## 1.3 第一次上电前必须做

**左右驱动轮必须悬空。**

还要保证：

```text
1. 人手可以立即按 RST；
2. 人手可以立即断电；
3. 电机供电已经正确接入；
4. STM32、驱动、电机霍尔共地；
5. 串口已经打开，能完整保存日志；
6. 不要让车轮顶着地面做第一次方向确认。
```

原因：当前 MotorTest 为了方便定位，很多运行期异常只报警、不自动停机。

---

# 2. 先把 90%、45% 这两个概念分清

当前有三个不同概念：

```text
总输出上限                    90%
正常 PID 起步前馈             45%
反馈异常时固定 fallback       90%
```

对应宏：

```c
#define MOTOR_TEST_DUTY                       9000U
#define MOTOR_TEST_PID_START_DUTY              4500U
#define MOTOR_TEST_DIAGNOSTIC_FALLBACK_DUTY    9000U
```

## 2.1 MOTOR_TEST_DUTY = 9000

```text
9000 / 10000 = 90%
```

这是当前 MotorTest 的**总输出绝对上限**。

PID 最终输出不会超过：

```text
-9000 ... +9000
```

## 2.2 MOTOR_TEST_PID_START_DUTY = 4500

```text
4500 / 10000 = 45%
```

它只是**正常闭环起步前馈**。

也就是说反馈正常时，PID 不需要一启动就直接给 90%，而是从较温和的 45% 初始值开始工作。

## 2.3 MOTOR_TEST_DIAGNOSTIC_FALLBACK_DUTY = 9000

当下面这些情况发生时：

```text
霍尔反馈拿不到
反馈 valid_mask 不完整
反馈过期
反馈方向明显错误
反馈速度超过诊断阈值
PID 本周期无法更新
```

MotorTest 不退出，而是进入：

```text
mode=FALLBACK
```

此时固定请求：

```text
90% duty
```

目的不是“用 90% 做闭环控制”，而是让现场能明确判断：

```text
CTRL 已经明确请求 90%
↓
TIM2/TIM3 CCR 有没有跟着变化
↓
PA7/PA6/PA3/PA2 有没有 PWM
↓
RZ7889 FI/BI 有没有收到
↓
电机端到底有没有动作
```

这样就不会因为霍尔先有问题，导致电机驱动链也没法继续查。

---

# 3. 当前硬件定义

## 3.1 RZ7889 左右轮 PWM

```text
左轮 / DRV1
PA7 = FI = TIM3_CH2
PA6 = BI = TIM3_CH1

右轮 / DRV2
PA3 = FI = TIM2_CH4
PA2 = BI = TIM2_CH3
```

MotorTest 当前 PWM 约 5 kHz。

日志里会直接输出：

```text
FI_PA7_CH2
BI_PA6_CH1
FI_PA3_CH4
BI_PA2_CH3
```

这些不是“软件推测值”，而是直接读取 TIM2/TIM3 的实际 CCR。

## 3.2 AB 霍尔

```text
左轮：PC5 = A，PC4 = B
右轮：PC7 = A，PC6 = B
```

当前电机/减速参数：

```text
12 极对
30:1 减速比
AB 四倍频
```

所以每车轮机械圈：

```text
12 × 4 × 30 = 1440 count/rev
```

对应：

```c
#define MOTOR_TEST_ENCODER_POLE_PAIRS 12U
#define MOTOR_TEST_ENCODER_GEAR_RATIO 30U
#define MOTOR_TEST_ENCODER_COUNTS_PER_REVOLUTION \
  (MOTOR_TEST_ENCODER_POLE_PAIRS * 4U * MOTOR_TEST_ENCODER_GEAR_RATIO)
```

以后换电机或减速箱，这里必须重新确认。

---

# 4. 现场最常改：四个方向宏

配置文件：

```text
Tests/MotorTest/Inc/motor_test_config.h
```

文件里已经把这四个宏放在醒目区域。

## 4.1 电机物理方向

```c
#define MOTOR_TEST_LEFT_DIRECTION_INVERTED   true
#define MOTOR_TEST_RIGHT_DIRECTION_INVERTED  false
```

它们改变的是：

```text
RZ7889 FI / BI 的逻辑方向
```

如果命令“前进”，但某个轮物理上往后转，就改对应电机方向宏。

例如右轮物理转反：

```c
#define MOTOR_TEST_RIGHT_DIRECTION_INVERTED true
```

## 4.2 霍尔反馈方向

```c
#define MOTOR_TEST_ENCODER_LEFT_DIRECTION_INVERTED   true
#define MOTOR_TEST_ENCODER_RIGHT_DIRECTION_INVERTED  false
```

它们只改变：

```text
AB 霍尔计数和 rpm 的正负号
```

不会改变电机真实转向。

判断顺序：

```text
第一步：肉眼看轮子真实方向
第二步：再看串口 rpm 正负号
```

例如：

```text
右轮真实已经向前
Rtgt=40000
Rrpm=-15625
```

这时优先改：

```c
#define MOTOR_TEST_ENCODER_RIGHT_DIRECTION_INVERTED true
```

## 4.3 不要同时乱反两个宏

不要因为日志出现方向 WARN，就同时改：

```text
右电机方向
+
右霍尔方向
```

否则可能把真实物理方向问题掩盖掉。

---

# 5. 第一次编译

在仓库根目录执行。

先确认目录中能看到：

```text
CMakeLists.txt
CMakePresets.json
Tests/
Firmware/
Core/
```

PowerShell：

```powershell
if (Test-Path .\build\Debug) { Remove-Item -Recurse -Force .\build\Debug }
cmake --preset Debug -DBUILD_MOTOR_TEST_FIRMWARE=ON
cmake --build --preset Debug --target JINGFANG_motor_test --parallel
```

成功后烧：

```text
build/Debug/Tests/MotorTest/JINGFANG_motor_test.hex
```

---

# 6. 只改宏以后怎么重新编译

例如只改：

```c
#define MOTOR_TEST_ENCODER_RIGHT_DIRECTION_INVERTED true
```

不需要每次删除 build，直接：

```powershell
cmake --build --preset Debug --target JINGFANG_motor_test --parallel
```

然后重新烧新的 HEX。

如果 CMake 缓存状态不对，再完整清理：

```powershell
if (Test-Path .\build\Debug) { Remove-Item -Recurse -Force .\build\Debug }
cmake --preset Debug -DBUILD_MOTOR_TEST_FIRMWARE=ON
cmake --build --preset Debug --target JINGFANG_motor_test --parallel
```

---

# 7. 当前默认 RZ7889 测试行为

关键默认值：

```c
#define MOTOR_TEST_RZ7889_SKIP_LIFT 1U
#define MOTOR_TEST_TARGET_RPM_MILLI 40000
#define MOTOR_TEST_DUTY 9000U
#define MOTOR_TEST_PID_START_DUTY 4500U
#define MOTOR_TEST_DIAGNOSTIC_FALLBACK_DUTY 9000U
#define MOTOR_TEST_SEGMENT_MS 0U
#define MOTOR_TEST_SETTLE_MS 0U
```

流程：

```text
上电
→ USART3 打印固件身份和参数
→ 初始化 RobotState
→ 读取左右霍尔初始 AB
→ 尝试启动 Encoder/TIM7
→ 初始化 RZ7889 PWM
→ DRV3 保持 FI/BI 双低
→ 请求运动使能
→ 反馈正常：PID
→ 反馈异常：90% FALLBACK
→ 持续输出 STATE / ENC / CTRL / PWM / WARN
→ 人工 RST 或断电结束
```

默认：

```c
#define MOTOR_TEST_SEGMENT_MS 0U
```

表示持续运行，不按时间自动结束。

---

# 8. 哪些异常不会自动停

下面这些是运行期诊断项，只打印 `[WARN]`：

```text
feedback_unavailable
feedback_invalid_mask
feedback_stale
left_feedback_direction
right_feedback_direction
left_feedback_overspeed
right_feedback_overspeed
control_fallback
motor_output_rejected
left_possible_stall
right_possible_stall
left_persistent_stall
right_persistent_stall
motion enable rejected
Encoder_Start failed
```

看到 WARN 后不要只截这一句。

继续保存后面的：

```text
STATE
ENC
CTRL
PWM
```

至少 2~3 秒。

## 8.1 哪些情况仍然会 FATAL

只有测试程序本身已经无法可靠继续时，例如：

```text
测试参数非法
RobotState_Init 失败
MotorOutput_Init 失败
WheelSpeedController_Init 失败
RTOS osDelay 失败
升降杆组合测试本身失败（如果手动打开）
```

这些不是普通“方向反”“霍尔没边沿”的现场现象。

---

# 9. 运行日志固定看四类

正常运行期反复出现：

```text
DIAG STATE ...
ENC ...
DIAG CTRL ...
DIAG PWM ...
[WARN] ...
```

现场按这个顺序看。

## 9.1 STATE

例如：

```text
DIAG STATE t=100 state=2 allow=1 faults=0x00000000 inhibit=0x00000000 cmd_seen=1 cmd_age=0
```

重点：

```text
state=2
allow=1
```

表示软件最终运动闸门允许输出。

如果 `allow=0`，继续看 `faults`、`inhibit` 和后面的 PWM，不要先调 PID。

## 9.2 ENC

例如：

```text
ENC t=100 seq=10 L[AB=3 cnt=20 edge=20 rpm=15000 age=1 per=3 invalid=0] R[AB=2 cnt=18 edge=18 rpm=14000 age=2 per=3 invalid=0]
```

重点字段：

| 字段 | 含义 |
| --- | --- |
| `AB` | 当前 A/B 两位状态，0~3 |
| `cnt` | 累计四倍频计数 |
| `edge` | 合法边沿累计数 |
| `rpm` | milli-rpm，40000=40 rpm |
| `age` | 距最近合法边沿的毫秒数 |
| `per` | 最近边沿间隔 |
| `invalid` | 非法 AB 跳变累计数 |

轮子真实在转时：

```text
edge 应持续增长
cnt 应持续变化
```

如果轮子在转但 `edge=0`，优先查霍尔接线，不要调 PID。

## 9.3 CTRL

PID 模式：

```text
DIAG CTRL ... mode=PID ... Lduty=... Rduty=...
```

fallback：

```text
DIAG CTRL ... mode=FALLBACK ... Lduty=9000 Rduty=9000 ...
```

如果看到：

```text
mode=FALLBACK
Lduty=9000
Rduty=9000
```

说明软件已经明确要求 90% 诊断输出。

这时重点转去看 PWM。

## 9.4 PWM

例如：

```text
DIAG PWM t=100 L/TIM3[cen=1 ... FI_PA7_CH2=0 BI_PA6_CH1=9899] R/TIM2[cen=1 ... FI_PA3_CH4=9899 BI_PA2_CH3=0]
```

注意 CCR 的绝对值不是直接等于 `9000`，因为 duty 会按 ARR 换算。

如果 ARR 约 10999，90% 对应 CCR 大约是：

```text
9900 左右
```

所以：

```text
CTRL duty=9000
PWM CCR≈9900
```

是合理的。

---

# 10. MotorTest 配置宏详细说明

## 10.1 输出和目标速度

| 宏 | 当前值 | 作用 |
| --- | ---: | --- |
| `MOTOR_TEST_DUTY` | `9000U` | 总输出绝对上限，90% |
| `MOTOR_TEST_TARGET_RPM_MILLI` | `40000` | 目标 40 rpm |
| `MOTOR_TEST_PID_START_DUTY` | `4500U` | 正常 PID 起步前馈 45% |
| `MOTOR_TEST_DIAGNOSTIC_FALLBACK_DUTY` | `9000U` | 异常时固定诊断输出 90% |

不要把 `PID_START_DUTY` 当成总上限。

## 10.2 PID 参数

```c
#define MOTOR_TEST_PID_KP 500
#define MOTOR_TEST_PID_KI 10
#define MOTOR_TEST_PID_KD 0
```

测试人员第一次不要改这三个值。

先看：

```text
CTRL duty 是否非 0
PWM CCR 是否非 0
```

如果这两级已经都有输出，电机仍不转，优先查硬件后级。

## 10.3 反馈新鲜度

```c
#define MOTOR_TEST_PID_FEEDBACK_TIMEOUT_MS 100U
```

超过 100 ms 后，闭环认为反馈太旧。

当前行为：

```text
WARN
→ FALLBACK 90%
→ 继续测试
```

## 10.4 方向诊断阈值

```c
#define MOTOR_TEST_PID_DIRECTION_CHECK_RPM_MILLI 5000
```

即 5 rpm。

速度绝对值超过约 5 rpm 后才判断方向，避免接近零速时乱报。

## 10.5 超速诊断阈值

```c
#define MOTOR_TEST_PID_OVERSPEED_RPM_MILLI 100000
```

即 100 rpm。

当前它是**诊断阈值**，不是自动停机阈值。

## 10.6 疑似堵转诊断

```c
#define MOTOR_TEST_PID_STALL_DIAGNOSTIC_ENABLED 1
#define MOTOR_TEST_PID_STALL_TIMEOUT_MS 1000U
#define MOTOR_TEST_PID_STALL_DUTY_THRESHOLD 6000U
```

逻辑：

```text
|duty| >= 60%
且
|rpm| < 5 rpm
→ possible_stall

持续 1 秒
→ persistent_stall
```

仍然只报警，不自动停机。

## 10.7 编码器参数

```c
#define MOTOR_TEST_ENCODER_GEAR_RATIO 30U
#define MOTOR_TEST_ENCODER_POLE_PAIRS 12U
#define MOTOR_TEST_ENCODER_STOP_TIMEOUT_MS 1000U
#define MOTOR_TEST_ENCODER_WINDOW_MIN_COUNTS 2U
```

不要为了让 rpm “看起来正常”随便改减速比或极对数。

---

# 11. 最常见的现场判断

## 情况 A：CTRL=9000，PWM CCR 也接近 90%，电机不转

说明软件已经做到很后面了。

继续测：

```text
PA7 / PA6
PA3 / PA2
```

如果 MCU 引脚有 PWM，再往：

```text
RZ7889 FI/BI
驱动供电
电机电源
RZ7889 输出端
电机线
```

查。

## 情况 B：电机转了，但 ENC edge=0

优先查霍尔：

```text
左：PC5/PC4
右：PC7/PC6
霍尔供电
共地
A/B 线序
```

## 情况 C：电机真实方向正确，但 rpm 是负数

改对应：

```text
MOTOR_TEST_ENCODER_*_DIRECTION_INVERTED
```

## 情况 D：电机真实就转反了

改对应：

```text
MOTOR_TEST_*_DIRECTION_INVERTED
```

## 情况 E：串口完全没字

先查：

```text
是否烧对 HEX
PB10 -> CH340 RX
是否共地
921600 8N1
```

不要从电机开始查。

---

# 12. 现场反馈给研发时必须发什么

不要只发一句：

```text
电机不转
```

也不要只截最后一条 WARN。

请提供：

```text
1. 从 [JINGFANG MotorTest boot] 开始的完整启动日志；
2. 连续至少 2~3 秒 STATE/ENC/CTRL/PWM/WARN；
3. 左右轮实际有没有转；
4. 实际转向是前还是后；
5. 如果 CTRL/PWM 都有输出，示波器测 PA7/PA6/PA3/PA2 的结果。
```

有这些信息后，通常可以直接判断问题处于：

```text
状态机
霍尔
PID/fallback
PWM
GPIO AF
RZ7889
电源
电机
```

哪一级，而不是靠改参数猜。

更详细的逐行日志解释见：

```text
Tests/MotorTest/DIAGNOSIS.md
```
