# MotorTest 现场诊断手册：电机不转时逐级排查

当前主线：

```text
JINGFANG_motor_test
= RZ7889 + AB 霍尔 + 轮速 PID + USART3 持续诊断
```

这份文档不是给控制算法开发看的，而是给现场测试人员用的。

目标只有一个：

```text
不要瞎调参数，先根据日志确认问题卡在哪一级。
```

---

# 1. 最重要：现在普通运行异常不会自动停

下面这些运行期问题只打印 `[WARN]`：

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

它们都不会因为“发现异常”就自动退出 MotorTest。

所以看到 WARN 后：

```text
不要马上断定是哪一个器件坏了
不要只截 WARN 一行
继续看 STATE / ENC / CTRL / PWM
```

默认：

```c
#define MOTOR_TEST_SEGMENT_MS 0U
```

表示持续运行，直到人工 RST 或断电。

因此第一次测试必须让轮子悬空。

---

# 2. 90%、45% 到底分别是什么

当前配置：

```c
#define MOTOR_TEST_DUTY                       9000U
#define MOTOR_TEST_PID_START_DUTY              4500U
#define MOTOR_TEST_DIAGNOSTIC_FALLBACK_DUTY    9000U
```

解释：

```text
MOTOR_TEST_DUTY
= 总输出上限
= 90%

MOTOR_TEST_PID_START_DUTY
= 反馈正常时 PID 起步初始值
= 45%

MOTOR_TEST_DIAGNOSTIC_FALLBACK_DUTY
= 反馈异常时固定诊断输出
= 90%
```

为什么 PID 起步不直接 90%？

因为反馈正常时没有必要一上来就猛推，45% 只是比较温和的闭环起步点。

为什么 fallback 给 90%？

因为 fallback 的目的不是做精确控制，而是明确回答：

```text
软件已经明确要求很高输出以后，
PWM/RZ7889/电机后级到底有没有动作？
```

---

# 3. 串口接线

固定：

```text
USART3
PB10 = TX
PB11 = RX
921600
8N1
```

只看日志：

```text
PB10/TX -> CH340/CH343 RX
GND     -> CH340/CH343 GND
```

如果上电完全没字，先查串口，不要查电机。

---

# 4. 完整诊断链

从软件目标到真实电机和反馈：

```text
目标速度 40 rpm
        ↓
WheelSpeedController 或 90% fallback
        ↓
RobotState
        ↓
MotorOutput
        ↓
MotorBoard / RZ7889 驱动接口
        ↓
TIM3 / TIM2
        ↓
PA7 / PA6 / PA3 / PA2
        ↓
RZ7889 FI / BI
        ↓
RZ7889 功率级
        ↓
电机
        ↓
AB 霍尔
        ↓
PC5 / PC4 / PC7 / PC6
        ↓
Encoder cnt / edge / rpm
```

现场就按这个顺序查。

---

# 5. 启动日志怎么读

第一行：

```text
[JINGFANG MotorTest boot]
```

说明：

```text
STM32 已经进入 MotorTest
USART3 TX 基本正常
```

接下来：

```text
MODE RZ7889 + AB Hall closed-loop diagnostic, target=40000 milli-rpm, limit=9000/10000, pid_start=4500/10000, fallback=9000/10000
```

测试人员只需要看：

```text
target=40000  -> 40 rpm
limit=9000    -> 总上限 90%
pid_start=4500-> 正常 PID 起步 45%
fallback=9000 -> 反馈异常时 90%
```

如果这行不是 RZ7889，说明可能烧错固件。

---

# 6. 霍尔初始状态怎么读

启动时会先打印：

```text
[STEP] Hall GPIO before start L_AB=... R_AB=...
```

AB 数字含义：

```text
0 = 00
1 = 01
2 = 10
3 = 11
```

单独出现 `AB=3` 或 `AB=2` 都不能说明坏了。

真正重要的是轮子转动以后：

```text
AB 会不会变化
edge 会不会增长
cnt 会不会变化
```

---

# 7. Encoder_Start 失败怎么办

如果看到：

```text
[WARN] Encoder_Start failed ...
[WARN] continue without closed-loop feedback; 90% fallback diagnostic will run
```

程序不会停。

后面会进入：

```text
mode=FALLBACK
Lduty=9000
Rduty=9000
```

这个时候先不要修 PID。

直接看 PWM：

```text
TIM2/TIM3 有没有输出
```

这样即使霍尔坏了，也能先确认电机驱动链是否正常。

---

# 8. STATE：最终运动闸门

示例：

```text
DIAG STATE t=100 state=2 allow=1 faults=0x00000000 inhibit=0x00000000 cmd_seen=1 cmd_age=0
```

主要字段：

| 字段 | 正常 | 含义 |
| --- | --- | --- |
| `state` | `2` | ACTIVE |
| `allow` | `1` | MotorOutput 允许输出 |
| `faults` | `0` | 没有故障位 |
| `inhibit` | `0` | 没有运动禁止位 |
| `cmd_seen` | `1` | 测试循环已经刷新命令 |
| `cmd_age` | 很小 | 命令没有超时 |

## 8.1 allow=1

继续看 CTRL/PWM。

## 8.2 allow=0

说明即使 CTRL 有 duty，MotorOutput 也可能拒绝。

当前程序不会因此退出，而是会同时输出：

```text
[WARN] motor_output_rejected
```

继续看 PWM 是否为 0，以及 `faults/inhibit/state`。

---

# 9. ENC：编码器值逐项解释

示例：

```text
ENC t=100 seq=10 L[AB=3 cnt=20 edge=20 rpm=15000 age=1 per=3 invalid=0] R[AB=2 cnt=-6 edge=6 rpm=-15625 age=0 per=2 invalid=0]
```

## 9.1 AB

当前 A/B 两个 GPIO 状态。

正常正交变化通常类似：

```text
00 -> 01 -> 11 -> 10 -> 00
```

反向则顺序相反。

如果轮子真实在转但 AB 永远不变：

```text
优先查霍尔供电/接线/GPIO
```

## 9.2 cnt

累计四倍频计数。

轮子持续转时必须持续变化。

## 9.3 edge

合法 AB 边沿数量。

这是现场判断霍尔有没有真正工作的关键值。

轮子真实在转时：

```text
edge 应持续增长
```

如果轮子转但 `edge=0`：

```text
左：PC5=A，PC4=B
右：PC7=A，PC6=B
```

查霍尔供电、共地、线序和电平。

## 9.4 rpm

单位 milli-rpm：

```text
40000  = 40 rpm
-15625 = -15.625 rpm
```

负号表示当前软件解释的方向是负。

## 9.5 age

距离最近合法边沿的时间，单位 ms。

如果从来没有边沿：

```text
4294967295
```

这表示 `UINT32_MAX`，也就是“从启动到现在还没见过合法边沿”。

## 9.6 per

最近两个合法边沿的间隔，单位 ms。

## 9.7 invalid

非法 AB 跳变次数。

如果持续快速增加：

```text
可能有毛刺
可能线接触不好
可能 A/B 采样丢了中间状态
```

---

# 10. CTRL：软件最终请求多少 duty

## 10.1 正常 PID

```text
DIAG CTRL ... mode=PID ... Lduty=... Rduty=... feedback_ok=1
```

说明反馈可用，WheelSpeedController 正常工作。

## 10.2 FALLBACK

```text
DIAG CTRL ... mode=FALLBACK ... Lduty=9000 Rduty=9000 feedback_ok=0
```

说明：

```text
闭环当前不可信
但 MotorTest 没停
软件改为固定 90% 诊断输出
```

这时不用再纠结 PID 参数，继续看 PWM。

## 10.3 duty 正负号

有符号 duty：

```text
+9000
-9000
```

正负只是逻辑方向。

由于左轮当前软件方向反相，逻辑正转时可能是 BI 有 PWM、FI 为 0。

---

# 11. PWM：TIM2/TIM3 到底有没有输出

绑定：

```text
左轮
PA7 = FI = TIM3_CH2
PA6 = BI = TIM3_CH1

右轮
PA3 = FI = TIM2_CH4
PA2 = BI = TIM2_CH3
```

示例：

```text
DIAG PWM t=100 L/TIM3[cen=1 ccer=0x... arr=10999 FI_PA7_CH2=0 BI_PA6_CH1=9899] R/TIM2[cen=1 ccer=0x... arr=10999 FI_PA3_CH4=9899 BI_PA2_CH3=0]
```

## 11.1 cen=1

定时器正在运行。

## 11.2 arr=10999

当前 PWM 周期计数上限。

## 11.3 90% 为什么 CCR 不是 9000

CTRL 的 `duty=9000` 是万分比单位。

换算：

```text
CCR ≈ (ARR + 1) × 0.9
```

如果：

```text
ARR=10999
```

那么：

```text
CCR≈9900
```

所以：

```text
CTRL duty=9000
PWM CCR≈9900
```

是正常的。

---

# 12. 方向怎么改

## 12.1 轮子真实物理方向错

改电机方向：

```c
#define MOTOR_TEST_LEFT_DIRECTION_INVERTED   true
#define MOTOR_TEST_RIGHT_DIRECTION_INVERTED  false
```

例如右轮真实往后：

```c
#define MOTOR_TEST_RIGHT_DIRECTION_INVERTED true
```

## 12.2 轮子真实方向正确，但 rpm 是负数

改霍尔方向：

```c
#define MOTOR_TEST_ENCODER_LEFT_DIRECTION_INVERTED   true
#define MOTOR_TEST_ENCODER_RIGHT_DIRECTION_INVERTED  false
```

例如右轮真实已经向前，但：

```text
Rtgt=40000
Rrpm=-15625
```

优先：

```c
#define MOTOR_TEST_ENCODER_RIGHT_DIRECTION_INVERTED true
```

## 12.3 判断顺序

永远：

```text
先看真实轮子方向
再看 rpm 正负
```

不要同时乱改电机和霍尔方向。

---

# 13. 每个 WARN 怎么处理

## feedback_unavailable

没有拿到反馈快照。

行为：

```text
进入 90% FALLBACK
继续运行
```

优先看 ENC 是否 unavailable、Encoder 是否启动成功。

## feedback_invalid_mask

反馈对象存在，但左右轮有效位不完整。

继续 90% fallback。

## feedback_stale

反馈太旧，超过：

```c
MOTOR_TEST_PID_FEEDBACK_TIMEOUT_MS = 100 ms
```

继续 fallback，不停。

## left_feedback_direction / right_feedback_direction

反馈方向和目标方向相反。

先肉眼确认真实轮子方向，再决定改电机方向还是霍尔方向。

## left_feedback_overspeed / right_feedback_overspeed

反馈绝对速度超过当前诊断阈值：

```text
100 rpm
```

这是诊断 WARN，不自动停机。

## control_fallback

PID 当前没被使用，固定 90% 诊断输出正在生效。

## motor_output_rejected

MotorOutput 当前没有接受非零 duty。

重点看：

```text
STATE allow
faults
inhibit
PWM CCR
```

## possible_stall

当前条件：

```text
|duty| >= 60%
且
|rpm| < 5 rpm
```

不一定是真机械堵转，也可能是：

```text
RZ7889 没输出
电机没供电
电机线断
霍尔没反馈
```

所以必须同时看 PWM 和真实轮子。

## persistent_stall

possible stall 持续超过 1 秒。

仍然不会自动停机。

---

# 14. 典型案例：右轮 rpm 反向，左轮 edge=0

例如日志：

```text
STATE allow=1
CTRL Ltgt=40000 Rtgt=40000
右：Rrpm=-15625 edge=6
左：Lrpm=0 edge=0
PWM 左右均有非零 CCR
```

判断：

```text
RobotState：正常
控制输出：有
PWM：有
右霍尔：确实有边沿，但方向与目标相反
左霍尔：没有合法边沿
```

下一步：

```text
1. 肉眼看右轮真实方向；
2. 真实方向正确 -> 改右霍尔方向宏；
3. 真实方向错误 -> 改右电机方向宏；
4. 看左轮真实有没有转；
5. 左轮转但 edge=0 -> 查 PC5/PC4 霍尔；
6. 左轮完全不转但 PWM 有 -> 查 RZ7889/电源/电机后级。
```

当前新版不会因为右轮先报方向错就立刻停掉，所以可以继续同时观察左轮。

---

# 15. 典型案例：FALLBACK 90%，电机仍完全不转

如果：

```text
mode=FALLBACK
Lduty=9000
Rduty=9000
PWM CCR≈9900
```

但电机完全不转：

```text
PID 已经不是重点
霍尔也不是“电机完全不转”的首要限制因素
```

用示波器测：

```text
PA7
PA6
PA3
PA2
```

如果 MCU 引脚有 PWM，再测 RZ7889 FI/BI。

如果 RZ7889 输入也有 PWM，再查：

```text
RZ7889 电源
电机电源
芯片焊接
输出端
电机线
电机本体
```

---

# 16. 典型案例：电机明显在转，edge=0

这时电机驱动链已经能动作。

重点转到霍尔：

```text
PC5/PC4 或 PC7/PC6
霍尔供电
共地
A/B 电平幅度
线序
```

不要继续提高 duty。

---

# 17. 典型案例：CTRL 有 duty，但 PWM CCR=0

说明问题还在 MCU 软件/PWM 层。

重点查：

```text
MotorOutput
MotorBoard
TIM2/TIM3 通道启动
GPIO AF
```

不要先拆电机。

---

# 18. 现场要发给研发的完整信息

至少发：

```text
1. 从 [JINGFANG MotorTest boot] 开始的完整启动日志；
2. 连续至少 2~3 秒 STATE/ENC/CTRL/PWM/WARN；
3. 左轮真实有没有转；
4. 右轮真实有没有转；
5. 两个轮实际方向；
6. 如果 PWM 日志非零，PA7/PA6/PA3/PA2 示波器结果。
```

不要只发：

```text
电机不转
```

有完整日志后，可以把问题快速分到：

```text
RobotState
Encoder
PID/FALLBACK
MotorOutput
TIM/PWM
GPIO
RZ7889
电源
电机
```

某一级。

---

# 19. 编译命令

第一次：

```powershell
if (Test-Path .\build\Debug) { Remove-Item -Recurse -Force .\build\Debug }
cmake --preset Debug -DBUILD_MOTOR_TEST_FIRMWARE=ON
cmake --build --preset Debug --target JINGFANG_motor_test --parallel
```

只改宏后：

```powershell
cmake --build --preset Debug --target JINGFANG_motor_test --parallel
```

烧录：

```text
build/Debug/Tests/MotorTest/JINGFANG_motor_test.hex
```
