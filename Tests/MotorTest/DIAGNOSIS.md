# MotorTest 串口诊断：电机不转时按这条链路查

当前主线测试固件：

```text
JINGFANG_motor_test
= RZ7889 + AB 霍尔 + 左右轮速 PID 闭环
```

诊断串口固定：

```text
USART3
PB10 = TX
PB11 = RX
921600, 8N1
```

只看日志时：

```text
STM32 PB10/TX -> CH340/CH343 RX
STM32 GND     -> CH340/CH343 GND
```

## 1. 为什么增加这套诊断

现场出现“电机不转”时，不再先改 PID、占空比或方向宏。先顺着下面的实际链路定位：

```text
固件是否启动
  ↓
RobotState 是否允许运动
  ↓
AB 霍尔是否有真实边沿
  ↓
PID 是否算出非零 duty
  ↓
MotorOutput 是否接受 duty
  ↓
TIM2/TIM3 是否真的启动
  ↓
FI/BI 对应 CCR 是否非零
  ↓
PA7/PA6、PA3/PA2 是否有 PWM 波形
  ↓
RZ7889 输入是否收到 PWM
  ↓
RZ7889 电机输出、电机供电、电机接线
```

只要把串口日志从上电开始完整保存，基本可以先把软件链路和硬件后级分开。

## 2. 上电初始化日志

正常应依次看到类似：

```text
[JINGFANG MotorTest boot]
MODE RZ7889 + AB Hall closed-loop ...
UART USART3 PB10_TX/PB11_RX 921600 8N1
HALL L:PC5=A PC4=B, R:PC7=A PC6=B, CPR=1440
[INFO] isolated MotorTest skips unrelated Platform_Init I2C/CRC setup
[OK] RobotState initialized ...
[STEP] Hall GPIO before start L_AB=... R_AB=...
[OK] Encoder started: TIM7 cen=1 ...
[OK] MotorOutput initialized
[INIT] PWM L/TIM3 ... | R/TIM2 ...
[OK] DRV3 lift skipped and forced FI/BI low
[STEP] entering motor test; runtime DIAG follows
[STEP] requesting motion enable ...
[OK] STATE ... state=2 allow=1 ...
[OK] WheelSpeedController initialized ...
[OK] PID segment start ...
```

`state=2` 对应 `ROBOT_STATE_ACTIVE`。正常运行时 `allow=1`、`faults=0`、`inhibit=0`。

这版独立 MotorTest 不再调用与电机测试无关的完整 `Platform_Init()`，因此五路 I2C 注册或协议 CRC 自检不会在电机测试启动前把系统静默停住。

## 3. ENC：霍尔到底有没有工作

运行时持续输出：

```text
ENC t=... seq=...
L[AB=... cnt=... edge=... rpm=... age=... per=... invalid=...]
R[AB=... cnt=... edge=... rpm=... age=... per=... invalid=...]
```

字段：

| 字段 | 含义 |
| --- | --- |
| `AB` | 当前 A/B 两位相位，0~3；bit0=A，bit1=B |
| `cnt` | 四倍频累计计数 |
| `edge` | 合法霍尔边沿累计数 |
| `rpm` | 轮速，单位 milli-rpm；`40000` = 40 rpm |
| `age` | 距离最近一个合法边沿多久，单位 ms；从未有边沿时显示 `4294967295` |
| `per` | 最近两个合法边沿的间隔，单位 ms |
| `invalid` | 非法 AB 跳变累计数 |

### 电机在转，但 `edge=0`

优先查霍尔链路，而不是 PID：

```text
左：PC5=A、PC4=B
右：PC7=A、PC6=B
```

检查霍尔供电、共地、A/B 接线和电平。

### `AB` 会变、`edge` 增长，但 `invalid` 快速增加

说明 MCU 确实看到了电平变化，但 AB 顺序/信号质量有问题。重点查接触不良、毛刺、电平、A/B 线序，不要先增大 PID。

### `rpm` 符号与实际前进方向相反

说明反馈方向配置需要核对。当前主线要求逻辑前进时左右 `rpm` 都为正。

## 4. CTRL：PID 有没有真正要求电机转

会看到：

```text
DIAG CTRL t=...
Ltgt=40000 Lrpm=... Lduty=...
Rtgt=40000 Rrpm=... Rduty=...
feedback_ok=1
```

判断：

```text
Lduty/Rduty 接近 0
→ 控制器没有要求明显输出，查目标、反馈和 PID。

Lduty/Rduty 明显非 0
→ PID 已经要求转动，继续看 PWM 行，不要继续盲调 PID。
```

启动前馈当前为 `4500/10000 = 45%`，输出安全上限为 `7000/10000 = 70%`。

## 5. STATE：是不是被安全闸门挡住

日志：

```text
DIAG STATE t=... state=... allow=... faults=0x........ inhibit=0x........ cmd_seen=... cmd_age=...
```

正常：

```text
state=2
allow=1
faults=0x00000000
inhibit=0x00000000
cmd_seen=1
```

如果 `CTRL` 已经算出 duty，但随后出现：

```text
[ERR] PID motor_output_rejected
```

马上看同一组 `[FAIL] STATE`。若 `allow=0`，先定位状态、故障位或命令超时，不要查 RZ7889。

## 6. PWM：软件到底有没有写到 TIM2/TIM3

RZ7889 主线绑定：

```text
左轮 / DRV1
PA7 = FI = TIM3_CH2
PA6 = BI = TIM3_CH1

右轮 / DRV2
PA3 = FI = TIM2_CH4
PA2 = BI = TIM2_CH3
```

运行日志：

```text
DIAG PWM t=...
L/TIM3[cen=1 ccer=... arr=10999 FI_PA7_CH2=... BI_PA6_CH1=...]
R/TIM2[cen=1 ccer=... arr=10999 FI_PA3_CH4=... BI_PA2_CH3=...]
```

正常至少要满足：

```text
cen=1
CCER 中目标 PWM 通道已使能
CTRL duty 非 0 时，对应 FI/BI 至少有一路 CCR 非 0
```

注意当前左轮软件配置了方向反相，因此“逻辑正转”时左侧可能表现为：

```text
FI_PA7_CH2 = 0
BI_PA6_CH1 > 0
```

这是当前配置下的正常现象，不要看到 FI=0 就直接判定左轮没输出。右轮正转通常是 FI 非零、BI 为零。

## 7. 最关键的定位表

| 现场现象 | 优先定位 |
| --- | --- |
| 上电后串口完全没字 | 固件是否烧对、USART3 PB10、波特率、供电 |
| 有 boot，但停在某个 `[FATAL]` | 按该初始化阶段查，不动 PID |
| `ENC edge` 不增长，电机实际也没转 | 不能仅凭这一项判断霍尔坏，继续先看 CTRL/PWM |
| `CTRL duty` 明显非 0，但 PWM CCR 全 0 | 软件 PWM/MotorOutput/定时器链路 |
| `CTRL duty` 非 0，PWM CCR 非 0，但 PA 引脚示波器无波形 | GPIO AF、定时器通道或 MCU 引脚层 |
| PA 引脚已有正确 PWM，但 RZ7889 输入脚没有 | PCB/连接/焊接线路 |
| RZ7889 FI/BI 已有 PWM，但电机端没电压 | RZ7889 供电、驱动器、电机电源或芯片硬件 |
| 电机已经转，但 `ENC edge=0` | 霍尔供电/共地/A-B 接线/PC4~PC7 |
| `ENC edge` 增长且 `invalid` 快速增长 | 霍尔毛刺、线序或电平质量 |
| rpm 明显反向并报 `left/right_feedback_direction` | 霍尔方向宏或 A/B 方向 |
| duty 较高、rpm 接近 0，1 秒后 `stall_timeout` | 真堵转、电机后级不动作或霍尔无反馈 |

## 8. 现场出现“电机不转”要发什么日志

不要只截最后一句错误。请从下面这行开始：

```text
[JINGFANG MotorTest boot]
```

一直复制到：

```text
[ERR] ...
[FATAL] ...
```

或者至少连续 2~3 秒的：

```text
STATE
ENC
CTRL
PWM
```

四类日志。

如果 `CTRL duty != 0` 且 `PWM CCR != 0`，还请同时用示波器或逻辑分析仪测：

```text
PA7 / PA6
PA3 / PA2
```

这样可以直接把问题分成“MCU 软件以前”和“RZ7889/电机硬件以后”两半，不再靠调参数猜。
