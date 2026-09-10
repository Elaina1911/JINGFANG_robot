# MotorTest：RZ7889 + AB 霍尔轮速 PID 实机测试

`JINGFANG_motor_test` 是独立电机实测固件，不进入正式产品 App。它只启动左右
底盘电机、两路 AB 霍尔、增量式轮速 PID 和 USART3 文本控制台，不启动 ToF、
IMU、正式上位机协议或升降杆。

## 1. 当前默认参数

| 项目 | 默认值 |
|---|---:|
| 上电目标速度 | 0 rpm，必须发送 `speed` 命令显式启动 |
| PID 原始参数 | Kp=500，Ki=10，Kd=0 |
| PID 实际增益 | 原始参数 ÷ 10000 |
| 起步前馈 | 45% |
| 输出绝对上限 | 90% |
| 反馈异常 fallback | 0%，立即滑行停车并继续输出诊断 |
| PWM | 约 5 kHz |
| 控制周期 | 10 ms（100 Hz） |
| 串口遥测 | 200 ms（5 Hz） |
| 霍尔换算 | 12 极对 × AB 四倍频 × 30:1 = 1440 count/车轮圈 |

该固件持续运行，直到复位或断电；上电后保持停车。第一次测试仍必须架空车轮、
使用限流电源，并保证可以立即断开电机电源。

## 2. 接线

### 电机驱动

```text
左轮：PA7 = FI / TIM3_CH2，PA6 = BI / TIM3_CH1
右轮：PA3 = FI / TIM2_CH4，PA2 = BI / TIM2_CH3
```

### AB 霍尔

```text
左轮：PD12 = A，PD13 = B
右轮：PC6 = A，PC7 = B
```

霍尔、STM32、电机驱动和串口模块必须共地。

### USART3 调参串口

```text
STM32 PB10 / USART3_TX -> CH343 RX
STM32 PB11 / USART3_RX <- CH343 TX
STM32 GND              -- CH343 GND
```

串口参数：`921600, 8N1, 无流控`。调参需要收发双向连接，TX/RX 必须交叉。
固件使用 256 字节 ReceiveToIdle circular DMA 接收环；不能改回每 10 ms 轮询
单字节寄存器，否则一条命令会在 921600 波特率下发生硬件 overrun，只残留首字符。

## 3. 在线命令

串口助手发送 ASCII 文本，以回车或换行结束。命令不区分大小写。

### 同时设置左右轮目标速度

```text
speed 40
```

单位为车轮 rpm，有效范围 `-100..100`。负值表示反转。

### 分别设置左右轮目标速度

```text
speed 35 40
```

第一个值是左轮，第二个值是右轮，可用于补偿直行偏差，也可用相反符号测试
原地转向。

### 修改 PID

```text
pid 500 10 0
```

参数顺序为 `Kp Ki Kd`，均为 `0..100000` 的整数，实际增益等于输入值除以
10000。例如 `Kp=500` 表示实际比例增益 `0.05`。新参数同时应用到左右轮，
控制器误差历史会被复位，防止旧积分/增量影响新参数。

### 停车和查询

```text
stop
show
help
```

- `stop`：把左右轮目标设为 0，并立即把 PID 起始输出复位为 0；即使反馈异常，
  fallback 也不会再次给电机非零输出。
- `show`：显示当前左右目标速度和 PID 原始参数。
- `help` 或 `?`：显示命令速查。

命令成功返回 `OK ...`，格式或范围错误返回 `ERR ...`。超长命令整行丢弃，不会
执行半条命令。启动日志出现 `[OK] USART3 command DMA ready` 才表示命令接收链
已经建立；只看到周期 PID 日志仅能证明 TX 正常，不能证明 RX 正常。

### VOFA+ 四通道波形

VOFA+ 新建串口设备时选择 `JustFloat`，串口仍为 `921600, 8N1, 无流控`。发送：

```text
vofa on
```

固件随后以 50 Hz 输出 4 个 little-endian `float32`，并追加 JustFloat 帧尾
`00 00 80 7F`。通道顺序和单位固定为：

1. 左轮目标转速，rpm；
2. 左轮实际转速，rpm；
3. 右轮目标转速，rpm；
4. 右轮实际转速，rpm。

开启后普通文本日志和命令回显会暂停，避免污染波形；USART3 RX 仍接受
`speed`、`pid`、`stop`。在 VOFA+ 命令发送框中以 ASCII 加换行发送
`vofa off` 可恢复文本日志。第一次 `OK vofa=on ...` 是切换前的文本确认，
JustFloat 会从随后第一个合法帧尾重新同步。

## 4. 周期遥测

固件每 200 ms 只输出一行与调速直接相关的数据：

```text
PID t=1234 mode=PID target_rpm_milli=40000/40000 rpm_milli=38600/40100 duty=5120/4870 hall=L[ab=2 cnt=925 edge=925 bad=0] R[ab=1 cnt=948 edge=948 bad=0] diag=0x00000000
```

字段含义：

| 字段 | 含义 |
|---|---|
| `target_rpm_milli` | 左/右目标速度，1000 表示 1 rpm |
| `rpm_milli` | 左/右霍尔实测速度 |
| `duty` | 左/右有符号输出，10000 表示 100% |
| `ab` | 当前 AB 两位相位状态，范围 0..3 |
| `cnt` | 四倍频累计计数，可用于检查方向和里程积分 |
| `edge` | 合法边沿累计数 |
| `bad` | 非法相位跳变累计数，正常应保持 0 或极低 |
| `mode` | `PID` 为闭环；`FALLBACK` 表示反馈暂不可用或异常 |
| `diag` | 诊断位图；0 表示本周期未发现异常 |

`diag` 位定义见 `motor_test.c` 的 `MOTOR_TEST_DIAG_*`。运行期不再重复打印
RobotState、PWM 寄存器和逐条 WARN，避免干扰速度曲线观察。启动失败仍会打印
一次 `[FATAL]`，命令响应也会单独输出。

## 5. 建议调参顺序

1. 架空轮子，上电后确认 `mode=STOP`、`duty=0/0`；也可发送 `stop` 再确认应答。
2. 发送 `speed 15`，确认左右 `cnt` 方向和 `rpm_milli` 符号正确。
3. 保持 `Ki=0、Kd=0`，逐步增加 Kp，使速度能较快接近目标且不过度振荡。
4. 小幅增加 Ki，消除稳态误差；如果 duty 来回缓慢摆动，减小 Ki。
5. 机械噪声较大时尽量保持 Kd 为 0；确需抑制快速变化时再从很小值开始。
6. 分别测试 `speed 20`、`speed 40`、`speed 60`，观察启动、稳态和停车。
7. 每次记录命令和连续数秒 `PID` 行，确定参数后再修改默认宏。

当前增量式 PID 默认参数位于：

```c
// Tests/MotorTest/Inc/motor_test_config.h
#define MOTOR_TEST_PID_KP 500
#define MOTOR_TEST_PID_KI 10
#define MOTOR_TEST_PID_KD 0
```

在线调参只在本次上电期间有效，复位后恢复上述编译期默认值。

## 6. 构建

```powershell
cmake -S . -B build-motor-pid -DCMAKE_BUILD_TYPE=Release -DBUILD_MOTOR_TEST_FIRMWARE=ON
cmake --build build-motor-pid --target JINGFANG_motor_test -j 8
```

生成文件：

```text
build-motor-pid/Tests/MotorTest/JINGFANG_motor_test.elf
build-motor-pid/Tests/MotorTest/JINGFANG_motor_test.hex
```

## 7. 方向配置

如果电机物理方向错误，修改：

```c
#define MOTOR_TEST_LEFT_DIRECTION_INVERTED  true
#define MOTOR_TEST_RIGHT_DIRECTION_INVERTED false
```

如果轮子物理方向正确、但霍尔速度符号相反，修改：

```c
#define MOTOR_TEST_ENCODER_LEFT_DIRECTION_INVERTED  true
#define MOTOR_TEST_ENCODER_RIGHT_DIRECTION_INVERTED false
```

不要为了消除方向异常同时修改电机方向和霍尔方向；先确认物理前进方向，再单独
修正反馈符号。

## 8. 快速故障判断

- 轮子转但 `edge/cnt` 不变：检查霍尔供电、共地、PD12/PD13/PC6/PC7 接线。
- `bad` 持续快速增加：检查 A/B 接反、信号电平、抖动或采样频率。
- `mode=FALLBACK`：结合 `diag` 位检查反馈无效、过期、方向或超速。
- `rpm_milli` 符号与目标相反：只调整对应霍尔方向宏。
- `duty` 已较大但速度仍低：先查供电、驱动和机械负载，再继续增加 PID。
- 串口能看日志但命令无响应：确认 PB11 已接 CH343 TX，并发送了回车/换行。
