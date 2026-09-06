# JINGFANG Robot 电机 PID 在线调试固件

## 测试内容

该固件只测试左右底盘电机、RZ7889 驱动、两路 AB 霍尔和增量式轮速 PID，
不启动正式 App、ToF、IMU、上位机协议或升降杆控制。

当前参数：

- 运动方向：左右轮逻辑前进
- 目标轮速：40 rpm
- PID：`Kp=500`、`Ki=10`、`Kd=0`，实际增益按控制器约定除以 10000
- PID 起步占空比：45%
- 输出绝对上限：90%
- PWM 频率：约 5 kHz
- 运行时间：持续运行，直到人工复位或断电
- 霍尔参数：12 极对、30:1 减速、AB 四倍频，共 1440 count/车轮圈

这是独立实机测试固件：上电初始化成功后会直接以默认 40 rpm 驱动左右轮，
不是“上电保持静止”的正式整机 App。第一次使用必须架空车轮并使用限流电源。

## 接线

### 电机驱动

- 左轮：PA7 = FI / TIM3_CH2，PA6 = BI / TIM3_CH1
- 右轮：PA3 = FI / TIM2_CH4，PA2 = BI / TIM2_CH3

### AB 霍尔

- 左轮：PC5 = A，PC4 = B
- 右轮：PC7 = A，PC6 = B
- 霍尔、主控和电机驱动必须共地

### 诊断串口

- PB10 / USART3_TX 接 CH343 RX
- PB11 / USART3_RX 接 CH343 TX（只看日志时可以不接）
- GND 共地
- 921600、8N1、无流控

## 预期现象

上电初始化完成后，两轮进入逻辑前进轮速闭环，目标均为 40 rpm。串口每
200 ms 只输出一行 `PID` 数据，包含目标速度、实测速度、占空比、左右 AB
相状态、累计计数、有效边沿、非法跳变和诊断位，不再周期打印冗余状态日志。

为了方便排查驱动链，霍尔反馈缺失、过期或方向异常时固件会报警并切到 90%
固定诊断输出，而不会自动结束。因此第一次烧录必须架空左右轮、使用限流电源，
并保证可以立即复位或断开电机电源。

## 在线命令

串口接收同样使用 PB11，命令以回车或换行结束：

```text
speed 40              双轮目标都设为 40 rpm
speed 35 42           左轮 35 rpm，右轮 42 rpm
pid 500 10 0          双轮 Kp/Ki/Kd；实际增益为输入值除以 10000
stop                   双轮立即输出 0，反馈异常时也不会进入 fallback
show                   显示当前目标和 PID 参数
help                   显示命令帮助
```

限制：轮速范围 `-100..100 rpm`，每个 PID 原始参数范围 `0..100000`。在线修改
只在本次上电期间有效，复位后恢复编译期默认值。

## 烧录文件

- `JINGFANG_motor_pid_ab_hall_usart3.hex`：推荐使用 J-Link 或 STM32CubeProgrammer。
- `JINGFANG_motor_pid_ab_hall_usart3.bin`：裸二进制，烧录地址 `0x08000000`。

## SHA-256

```text
59AE2B35F254249DDAD43AB34C4B3DA4835C6AE3B3856795B8405BC9E73B5243  JINGFANG_motor_pid_ab_hall_usart3.hex
604118B3F9C27C6F38BE9EAA8EBDF7660CF9187AEC18C14EC3BE0C4C4BD492E6  JINGFANG_motor_pid_ab_hall_usart3.bin
```
