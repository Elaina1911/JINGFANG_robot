# 三路回仓红外接收方案与实机测试

> [!NOTE]
> 统一编译、烧录和串口查看步骤见
> [《实机测试与编译手册》](实机测试与编译手册.md)。本文继续保留红外协议、
> 接收原理和专项诊断说明。

## 1. 当前阶段范围

当前先完成底盘**接收端**，暂不把红外结果接入正式回仓运动状态机。

第一阶段目标：

```text
PF6 = 左侧红外接收
PF7 = 中间红外接收
PF8 = 右侧红外接收
        ↓
双边沿 EXTI
        ↓
DWT 微秒计时
        ↓
NEC 32-bit 解码
        ↓
USART3 输出三路诊断
```

对应驱动：

```text
Firmware/Devices/DockIr/Inc/dock_ir.h
Firmware/Devices/DockIr/Src/dock_ir.c
```

对应独立实机测试固件：

```text
JINGFANG_dock_ir_hw_test
```

这个测试固件不会启动正式底盘控制、电机 PWM、ToF、IMU、升降杆或上位机二进制协议。

---

## 2. 三路接线固定定义

底盘端固定：

```text
左接收模块 OUT   -> PF6
中接收模块 OUT   -> PF7
右接收模块 OUT   -> PF8
```

网络名建议后续原理图统一为：

```text
DOCK_IR_L -> PF6
DOCK_IR_C -> PF7
DOCK_IR_R -> PF8
```

三个接收模块还必须：

```text
VCC -> 模块允许的电源
GND -> 底盘 GND
```

### 电平注意

当前驱动将 PF6/PF7/PF8 配置成 `GPIO_PULLUP`。常见 38 kHz 解调接收头是“空闲高、收到载波 burst 时拉低”，内部上拉可以让模块未连接或线路暂时断开时 MCU 输入也保持确定高电平，减少浮空误触发。

如果模块使用 5 V 供电，不要直接假设 OUT 一定是 3.3 V。先测模块空闲时 OUT 高电平，再确认 STM32H723 对应管脚电平兼容；不确定时优先使用 3.3 V 供电或增加电平转换。内部上拉不能把一个主动输出的 5 V 高电平自动变成 3.3 V。

---

## 3. 接收端不产生 38 kHz

图中这种常见 940 nm 红外接收板属于**解调接收模块**。

接收端工作链路：

```text
充电桩红外 LED
   发 38 kHz carrier burst
          ↓
三路接收模块内部完成 38 kHz 滤波/解调
          ↓
OUT 输出低有效数字包络
          ↓
PF6 / PF7 / PF8
```

所以底盘 STM32：

```text
不产生 38 kHz
不采样 38 kHz 方波
不需要 26.3 us 周期的软件轮询
```

它只需要测接收模块 OUT 的包络脉冲宽度。

真正需要产生 38 kHz 的是**充电桩发射端**。

---

## 4. 当前驱动怎么采集

`DockIr_Start()` 会在运行时完成：

```text
PF6/PF7/PF8 -> GPIO_MODE_IT_RISING_FALLING
Pull         -> GPIO_PULLUP
IRQ          -> EXTI9_5_IRQn
DWT CYCCNT   -> 微秒脉宽计时
```

三路分别对应 EXTI6、EXTI7、EXTI8，共用 `EXTI9_5_IRQn`。

驱动自己提供 `EXTI9_5_IRQHandler()`，因此当前第一阶段不需要修改 CubeMX 生成的 `stm32h7xx_it.c`。

> 后续如果 EXTI5 或 EXTI9 被分配给其他业务，需要把该共享 IRQ 入口统一收口，不能再让不同模块各自定义同名 IRQ Handler。

---

## 5. 第一版解码协议：NEC 32-bit

第一版先使用容易拿逻辑分析仪/遥控器验证的 NEC 时序。

典型包络：

```text
9 ms LOW leader
4.5 ms HIGH space

每一位：
560 us LOW
+ 560 us HIGH   -> bit 0
或
560 us LOW
+ 1.69 ms HIGH  -> bit 1
```

当前驱动使用容差窗口，而不是要求完全等于标准时间。

完整 32 bit 按 NEC 常规格式校验：

```text
address
~address
command
~command
```

只有两个反码关系都正确，才累计为 `valid_frame_count`。

另外支持 NEC repeat 帧，repeat 会刷新该通道的活动时间，并累计 `repeat_frame_count`。

### 为什么第一版先 NEC

因为当前最重要的是把以下链路逐层验证清楚：

```text
发射板是否真的有 38 kHz
→ 接收模块是否能正确解调
→ PF6/PF7/PF8 是否都有边沿
→ 微秒计时是否合理
→ 完整帧是否能稳定通过校验
```

等实板距离、遮光罩、三路视场和充电桩安装位置确定后，再决定最终是否继续 NEC，或者换成更短的 Dock 专用帧。

---

## 6. 编译三路红外测试固件

在仓库根目录执行。

第一次切换到 Hardware Test 建议清理旧 Debug 缓存：

```powershell
if (Test-Path .\build\Debug) { Remove-Item -Recurse -Force .\build\Debug }
```

配置：

```powershell
cmake --preset Debug -DBUILD_HARDWARE_TEST_FIRMWARES=ON
```

只编译红外测试：

```powershell
cmake --build --preset Debug --target JINGFANG_dock_ir_hw_test --parallel
```

正常会生成：

```text
build/Debug/Tests/Hardware/JINGFANG_dock_ir_hw_test.elf
build/Debug/Tests/Hardware/JINGFANG_dock_ir_hw_test.hex
```

现场烧录优先用：

```text
JINGFANG_dock_ir_hw_test.hex
```

---

## 7. 日志串口

当前红外独立测试使用：

```text
USART3
PB10 = TX
PB11 = RX
921600 baud
8N1
```

只观察日志最少接：

```text
STM32 PB10 / TX -> CH340/CH343 RX
STM32 GND       -> CH340/CH343 GND
```

若也接 RX，则仍按 UART 交叉原则：

```text
CH340/CH343 TX -> STM32 PB11 / RX
```

上电应先看到：

```text
[JINGFANG Dock IR hardware test]
PF6=LEFT PF7=CENTER PF8=RIGHT, receiver OUT active-low
USART3 PB10_TX/PB11_RX 921600 8N1, NEC 32-bit decoder
Receiver side does NOT generate 38kHz; transmitter must send 38kHz bursts
[OK] DockIr started, waiting for IR frames...
```

---

## 8. 日志怎么看

测试约每 250 ms 输出一次三路快照。

未收到完整帧时可能类似：

```text
IR SNAP seq=0 active=0x00
IR L act=0 level=H edge=0 frame=0 rpt=0 err=0 addr=-- cmd=-- raw=-------- age=-- low=0us high=0us
IR C act=0 level=H edge=0 frame=0 rpt=0 err=0 addr=-- cmd=-- raw=-------- age=-- low=0us high=0us
IR R act=0 level=H edge=0 frame=0 rpt=0 err=0 addr=-- cmd=-- raw=-------- age=-- low=0us high=0us
```

收到 NEC 帧后例如：

```text
IR SNAP seq=68 active=0x02
IR C act=1 level=H edge=68 frame=1 rpt=0 err=0 addr=0x00 cmd=0x45 raw=0xBA45FF00 age=12ms low=562us high=1684us
```

字段含义：

| 字段 | 含义 |
| --- | --- |
| `act` | 最近 300 ms 内是否看到有效完整帧/repeat |
| `level` | 当前模块 OUT 电平，`L` 为低，`H` 为高 |
| `edge` | 捕获到的边沿总数 |
| `frame` | 通过 NEC 反码校验的完整帧数量 |
| `rpt` | NEC repeat 数量 |
| `err` | 已进入一帧后遇到非法时序/反码校验失败的数量 |
| `addr` | 最近有效地址 |
| `cmd` | 最近有效命令 |
| `raw` | 最近有效 32 位原始值 |
| `age` | 最近有效帧距离当前多久 |
| `low/high` | 最近捕获的低/高电平持续时间 |

`active_mask`：

```text
bit0 = PF6 / LEFT
bit1 = PF7 / CENTER
bit2 = PF8 / RIGHT
```

例如：

```text
0x01 = 左路最近看到有效帧
0x02 = 中路最近看到有效帧
0x04 = 右路最近看到有效帧
0x07 = 三路都在最近窗口看到有效帧
```

---

## 9. 第一轮实板建议怎么测

### 第一步：不接充电桩自制发射代码

先拿一个常见 38 kHz NEC 红外遥控器对着三路模块分别按键。

目的不是验证回仓，而是先确认：

```text
PF6 / PF7 / PF8 三路都能产生 edge
frame 能增加
err 不持续高速增加
addr/cmd 能稳定重复
```

如果某一路 `edge` 一直为 0：

```text
检查该路 OUT 接线
检查 VCC/GND
检查模块 OUT 空闲电平
检查 PF6/PF7/PF8 是否接错
```

如果 `edge` 增长但 `frame=0`：

```text
先看 low/high 微秒值
```

若完全不像 9 ms / 4.5 ms / 560 us / 1.69 ms，说明：

- 发射端不是 NEC；或
- 模块不是 38 kHz 解调型；或
- 光学/电源干扰导致包络失真。

### 第二步：再上充电桩发射板

充电桩 MCU 用硬件定时器产生约 38 kHz PWM，然后按照 NEC 包络开关载波。

第一轮可以统一发一个测试码，例如：

```text
address = 0x52
command = 0x11
```

只要三路接收都能稳定解码，说明电气链路已经跑通。

### 第三步：再做三路方向性

接收链路确认后，再加机械遮光罩/角度限制，并测试同一发射源位于：

```text
左前
正前
右前
```

观察三路 `active` / `frame` 在固定时间窗口内的分布差异。

不要用普通 38 kHz 接收模块的模拟“强度”做闭环依据；这类模块内部有 AGC，适合使用**有效帧出现率、区域码和机械视场**做判断。

---

## 10. 充电桩最终协议建议

等第一阶段实测完成后，充电桩建议采用三路分区发射：

```text
LEFT_ZONE
CENTER_ZONE
RIGHT_ZONE
```

可以先继续 NEC，例如统一：

```text
address = 0x52
LEFT_ZONE   command = 0x11
CENTER_ZONE command = 0x22
RIGHT_ZONE  command = 0x33
```

三个发射区不要同时发不同码，建议时分发送，避免光学覆盖区内互相叠加：

```text
LEFT 帧
→ 空闲
→ CENTER 帧
→ 空闲
→ RIGHT 帧
→ 空闲
→ 循环
```

具体周期和机械发射角等实板后再定，不在当前接收驱动里硬编码。

---

## 11. 后续正式回仓的职责划分

第一阶段完成后再增加上层：

```text
DockIr 驱动
  只负责 PF6/PF7/PF8、脉宽、解码、最近信标状态
        ↓
Docking Service
  SEARCH / ALIGN / APPROACH / FINAL / CHARGE_VERIFY
        ↓
RZ7889 + AB 霍尔闭环
```

建议正式回仓时：

```text
红外 -> 判断充电桩方向/对齐区域
霍尔 -> 精确低速闭环运动
ToF  -> 最后距离与防撞
充电电压/触点 -> 最终确认真的回仓成功
```

不要让 DockIr 驱动直接操作电机，也不要在 EXTI ISR 中写回仓控制逻辑。
