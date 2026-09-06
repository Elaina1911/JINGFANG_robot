# MotorTest：RZ7889 + AB 霍尔闭环主线测试

> 当前 `main` 的 MotorTest **以 RZ7889 为主线**。
>
> 默认目标 `JINGFANG_motor_test` = **RZ7889 + 左右 AB 相霍尔 + 轮速 PID 闭环**。
>
> `JINGFANG_tb6612_motor_test` 只保留为独立兼容/历史硬件测试目标，不代表当前产品主线。

---

## 1. 先看这个：我要编译哪个固件

| 你想做什么 | 目标名 | 是否当前主线 | 反馈方式 |
| --- | --- | --- | --- |
| 测当前 RZ7889 底盘、40 rpm 持续闭环前进 | `JINGFANG_motor_test` | **是，默认推荐** | AB 霍尔闭环 |
| 测 RZ7889，先升降杆上升 32 s，再闭环前进 7 s | `JINGFANG_motor_test`，修改两个宏 | 备用组合流程 | AB 霍尔闭环 |
| 测旧 TB6612 模块的前/后/左转/右转 | `JINGFANG_tb6612_motor_test` | 否，仅兼容测试 | AB 霍尔仅作诊断，电机动作开环 |
| 正常产品固件 | `JINGFANG_robot` | 正式固件 | 不属于 MotorTest |

如果你只是要验证**现在这台车的左右驱动电机和霍尔闭环**，不要改任何宏，直接编译：

```text
JINGFANG_motor_test
```

---

## 2. 当前 RZ7889 主线到底是什么

当前默认组合固定为：

```text
RZ7889 电机驱动
    +
左右 AB 相霍尔编码器
    +
轮速 PID 闭环
    +
左右轮目标 40 rpm
    +
持续前进，直到复位/断电/保护触发
```

对应目标：

```text
JINGFANG_motor_test
```

当前 RZ7889 MotorTest **不使用 MT6701 做闭环反馈**。

CMake 中这个目标链接的是：

```text
Encoder
quadrature_decoder
wheel_speed_estimator
incremental_pid
wheel_speed_controller
RZ7889
```

不会给 `JINGFANG_motor_test` 链接 MT6701 驱动。

---

## 3. 硬件接线

### 3.1 RZ7889 电机驱动

当前板级绑定：

```text
左轮 / DRV1
PA7 = FI
PA6 = BI

右轮 / DRV2
PA3 = FI
PA2 = BI
```

MotorTest 使用当前已配置的 PWM 资源，RZ7889 主线按 5 kHz PWM 工作。

当前逻辑方向：

```c
#define MOTOR_TEST_LEFT_DIRECTION_INVERTED  true
#define MOTOR_TEST_RIGHT_DIRECTION_INVERTED false
```

也就是说，左轮因为实际安装方向原因在软件中做了方向反相。

### 3.2 AB 相霍尔编码器

```text
左轮霍尔：PC5 = A，PC4 = B
右轮霍尔：PC7 = A，PC6 = B
```

当前编码器方向配置：

```c
#define MOTOR_TEST_ENCODER_LEFT_DIRECTION_INVERTED  true
#define MOTOR_TEST_ENCODER_RIGHT_DIRECTION_INVERTED false
```

左电机方向已经反相，因此左侧霍尔反馈也同步反相，使“逻辑前进”和“反馈正转”保持一致。

不要为了让测试“能跑”而随便关闭方向保护。若方向错误，应先检查：

1. 左右电机接线；
2. A/B 霍尔是否接反；
3. 电机方向反相宏；
4. 编码器方向反相宏。

### 3.3 霍尔计数参数

当前配置：

```c
#define MOTOR_TEST_ENCODER_GEAR_RATIO 30U
#define MOTOR_TEST_ENCODER_POLE_PAIRS 12U
```

四倍频后按：

```text
12 × 4 × 30 = 1440 count / 车轮机械圈
```

代码中对应：

```c
#define MOTOR_TEST_ENCODER_COUNTS_PER_REVOLUTION \
  (MOTOR_TEST_ENCODER_POLE_PAIRS * 4U * MOTOR_TEST_ENCODER_GEAR_RATIO)
```

如果以后换电机、减速箱或霍尔规格，这几个宏必须重新确认，否则显示 rpm 和 PID 闭环都会按错误比例工作。

### 3.4 调试串口

MotorTest 的编码器/PID 诊断文本从：

```text
USART3
PB10 = TX
PB11 = RX
921600, 8N1
```

接 USB 转串口时交叉连接：

```text
CH340/CH343 RX  <- PB10 / STM32 TX
CH340/CH343 TX  -> PB11 / STM32 RX
GND             <-> GND
```

只看日志时，最少连接串口模块 RX、STM32 PB10 和共地即可。

---

## 4. 第一次编译 MotorTest

### 4.1 必须在仓库根目录执行

当前目录应该能看到：

```text
CMakeLists.txt
CMakePresets.json
Tests/
Firmware/
```

### 4.2 第一次切到 MotorTest 时建议清理旧缓存

PowerShell：

```powershell
if (Test-Path .\build\Debug) { Remove-Item -Recurse -Force .\build\Debug }
```

然后打开 MotorTest 构建开关：

```powershell
cmake --preset Debug -DBUILD_MOTOR_TEST_FIRMWARE=ON
```

这个开关的作用是：

```text
让 CMake 加入 Tests/MotorTest/CMakeLists.txt
```

它会让下面两个测试目标都进入构建系统：

```text
JINGFANG_motor_test
JINGFANG_tb6612_motor_test
```

**真正决定你编译哪个固件的是后面的 `--target`。**

---

## 5. 编译当前主线：RZ7889 + AB 霍尔闭环

当前默认宏不需要修改。

执行：

```powershell
cmake --preset Debug -DBUILD_MOTOR_TEST_FIRMWARE=ON
cmake --build --preset Debug --target JINGFANG_motor_test --parallel
```

正常会生成：

```text
build/Debug/Tests/MotorTest/JINGFANG_motor_test.elf
build/Debug/Tests/MotorTest/JINGFANG_motor_test.hex
```

现场烧录推荐使用：

```text
JINGFANG_motor_test.hex
```

不要误烧：

```text
JINGFANG_tb6612_motor_test.hex
```

---

## 6. 当前默认 RZ7889 测试行为

关键默认宏：

```c
#define MOTOR_TEST_RZ7889_SKIP_LIFT 1U
#define MOTOR_TEST_TARGET_RPM_MILLI 40000
#define MOTOR_TEST_DUTY             7000U
#define MOTOR_TEST_SEGMENT_MS       0U
#define MOTOR_TEST_SETTLE_MS        0U
```

实际流程：

```text
上电
→ DRV3 升降杆保持 FI/BI 双低
→ 启动左右 AB 霍尔
→ 初始化 RZ7889
→ 初始化轮速 PID
→ 左右轮目标 40 rpm
→ 持续闭环前进
→ 复位 / 断电 / 安全保护触发时停止
```

这里 `MOTOR_TEST_SEGMENT_MS = 0` **不是“运行 0 ms”**，对 RZ7889 目标来说代表：

```text
持续运行，不按时间自动结束
```

---

## 7. `motor_test_config.h` 各个宏的作用

配置文件：

```text
Tests/MotorTest/Inc/motor_test_config.h
```

### 7.1 RZ7889 主线控制宏

| 宏 | 当前值 | 作用 | 修改建议 |
| --- | ---: | --- | --- |
| `MOTOR_TEST_RZ7889_SKIP_LIFT` | `1U` | `1` 跳过升降杆；`0` 先运行升降杆组合测试 | **主线保持 1** |
| `MOTOR_TEST_DUTY` | `7000U` | PID 输出绝对上限，10000=100%，当前 7000=70% | 首轮不要继续加大 |
| `MOTOR_TEST_TARGET_RPM_MILLI` | `40000` | 目标轮速，单位 0.001 rpm；40000=40 rpm | 调速时改这个 |
| `MOTOR_TEST_SEGMENT_MS` | `0U` | RZ 运行时长；0=持续运行 | 定时测试可设 1000~10000 |
| `MOTOR_TEST_SETTLE_MS` | `0U` | PID 启动前 coast 等待时间 | 通常保持 0 |

注意代码还有硬限制：

```text
最大 MOTOR_TEST_DUTY = 7000
最大 MOTOR_TEST_SEGMENT_MS = 10000 ms
最大 MOTOR_TEST_SETTLE_MS = 3000 ms
```

超过这些限制，`MotorTest_ConfigValid()` 会直接拒绝启动。

因此不要把：

```c
#define MOTOR_TEST_DUTY 9000U
```

当成“90% 测试”。当前测试安全上限就是 70%。

### 7.2 PID 参数

当前：

```c
#define MOTOR_TEST_PID_KP 500
#define MOTOR_TEST_PID_KI 10
#define MOTOR_TEST_PID_KD 0
```

这些参数按代码约定以 `10000` 为缩放基准，当前是偏弱的初测参数。

用途：

| 宏 | 作用 |
| --- | --- |
| `MOTOR_TEST_PID_KP` | 比例项，速度误差越大，输出修正越明显 |
| `MOTOR_TEST_PID_KI` | 积分项，用于消除长期稳态误差 |
| `MOTOR_TEST_PID_KD` | 微分项，当前关闭 |

首次机械测试不要一上来大幅提高 KP/KI。先看串口中的目标速度、实际速度和 duty，再逐步调整。

### 7.3 PID 启动前馈

```c
#define MOTOR_TEST_PID_START_DUTY 4500U
```

作用：PID 启动时先给一个受限初始输出，当前为 45%，用于克服电机静摩擦死区。

要求：

```text
MOTOR_TEST_PID_START_DUTY <= MOTOR_TEST_DUTY
```

否则配置校验不通过。

### 7.4 霍尔反馈超时

```c
#define MOTOR_TEST_PID_FEEDBACK_TIMEOUT_MS 100U
```

意思是轮速反馈超过 100 ms 没有有效更新时，PID 不再认为反馈新鲜，并停止测试。

如果现场经常报反馈不可用，先查霍尔接线和中断/计数，不要第一反应把这个值无限加大。

### 7.5 方向检查阈值

```c
#define MOTOR_TEST_PID_DIRECTION_CHECK_RPM_MILLI 5000
```

即：

```text
5 rpm
```

实际速度绝对值超过约 5 rpm 后，代码才判断反馈方向是否和目标方向相反，避免低速抖动/零速噪声误判。

出现：

```text
PID ERR feedback_direction_or_overspeed
```

时，应优先检查电机方向和 A/B 霍尔方向。

### 7.6 超速保护

```c
#define MOTOR_TEST_PID_OVERSPEED_RPM_MILLI 100000
```

即：

```text
100 rpm
```

任一路机械轮速超过该阈值，测试立即停止。

### 7.7 堵转保护

```c
#define MOTOR_TEST_PID_STALL_PROTECTION_ENABLED 1
#define MOTOR_TEST_PID_STALL_TIMEOUT_MS 1000U
#define MOTOR_TEST_PID_STALL_DUTY_THRESHOLD 6000U
```

当前逻辑可以理解为：

```text
任一路 PID 输出 >= 60%
并且轮速仍低于约 5 rpm
持续 1 秒
→ 判定堵转/霍尔丢失风险
→ 双轮停止
```

主线实机测试建议保持堵转保护开启。

不要为了让一个没有霍尔反馈的电机继续转而把它关掉；现在 MotorTest 的目的就是验证闭环反馈。

### 7.8 电机方向宏

```c
#define MOTOR_TEST_LEFT_DIRECTION_INVERTED  true
#define MOTOR_TEST_RIGHT_DIRECTION_INVERTED false
```

控制 RZ7889 逻辑正方向和实际 FI/BI 方向之间是否反相。

如果命令“前进”但某个轮实际反转，应确认机械安装和接线后再调整对应宏。

### 7.9 霍尔方向宏

```c
#define MOTOR_TEST_ENCODER_LEFT_DIRECTION_INVERTED  true
#define MOTOR_TEST_ENCODER_RIGHT_DIRECTION_INVERTED false
```

只影响 AB 霍尔计数解释方向。

要求：

```text
逻辑前进时，左右轮反馈都应为正 rpm
```

如果电机实际方向正确，但日志 rpm 符号错误，优先调整对应 `MOTOR_TEST_ENCODER_*_DIRECTION_INVERTED`。

### 7.10 霍尔规格和减速比

```c
#define MOTOR_TEST_ENCODER_GEAR_RATIO 30U
#define MOTOR_TEST_ENCODER_POLE_PAIRS 12U
```

最终每车轮机械圈计数：

```c
#define MOTOR_TEST_ENCODER_COUNTS_PER_REVOLUTION \
  (MOTOR_TEST_ENCODER_POLE_PAIRS * 4U * MOTOR_TEST_ENCODER_GEAR_RATIO)
```

当前即：

```text
1440 count / rev
```

这三个量决定 rpm 换算是否准确。

### 7.11 编码器停止判定和测速窗口

```c
#define MOTOR_TEST_ENCODER_STOP_TIMEOUT_MS   1000U
#define MOTOR_TEST_ENCODER_WINDOW_MIN_COUNTS 2U
```

作用：

- `STOP_TIMEOUT_MS`：长时间没有霍尔边沿后将速度归零；
- `WINDOW_MIN_COUNTS`：窗口测速至少需要多少计数差，降低极低速下的噪声影响。

### 7.12 串口日志周期

```c
#define MOTOR_TEST_ENCODER_LOG_PERIOD_MS 100U
```

编码器和 PID 诊断大约每 100 ms 输出一次。

例如：

```text
ENC t=... Lcnt=... Lrpm_milli=... Rcnt=... Rrpm_milli=...
PID t=... Ltgt=40000 Lrpm=... Lduty=... Rtgt=40000 Rrpm=... Rduty=...
```

`rpm_milli=40000` 就是 40 rpm。

### 7.13 测试命令安全超时

```c
#define MOTOR_TEST_COMMAND_TIMEOUT_MS 250U
```

MotorTest 内部会持续刷新安全状态。如果任务异常卡死、长时间不再刷新，电机输出安全层会撤销输出。

这个值不是客户串口遥控超时，也不是正式固件上位机协议参数；它只属于独立 MotorTest。

---

## 8. 想让 RZ7889 只跑固定几秒怎么改

例如希望：

```text
40 rpm 闭环前进 5 秒后自动停止
```

只改：

```c
#define MOTOR_TEST_SEGMENT_MS 5000U
```

保持：

```c
#define MOTOR_TEST_RZ7889_SKIP_LIFT 1U
```

然后重新编译：

```powershell
cmake --build --preset Debug --target JINGFANG_motor_test --parallel
```

因为改的是头文件，正常情况下 Ninja 会自动发现依赖并重新编译相关文件。

如果怀疑拿到了旧缓存/旧固件，再执行一次完整清理：

```powershell
if (Test-Path .\build\Debug) { Remove-Item -Recurse -Force .\build\Debug }
cmake --preset Debug -DBUILD_MOTOR_TEST_FIRMWARE=ON
cmake --build --preset Debug --target JINGFANG_motor_test --parallel
```

---

## 9. 想恢复“升降杆 + RZ7889 闭环 7 秒”怎么编译

这个是**备用组合测试**，不是当前默认主线。

修改：

```text
Tests/MotorTest/Inc/motor_test_config.h
```

把：

```c
#define MOTOR_TEST_RZ7889_SKIP_LIFT 1U
#define MOTOR_TEST_SEGMENT_MS       0U
```

改为：

```c
#define MOTOR_TEST_RZ7889_SKIP_LIFT 0U
#define MOTOR_TEST_SEGMENT_MS       7000U
```

然后：

```powershell
cmake --preset Debug -DBUILD_MOTOR_TEST_FIRMWARE=ON
cmake --build --preset Debug --target JINGFANG_motor_test --parallel
```

此时流程：

```text
上电双低等待
→ DRV3 上升约 32 s
→ DRV3 双低停止
→ RZ7889 左右轮 40 rpm
→ AB 霍尔 PID 闭环前进 7 s
→ 双轮停止
```

测试完成后如果要回到当前主线，记得恢复：

```c
#define MOTOR_TEST_RZ7889_SKIP_LIFT 1U
#define MOTOR_TEST_SEGMENT_MS       0U
```

---

## 10. 编译 TB6612 兼容测试固件

> TB6612 **不是当前产品主线**。

只在明确拿着 TB6612 硬件做独立验证时使用。

先启用 MotorTest：

```powershell
cmake --preset Debug -DBUILD_MOTOR_TEST_FIRMWARE=ON
```

然后明确指定 TB6612 目标：

```powershell
cmake --build --preset Debug --target JINGFANG_tb6612_motor_test --parallel
```

输出：

```text
build/Debug/Tests/MotorTest/JINGFANG_tb6612_motor_test.elf
build/Debug/Tests/MotorTest/JINGFANG_tb6612_motor_test.hex
```

TB6612 当前默认参数来自 `motor_test_config.h` 的 `#else` 分支：

```c
#define MOTOR_TEST_DUTY       5000U
#define MOTOR_TEST_SEGMENT_MS 6000U
#define MOTOR_TEST_SETTLE_MS  1000U
```

即 50% 占空比，每个动作 6 秒，中间 coast 1 秒。

动作顺序：

```text
前进
→ coast
→ 后退
→ coast
→ 原地一个方向旋转
→ coast
→ 原地另一个方向旋转
→ 停止
```

TB6612 板级测试接线：

```text
左轮：PWMA=PA7，AIN1=PA6，AIN2=PA0
右轮：PWMB=PA3，BIN1=PA2，BIN2=PA1
STBY：外部固定 5 V
```

该接线会占用正式新板用于其他功能的资源，因此只能烧独立测试固件。

---

## 11. 如何确认自己编译的是想要的固件

### RZ7889 主线

命令必须包含：

```text
--target JINGFANG_motor_test
```

最终文件名必须是：

```text
JINGFANG_motor_test.hex
```

### TB6612

命令必须包含：

```text
--target JINGFANG_tb6612_motor_test
```

最终文件名必须是：

```text
JINGFANG_tb6612_motor_test.hex
```

### 正式固件

正式产品文件名是：

```text
JINGFANG_robot.elf
JINGFANG_robot.hex
```

不要把测试固件长期当正式固件运行。

---

## 12. CMake 开关为什么改了以后还会保留

`BUILD_MOTOR_TEST_FIRMWARE` 是 CMake Cache 变量。

执行过：

```powershell
cmake --preset Debug -DBUILD_MOTOR_TEST_FIRMWARE=ON
```

以后这个 `build/Debug` 目录会记住它是 ON，直到你重新设为 OFF 或删除构建目录。

关闭方法：

```powershell
cmake --preset Debug -DBUILD_MOTOR_TEST_FIRMWARE=OFF
```

最干净的恢复方法：

```powershell
if (Test-Path .\build\Debug) { Remove-Item -Recurse -Force .\build\Debug }
cmake --preset Debug
```

这对完全小白很重要：**不要因为看到 MotorTest 目标还在，就误以为源码没有改成功。很多时候只是 CMake 缓存仍然是 ON。**

---

## 13. 上电前安全检查

RZ7889 闭环测试必须确认：

- 左右轮悬空；
- RZ7889 电机动力电源正确；
- 两路电机都已接好；
- 两路 AB 霍尔都已接好；
- PC5/PC4、PC7/PC6 没有接错；
- 串口日志最好已经接好；
- 人手不要接触旋转轮组；
- 准备立即断开电机动力电源；
- 第一次测试不要让车轮落地直接跑。

当前测试具备方向、反馈有效性、100 rpm 超速、堵转等保护，但这些软件保护不能代替现场断电手段。

---

## 14. 串口日志怎么看

正常闭环运行会看到类似：

```text
ENC t=12345 Lcnt=... Lrpm_milli=... Rcnt=... Rrpm_milli=...
PID t=12345 Ltgt=40000 Lrpm=... Lduty=... Rtgt=40000 Rrpm=... Rduty=...
```

重点看：

```text
Ltgt / Rtgt
```

目标应该为：

```text
40000 = 40 rpm
```

然后看：

```text
Lrpm / Rrpm
```

实际值应该逐渐接近目标，且前进时符号应和目标一致。

最后看：

```text
Lduty / Rduty
```

可以判断 PID 当前给了多大输出。

### 常见错误

```text
PID ERR feedback_unavailable
```

含义：轮速反馈不可用/超时。检查霍尔、计数和接线。

```text
PID ERR feedback_direction_or_overspeed
```

含义：反馈方向和目标相反，或者机械轮速超过 100 rpm。先断电，再查方向宏和 A/B 相。

```text
PID ERR stall_timeout
```

含义：输出已经较高，但持续没有足够轮速。可能是堵转、电机没接、霍尔没反馈或机械卡死。

```text
PID ERR motor_output_rejected
```

含义：最终电机输出安全层拒绝本次输出，需要检查状态机/硬件输出初始化和安全条件。

---

## 15. 最常用的三个复制粘贴方案

### 方案 A：当前主线，RZ7889 + AB 霍尔持续闭环

保持默认宏不改：

```powershell
if (Test-Path .\build\Debug) { Remove-Item -Recurse -Force .\build\Debug }
cmake --preset Debug -DBUILD_MOTOR_TEST_FIRMWARE=ON
cmake --build --preset Debug --target JINGFANG_motor_test --parallel
```

烧：

```text
build/Debug/Tests/MotorTest/JINGFANG_motor_test.hex
```

### 方案 B：RZ7889 + 升降杆组合测试

先改：

```c
#define MOTOR_TEST_RZ7889_SKIP_LIFT 0U
#define MOTOR_TEST_SEGMENT_MS       7000U
```

再编译：

```powershell
cmake --preset Debug -DBUILD_MOTOR_TEST_FIRMWARE=ON
cmake --build --preset Debug --target JINGFANG_motor_test --parallel
```

### 方案 C：旧 TB6612 独立测试

```powershell
cmake --preset Debug -DBUILD_MOTOR_TEST_FIRMWARE=ON
cmake --build --preset Debug --target JINGFANG_tb6612_motor_test --parallel
```

---

## 16. 当前 MotorTest 的统一判断基线

以后看到 MotorTest 相关问题，先按下面理解：

```text
当前产品驱动主线：RZ7889
当前 JINGFANG_motor_test：RZ7889
当前 MotorTest 轮速反馈：AB 相霍尔
当前 RZ7889 控制方式：轮速 PID 闭环
当前默认目标：40 rpm 持续前进
当前默认升降杆行为：跳过，DRV3 保持双低
TB6612：仅兼容/历史独立测试
MT6701：不是当前 MotorTest 的闭环反馈源
```

如果以后真的更换 MotorTest 主线，必须同时更新：

```text
Tests/MotorTest/README.md
Tests/MotorTest/Inc/motor_test_config.h
Tests/MotorTest/CMakeLists.txt
根 README 的 MotorTest 章节
```

避免代码已经换了，但客户文档还停留在旧硬件方案。
