# JINGFANG Robot SDK / 固件使用手册

> 面向客户、集成人员和二次开发人员的完整操作说明。
>
> 本手册按“**第一次接触 STM32 工程也能照着操作**”编写。建议从头按顺序执行，不要跳过安全检查。

---

## 1. 这套工程是什么

JINGFANG Robot 固件运行在 **STM32H723** 主控上，使用 FreeRTOS。它负责：

- 接收 RK3576 / ROS2 下发的底盘速度、模式、急停和参数命令；
- 读取左右轮编码器；
- 读取 IMU；
- 读取前、左、右三路 ToF；
- 执行差速底盘运动学、轮速 PID 和可选航向保持；
- 管理故障、急停、命令超时和避障安全状态；
- 驱动左右电机；
- 通过 USART1 回传底盘状态、轮速里程计、IMU 和 ToF 遥测。

工程的主要软件分层如下：

```text
┌─────────────────────────────────────────────┐
│ App                                         │
│ 启动、总配置、固定周期安全/控制主循环       │
├─────────────────────────────────────────────┤
│ Services                                    │
│ 通信、状态机、编码器、IMU、ToF、命令邮箱   │
├───────────────────┬─────────────────────────┤
│ Control           │ Protocol                │
│ 运动学/PID/电机   │ UART V2 帧编解码        │
├───────────────────┴─────────────────────────┤
│ Devices / Platform                          │
│ 电机/传感器驱动、HAL、I2C、UART DMA、CRC   │
├─────────────────────────────────────────────┤
│ STM32Cube HAL + FreeRTOS                     │
└─────────────────────────────────────────────┘
```

### 1.1 客户通常只需要改哪里

大多数项目参数集中在：

```text
Firmware/App/Inc/app_config.h
```

如果只是做正常集成，优先只改这个文件和上位机 UART 协议代码，不要随意修改 `Core/`、`Drivers/` 或底层 DMA 实现。

---

## 2. 最重要的安全说明

### 2.1 正式固件默认禁止真实运动输出

当前 `Firmware/App/Inc/app_config.h` 中：

```c
#define APP_MOTION_OUTPUT_ENABLED 0U
```

`0U` 表示正式应用的运动输出门禁关闭。此时即使上位机发送 `ACTIVE`、`MANUAL` 或 `DOCK_ASSIST`，通信服务也不会发布 `enabled=true` 的正式运动命令。

这个默认值是有意设计的。**客户第一次拿到板子时，不应直接让机器人带轮落地运动。**

### 2.2 推荐的首次上电顺序

请严格按以下顺序做：

1. 断开电机动力电源，先确认主控可以正常烧录；
2. 编译并烧录默认正式固件；
3. 只检查串口通信和遥测，不尝试运动；
4. 分别运行编码器、IMU、ToF 硬件测试；
5. 把车轮悬空，运行独立电机测试固件；
6. 确认左右轮方向、编码器正负方向、急停和限速逻辑；
7. 再由项目负责人把 `APP_MOTION_OUTPUT_ENABLED` 改为 `1U`；
8. 重新编译、重新烧录；
9. 首次落地只使用低速度，附近必须有人可以切断动力或触发急停。

### 2.3 不要绕过安全链

正式工程的主控制链是：

```text
UART 命令
  ↓
Communication
  ↓
ChassisCommandMailbox（只保留最新命令）
  ↓
RobotState 安全状态机
  ↓
ChassisController
  ↓
MotorOutput 安全复核
  ↓
电机驱动
```

不要为了“让电机先动起来”而直接从业务代码调用底层 PWM 绕过状态机。这样会绕开命令超时、急停、故障和避障逻辑。

---

## 3. 第一次使用：需要安装什么软件

本工程使用 CMake + Ninja + Arm GNU Toolchain 编译。

### 3.1 必装软件

| 软件 | 用途 | 是否必须 |
| --- | --- | --- |
| Git | 下载/更新源码 | 推荐 |
| CMake 3.22 或更高 | 生成构建文件 | 必须 |
| Ninja | CMakePresets 指定的构建器 | 必须 |
| Arm GNU Toolchain | 编译 STM32H723 固件 | 必须 |
| STM32CubeProgrammer | 通过 ST-LINK 烧录 | 必须 |
| VS Code / CLion | 看代码、修改参数 | 可选 |
| STM32CubeMX | 修改 `.ioc` 外设配置 | 仅高级开发需要 |

> 对软件经验较少的客户，推荐 Windows 10/11 + VS Code + STM32CubeProgrammer。编译本身仍使用下面的命令行，不要求客户学习复杂 IDE 工程配置。

### 3.2 安装完成后先做环境检查

打开 **PowerShell** 或终端，逐行执行：

```powershell
git --version
cmake --version
ninja --version
arm-none-eabi-gcc --version
arm-none-eabi-objcopy --version
```

每条命令都应该能显示版本信息。

如果出现类似：

```text
'arm-none-eabi-gcc' is not recognized...
```

说明 Arm 编译器的 `bin` 目录没有加入系统 `PATH`。把工具链目录下包含 `arm-none-eabi-gcc.exe` 的 `bin` 目录加入 `PATH`，关闭终端后重新打开，再执行检查命令。

如果：

```text
ninja: command not found
```

则需要安装 Ninja 并加入 `PATH`。

---

## 4. 获取源码

### 4.1 方式 A：Git 克隆（推荐）

有仓库权限时：

```powershell
git clone https://github.com/Elaina1911/JINGFANG_robot.git
cd JINGFANG_robot
```

如果公司使用 SSH，也可以：

```powershell
git clone git@github.com:Elaina1911/JINGFANG_robot.git
cd JINGFANG_robot
```

### 4.2 方式 B：下载 ZIP

如果客户不需要提交代码，也可以在 GitHub 下载源码 ZIP，解压后进入 `JINGFANG_robot` 目录。

注意：ZIP 方式不能直接使用 `git pull` 更新。收到新版本时，需要重新下载或人工覆盖。

### 4.3 确认当前目录正确

正确的仓库根目录中应该看到：

```text
CMakeLists.txt
CMakePresets.json
JINGFANG_robot.ioc
Firmware/
Core/
Drivers/
Middlewares/
Tests/
Docs/
```

所有后续命令，除非特别说明，都在这个仓库根目录执行。

---

## 5. 十分钟编译正式固件

### 5.1 第一步：生成 Debug 构建目录

```powershell
cmake --preset Debug
```

成功时会生成：

```text
build/Debug/
```

### 5.2 第二步：开始编译

```powershell
cmake --build --preset Debug --parallel
```

编译成功后，最重要的产物是：

```text
build/Debug/JINGFANG_robot.elf
```

同时会生成链接 map 文件：

```text
build/Debug/JINGFANG_robot.map
```

### 5.3 需要 HEX 时转换

正式目标当前主要产出 ELF。如果现场下载流程要求 HEX，执行：

```powershell
arm-none-eabi-objcopy -O ihex build/Debug/JINGFANG_robot.elf build/Debug/JINGFANG_robot.hex
```

生成：

```text
build/Debug/JINGFANG_robot.hex
```

需要裸 BIN 时：

```powershell
arm-none-eabi-objcopy -O binary build/Debug/JINGFANG_robot.elf build/Debug/JINGFANG_robot.bin
```

### 5.4 如何判断“编译真的成功”

满足以下三点即可：

- 命令最后没有 `FAILED` / `error:`；
- `build/Debug/JINGFANG_robot.elf` 存在；
- 编译结尾能看到 Flash/RAM 使用量或正常链接完成信息。

警告 `warning:` 不一定导致编译失败，但客户不要自行忽略大量新警告；如果是项目交付版本，应把完整日志交给研发确认。

---

## 6. Debug、Release 应该用哪个

工程已经提供四个 CMake preset：

| Preset | 用途 | 客户建议 |
| --- | --- | --- |
| `Debug` | `-O0 -g3`，方便调试 | **首次使用推荐** |
| `RelWithDebInfo` | 优化并保留部分调试信息 | 开发后期可用 |
| `Release` | 体积/运行优化，无调试信息 | 产品发布 |
| `MinSizeRel` | 优先减小体积 | 一般不需要 |

编译 Release：

```powershell
cmake --preset Release
cmake --build --preset Release --parallel
```

产物：

```text
build/Release/JINGFANG_robot.elf
```

不要把 Debug 和 Release 的文件混用。烧录前确认路径中的目录名。

---

## 7. 清理并重新编译

修改普通 `.c/.h` 后，通常直接再次执行：

```powershell
cmake --build --preset Debug --parallel
```

即可增量编译。

如果修改了 CMake、切换了较大的构建选项，或出现缓存异常，可先清理：

```powershell
cmake --build --preset Debug --target clean
cmake --preset Debug
cmake --build --preset Debug --parallel
```

如果仍有奇怪问题，最直接的方法是删除整个：

```text
build/Debug/
```

然后重新执行：

```powershell
cmake --preset Debug
cmake --build --preset Debug --parallel
```

---

## 8. 烧录固件

### 8.1 硬件连接

推荐使用 ST-LINK，至少确认：

- SWDIO；
- SWCLK；
- GND；
- VTref/目标板电压参考；
- 如需自动复位，可连接 NRST。

烧录前确认目标板供电正确，电机动力部分最好先断开。

### 8.2 用 STM32CubeProgrammer GUI 烧录

新手推荐图形界面：

1. 打开 STM32CubeProgrammer；
2. 右侧连接方式选择 ST-LINK / SWD；
3. 连接目标板；
4. 选择编译得到的 `JINGFANG_robot.elf` 或转换后的 `JINGFANG_robot.hex`；
5. 执行 Download / Program；
6. 下载成功后 Reset；
7. 断开并重新上电，观察上位机通信。

如果连接失败，先不要反复改固件，优先检查供电、SWDIO/SWCLK、GND、ST-LINK 固件和目标板是否被复位脚持续拉低。

### 8.3 烧录哪个文件

| 场景 | 文件 |
| --- | --- |
| 正式 Debug 固件 | `build/Debug/JINGFANG_robot.elf` |
| 正式 Release 固件 | `build/Release/JINGFANG_robot.elf` |
| 手工转换的 HEX | `build/Debug/JINGFANG_robot.hex` |
| 独立硬件测试 | 对应测试目标的 `.hex` |

**不要把 `Tests` 里的独立测试固件当正式产品固件长期运行。**

---

## 9. 第一次上电后应该看到什么

正式固件的 FreeRTOS `systemTask` 会进入：

```c
App_Run(argument);
```

`App_Run()` 依次初始化：

1. Platform；
2. RobotState；
3. MotorOutput；
4. ChassisController；
5. AB 霍尔编码器或 MT6701；
6. USART1 通信服务；
7. USART2 IMU 服务；
8. 三路 ToF 服务。

任一关键初始化失败，程序不会“带故障继续运动”，而会进入故障/停止路径。

初始化完成后，每 `APP_SYSTEM_PERIOD_MS`，当前默认 **10 ms**，执行一次：

```text
更新 RobotState
→ 更新轮速反馈
→ 读取最新速度命令
→ 读取 IMU 航向
→ ChassisController 计算
→ MotorOutput 设置左右轮
→ MotorOutput 再次执行安全复核
```

---

## 10. 上位机 UART 接口

### 10.1 串口参数

正式底盘主通信口：

```text
USART1
921600 baud
8 data bits
No parity
1 stop bit
No hardware flow control
```

即常写的：

```text
921600, 8N1
```

IMU 使用 USART2，当前也固定为 921600。上位机不要误把 IMU 串口当成底盘协议串口。

### 10.2 V2 帧结构

```text
AA 55 VER TYPE SEQ FLAGS LEN_L LEN_H PAYLOAD... CRC_L CRC_H
```

主要规则：

- 帧头：`0xAA 0x55`；
- 版本：`0x02`；
- 多字节字段：小端；
- 最大 payload：64 字节；
- CRC：CRC16-Modbus；
- CRC 覆盖 `VER` 到 `PAYLOAD`；
- CRC 低字节先发；
- `SEQ` 为 8 位序号并允许回绕。

完整协议请以：

**[uart_protocol_v2.md](uart_protocol_v2.md)**

为准。

### 10.3 最常用消息

上位机 → STM32：

| Type | 名称 | 用途 |
| --- | --- | --- |
| `0x10` | `CMD_CHASSIS_TWIST` | 连续速度命令 |
| `0x11` | `CMD_MODE` | STANDBY/ACTIVE/MANUAL 等模式 |
| `0x12` | `CMD_PARAM_SET` | 运行参数设置 |
| `0x13` | `CMD_PARAM_GET` | 参数查询 |
| `0x14` | `CMD_TIME_SYNC` | 时间同步 |
| `0x1F` | `CMD_ESTOP` | 急停/释放急停 |

STM32 → 上位机：

| Type | 名称 | 用途 |
| --- | --- | --- |
| `0x80` | `TELEM_BASE_STATE` | 状态、故障、命令年龄 |
| `0x81` | `TELEM_WHEEL_ODOM` | 左右轮速度/计数/底盘速度 |
| `0x82` | `TELEM_IMU` | IMU 数据 |
| `0x83` | `TELEM_TOF` | 三路距离和阻挡状态 |
| `0x85` | `EVENT_FAULT` | 故障事件 |
| `0x86` | `ACK` | 成功应答 |
| `0x87` | `NACK` | 拒绝/错误应答 |
| `0x88` | `PARAM_VALUE` | 参数读取结果 |

`0x84 TELEM_BATTERY` 目前保留编号，但当前工程还没有真实电池采样，不会正常调度发送。

---

## 11. 上位机正确的“让车动起来”流程

> 本节假设研发已经完成台架测试，并把 `APP_MOTION_OUTPUT_ENABLED` 改为 `1U`。如果仍为 `0U`，下面的运动使能请求会被安全门禁阻止。

### 11.1 为什么不能只发 ACTIVE

固件要求运动模式切换前已经存在**新鲜的速度命令**，避免一次孤立的 `ACTIVE` 恢复很久以前的旧速度。

推荐顺序：

1. 建立 USART1 921600 连接；
2. 接收并解析基础遥测；
3. 先发送一条低速 `CMD_CHASSIS_TWIST`；
4. 紧接着发送 `CMD_MODE = ACTIVE` 或 `MANUAL`；
5. 持续周期发送新的 `CMD_CHASSIS_TWIST`；
6. 停车时把速度逐渐发到 0，或切 `STANDBY`；
7. 紧急情况使用 `CMD_ESTOP`。

### 11.2 速度单位

`CMD_CHASSIS_TWIST` 使用：

```text
线速度 vx       mm/s
角速度 wz       mrad/s
线加速度限制    mm/s²
角加速度限制    mrad/s²
TTL              ms
```

例如：

- `vx = 100` 表示前进 100 mm/s，也就是 0.1 m/s；
- `wz = 500` 表示 500 mrad/s，也就是 0.5 rad/s。

### 11.3 当前硬上限

默认配置：

```text
APP_MAX_LINEAR_MM_PER_S       = 250 mm/s
APP_MAX_ANGULAR_MRAD_PER_S    = 1000 mrad/s
```

即上位机即使发送更大数值，控制层仍会执行系统限幅。

### 11.4 命令超时

默认：

```text
APP_COMMAND_TIMEOUT_MS = 250 ms
```

速度命令必须持续刷新。超过有效时间后，系统不会继续保持旧命令。

不要把“只发一帧速度，让车一直走”当作正常控制方式。

### 11.5 序号规则

固件采用 latest-value 控制，不是 FIFO 命令队列。

序号按模 256 比较：

- 差值 `1..127`：新命令；
- 差值 `0`：重复帧；
- 差值 `128..255`：旧命令。

重复帧不会重复执行业务，也不会刷新运动 TTL。

---

## 12. `CMD_CHASSIS_TWIST` 最小字段说明

payload 固定 12 字节：

| 偏移 | 字段 | 类型 | 单位 |
| --- | --- | --- | --- |
| 0 | `vx_mm_s` | int16 | mm/s |
| 2 | `wz_mrad_s` | int16 | mrad/s |
| 4 | `ax_mm_s2` | int16 | mm/s² |
| 6 | `aw_mrad_s2` | int16 | mrad/s² |
| 8 | `ttl_ms` | uint16 | ms |
| 10 | `flags` | uint8 | bit |
| 11 | `reserved` | uint8 | 必须为 0 |

flags：

```text
bit0 HOLD_YAW
bit1 SOFT_STOP
bit2 RESET_INTEGRATOR
```

如果客户暂时不用特殊功能，可先全部设 0。

---

## 13. 模式、急停和故障

### 13.1 RobotState 状态

固件内部状态：

```text
BOOT
STANDBY
ACTIVE
FAULT
ESTOP
```

### 13.2 常见模式

通信模式包括：

```text
0 STANDBY
1 ACTIVE
2 MANUAL
3 DOCK_ASSIST
4 FAULT_RESET
5 ESTOP_ASSERT
6 ESTOP_RELEASE
```

### 13.3 急停不是普通停车

急停被锁存后：

- 电机运动输出被禁止；
- 系统进入 ESTOP；
- 释放急停不会自动重新进入 ACTIVE；
- 上位机必须重新建立安全状态和运动模式。

### 13.4 主要故障位

```text
ROBOT_FAULT_COMMAND_TIMEOUT
ROBOT_FAULT_SCHEDULER
ROBOT_FAULT_CONTROL_OVERRUN
ROBOT_FAULT_HARDWARE
ROBOT_FAULT_COMMUNICATION
ROBOT_FAULT_OBSTACLE_SENSOR
ROBOT_FAULT_IMU_SENSOR
ROBOT_FAULT_ESTOP
ROBOT_FAULT_INTERNAL
```

客户调试时应优先查看 `TELEM_BASE_STATE.active_faults`，不要只看“电机为什么不转”。

---

## 14. 常用配置文件 `app_config.h`

文件：

```text
Firmware/App/Inc/app_config.h
```

### 14.1 机械尺寸

```c
#define APP_WHEEL_DIAMETER_MM       130U
#define APP_WHEEL_CIRCUMFERENCE_MM  408
#define APP_TRACK_WIDTH_MM          300
```

控制计算实际使用轮周长和轮距。

更换轮胎或机械结构后必须重新标定，否则里程计、轮速换算和转向都会有系统误差。

### 14.2 轮速 PID

```c
#define APP_WHEEL_SPEED_CONTROLLER_KP 1000
#define APP_WHEEL_SPEED_CONTROLLER_KI 0
#define APP_WHEEL_SPEED_CONTROLLER_KD 0
```

代码中 PID 参数采用缩放表示，注释说明实际值需要除以 10000。

没有台架数据时，不要随意把 Kp 放大数十倍。

### 14.3 航向保持

```c
#define APP_HEADING_HOLD_ENABLED true
```

当命令设置 `HOLD_YAW`，同时满足线速度阈值、角速度死区和有效 IMU 航向反馈时，控制器可启用 yaw hold。

### 14.4 速度上限

```c
#define APP_MAX_LINEAR_MM_PER_S      250
#define APP_MAX_ANGULAR_MRAD_PER_S  1000
```

客户第一次落地测试建议从远低于上限的速度开始。

### 14.5 编码器类型选择

```c
#define APP_USE_MAGNETIC_ENCODER 0U
```

- `0U`：使用 AB 霍尔编码器；
- `1U`：使用 MT6701 磁编码器。

改完必须重新编译烧录。

### 14.6 电机/编码器方向反转

```c
#define APP_MOTOR_LEFT_DIRECTION_INVERTED    false
#define APP_MOTOR_RIGHT_DIRECTION_INVERTED   false
#define APP_ENCODER_LEFT_DIRECTION_INVERTED  false
#define APP_ENCODER_RIGHT_DIRECTION_INVERTED false
```

正确原则：

- 上位机发正线速度时，左右轮都应产生“前进”机械方向；
- 轮子实际向前转时，对应编码器速度也应为正。

如果电机正方向错误，改 `APP_MOTOR_*_DIRECTION_INVERTED`。

如果轮子方向正确但编码器符号相反，改 `APP_ENCODER_*_DIRECTION_INVERTED`。

不要用 PID 符号或上位机乘负号来掩盖底层方向配置错误。

### 14.7 ToF 阈值

默认：

```text
前方停止 300 mm，释放 400 mm
侧方停止 200 mm，释放 300 mm
```

停止阈值和释放阈值之间有滞回，避免距离在边界附近来回抖动。

### 14.8 遥测周期

默认：

```text
基础状态 100 ms
轮速/里程计 20 ms
IMU 20 ms
ToF 50 ms
```

不要为了“数据越快越好”把所有遥测都设成 1 ms，这会增加串口和任务负担。

---

## 15. 独立电机测试固件

正式上车前必须建议做一次。

### 15.1 打开测试目标

在仓库根目录：

```powershell
cmake --preset Debug -DBUILD_MOTOR_TEST_FIRMWARE=ON
```

### 15.2 编译 RZ7889 电机测试

```powershell
cmake --build --preset Debug --target JINGFANG_motor_test --parallel
```

该目标构建后会自动生成 `.elf` 和 `.hex`。

通常可在 `build/Debug/Tests/MotorTest/` 附近找到对应目标文件；如果不确定，在 `build/Debug` 中搜索：

```text
JINGFANG_motor_test.hex
```

### 15.3 另一个测试目标

工程还保留：

```text
JINGFANG_tb6612_motor_test
```

它只用于独立 TB6612 测试，不进入正式 `JINGFANG_robot` 固件。除非你的硬件明确是 TB6612，否则不要烧这个目标。

### 15.4 电机测试必须悬空轮

检查：

- 左轮是否按预期方向转；
- 右轮是否按预期方向转；
- 0 占空比是否停止；
- 正负方向切换是否正确；
- 电机驱动无异常发热；
- 电源电流是否正常。

如果方向不对，先改方向配置，不要直接落地测试。

---

## 16. 独立传感器硬件测试固件

### 16.1 启用目标

```powershell
cmake --preset Debug -DBUILD_HARDWARE_TEST_FIRMWARES=ON
```

### 16.2 可用目标

| 目标 | 用途 |
| --- | --- |
| `JINGFANG_encoder_hw_test` | AB 霍尔编码器 |
| `JINGFANG_mt6701_hw_test` | MT6701 磁编码器 |
| `JINGFANG_imu_hw_test` | IMU |
| `JINGFANG_tof_hw_test` | 三路 ToF |
| `JINGFANG_uart_stress_hw_test` | UART DMA 压力测试 |
| `JINGFANG_uart_text_hw_test` | UART 文本测试 |

例如编译 IMU：

```powershell
cmake --build --preset Debug --target JINGFANG_imu_hw_test --parallel
```

编译 ToF：

```powershell
cmake --build --preset Debug --target JINGFANG_tof_hw_test --parallel
```

独立硬件测试目标会在链接后自动生成 HEX，方便直接烧录。

完成测试后，记得重新烧回正式：

```text
JINGFANG_robot.elf / JINGFANG_robot.hex
```

---

## 17. 主机单元测试（开发人员可选）

这一节不是客户烧录必需步骤，主要用于修改源码后的软件回归。

主机测试不使用 Arm 编译器，而使用电脑上的本地 C 编译器。

如果电脑已经有 GCC/Clang/MSVC，可执行：

```powershell
cmake -S Tests -B build/host-tests -G Ninja
cmake --build build/host-tests --parallel
ctest --test-dir build/host-tests --output-on-failure
```

测试覆盖协议、CRC、命令序列、参数、状态机、运动学、控制器、编码器、IMU、避障等模块。

如果客户电脑没有桌面 C 编译器，可以跳过这一节，不影响 STM32 固件正常交叉编译。

---

## 18. 软件 API：应该调用哪一层

如果客户需要二次开发 STM32 端功能，请尽量使用 `Firmware/Services/Inc` 和 `Firmware/Control/Inc` 暴露的接口，而不是直接进入底层驱动内部。

### 18.1 应用入口

```c
void App_Run(void *argument);
```

文件：

```text
Firmware/App/Inc/app.h
```

正常产品无需自己再次调用。FreeRTOS 的 `systemTask` 已经调用它。

### 18.2 通信服务

头文件：

```text
Firmware/Services/Inc/communication.h
```

主要接口：

```c
bool Communication_Start(uint16_t max_fragment_length);
CommunicationStats Communication_GetStats(void);
```

`Communication_Start()` 已由 `App_Run()` 调用。普通业务不要重复启动。

`Communication_GetStats()` 可用于诊断：

- 有效帧数；
- 长度错误；
- CRC 错误；
- 协议版本错误；
- UART 错误；
- DMA 覆盖丢字节。

### 18.3 RobotState

头文件：

```text
Firmware/Services/Inc/robot_state.h
```

常用：

```c
RobotStateSnapshot RobotState_GetSnapshot(uint32_t now_ms);
bool RobotState_IsMotionAllowed(uint32_t now_ms);
void RobotState_RaiseFault(RobotFaultMask faults);
void RobotState_ClearFaults(RobotFaultMask faults);
void RobotState_AssertEstop(void);
void RobotState_ReleaseEstop(void);
```

新功能涉及运动安全时，应接入 RobotState，而不是自己增加一个与状态机无关的全局 bool。

### 18.4 AB 编码器

头文件：

```text
Firmware/Services/Inc/encoder.h
```

主要接口：

```c
bool Encoder_Start(const EncoderConfig *config);
void Encoder_Update(uint32_t now_ms);
bool Encoder_GetSnapshot(EncoderSnapshot *snapshot);
bool Encoder_GetWheelSpeedFeedback(WheelSpeedFeedbackSnapshot *feedback);
```

正式应用已经周期调用 `Encoder_Update()`。如果只是读取结果，请调用快照接口，不要再次初始化硬件。

### 18.5 MT6701

服务层文件：

```text
Firmware/Services/Inc/magnetic_encoder.h
```

底层设备文件：

```text
Firmware/Devices/MT6701/Inc/mt6701.h
Firmware/Devices/MT6701/Inc/mt6701_board.h
```

正常 App 通过 `APP_USE_MAGNETIC_ENCODER` 在 AB 霍尔和 MT6701 之间二选一，上层控制器得到统一的 `WheelSpeedFeedbackSnapshot`。

### 18.6 IMU

头文件：

```text
Firmware/Services/Inc/imu.h
```

主要接口：

```c
bool Imu_Start(const ImuConfig *config);
bool Imu_GetSnapshot(ImuSnapshot *snapshot);
ImuStats Imu_GetStats(void);
```

读取姿态时使用 `Imu_GetSnapshot()`，不要直接从 UART DMA buffer 取数据。

### 18.7 ToF / 避障

头文件：

```text
Firmware/Services/Inc/obstacle.h
```

主要接口：

```c
bool Obstacle_Start(const ObstacleConfig *config);
bool Obstacle_GetSnapshot(ObstacleSnapshot *snapshot);
```

快照包含：

- front/left/right 距离；
- valid mask；
- blocked mask；
- unavailable mask；
- 厂商 range status；
- 样本时间戳。

### 18.8 底盘运动学

头文件：

```text
Firmware/Control/Inc/chassis_kinematics.h
```

接口：

```c
bool ChassisKinematics_TwistToWheelSetpoint(...);
bool ChassisKinematics_WheelFeedbackToTwist(...);
```

它是纯控制数学层。不要在这里读 UART、GPIO 或 FreeRTOS 对象。

### 18.9 底盘控制器

头文件：

```text
Firmware/Control/Inc/chassis_controller.h
```

主要接口：

```c
bool ChassisController_Init(...);
void ChassisController_Reset(...);
bool ChassisController_Update(...);
```

`Update()` 输入：

- 最新 ChassisCommand；
- 左右轮反馈；
- IMU 航向反馈；
- 当前毫秒时间。

输出：

- 限幅后的 twist；
- 航向修正；
- 左右轮目标；
- 左右轮 PID 输出；
- 命令/反馈有效性诊断。

正式 App 已经维护唯一的主控制器实例。普通业务不要创建第二套同时驱动电机的控制环。

### 18.10 协议编解码

头文件：

```text
Firmware/Protocol/Inc/chassis_protocol.h
```

主要接口：

```c
bool ChassisProtocolParser_Init(...);
size_t ChassisProtocolParser_Process(...);
bool ChassisProtocol_EncodeFrame(...);
```

它支持 DMA 环形流上的零拷贝 payload view。解析回调中的 payload 指针只在回调期间有效，不要把指针保存到以后使用。

---

## 19. 工程目录：哪些能改，哪些尽量别改

### 19.1 `Firmware/App`

**最常改。**

- `app_config.h`：产品配置；
- `app.c`：启动顺序和唯一主控制链。

### 19.2 `Firmware/Services`

业务服务层。

适合新增：

- 新传感器服务；
- 新安全状态；
- 新遥测聚合；
- 新业务状态机。

### 19.3 `Firmware/Control`

尽量保持硬件无关。

适合新增：

- 控制器；
- 滤波；
- 运动学；
- 限幅和估计器。

### 19.4 `Firmware/Devices`

设备驱动。

适合放具体芯片：

- RZ7889；
- AB 编码器板级驱动；
- Hiwonder IMU；
- MT6701；
- VL53L0X / VL53L1X。

### 19.5 `Firmware/Platform`

STM32 HAL 适配。

普通客户尽量不要改。这里涉及：

- I2C；
- UART DMA；
- DMA ring cursor；
- CRC；
- 系统时间和 panic。

### 19.6 `Core/Drivers/Middlewares`

大部分来自 STM32CubeMX / STM32 HAL / FreeRTOS。

如果只是调速度、轮径、协议或传感器，不要先修改这里。

修改 `.ioc` 并重新生成代码前，应先提交/备份当前工程，避免覆盖人工代码。

---

## 20. 常见问题排查

### 20.1 `cmake --preset Debug` 找不到 Ninja

现象：

```text
CMake was unable to find a build program corresponding to "Ninja"
```

处理：

1. 安装 Ninja；
2. 确认 `ninja --version` 正常；
3. 关闭并重新打开 PowerShell；
4. 删除 `build/Debug` 后重新执行 `cmake --preset Debug`。

### 20.2 找不到 `arm-none-eabi-gcc`

现象：

```text
arm-none-eabi-gcc: command not found
```

处理：

1. 找到 Arm GNU Toolchain 的 `bin` 目录；
2. 加入系统 PATH；
3. 新终端执行 `arm-none-eabi-gcc --version`；
4. 删除 `build/Debug` 再配置。

### 20.3 编译成功但不知道文件在哪里

正式 Debug：

```text
build/Debug/JINGFANG_robot.elf
```

正式 Release：

```text
build/Release/JINGFANG_robot.elf
```

测试固件可直接在 `build/Debug` 搜索对应目标名，例如：

```text
JINGFANG_imu_hw_test.hex
```

### 20.4 烧录成功但电机不转

首先检查：

```c
#define APP_MOTION_OUTPUT_ENABLED 0U
```

如果仍为 0，这是**正常安全行为**，不是故障。

如果已经为 1，再依次检查：

1. 是否持续收到新鲜 `CMD_CHASSIS_TWIST`；
2. 是否正确切到 ACTIVE/MANUAL；
3. `TELEM_BASE_STATE.robot_state`；
4. `active_faults`；
5. `motion_inhibits`；
6. `motion_allowed`；
7. ESTOP 是否锁存；
8. 编码器反馈是否有效；
9. ToF 是否认为前方被阻挡；
10. 电机动力电源和驱动是否正常。

### 20.5 车一使能就马上停

常见原因：

- 速度命令没有持续发送；
- 250 ms 命令超时；
- 编码器反馈过期；
- ToF unavailable/blocked；
- RobotState 进入 FAULT；
- IMU/通信/调度相关故障。

不要第一时间把超时改成几秒来“解决”，先找上位机为什么没有按周期发命令。

### 20.6 车前进时左右轮一个正一个负

先悬空轮。

检查：

```c
APP_MOTOR_LEFT_DIRECTION_INVERTED
APP_MOTOR_RIGHT_DIRECTION_INVERTED
```

让逻辑正速度对应真实车辆前进。

### 20.7 电机方向对，但里程计方向反

检查：

```c
APP_ENCODER_LEFT_DIRECTION_INVERTED
APP_ENCODER_RIGHT_DIRECTION_INVERTED
```

电机方向配置和编码器方向配置是两件事。

### 20.8 UART 完全收不到数据

依次检查：

- 是否连接 USART1，而不是 USART2；
- 波特率是否 921600；
- TX/RX 是否交叉；
- GND 是否共地；
- 8N1 是否正确；
- 上位机是否发送二进制数据而不是十六进制字符串文本；
- CRC 是否 CRC16-Modbus；
- LEN 是否只表示 payload 长度；
- 多字节字段是否小端。

可读取 `Communication_GetStats()` 或基础遥测诊断 CRC/长度/UART/DMA 错误。

### 20.9 能收到帧但总是 NACK

检查 NACK 的 `status`：

```text
0 OK
1 BAD_LENGTH
2 BAD_RANGE
3 BAD_STATE
4 BUSY
5 DENIED
6 UNKNOWN_TYPE
7 INTERNAL
```

再检查 `detail`。

常见情况：

- reserved 字段没有填 0；
- payload 长度不对；
- 当前状态不允许使能；
- `SAVE` 参数标志被拒绝，因为当前没有非易失参数保存；
- 参数类型或范围错误。

### 20.10 PARAM_SET 为什么保存不了

当前固件没有实现非易失参数存储。

`SAVE` 会返回 `DENIED`，这是设计行为。

目前可写的是部分运行时参数，掉电后会恢复编译配置。需要永久参数保存时，应另外实现 Flash/EEPROM 参数服务，不能假设现有 `PARAM_SET` 已经落盘。

### 20.11 电池遥测为什么没有

协议保留 `TELEM_BATTERY (0x84)`，但当前工程尚未接入真实电压/电流/SOC 采样，因此不会正常调度电池帧。

不要在上位机把“没收到 0x84”直接判成整机通信故障。

---

## 21. 修改代码后的最低验证要求

### 21.1 只改文档

不需要烧录。

### 21.2 只改 `app_config.h`

至少：

1. Debug 全量编译成功；
2. 烧录；
3. 检查基础遥测；
4. 如果涉及电机/编码器/速度/PID，做悬空轮测试。

### 21.3 改协议

至少：

- `chassis_protocol_test`；
- `communication_codec_test`；
- `communication_command_sequence_test`；
- 实机 UART 测试；
- 与上位机同步升级协议实现。

协议字段一旦改变，应同步更新：

```text
Docs/uart_protocol_v2.md
Firmware/Protocol/Inc/chassis_protocol.h
上位机协议代码
相关测试
```

### 21.4 改控制器/PID/运动学

至少：

- 主机单元测试；
- 悬空轮；
- 低速直线；
- 低速原地转向；
- 命令超时；
- 急停；
- 编码器断开/异常反馈安全测试。

---

## 22. 给上位机开发人员的最小集成清单

如果客户只负责 RK3576/ROS2，不修改 STM32，至少要完成：

- [ ] 打开 USART1，921600 8N1；
- [ ] 实现 V2 帧打包；
- [ ] 实现 CRC16-Modbus；
- [ ] `SEQ` 每条新命令递增并允许 255→0 回绕；
- [ ] 持续发送 `CMD_CHASSIS_TWIST`；
- [ ] 实现 `CMD_MODE`；
- [ ] 实现 `CMD_ESTOP`；
- [ ] 解析 `TELEM_BASE_STATE`；
- [ ] 解析 `TELEM_WHEEL_ODOM`；
- [ ] 解析 `TELEM_IMU`；
- [ ] 解析 `TELEM_TOF`；
- [ ] 解析 ACK/NACK；
- [ ] 对 active_faults、motion_inhibits、estop_latched 做 UI 告警；
- [ ] 通信断开后上位机自身也进入停车/不可使能状态；
- [ ] 不依赖 `TELEM_BATTERY`，直到 MCU 真实电池采样实现。

ROS2 推荐映射：

```text
/cmd_vel            → CMD_CHASSIS_TWIST
模式/人工控制        → CMD_MODE
急停                 → CMD_ESTOP
TELEM_WHEEL_ODOM     → odom / 融合输入
TELEM_IMU            → imu / 融合输入
TELEM_TOF            → 近距离避障/回仓输入
TELEM_BASE_STATE     → 状态面板/故障管理
```

---

## 23. 给 STM32 二次开发人员的最小规范

新增模块时建议遵循：

1. 芯片寄存器/厂商 API 放 `Devices`；
2. HAL/RTOS 适配放 `Platform`；
3. 设备状态聚合、线程、快照放 `Services`；
4. 数学控制逻辑放 `Control`；
5. 线上格式放 `Protocol`；
6. 总体装配和参数放 `App`；
7. 对外头文件放各模块 `Inc`；
8. 复杂实现和内部共享结构不要塞进公共头文件；
9. ISR 只做必要采集/通知，不在中断里跑复杂协议业务；
10. 共享实时数据尽量通过现有快照/mailbox 模式传递；
11. 任何失败路径都要考虑“电机应该做什么”；
12. 新协议、新状态、新参数必须同步文档和测试。

---

## 24. 现场交付建议

给不熟悉软件的客户交付时，建议固定版本，不要让客户直接使用不断变化的 `main`。

一次正式交付至少给出：

```text
1. 固件版本号 / Git commit
2. JINGFANG_robot.hex 或 .elf
3. 本使用手册
4. uart_protocol_v2.md
5. 当前 app_config.h 参数表
6. 板卡接线图/接口定义
7. 已验证的上位机程序版本
8. 首次上电/急停/恢复操作说明
```

如果客户只需要使用而不需要二次开发，最好直接给已验证的 HEX，并把“重新编译”作为高级操作，不要求现场人员每次自己构建源码。

---

## 25. 快速命令备忘

### 正式 Debug

```powershell
cmake --preset Debug
cmake --build --preset Debug --parallel
```

### 转 HEX

```powershell
arm-none-eabi-objcopy -O ihex build/Debug/JINGFANG_robot.elf build/Debug/JINGFANG_robot.hex
```

### 正式 Release

```powershell
cmake --preset Release
cmake --build --preset Release --parallel
```

### 电机测试

```powershell
cmake --preset Debug -DBUILD_MOTOR_TEST_FIRMWARE=ON
cmake --build --preset Debug --target JINGFANG_motor_test --parallel
```

### 编码器测试

```powershell
cmake --preset Debug -DBUILD_HARDWARE_TEST_FIRMWARES=ON
cmake --build --preset Debug --target JINGFANG_encoder_hw_test --parallel
```

### IMU 测试

```powershell
cmake --preset Debug -DBUILD_HARDWARE_TEST_FIRMWARES=ON
cmake --build --preset Debug --target JINGFANG_imu_hw_test --parallel
```

### ToF 测试

```powershell
cmake --preset Debug -DBUILD_HARDWARE_TEST_FIRMWARES=ON
cmake --build --preset Debug --target JINGFANG_tof_hw_test --parallel
```

### 软件单元测试

```powershell
cmake -S Tests -B build/host-tests -G Ninja
cmake --build build/host-tests --parallel
ctest --test-dir build/host-tests --output-on-failure
```

---

## 26. 文档索引

- [仓库首页 / 快速开始](../README.md)
- [UART V2 协议](uart_protocol_v2.md)
- [控制层说明](../Firmware/Control/README.md)
- [设备层说明](../Firmware/Devices/README.md)
- [AB 编码器说明](../Firmware/Devices/Encoder/README.md)
- [MT6701 说明](../Firmware/Devices/MT6701/README.md)
- [ToF 说明](../Firmware/Devices/ToF/README.md)

---

## 27. 出现问题时，先收集这 8 项信息

为了避免“车不动”“串口不行”这种无法定位的问题，反馈给研发时至少提供：

1. 使用的 Git commit / 交付版本；
2. `app_config.h` 是否修改过；
3. `APP_MOTION_OUTPUT_ENABLED` 当前值；
4. 烧录的是哪个文件名；
5. 完整编译错误日志或截图；
6. `TELEM_BASE_STATE` 中 state / faults / inhibits / motion_allowed；
7. 串口参数和接线；
8. 问题发生前上位机最后发送的命令类型、SEQ 和 payload。

有这些信息，绝大多数问题都可以快速区分为：编译环境、烧录、接线、协议、状态机、传感器或电机控制问题。
