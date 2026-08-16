# JINGFANG Robot SDK / 固件使用手册

> 面向客户、集成人员和二次开发人员的完整操作说明。
>
> **本文档以当前 `main` 分支和 2026-08-01 新板原理图为基线。** `old` 分支只保留旧板引脚和历史实测。若本文与旧截图或旧分支说明冲突，以当前 `main` 源码、`JINGFANG_robot.ioc` 和 `Firmware/App/Inc/app_config.h` 为准。

---

## 1. 这套工程是什么

JINGFANG Robot 固件运行在 **STM32H723** 主控上，使用 FreeRTOS，主要负责：

- 接收 RK3576 / ROS2 下发的底盘速度、模式、急停和参数命令；
- 读取左右轮 AB 霍尔或 MT6701 编码器；
- 读取 IMU；
- 读取左侧、左前、中前、右前、右侧五路 ToF；
- 执行差速底盘运动学和轮速 PID；
- 可选执行 IMU 航向保持；
- 管理命令超时、故障、急停和避障安全状态；
- 驱动左右 RZ7889 电机；
- 通过 USART3 回传底盘状态、轮速里程计、IMU 和 ToF 遥测。

工程软件分层：

```text
App
  启动、总配置、固定周期主控制链

Services
  通信、状态机、编码器、IMU、ToF、命令邮箱

Control
  运动学、PID、轮速闭环、电机输出

Protocol
  UART V2 帧编解码

Devices
  电机、编码器、IMU、ToF 具体器件驱动

Platform
  STM32 HAL、I2C、UART DMA、CRC、系统时间

Core / Drivers / Middlewares
  STM32CubeMX、HAL、FreeRTOS 生成或第三方代码
```

普通客户通常只需要：

1. 编译；
2. 烧录；
3. 修改 `Firmware/App/Inc/app_config.h`；
4. 在上位机实现 UART V2 协议。

---

## 2. 第一次使用前必须知道的安全限制

### 2.1 正式固件默认禁止真实运动输出

当前：

```c
#define APP_MOTION_OUTPUT_ENABLED 0U
```

文件：

```text
Firmware/App/Inc/app_config.h
```

`0U` 表示：

- 可以启动系统；
- 可以收发 UART；
- 可以读取编码器、IMU、ToF；
- 可以发送遥测；
- **正式通信链不会允许电机真正进入运动状态。**

这是安全门禁，不是程序错误。

只有完成以下验证后，项目负责人才能考虑改为：

```c
#define APP_MOTION_OUTPUT_ENABLED 1U
```

### 2.2 推荐首次调试顺序

请按顺序执行：

1. 电机动力电源先断开；
2. 确认 STM32 可以正常连接和烧录；
3. 编译正式 Debug 固件；
4. 烧录后只验证 USART3 通信和遥测；
5. 独立验证编码器；
6. 独立验证 IMU；
7. 独立验证 ToF；
8. 车轮悬空后运行电机测试；
9. 如使用升降杆，单独运行 `LiftTest`；
10. 检查电机方向和编码器正负号；
11. 验证急停和命令超时；
12. 最后才允许开启正式运动门禁；
13. 首次落地只允许低速测试。

### 2.3 不要绕过安全链

正式运动链：

```text
USART3 命令
   ↓
Communication
   ↓
ChassisCommandMailbox
   ↓
RobotState
   ↓
ChassisController
   ↓
MotorOutput
   ↓
RZ7889
```

不要为了“先让电机转起来”直接在业务代码里写 TIM/PWM。

---

## 3. 客户电脑需要安装的软件

推荐 Windows 10/11。

必装：

| 软件 | 用途 |
| --- | --- |
| Git | 下载/更新源码 |
| CMake 3.22+ | 配置工程 |
| Ninja | 实际执行编译 |
| Arm GNU Toolchain | STM32 交叉编译 |
| STM32CubeProgrammer | ST-LINK 烧录 |

可选：

| 软件 | 用途 |
| --- | --- |
| VS Code / CLion | 看代码、修改配置 |
| STM32CubeMX | 修改 `.ioc`，仅高级开发使用 |

### 3.1 安装完成后先检查环境

PowerShell 中执行：

```powershell
git --version
cmake --version
ninja --version
arm-none-eabi-gcc --version
arm-none-eabi-objcopy --version
```

每一条都应该显示版本号。

如果出现：

```text
arm-none-eabi-gcc: command not found
```

或 Windows 提示“不是内部或外部命令”，说明 Arm Toolchain 的 `bin` 没有加入 `PATH`。

找到包含：

```text
arm-none-eabi-gcc.exe
arm-none-eabi-objcopy.exe
```

的目录，将该目录加入系统 PATH，关闭并重新打开 PowerShell。

如果 CMake 报找不到 Ninja，则先确保：

```powershell
ninja --version
```

可以成功执行。

---

## 4. 获取 `main` 分支源码

### 4.1 推荐方式：Git

```powershell
git clone https://github.com/Elaina1911/JINGFANG_robot.git
cd JINGFANG_robot
git switch main
```

然后确认：

```powershell
git branch --show-current
```

应该输出：

```text
main
```

如果仓库已经克隆过：

```powershell
git fetch origin
git switch main
git pull origin main
```

### 4.2 不会 Git 的客户

可以直接从 GitHub 或 Gitee 下载 `main` 分支 ZIP。

ZIP 方式适合只使用、不提交代码的客户。

收到新版本后重新下载即可，不需要学习 `git pull`。

### 4.3 确认目录正确

仓库根目录至少应该看到：

```text
CMakeLists.txt
CMakePresets.json
JINGFANG_robot.ioc
Core/
Firmware/
Tests/
Docs/
```

后面的编译命令默认都在仓库根目录执行。

---

## 5. 最简单的正式固件编译方式

### 5.1 Debug 配置

执行：

```powershell
cmake --preset Debug
```

正常会创建：

```text
build/Debug/
```

### 5.2 编译

执行：

```powershell
cmake --build --preset Debug --parallel
```

成功后正式固件：

```text
build/Debug/JINGFANG_robot.elf
```

通常还会看到：

```text
build/Debug/JINGFANG_robot.map
```

### 5.3 需要 HEX 时

```powershell
arm-none-eabi-objcopy -O ihex build/Debug/JINGFANG_robot.elf build/Debug/JINGFANG_robot.hex
```

输出：

```text
build/Debug/JINGFANG_robot.hex
```

### 5.4 需要 BIN 时

```powershell
arm-none-eabi-objcopy -O binary build/Debug/JINGFANG_robot.elf build/Debug/JINGFANG_robot.bin
```

### 5.5 如何判断编译成功

确认：

- 终端最后没有 `FAILED`；
- 没有 `error:`；
- `build/Debug/JINGFANG_robot.elf` 存在。

---

## 6. Debug / Release 怎么选

工程预设：

```text
Debug
RelWithDebInfo
Release
MinSizeRel
```

第一次使用请用：

```text
Debug
```

发布固件可以使用：

```powershell
cmake --preset Release
cmake --build --preset Release --parallel
```

输出：

```text
build/Release/JINGFANG_robot.elf
```

不要把 Debug 和 Release 输出目录里的文件混在一起。

---

## 7. 修改代码后如何重新编译

普通 `.c/.h` 修改后直接：

```powershell
cmake --build --preset Debug --parallel
```

如果修改了 CMake 构建选项：

```powershell
cmake --preset Debug
cmake --build --preset Debug --parallel
```

如果缓存异常：

```powershell
cmake --build --preset Debug --target clean
cmake --preset Debug
cmake --build --preset Debug --parallel
```

仍不正常时，可以直接删除：

```text
build/Debug/
```

再重新配置和编译。

---

## 8. 烧录固件

### 8.1 推荐硬件

使用 ST-LINK / SWD。

至少连接：

```text
SWDIO
SWCLK
GND
VTref
```

必要时再连接：

```text
NRST
```

首次烧录时建议断开电机动力电源。

### 8.2 STM32CubeProgrammer 图形界面

1. 打开 STM32CubeProgrammer；
2. 右侧选择 `ST-LINK`；
3. 接口选择 SWD；
4. Connect；
5. 选择 `JINGFANG_robot.elf` 或 `.hex`；
6. Download / Program；
7. 等待 Verify 成功；
8. Reset；
9. 重新上电。

### 8.3 烧录哪个文件

| 场景 | 文件 |
| --- | --- |
| 正式 Debug | `build/Debug/JINGFANG_robot.elf` |
| 正式 Release | `build/Release/JINGFANG_robot.elf` |
| 手工转换 HEX | `build/Debug/JINGFANG_robot.hex` |
| 独立测试 | 对应测试目标 `.hex` |

**不要把 Tests 目录下的测试固件当正式产品固件长期运行。**

---

## 9. 正式固件启动后做什么

FreeRTOS `systemTask` 进入：

```c
App_Run(argument);
```

主要初始化顺序：

1. Platform；
2. RobotState；
3. MotorOutput；
4. ChassisController；
5. AB 霍尔或 MT6701；
6. USART3 通信；
7. USART2 IMU；
8. 五路 ToF。

初始化失败不会继续带故障运动，而会进入安全停止路径。

主控制周期：

```c
APP_SYSTEM_PERIOD_MS = 10 ms
```

主要循环：

```text
RobotState_Update
→ 更新轮速反馈
→ 读取最新命令
→ 读取 IMU 航向
→ ChassisController_Update
→ MotorOutput_SetDuty
→ MotorOutput_EnforceSafety
```

---

## 10. UART 上位机接口

### 10.1 串口参数

底盘主通信：

```text
USART3（PB10 TX、PB11 RX）
921600 baud
8 data bits
No parity
1 stop bit
No flow control
```

即：

```text
921600 8N1
```

IMU 使用 USART2，同样为 921600，不要接错。

### 10.2 V2 帧

```text
AA 55 VER TYPE SEQ FLAGS LEN_L LEN_H PAYLOAD... CRC_L CRC_H
```

规则：

- `VER = 0x02`；
- 多字节字段小端；
- 最大 payload 64 字节；
- CRC 为 CRC16-Modbus；
- CRC 覆盖 `VER..PAYLOAD`；
- CRC 低字节先发送。

完整字段定义见：

[Docs/uart_protocol_v2.md](Docs/uart_protocol_v2.md)

### 10.3 上位机常用命令

| Type | 名称 | 用途 |
| --- | --- | --- |
| `0x10` | `CMD_CHASSIS_TWIST` | 连续速度 |
| `0x11` | `CMD_MODE` | 模式 |
| `0x12` | `CMD_PARAM_SET` | 参数设置 |
| `0x13` | `CMD_PARAM_GET` | 参数读取 |
| `0x14` | `CMD_TIME_SYNC` | 时间同步 |
| `0x1F` | `CMD_ESTOP` | 急停 |

### 10.4 STM32 回传

| Type | 名称 |
| --- | --- |
| `0x80` | `TELEM_BASE_STATE` |
| `0x81` | `TELEM_WHEEL_ODOM` |
| `0x82` | `TELEM_IMU` |
| `0x83` | `TELEM_TOF` |
| `0x85` | `EVENT_FAULT` |
| `0x86` | `ACK` |
| `0x87` | `NACK` |
| `0x88` | `PARAM_VALUE` |

`0x84 TELEM_BATTERY` 目前仅保留编号，没有真实电池采样，不应等待它作为链路健康判断。

---

## 11. 正确让底盘进入运动的流程

> 只有研发已经把 `APP_MOTION_OUTPUT_ENABLED` 改成 `1U` 后，本节才可能真正驱动电机。

推荐顺序：

1. USART3 建立连接；
2. 上位机开始解析基础遥测；
3. 发送一条低速 `CMD_CHASSIS_TWIST`；
4. 再发送 `CMD_MODE = ACTIVE` 或 `MANUAL`；
5. 持续发送新的 `CMD_CHASSIS_TWIST`；
6. 正常停车时发送零速或切回 `STANDBY`；
7. 紧急情况使用 `CMD_ESTOP`。

为什么不能只发一次 ACTIVE？

因为固件要求使能前已经存在新鲜速度命令，防止恢复旧速度。

### 11.1 速度单位

```text
vx                mm/s
wz                mrad/s
ax                mm/s²
angular accel     mrad/s²
ttl               ms
```

例如：

```text
vx = 100     → 0.1 m/s
wz = 500     → 0.5 rad/s
```

### 11.2 当前速度硬上限

```c
#define APP_MAX_LINEAR_MM_PER_S       250
#define APP_MAX_ANGULAR_MRAD_PER_S   1000
```

### 11.3 命令超时

```c
#define APP_COMMAND_TIMEOUT_MS 250U
```

上位机必须周期发送控制命令。

不要设计成“发一帧速度后一直走”。

### 11.4 SEQ 规则

最新值控制，不是 FIFO。

模 256 半范围比较：

```text
差值 1..127    新帧
差值 0         重复帧
差值 128..255  旧帧
```

重复帧不会刷新运动 TTL。

---

## 12. CMD_CHASSIS_TWIST 快速说明

payload 12 字节：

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

客户如果暂时不用特殊功能，flags 全部写 0。

---

## 13. 状态、故障、急停

RobotState：

```text
BOOT
STANDBY
ACTIVE
FAULT
ESTOP
```

常用模式：

```text
0 STANDBY
1 ACTIVE
2 MANUAL
3 DOCK_ASSIST
4 FAULT_RESET
5 ESTOP_ASSERT
6 ESTOP_RELEASE
```

急停释放后不会自动重新 ACTIVE。

上位机必须重新确认状态并重新申请运动。

常见故障：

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

调试“车为什么不动”时，请先看：

```text
TELEM_BASE_STATE.robot_state
TELEM_BASE_STATE.active_faults
TELEM_BASE_STATE.motion_inhibits
TELEM_BASE_STATE.motion_allowed
```

---

## 14. `main` 分支当前关键配置

配置文件：

```text
Firmware/App/Inc/app_config.h
```

这是正式产品唯一的编译期配置入口。当前配置身份为：

```c
#define APP_CONFIG_VERSION       2U
#define APP_HARDWARE_REVISION    20260801U
```

`APP_CONFIG_VERSION` 在配置字段含义发生变化时递增，`APP_HARDWARE_REVISION` 用于防止把旧板参数误用于新板。该文件只放产品策略、标定值和功能选择；引脚、复用功能、DMA、中断及时钟必须同步修改 `JINGFANG_robot.ioc` 和相应 `*_board.c/h`。文件末尾带有编译期检查，非法的超时、PID 限幅、反馈源选择或 ToF 滞回配置会直接导致编译失败。

### 14.1 新板资源分配

当前 `main` 使用 2026-08-01 新板资源：

| 功能 | 外设与引脚 | 说明 |
| --- | --- | --- |
| 上位机协议 | USART3：PB10 TX、PB11 RX | 921600 8N1；RX/TX DMA |
| IMU | USART2：PD5 TX、PD6 RX | 固定 921600；RX DMA |
| 扩展串口 | USART1：PA9 TX、PA10 RX | 仅保留初始化，不启用 DMA/IRQ |
| 左轮 MT6701 | SPI1：PA5 SCK、PB4 MISO、PA4 CS | 正式轮速反馈 |
| 右轮 MT6701 | SPI2：PA12 SCK、PB14 MISO、PA11 CS | 正式轮速反馈 |
| 备用 AB 霍尔 | 左轮 PC5 A/PC4 B；右轮 PC7 A/PC6 B | 与 MT6701 二选一 |
| 左轮 RZ7889 | PA7 DRV1_FI、PA6 DRV1_BI | TIM3，5 kHz |
| 右轮 RZ7889 | PA3 DRV2_FI、PA2 DRV2_BI | TIM2，5 kHz |
| 升降杆 DRV3 | PA1 DRV3_FI、PA0 DRV3_BI | GPIO 高低电平，默认双低 |
| 中前 VL53L1X | I2C4：PF14 SCL、PF15 SDA；PD10 XSHUT | TOF1，400 kHz |
| 左前 VL53L0X | I2C2：PF1 SCL、PF0 SDA；PG4 XSHUT | TOF2，400 kHz |
| 右前 VL53L0X | I2C1：PB6 SCL、PB7 SDA；PG2 XSHUT | TOF3，400 kHz |
| 左侧 VL53L0X | I2C5：PC11 SCL、PC10 SDA；PD14 XSHUT | TOF4，400 kHz |
| 右侧 VL53L0X | I2C3：PA8 SCL、PC9 SDA；PD13 XSHUT | TOF5，400 kHz |

USART DMA 环形缓冲放在 RAM_D2，不得迁入 DTCM。五颗 ToF 各自独占一条 I2C 总线并保留默认地址 `0x29`。当前装配映射假定 TOF2/3 为左前/右前、TOF4/5 为左侧/右侧；若机械装配编号不同，只调整 `tof_board.c` 的板级绑定表。雷达只在板上过渡，不连接 MCU。旧板的 CubeMX 和板级引脚绑定只保留在 `old` 分支。

### 14.2 底盘尺寸

```c
#define APP_WHEEL_DIAMETER_MM       130U
#define APP_WHEEL_CIRCUMFERENCE_MM  408
#define APP_TRACK_WIDTH_MM          300
```

控制器实际使用轮周长和轮距。

换轮胎、改变轮距后必须重新标定。

### 14.3 轮速 PID

```c
#define APP_WHEEL_SPEED_CONTROLLER_KP 1000
#define APP_WHEEL_SPEED_CONTROLLER_KI 0
#define APP_WHEEL_SPEED_CONTROLLER_KD 0
```

注释定义实际增益需要除以 10000。

没有台架数据时不要大幅修改。

### 14.4 航向保持

```c
#define APP_HEADING_HOLD_ENABLED true
```

只有命令带 `HOLD_YAW` 且 IMU 航向有效时才会参与。

### 14.5 AB 霍尔 / MT6701 选择

```c
#define APP_USE_MAGNETIC_ENCODER 1U
```

```text
0 = AB 霍尔
1 = MT6701
```

当前新板正式固件选择两路 MT6701。只有明确改为 `0U` 并完成 AB 引脚与方向实测后，才使用 AB 霍尔反馈。

### 14.6 AB 霍尔备用标定

当前源码：

```c
#define APP_ENCODER_POLE_PAIRS 12U
#define APP_ENCODER_GEAR_RATIO 30U
#define APP_ENCODER_COUNTS_PER_REVOLUTION \
  (APP_ENCODER_POLE_PAIRS * 4U * APP_ENCODER_GEAR_RATIO)
```

因此：

```text
12 × 4 × 30 = 1440 count / 车轮机械圈
```

注意：这里不是“电机轴一圈”的计数，而是当前 30:1 减速之后的**车轮机械圈**计数基线。

### 14.7 当前方向配置

已经经过首轮离地实测：

```c
#define APP_MOTOR_LEFT_DIRECTION_INVERTED    true
#define APP_MOTOR_RIGHT_DIRECTION_INVERTED   false
#define APP_ENCODER_LEFT_DIRECTION_INVERTED  false
#define APP_ENCODER_RIGHT_DIRECTION_INVERTED false
```

含义：

- 左驱动电机逻辑方向已经反相；
- 右驱动电机保持默认；
- 左右编码器当前不反相。

**不要从 `old` 分支复制旧板方向或板级资源覆盖这里。**

正确判断方法：

1. 正线速度时左右轮机械方向都应对应整车前进；
2. 轮子机械向前旋转时编码器速度应为正。

如果电机机械方向错，改电机 inversion。

如果电机方向对但反馈符号错，改编码器 inversion。

### 14.8 ToF 阈值

```text
前方停止    300 mm
前方释放    400 mm
侧方停止    200 mm
侧方释放    300 mm
```

前方阈值同时用于左前、中前、右前三路，任一路阻挡都会触发下位机安全停车；侧方阈值只用于最外侧两路，阻挡结果回传给上位机但不冒充前方障碍。释放距离大于停止距离是为了形成滞回，避免抖动。

### 14.9 遥测周期

```text
基础状态      100 ms
轮速/里程计    20 ms
IMU             20 ms
ToF             50 ms
```

### 14.10 正式运动门禁

```c
#define APP_MOTION_OUTPUT_ENABLED 0U
```

这是现场最容易误判的配置，请每次交付前明确记录当前值。

---

## 15. 左右驱动电机独立测试

### 15.1 开启目标

```powershell
cmake --preset Debug -DBUILD_MOTOR_TEST_FIRMWARE=ON
```

### 15.2 编译

```powershell
cmake --build --preset Debug --target JINGFANG_motor_test --parallel
```

构建后会自动生成 `.elf` 和 `.hex`。

当前 `JINGFANG_motor_test` 是新板组合实测流程：先让 DRV3 升降杆上升 32 秒并双低停止，再读取两路 MT6701，以弱参数 PID 驱动底盘直行 7 秒。烧录前必须悬空左右轮、确认升降杆有完整安全行程，并连接电机动力电源。任何反馈方向、超速、反馈超时或堵转检查失败都会停止输出。

通常在：

```text
build/Debug/Tests/MotorTest/
```

附近。

如果找不到，直接在 `build/Debug` 搜索：

```text
JINGFANG_motor_test.hex
```

### 15.3 测试注意事项

必须悬空左右轮。

检查：

- 左右轮方向；
- 零命令是否停止；
- 正反切换；
- 电机驱动温度；
- 电源电流；
- 是否有异常噪声或机械卡滞。

### 15.4 TB6612 测试目标

工程还有：

```text
JINGFANG_tb6612_motor_test
```

它只用于 TB6612 独立验证，不是正式 RZ7889 产品固件。

硬件不是 TB6612 时不要烧这个目标。

---

## 16. 升降杆 DRV3 独立测试

当前 `main` 提供：

```text
Tests/LiftTest/
```

目标：

```text
JINGFANG_lift_test
```

这个测试：

- 不链接正式 App；
- 不运行底盘 PID；
- 不运行编码器、IMU、ToF；
- 不接收正式上位机控制；
- **不会让左右轮动作。**

### 16.1 当前 DRV3 引脚

```text
PA1 = DRV3_FI
PA0 = DRV3_BI
```

LiftTest 中作为 GPIO 使用，不做 PWM 调速。

### 16.2 已实测方向

当前接线：

```text
FI = 高
BI = 低
```

对应升降杆：

```text
上升
```

反向理论命令：

```text
FI = 低
BI = 高
```

停止：

```text
FI = 低
BI = 低
```

### 16.3 测试流程

当前独立测试：

1. 上电 coast 3 秒；
2. FI 高 / BI 低运行 32 秒；
3. FI/BI 双低；
4. 永久 coast；
5. 不自动重复。

### 16.4 编译 LiftTest

```powershell
cmake --preset Debug -DBUILD_LIFT_TEST_FIRMWARE=ON
cmake --build --preset Debug --target JINGFANG_lift_test --parallel
```

输出通常在：

```text
build/Debug/Tests/LiftTest/JINGFANG_lift_test.elf
build/Debug/Tests/LiftTest/JINGFANG_lift_test.hex
```

详细实机说明：

[Tests/LiftTest/README.md](Tests/LiftTest/README.md)

首次升降测试仍应准备快速断开电机电源。

---

## 17. 编码器 / IMU / ToF 独立硬件测试

先开启：

```powershell
cmake --preset Debug -DBUILD_HARDWARE_TEST_FIRMWARES=ON
```

可用目标：

| 目标 | 用途 |
| --- | --- |
| `JINGFANG_encoder_hw_test` | AB 霍尔 |
| `JINGFANG_mt6701_hw_test` | MT6701 |
| `JINGFANG_imu_hw_test` | IMU |
| `JINGFANG_tof_hw_test` | ToF |
| `JINGFANG_uart_stress_hw_test` | UART DMA 压测 |
| `JINGFANG_uart_text_hw_test` | UART 文本诊断 |

例如：

```powershell
cmake --build --preset Debug --target JINGFANG_encoder_hw_test --parallel
cmake --build --preset Debug --target JINGFANG_imu_hw_test --parallel
cmake --build --preset Debug --target JINGFANG_tof_hw_test --parallel
```

这些目标会自动生成同名 HEX。

测试完后不要忘记重新烧回：

```text
JINGFANG_robot.elf
```

或正式 HEX。

---

## 18. 主机单元测试

这部分主要给修改 STM32 源码的研发人员。

主机测试使用电脑本地 C 编译器，不使用 Arm GCC。

如果已有 GCC / Clang / MSVC：

```powershell
cmake -S Tests -B build/host-tests -G Ninja
cmake --build build/host-tests --parallel
ctest --test-dir build/host-tests --output-on-failure
```

覆盖：

- RobotState；
- CRC；
- UART V2 parser；
- 命令序列；
- 参数处理；
- 编码器；
- IMU；
- ToF；
- 运动学；
- 控制器。

客户电脑没有桌面 C 编译器时可以跳过，不影响 STM32 正式固件编译。

---

## 19. STM32 二次开发 API

普通二次开发优先使用 `Services` 和 `Control` 的公共头文件。

### 19.1 App

```c
void App_Run(void *argument);
```

文件：

```text
Firmware/App/Inc/app.h
```

FreeRTOS 已经调用，不要自己重复启动。

### 19.2 Communication

```c
bool Communication_Start(uint16_t max_fragment_length);
CommunicationStats Communication_GetStats(void);
```

文件：

```text
Firmware/Services/Inc/communication.h
```

统计包含：

- 有效协议帧；
- 长度错误；
- CRC 错误；
- 版本错误；
- UART 错误；
- DMA overrun。

### 19.3 RobotState

```c
RobotStateSnapshot RobotState_GetSnapshot(uint32_t now_ms);
bool RobotState_IsMotionAllowed(uint32_t now_ms);
void RobotState_RaiseFault(RobotFaultMask faults);
void RobotState_ClearFaults(RobotFaultMask faults);
void RobotState_AssertEstop(void);
void RobotState_ReleaseEstop(void);
```

文件：

```text
Firmware/Services/Inc/robot_state.h
```

新增安全功能应接入 RobotState，不要自己做旁路全局开关。

### 19.4 AB 编码器

```c
bool Encoder_Start(const EncoderConfig *config);
void Encoder_Update(uint32_t now_ms);
bool Encoder_GetSnapshot(EncoderSnapshot *snapshot);
bool Encoder_GetWheelSpeedFeedback(WheelSpeedFeedbackSnapshot *feedback);
```

文件：

```text
Firmware/Services/Inc/encoder.h
```

正式 App 已经维护更新周期，业务读取时只读快照。

### 19.5 MT6701

服务层：

```text
Firmware/Services/Inc/magnetic_encoder.h
```

设备层：

```text
Firmware/Devices/MT6701/Inc/mt6701.h
Firmware/Devices/MT6701/Inc/mt6701_board.h
```

### 19.6 IMU

```c
bool Imu_Start(const ImuConfig *config);
bool Imu_GetSnapshot(ImuSnapshot *snapshot);
ImuStats Imu_GetStats(void);
```

文件：

```text
Firmware/Services/Inc/imu.h
```

不要直接读 UART DMA buffer。

### 19.7 ToF

```c
bool Obstacle_Start(const ObstacleConfig *config);
bool Obstacle_GetSnapshot(ObstacleSnapshot *snapshot);
```

文件：

```text
Firmware/Services/Inc/obstacle.h
```

快照包括：

```text
left-side/left-front/front-center/right-front/right-side distance
valid_mask
blocked_mask
unavailable_mask
range status
sample timestamp
```

### 19.8 底盘运动学

```c
bool ChassisKinematics_TwistToWheelSetpoint(...);
bool ChassisKinematics_WheelFeedbackToTwist(...);
```

文件：

```text
Firmware/Control/Inc/chassis_kinematics.h
```

保持纯数学逻辑，不要在这里访问 UART/GPIO/FreeRTOS。

### 19.9 ChassisController

```c
bool ChassisController_Init(...);
void ChassisController_Reset(...);
bool ChassisController_Update(...);
```

文件：

```text
Firmware/Control/Inc/chassis_controller.h
```

正式 App 只维护一个主控制器实例。

### 19.10 协议编解码

```c
bool ChassisProtocolParser_Init(...);
size_t ChassisProtocolParser_Process(...);
bool ChassisProtocol_EncodeFrame(...);
```

文件：

```text
Firmware/Protocol/Inc/chassis_protocol.h
```

解析回调里的 payload view 只在回调期间有效，不要把内部 DMA 指针保存起来长期使用。

---

## 20. 哪些目录可以改

### `Firmware/App`

最常改。

- `app_config.h`：正式产品唯一编译期配置入口，包含版本、标定、功能选择和合法性检查；
- `app.c`：总体装配。

### `Firmware/Services`

适合业务服务、任务、状态快照和聚合。

### `Firmware/Control`

适合运动学、PID、滤波、控制算法。

### `Firmware/Protocol`

适合线上二进制格式。

协议变化必须同时修改上位机。

### `Firmware/Devices`

具体芯片驱动。

### `Firmware/Platform`

HAL / RTOS 平台适配。

普通客户不要随意改。

### `Core / Drivers / Middlewares`

大部分是 CubeMX / HAL / FreeRTOS 内容。

只是调轮径、PID、方向、ToF 阈值时不要先改这里。

修改 `.ioc` 并重新生成代码前必须先做 Git 提交或备份。

---

## 21. 常见问题排查

### 21.1 CMake 找不到 Ninja

现象：

```text
CMake was unable to find a build program corresponding to "Ninja"
```

处理：

```powershell
ninja --version
```

如果失败，安装 Ninja 并加入 PATH，然后删除 `build/Debug` 重新配置。

### 21.2 找不到 Arm GCC

```text
arm-none-eabi-gcc: command not found
```

处理：

1. 找到 Toolchain `bin`；
2. 加 PATH；
3. 新开 PowerShell；
4. 执行 `arm-none-eabi-gcc --version`；
5. 删除旧构建目录重新配置。

### 21.3 编译成功但不知道固件在哪

正式 Debug：

```text
build/Debug/JINGFANG_robot.elf
```

正式 Release：

```text
build/Release/JINGFANG_robot.elf
```

测试固件可在 `build/Debug` 搜索目标名。

### 21.4 烧录成功但车不动

第一件事检查：

```c
#define APP_MOTION_OUTPUT_ENABLED 0U
```

如果是 0，正式应用不运动是预期行为。

如果已经为 1，再检查：

1. Twist 是否持续发送；
2. 是否 ACTIVE/MANUAL；
3. `robot_state`；
4. `active_faults`；
5. `motion_inhibits`；
6. `motion_allowed`；
7. ESTOP；
8. 编码器反馈；
9. ToF blocked/unavailable；
10. 电机电源。

### 21.5 一使能就停

常见原因：

- 250 ms 命令超时；
- 上位机只发了一帧速度；
- 编码器反馈超时；
- ToF 阻挡；
- RobotState FAULT；
- 传感器故障。

不要先把超时改成几秒掩盖问题。

### 21.6 左右轮方向不对

`main` 当前：

```c
APP_MOTOR_LEFT_DIRECTION_INVERTED  = true
APP_MOTOR_RIGHT_DIRECTION_INVERTED = false
```

这是已经实测过的当前基线。

如果更换电机、驱动接线或机械方向，必须重新悬空验证。

### 21.7 轮子方向正确但编码器符号错

当前：

```c
APP_ENCODER_LEFT_DIRECTION_INVERTED  = false
APP_ENCODER_RIGHT_DIRECTION_INVERTED = false
```

必要时只修改对应编码器方向，不要通过上位机乘负号掩盖。

### 21.8 里程计比例明显不对

默认使用 MT6701 时检查左右磁编码器安装、方向和轮周长；如果显式切换为 AB 霍尔，再检查：

```text
APP_ENCODER_POLE_PAIRS = 12
APP_ENCODER_GEAR_RATIO = 30
APP_ENCODER_COUNTS_PER_REVOLUTION = 1440
```

同时检查轮周长：

```text
408 mm
```

### 21.9 UART 完全无数据

检查：

- 用的是 USART3，PB10 TX、PB11 RX；
- 921600；
- 8N1；
- TX/RX 交叉；
- 共地；
- 上位机发的是二进制字节，不是 ASCII 十六进制字符串；
- CRC16-Modbus；
- 小端；
- LEN 只统计 payload。

### 21.10 一直收到 NACK

status：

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

常见原因：

- reserved 没填 0；
- payload 长度错；
- 当前状态不允许；
- 参数范围错；
- 设置了当前不支持的 SAVE。

### 21.11 PARAM_SET 为什么掉电失效

当前没有实现非易失参数存储。

运行时参数重启后会回到编译配置。

`SAVE` 被拒绝是当前设计行为。

### 21.12 为什么没有电池遥测

`TELEM_BATTERY` 只是协议保留号。

当前没有真实电压、电流、SOC 采样，所以不会正常发送 0x84。

### 21.13 LiftTest 烧进去左右轮为什么没反应

这是正常的。

`JINGFANG_lift_test` 故意不运行左右底盘电机控制，只验证 DRV3 升降杆。

测试后请重新烧回正式固件。

---

## 22. 修改代码后的最低验证要求

只改文档：

```text
无需烧录
```

只改 `app_config.h`：

1. Debug 编译；
2. 烧录；
3. 看基础遥测；
4. 涉及电机、编码器、PID、速度时悬空验证。

改协议：

至少跑：

```text
chassis_protocol_test
communication_codec_test
communication_command_sequence_test
```

并同步：

```text
Docs/uart_protocol_v2.md
STM32 协议代码
上位机协议代码
测试
```

改控制器 / PID / 运动学：

至少验证：

- 主机单元测试；
- 悬空轮；
- 低速直线；
- 低速转向；
- 命令超时；
- 急停；
- 编码器异常安全行为。

---

## 23. RK3576 / ROS2 最小集成清单

上位机至少需要：

- [ ] USART3（PB10/PB11）921600 8N1；
- [ ] V2 帧打包；
- [ ] CRC16-Modbus；
- [ ] SEQ 递增和 255→0 回绕；
- [ ] 周期发送 `CMD_CHASSIS_TWIST`；
- [ ] `CMD_MODE`；
- [ ] `CMD_ESTOP`；
- [ ] 解析 `TELEM_BASE_STATE`；
- [ ] 解析 `TELEM_WHEEL_ODOM`；
- [ ] 解析 `TELEM_IMU`；
- [ ] 解析 `TELEM_TOF`；
- [ ] 解析 ACK/NACK；
- [ ] 显示 faults/inhibits/estop；
- [ ] 通信断开后上位机自己也禁止运动。

ROS2 推荐：

```text
/cmd_vel        → CMD_CHASSIS_TWIST
模式             → CMD_MODE
急停             → CMD_ESTOP
WHEEL_ODOM       → odom / localization
IMU              → imu / localization
TOF              → 近距离避障
BASE_STATE       → 状态面板
```

---

## 24. STM32 二次开发规则

建议：

1. 具体芯片驱动放 `Devices`；
2. HAL/RTOS 适配放 `Platform`；
3. 任务和快照放 `Services`；
4. 数学控制放 `Control`；
5. 线上格式放 `Protocol`；
6. 参数和装配放 `App`；
7. 对外 API 放 `Inc`；
8. ISR 不做复杂业务；
9. 共享实时数据优先用快照/mailbox；
10. 新功能必须考虑故障时电机行为；
11. 协议/状态/参数变化同步文档和测试；
12. 不要引入第二套绕过 RobotState 的运动控制链。

---

## 25. 客户交付建议

客户软件水平较低时，最好不要要求客户每次都自己编译。

正式交付建议提供：

```text
1. 固定 Git commit
2. 已验证的 JINGFANG_robot.hex 或 .elf
3. 本使用手册
4. uart_protocol_v2.md
5. 当前 app_config.h 参数表
6. 硬件接线图
7. 已验证上位机版本
8. 首次上电说明
9. 急停/恢复说明
```

如果客户只负责使用，建议把：

```text
“烧录已验证 HEX”
```

作为标准流程，把：

```text
“自己改源码重新编译”
```

作为高级流程。

---

## 26. 快速命令备忘

### 正式 Debug

```powershell
cmake --preset Debug
cmake --build --preset Debug --parallel
```

### 转 HEX

```powershell
arm-none-eabi-objcopy -O ihex build/Debug/JINGFANG_robot.elf build/Debug/JINGFANG_robot.hex
```

### Release

```powershell
cmake --preset Release
cmake --build --preset Release --parallel
```

### RZ7889 电机测试

```powershell
cmake --preset Debug -DBUILD_MOTOR_TEST_FIRMWARE=ON
cmake --build --preset Debug --target JINGFANG_motor_test --parallel
```

### 升降杆测试

```powershell
cmake --preset Debug -DBUILD_LIFT_TEST_FIRMWARE=ON
cmake --build --preset Debug --target JINGFANG_lift_test --parallel
```

### AB 编码器测试

```powershell
cmake --preset Debug -DBUILD_HARDWARE_TEST_FIRMWARES=ON
cmake --build --preset Debug --target JINGFANG_encoder_hw_test --parallel
```

### MT6701 测试

```powershell
cmake --preset Debug -DBUILD_HARDWARE_TEST_FIRMWARES=ON
cmake --build --preset Debug --target JINGFANG_mt6701_hw_test --parallel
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

### 主机单元测试

```powershell
cmake -S Tests -B build/host-tests -G Ninja
cmake --build build/host-tests --parallel
ctest --test-dir build/host-tests --output-on-failure
```

---

## 27. 文档索引

- [UART V2 协议](Docs/uart_protocol_v2.md)
- [控制层说明](Firmware/Control/README.md)
- [设备层说明](Firmware/Devices/README.md)
- [AB 编码器说明](Firmware/Devices/Encoder/README.md)
- [MT6701 说明](Firmware/Devices/MT6701/README.md)
- [ToF 说明](Firmware/Devices/ToF/README.md)
- [升降杆 LiftTest](Tests/LiftTest/README.md)

---

## 28. 出问题时请先收集这些信息

反馈给研发时不要只说“车不动”或“串口不行”。

至少提供：

1. 当前 Git commit；
2. 当前分支（正式新板应为 `main`）；
3. `app_config.h` 是否修改；
4. `APP_MOTION_OUTPUT_ENABLED` 当前值；
5. 烧录文件完整文件名；
6. 完整编译日志；
7. USART3 参数和 PB10/PB11 接线；
8. `TELEM_BASE_STATE` 的 state/faults/inhibits/motion_allowed；
9. 上位机最后发送的 TYPE/SEQ/payload；
10. 如果是运动问题，说明是否已经做悬空轮测试；
11. 如果是里程计问题，说明当前反馈源；MT6701 检查安装和方向，AB 霍尔检查 12 极对、30:1、1440 count/轮圈；
12. 如果是升降杆问题，说明烧录的是正式固件还是 `JINGFANG_lift_test`。

这些信息通常足以快速判断问题属于：

```text
编译环境
烧录
硬件接线
UART 协议
状态机
编码器
IMU
ToF
电机方向
升降杆
上位机控制周期
```
