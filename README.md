# JINGFANG Robot 固件

JINGFANG Robot 是基于 **STM32H723 + FreeRTOS** 的差速底盘控制固件。工程包含电机控制、AB 霍尔/MT6701 编码器、IMU、三路 ToF 避障、底盘闭环控制，以及 STM32H7 与 RK3576/ROS2 之间的 UART 二进制协议。

> [!IMPORTANT]
> **第一次使用请先阅读完整手册，不要直接让车轮落地运行。**
>
> 当前正式固件在 `Firmware/App/Inc/app_config.h` 中默认设置：
>
> ```c
> #define APP_MOTION_OUTPUT_ENABLED 0U
> ```
>
> 因此默认固件允许初始化、通信和遥测，但会阻止正式应用通过通信命令使能真实运动输出。请先完成编译、烧录、通信、传感器和悬空轮方向测试，再由项目负责人明确决定是否改为 `1U`。

> [!NOTE]
> **本 README 以当前 `old` 分支为基线。** 当前实车标定已经确认：左电机逻辑方向需要反相；AB 霍尔按 **12 极对 × 四倍频 × 30:1 减速比 = 1440 count/车轮机械圈** 计算。若与旧截图、旧说明冲突，以 `Firmware/App/Inc/app_config.h` 的当前代码为准。

## 从这里开始

如果你是第一次接触本工程，请按下面顺序操作：

1. 阅读 **[完整 SDK / 使用手册](Docs/SDK_USER_MANUAL.md)**。
2. 安装 Git、CMake 3.22+、Ninja、Arm GNU Toolchain 和 STM32CubeProgrammer。
3. 在仓库根目录检查工具：

   ```bash
   git --version
   cmake --version
   ninja --version
   arm-none-eabi-gcc --version
   ```

4. 编译 Debug 固件：

   ```bash
   cmake --preset Debug
   cmake --build --preset Debug --parallel
   ```

5. 编译成功后，主固件位于：

   ```text
   build/Debug/JINGFANG_robot.elf
   ```

6. 如果现场下载工具更习惯 HEX，可额外转换：

   ```bash
   arm-none-eabi-objcopy -O ihex build/Debug/JINGFANG_robot.elf build/Debug/JINGFANG_robot.hex
   ```

7. 使用 ST-LINK + STM32CubeProgrammer 烧录 `.elf` 或 `.hex`，复位后再做通信检查。

## 最常用文档

| 文档 | 用途 |
| --- | --- |
| [Docs/SDK_USER_MANUAL.md](Docs/SDK_USER_MANUAL.md) | **完整客户使用手册**：安装、编译、烧录、测试、配置、API、故障排查 |
| [Docs/uart_protocol_v2.md](Docs/uart_protocol_v2.md) | RK3576/ROS2 ↔ STM32H7 UART V2 协议、消息和字段定义 |
| [Firmware/Control/README.md](Firmware/Control/README.md) | 底盘运动学、PID 和控制层说明 |
| [Firmware/Devices/README.md](Firmware/Devices/README.md) | 设备驱动层概览 |
| [Firmware/Devices/Encoder/README.md](Firmware/Devices/Encoder/README.md) | AB 编码器说明 |
| [Firmware/Devices/MT6701/README.md](Firmware/Devices/MT6701/README.md) | MT6701 磁编码器说明 |
| [Firmware/Devices/ToF/README.md](Firmware/Devices/ToF/README.md) | 三路 ToF 说明 |
| [Tests/LiftTest/README.md](Tests/LiftTest/README.md) | `old` 分支升降杆 DRV3 独立实机测试说明 |

## 工程目录

```text
JINGFANG_robot/
├─ Core/                 STM32CubeMX 生成代码、FreeRTOS 入口
├─ Drivers/              STM32 HAL/CMSIS 驱动
├─ Middlewares/          FreeRTOS 等中间件
├─ Firmware/
│  ├─ App/               应用启动、总配置、固定周期控制主链
│  ├─ Services/          通信、编码器、IMU、ToF、状态机等服务
│  ├─ Control/           运动学、PID、轮速闭环、电机输出
│  ├─ Devices/           电机/编码器/IMU/ToF 设备驱动
│  ├─ Protocol/          底盘 UART V2 协议编解码
│  └─ Platform/          HAL、I2C、UART DMA、CRC 等平台封装
├─ Tests/
│  ├─ MotorTest/         左右驱动电机独立实机测试
│  ├─ Hardware/          编码器、IMU、ToF、UART 等硬件测试
│  └─ LiftTest/          DRV3 升降杆独立点动测试（old 分支）
├─ Docs/                 协议、硬件资料和使用文档
├─ CMakeLists.txt        正式固件构建入口
└─ CMakePresets.json     Debug/Release 等标准构建预设
```

## 正式固件的运行主链

FreeRTOS 的 `systemTask` 调用 `App_Run()`。应用初始化完成后，每 `10 ms` 执行一次主要安全/控制流程：

```text
上位机命令
   ↓
Communication + latest-value mailbox
   ↓
RobotState 安全状态机
   ↓
Encoder / MT6701 + IMU 反馈
   ↓
ChassisController
   ↓
MotorOutput
   ↓
RZ7889 电机驱动
```

任何关键命令、反馈或控制计算异常时，正式控制链不会继续沿用旧 PWM，而是进入安全输出路径。

## UART 上位机接口

当前底盘主通信口为 **USART1，921600，8N1**。V2 帧格式：

```text
AA 55 VER TYPE SEQ FLAGS LEN_L LEN_H PAYLOAD... CRC_L CRC_H
```

协议版本为 `0x02`，CRC 为 CRC16-Modbus。完整消息类型、字段偏移、ACK/NACK、参数 ID 和 ROS2 映射见 [Docs/uart_protocol_v2.md](Docs/uart_protocol_v2.md)。

## 修改参数时优先看这里

大多数现场可调参数集中在：

```text
Firmware/App/Inc/app_config.h
```

包括：

- 控制周期和命令超时；
- 轮周长、轮距；
- 轮速 PID、航向保持 PID；
- 最大线速度/角速度和最大加速度；
- AB 霍尔 / MT6701 反馈源选择；
- 左右电机/编码器方向反转；
- IMU 波特率和超时；
- ToF 停止/释放距离；
- 遥测周期；
- **正式运动输出总门禁 `APP_MOTION_OUTPUT_ENABLED`**。

当前 `old` 分支与实车相关的关键默认值是：

```c
#define APP_ENCODER_POLE_PAIRS                 12U
#define APP_ENCODER_GEAR_RATIO                 30U
#define APP_ENCODER_COUNTS_PER_REVOLUTION \
  (APP_ENCODER_POLE_PAIRS * 4U * APP_ENCODER_GEAR_RATIO)

#define APP_MOTOR_LEFT_DIRECTION_INVERTED    true
#define APP_MOTOR_RIGHT_DIRECTION_INVERTED   false
#define APP_ENCODER_LEFT_DIRECTION_INVERTED  false
#define APP_ENCODER_RIGHT_DIRECTION_INVERTED false
```

即 AB 霍尔当前按 **1440 count/车轮机械圈**，左电机方向已经按首轮离地实测反相。不要把其他分支的旧参数直接覆盖过来。

修改后必须重新编译并重新烧录。

## 独立硬件测试固件

正式上车前，建议至少做一次独立硬件测试。不同测试可以分别开启，不要求一次把所有目标都打开。

### 电机测试

```bash
cmake --preset Debug -DBUILD_MOTOR_TEST_FIRMWARE=ON
cmake --build --preset Debug --target JINGFANG_motor_test --parallel
```

### 编码器 / IMU / ToF 等硬件测试

```bash
cmake --preset Debug -DBUILD_HARDWARE_TEST_FIRMWARES=ON
cmake --build --preset Debug --target JINGFANG_encoder_hw_test --parallel
cmake --build --preset Debug --target JINGFANG_imu_hw_test --parallel
cmake --build --preset Debug --target JINGFANG_tof_hw_test --parallel
```

### 升降杆 DRV3 测试（`old` 分支）

```bash
cmake --preset Debug -DBUILD_LIFT_TEST_FIRMWARE=ON
cmake --build --preset Debug --target JINGFANG_lift_test --parallel
```

升降杆测试是独立固件，不链接正式 App、底盘 PID、IMU、ToF 或上位机通信，不会让左右轮动作。当前实测：`DRV3_FI` 高、`DRV3_BI` 低对应升降杆上升；测试流程上电先 coast 3 秒，再单向运行 2 秒，之后永久 coast。烧录前请先阅读 [Tests/LiftTest/README.md](Tests/LiftTest/README.md)。

这些独立硬件测试目标链接完成后会自动生成同名 `.hex`。详细步骤、安全顺序和故障排查见完整手册。

## 需要修改代码时的基本原则

- 客户集成优先改 `Firmware/App/Inc/app_config.h`，不要先改 CubeMX 生成代码。
- 上位机只通过 UART V2 协议控制底盘，不要从外部绕过 `RobotState` 或 `MotorOutput` 安全链。
- 新功能按现有分层放置：设备驱动 → Service → Control/Protocol → App。
- 不要在中断里做复杂业务；UART DMA 数据在任务上下文解析。
- 任何涉及电机方向、PID、速度上限、避障阈值的改动，都先做悬空轮或台架验证。
- `old` 分支包含未合并的实机标定和 LiftTest 修改，处理硬件参数时优先以该分支当前源码和对应测试 README 为准。

更多操作请直接阅读 **[Docs/SDK_USER_MANUAL.md](Docs/SDK_USER_MANUAL.md)**。