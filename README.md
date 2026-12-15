# JINGFANG Robot SDK / 固件使用手册

> 面向客户、集成人员和二次开发人员的完整操作说明。
>
> **本文档以当前 `main` 分支和 2026-08-01 新板原理图为基线。** `old` 分支只保留旧板引脚和历史实测。若本文与旧截图或旧分支说明冲突，以当前 `main` 源码、`JINGFANG_robot.ioc` 和 `Firmware/App/Inc/app_config.h` 为准。

> [!IMPORTANT]
> 如果你是第一次接触 STM32 / CMake / Arm 编译器，**不要跳着看**。请严格按本文 **第 3 → 4 → 5 → 8 节**操作。编译失败时直接看 **第 21 节**，不要先修改源码。

> [!TIP]
> 所有独立测试固件的目标名、接线、编译、烧录、串口参数、预期现象和故障排查，统一见 [《实机测试与编译手册》](Docs/实机测试与编译手册.md)。需要测试某个模块时从这一个入口开始，不必再到各目录猜目标名。

> [!TIP]
> Windows 串口联调可直接运行
> `Tools/serial_diagnostic/dist/金房机器人串口诊断工具.exe`。工具支持完整遥测解析、
> 原始帧与错误统计、连续比例遥控、Twist、模式、急停和升降杆命令；使用说明见
> [串口诊断工具 README](Tools/serial_diagnostic/README.md)。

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
- 通过独立 TTL 串口命令控制 DRV3 升降杆，上电/断链/急停保持双低；
- 通过可配置通信 UART（默认 USART3）回传底盘状态、轮速里程计、IMU、ToF 和升降状态遥测。

工程软件分层：

```text
App
  启动、总配置、固定周期主控制链

Services
  通信、状态机、编码器、IMU、ToF、升降杆、命令邮箱

Control
  运动学、PID、轮速闭环、电机输出

Protocol
  UART V2 帧编解码

Devices
  电机、升降杆 GPIO、编码器、IMU、ToF 具体器件驱动

Platform
  STM32 HAL、I2C、UART DMA、CRC、系统时间

Core / Drivers / Middlewares
  STM32CubeMX、HAL、FreeRTOS 生成或第三方代码
```

普通客户通常只需要：

1. 按本 README 安装编译环境；
2. 编译；
3. 烧录；
4. 必要时修改 `Firmware/App/Inc/app_config.h`；
5. 在上位机实现 UART V2 协议。

---

## 2. 第一次使用前必须知道的安全限制

### 2.1 正式固件运动输出

当前：

```c
#define APP_MOTION_OUTPUT_ENABLED 1U
```

文件：

```text
Firmware/App/Inc/app_config.h
```

`1U` 表示正式 App 允许在完成新鲜命令、模式和安全闸门检查后进入运动：

- 可以启动系统；
- 可以收发 UART；
- 可以读取编码器、IMU、ToF；
- 可以发送遥测；
- **当前建图调试配置不要求 IMU/ToF 在线，也不使用 ToF 自动停车；急停、命令
  超时、AB 霍尔反馈、硬件/控制故障和最终 PWM 闸门仍然有效。**

首次实车联调仍应架空车轮、限流供电，并准备好急停和断电手段。

当前最新的主线建图遥控与 PID 裸板实测固件位于：

```text
Releases/2026-09-07-main-ab-hall-usart3-pid-live-verified/
```

目录内包含带校验值和实测边界说明的 HEX/BIN。该版本已验证串口命令到电机
PWM 外设的完整软件链路，但尚未连接电机功率级、车轮和霍尔完成整车闭环验证。

### 2.2 推荐首次调试顺序

请按顺序执行：

1. 电机动力电源先断开；
2. 确认 STM32 可以正常连接和烧录；
3. 编译正式 Debug 固件；
4. 烧录后只验证当前配置的通信 UART 和遥测；
5. 独立验证编码器；
6. 独立验证 IMU；
7. 独立验证 ToF；
8. 车轮悬空后运行电机测试；
9. 首次接线用独立 `LiftTest` 核对方向，随后用正式协议 `CMD_LIFT_CONTROL(0x16)` 验证超时与急停；
10. 检查电机方向和编码器正负号；
11. 验证急停和命令超时；
12. 最后才允许开启正式运动门禁；
13. 首次落地只允许低速测试。

### 2.3 不要绕过安全链

正式运动链：

```text
通信 UART 命令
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

# 3. Windows 编译环境安装：完全小白请从这里开始

本工程**不是双击 `.ioc` 就能编译**，也不是安装 VS Code 后就能编译。

当前工程使用：

```text
CMake
  ↓
Ninja
  ↓
Arm GNU Toolchain (arm-none-eabi-gcc)
  ↓
JINGFANG_robot.elf
```

烧录再使用：

```text
STM32CubeProgrammer + ST-LINK / USB DFU
```

因此，一台全新的 Windows 电脑至少需要下面 5 项：

| 软件 | 本工程中的作用 | 是否必须 |
| --- | --- | --- |
| Git | 下载和更新源码 | 推荐；ZIP 用户可不装 |
| CMake 3.22 或更高 | 读取 `CMakeLists.txt` / `CMakePresets.json` | **必须** |
| Ninja | 真正执行编译任务 | **必须** |
| Arm GNU Toolchain | 提供 `arm-none-eabi-gcc` 等 STM32 交叉编译工具 | **必须** |
| STM32CubeProgrammer | 通过 ST-LINK 烧录 STM32 | **必须烧录时安装** |

可选：

| 软件 | 用途 |
| --- | --- |
| VS Code / CLion | 看代码、修改配置；**它们本身不是编译器** |
| STM32CubeMX | 修改 `.ioc`；仅高级开发需要 |
| STM32CubeIDE | 可以用于调试，但本 README 的标准编译流程不依赖它 |

> [!WARNING]
> **只安装 STM32CubeProgrammer、STM32CubeMX、VS Code，都不能保证本工程可以编译。**
>
> 本工程的 `cmake/gcc-arm-none-eabi.cmake` 会直接在系统 PATH 中查找 `arm-none-eabi-gcc`、`arm-none-eabi-g++`、`arm-none-eabi-objcopy`、`arm-none-eabi-size` 等命令；`CMakePresets.json` 又固定使用 Ninja。缺任何一个，配置或编译都会失败。

## 3.1 建议使用的 Windows 目录

为了减少中文路径、OneDrive 同步、路径过长、权限等问题，第一次使用建议把工具和工程放在简单英文路径。

例如：

```text
C:\Tools\Ninja\
C:\Work\JINGFANG_robot\
```

Arm Toolchain 使用安装器默认目录即可，不要求一定装到 `C:\Tools`。

不推荐第一次就把工程放在：

```text
桌面\客户项目\机器人最终版\...
OneDrive\...
包含大量中文、空格或非常深的目录
```

这些路径并非一定不能工作，但发生问题时更难排查。

## 3.2 安装 Git

官方 Windows 下载页：

<https://git-scm.com/download/win>

普通客户使用安装器默认选项即可。

安装完成后：

1. **把已经打开的 PowerShell / VS Code 终端全部关闭；**
2. 重新打开 PowerShell；
3. 执行：

```powershell
git --version
where.exe git
```

正常应该看到版本号和 `git.exe` 的实际路径。

如果提示：

```text
'git' 不是内部或外部命令
```

说明 Git 没安装好或 PATH 尚未生效。

如果客户通过 ZIP 获取源码，可以先跳过 Git，但后续无法使用 `git pull` 自动更新。

## 3.3 安装 CMake

官方下载页：

<https://cmake.org/download/>

Windows 64 位电脑优先使用 Windows x64 Installer。

本工程最低要求：

```text
CMake >= 3.22
```

安装时如果安装器提供“Add CMake to PATH”之类的选项，请启用。

安装完成后**关闭旧 PowerShell，重新打开**，执行：

```powershell
cmake --version
where.exe cmake
```

例如只要版本满足：

```text
cmake version 3.22.x
```

或更高即可。

如果版本低于 3.22，请升级，不要继续编译。

如果出现：

```text
'cmake' 不是内部或外部命令
```

优先重新安装 CMake 并确认 PATH，而不是修改工程源码。

## 3.4 安装 Ninja

Ninja 官方发布页：

<https://github.com/ninja-build/ninja/releases>

Windows 用户下载 Windows 版本 ZIP，解压后会得到：

```text
ninja.exe
```

为了让路径简单，推荐：

1. 新建目录：

```text
C:\Tools\Ninja
```

2. 把 `ninja.exe` 放进去：

```text
C:\Tools\Ninja\ninja.exe
```

3. 把下面这个**文件夹路径**加入 Windows PATH：

```text
C:\Tools\Ninja
```

注意：PATH 中加的是**包含 `ninja.exe` 的文件夹**，不是：

```text
C:\Tools\Ninja\ninja.exe
```

也不是下载的 ZIP 文件路径。

重新打开 PowerShell，执行：

```powershell
ninja --version
where.exe ninja
```

两条命令都成功后再继续。

## 3.5 安装最关键的 Arm GNU Toolchain

这是客户最容易漏装、装错的一项。

Arm 官方入口：

<https://developer.arm.com/Tools%20and%20Software/GNU%20Toolchain>

### 3.5.1 必须下载哪一种

STM32H723 是 Cortex-M7，本项目需要 **AArch32 bare-metal** 工具链。

请认准目标名称：

```text
arm-none-eabi
```

Windows 安装包的完整文件名会随版本变化，但**最后必须能看到**：

```text
arm-none-eabi
```

例如文件名形式通常类似：

```text
arm-gnu-toolchain-<版本>-mingw-w64-x86_64-arm-none-eabi.msi
```

某些发布版本也可能提供 `mingw-w64-i686` 的 Windows 包；关键仍然是目标必须为：

```text
arm-none-eabi
```

### 3.5.2 下面这些不要下载

不要因为名字里也有 Arm 就随便下载。

本工程**不要使用**：

```text
aarch64-none-elf
arm-none-linux-gnueabihf
aarch64-none-linux-gnu
```

简单理解：

```text
正确：arm-none-eabi
错误：aarch64-...
错误：...linux...
```

如果下载错工具链，后面 README 的命令 `arm-none-eabi-gcc` 根本不会存在。

### 3.5.3 Windows 推荐安装方式

对完全小白，优先使用官方 `.msi` 安装器，不推荐第一次手动解压 tar 包。

安装后要找到工具链的 `bin` 文件夹。

这个目录里面应该至少能看到：

```text
arm-none-eabi-gcc.exe
arm-none-eabi-g++.exe
arm-none-eabi-objcopy.exe
arm-none-eabi-size.exe
```

如果安装器没有自动把该 `bin` 目录加入 PATH，就按 **3.7 节**手动加入。

### 3.5.4 必须验证 7 条命令

关闭旧 PowerShell，重新打开，然后逐条执行：

```powershell
arm-none-eabi-gcc --version
arm-none-eabi-g++ --version
arm-none-eabi-objcopy --version
arm-none-eabi-size --version
where.exe arm-none-eabi-gcc
where.exe arm-none-eabi-objcopy
where.exe arm-none-eabi-size
```

只要其中有命令提示：

```text
不是内部或外部命令
```

或：

```text
INFO: Could not find files for the given pattern(s).
```

就说明环境还没配好，**不要继续执行 `cmake --preset Debug`**。

## 3.6 安装 STM32CubeProgrammer

官方下载页：

<https://www.st.com/content/st_com/en/stm32cubeprogrammer.html>

它负责：

```text
连接 ST-LINK
识别 STM32
擦除 Flash
烧录 ELF / HEX
Verify
```

> [!NOTE]
> STM32CubeProgrammer 是**烧录工具**，不是本项目的 C 编译器。
>
> 即使 CubeProgrammer 可以正常打开、可以连接板子，也不能说明 `arm-none-eabi-gcc` 已经安装。

安装完成后先不需要配置 PATH，后面按第 8 节使用 GUI 烧录即可。

## 3.7 Windows PATH 到底怎么加

如果 `where.exe ninja` 或 `where.exe arm-none-eabi-gcc` 找不到文件，按下面步骤操作。

### 方法：Windows 图形界面

1. 按 Windows 键；
2. 搜索：

```text
环境变量
```

3. 打开“编辑系统环境变量”；
4. 点击“环境变量”；
5. 在“用户变量”中找到 `Path`；
6. 点击“编辑”；
7. 点击“新建”；
8. 添加**包含 exe 的文件夹**。

例如 Ninja：

```text
C:\Tools\Ninja
```

Arm Toolchain 则添加它实际安装目录中的：

```text
...\bin
```

例如如果 `arm-none-eabi-gcc.exe` 位于：

```text
C:\某个目录\Arm GNU Toolchain\bin\arm-none-eabi-gcc.exe
```

PATH 应该添加：

```text
C:\某个目录\Arm GNU Toolchain\bin
```

**不要添加 `.exe` 本身。**

完成后一路确定保存。

然后：

1. 关闭所有 PowerShell；
2. 如果 VS Code 已经打开，也建议完全关闭后重新打开；
3. 新开 PowerShell；
4. 再执行 `where.exe ...` 检查。

### PATH 中有多个 Arm GCC 怎么办

执行：

```powershell
where.exe arm-none-eabi-gcc
```

如果输出两行甚至更多路径，说明电脑装过多套 Arm GCC。

Windows 通常优先使用 PATH 中排在前面的版本。

完全小白不要同时混用多套编译器。建议让项目研发确认应该保留哪一个，或者把准备使用的工具链 `bin` 放到 PATH 更靠前的位置。

## 3.8 最终环境验收：这一步全部通过才能开始编译

新开一个 PowerShell，逐条复制：

```powershell
git --version
cmake --version
ninja --version
arm-none-eabi-gcc --version
arm-none-eabi-g++ --version
arm-none-eabi-objcopy --version
arm-none-eabi-size --version
```

然后再执行：

```powershell
where.exe git
where.exe cmake
where.exe ninja
where.exe arm-none-eabi-gcc
where.exe arm-none-eabi-objcopy
```

判断标准：

- 每个 `--version` 都能输出版本；
- 每个 `where.exe` 都能输出一个真实 `.exe` 路径；
- CMake 版本不低于 3.22；
- Arm 编译器命令必须以 `arm-none-eabi-` 开头。

**这一节没通过，不要进入下一节。**

---

# 4. 获取 `main` 分支源码

## 4.1 先准备一个简单目录

推荐：

```text
C:\Work
```

PowerShell：

```powershell
New-Item -ItemType Directory -Force C:\Work
cd C:\Work
```

## 4.2 推荐方式：Git 克隆

在 `C:\Work` 中执行：

```powershell
git clone https://github.com/Elaina1911/JINGFANG_robot.git
cd JINGFANG_robot
git switch main
```

如果 GitHub 要求登录，按公司提供的 GitHub 账号/权限完成登录。

如果出现：

```text
Repository not found
```

或权限相关错误，优先检查仓库访问权限，不要修改代码。

确认当前分支：

```powershell
git branch --show-current
```

应该输出：

```text
main
```

查看当前提交：

```powershell
git log -1 --oneline
```

建议客户反馈问题时把这一行一起发给研发。

如果仓库已经克隆过：

```powershell
cd C:\Work\JINGFANG_robot
git fetch origin
git switch main
git pull origin main
```

## 4.3 不会 Git：下载 ZIP

可以直接从 GitHub 或公司提供的位置下载 `main` 分支 ZIP。

解压后，进入**真正包含 `CMakeLists.txt` 的目录**。

不要只看文件夹名字，要确认当前目录中存在：

```text
CMakeLists.txt
CMakePresets.json
JINGFANG_robot.ioc
Firmware
Core
Tests
Docs
```

ZIP 方式不能直接：

```powershell
git pull
```

收到新版本时应重新下载并重新解压。

## 4.4 确认 PowerShell 当前确实在仓库根目录

进入工程后执行：

```powershell
Get-Location
Get-ChildItem CMakeLists.txt
Get-ChildItem CMakePresets.json
```

如果后两条找不到文件，说明你不在工程根目录。

只有在能看到：

```text
CMakeLists.txt
CMakePresets.json
```

之后，才能继续执行 `cmake --preset Debug`。

## 4.5 让 CMake 自己列出本工程预设

在仓库根目录执行：

```powershell
cmake --list-presets
```

应该能看到类似：

```text
Debug
RelWithDebInfo
Release
MinSizeRel
```

如果提示找不到 preset，优先检查：

1. 是否在仓库根目录；
2. `CMakePresets.json` 是否存在；
3. CMake 是否至少 3.22；
4. 下载的是否真的是本项目完整源码。

---

# 5. 第一次编译正式固件：严格照做

> [!IMPORTANT]
> 第一次编译只构建正式 Debug 固件。**先不要打开 MotorTest、LiftTest 或 HardwareTest。**

## 5.1 编译前再做一次 30 秒检查

确保当前在仓库根目录，然后执行：

```powershell
cmake --version
ninja --version
arm-none-eabi-gcc --version
where.exe ninja
where.exe arm-none-eabi-gcc
cmake --list-presets
```

这 6 条全部成功再往下走。

## 5.2 第一步：配置 Debug 工程

执行：

```powershell
cmake --preset Debug
```

这一步不是“真正编译全部源码”，它主要做：

```text
读取 CMakeLists.txt
读取 CMakePresets.json
找到 Ninja
找到 arm-none-eabi-gcc
生成 build/Debug
生成 Ninja 构建文件
```

正常后会出现目录：

```text
build\Debug\
```

并且终端最后不应出现 `CMake Error`。

### 如果这一步失败

**不要继续执行下一条 build 命令。**

直接去看第 21 节对应错误。

最常见原因只有几个：

```text
CMake 没装 / 版本太旧
Ninja 没装或没进 PATH
Arm GNU Toolchain 没装
下载错工具链，不是 arm-none-eabi
Arm Toolchain bin 没进 PATH
不在仓库根目录
之前失败的 CMakeCache 还留着
```

## 5.3 第二步：真正编译

只有 `cmake --preset Debug` 成功后，执行：

```powershell
cmake --build --preset Debug --parallel
```

编译时会看到很多类似：

```text
Building C object ...
Linking C executable JINGFANG_robot.elf
```

最后还会打印 Flash/RAM 使用信息。

## 5.4 编译成功后文件在哪里

最重要的文件：

```text
build\Debug\JINGFANG_robot.elf
```

Map 文件通常为：

```text
build\Debug\JINGFANG_robot.map
```

PowerShell 可以直接确认：

```powershell
Get-Item .\build\Debug\JINGFANG_robot.elf
```

如果这条能显示文件大小和时间，说明 ELF 确实存在。

## 5.5 生成 HEX

正式目标当前主要生成 ELF。

如果需要 HEX，执行：

```powershell
arm-none-eabi-objcopy -O ihex .\build\Debug\JINGFANG_robot.elf .\build\Debug\JINGFANG_robot.hex
```

然后确认：

```powershell
Get-Item .\build\Debug\JINGFANG_robot.hex
```

输出：

```text
build\Debug\JINGFANG_robot.hex
```

## 5.6 生成 BIN

如果现场流程需要裸 BIN：

```powershell
arm-none-eabi-objcopy -O binary .\build\Debug\JINGFANG_robot.elf .\build\Debug\JINGFANG_robot.bin
```

确认：

```powershell
Get-Item .\build\Debug\JINGFANG_robot.bin
```

## 5.7 如何判断“编译真的成功”

必须同时满足：

- `cmake --preset Debug` 没有 `CMake Error`；
- `cmake --build --preset Debug --parallel` 最后没有 `FAILED`；
- 没有真正的 `error:`；
- `build\Debug\JINGFANG_robot.elf` 存在；
- 如果执行了 objcopy，则 `.hex` / `.bin` 也存在。

不要看到中间有很多英文输出就认为“应该成功了”。

## 5.8 第一次成功后建议把这 4 行保存下来

```powershell
cd C:\Work\JINGFANG_robot
cmake --preset Debug
cmake --build --preset Debug --parallel
arm-none-eabi-objcopy -O ihex .\build\Debug\JINGFANG_robot.elf .\build\Debug\JINGFANG_robot.hex
```

以后没有改构建选项时，通常只需要重新执行 build 和 objcopy。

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

## 7. 修改代码、切换测试目标后如何重新编译

普通 `.c/.h` 修改后直接：

```powershell
cmake --build --preset Debug --parallel
```

如果修改了 CMake 构建选项：

```powershell
cmake --preset Debug
cmake --build --preset Debug --parallel
```

### 7.1 一个很容易踩坑的点：测试开关会留在 CMake 缓存里

例如执行过：

```powershell
cmake --preset Debug -DBUILD_MOTOR_TEST_FIRMWARE=ON
```

这个 `ON` 会保存在：

```text
build\Debug\CMakeCache.txt
```

下一次普通 build 时它仍可能保持开启。

如果你想恢复“只构建正式固件”的干净状态，最简单方法：

```powershell
if (Test-Path .\build\Debug) { Remove-Item -Recurse -Force .\build\Debug }
cmake --preset Debug
cmake --build --preset Debug --parallel
```

### 7.2 普通 clean

可以先尝试：

```powershell
cmake --build --preset Debug --target clean
cmake --preset Debug
cmake --build --preset Debug --parallel
```

### 7.3 环境、工具链、Generator 发生变化时建议直接删构建目录

以下情况不要和旧缓存硬耗：

- 刚安装/更换 Arm GCC；
- 刚安装/更换 Ninja；
- CMake 版本大幅变化；
- CMake 曾经报“找不到编译器”；
- 构建目录从别的电脑复制过来；
- 从另一分支切回来后出现奇怪错误。

直接执行：

```powershell
if (Test-Path .\build\Debug) { Remove-Item -Recurse -Force .\build\Debug }
cmake --preset Debug
cmake --build --preset Debug --parallel
```

**不要把别人电脑生成的 `build/Debug` 当作源码的一部分复制使用。**

---

## 8. 烧录固件

### 8.1 烧录方式怎么选

客户日常升级优先使用 **USB DFU**；研发调试、断点和 SWD 救砖使用 **ST-LINK / SWD**。核心板自带 **BOOT** 和 **RST** 按键，所以客户使用 DFU 时不需要额外购买 ST-LINK。

如果使用 ST-LINK / SWD，至少连接：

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

### 8.4 CubeProgrammer 连不上板子时先检查什么

不要先重装整个工程，先按顺序检查：

1. 目标板是否供电；
2. ST-LINK 是否被电脑识别；
3. SWDIO / SWCLK 是否接反；
4. GND 是否共地；
5. VTref 是否存在；
6. 尝试降低 SWD Frequency；
7. 必要时接 NRST 并尝试 Connect Under Reset；
8. 确认没有别的软件同时占用 ST-LINK。

如果编译已经成功而 CubeProgrammer 连接失败，这是**烧录/硬件连接问题**，不要去修改 CMakeLists.txt。

## 8.5 USB DFU 烧录：客户按这个顺序操作

核心板自带独立 **BOOT** 和 **RST** 按键。客户日常升级固件时，推荐直接使用 **USB DFU + STM32CubeProgrammer**，不需要 ST-LINK。

> [!IMPORTANT]
> 客户优先使用 `JINGFANG_robot.hex`。HEX 已包含 Flash 地址，不需要自己填写地址。只有研发明确给 `.bin` 时才使用 BIN；本工程 BIN 的起始地址是 `0x08000000`。

### 8.5.1 进入 DFU

先用**可以传数据的 USB 线**连接核心板和电脑，然后严格按：

```text
1. 按住 BOOT，不要松
2. BOOT 保持按住时，按一下 RST
3. 松开 RST
4. 最后松开 BOOT
```

简写：`按住 BOOT → 按 RST → 松 RST → 松 BOOT`。

### 8.5.2 CubeProgrammer 下载 HEX

1. 打开 STM32CubeProgrammer；
2. 右侧连接方式选择 `USB`，不是 `ST-LINK`；
3. 点击 `Refresh`；
4. 选中出现的 DFU USB 设备（通常类似 `USB1`）；
5. 点击 `Connect`；
6. 打开正式固件 `JINGFANG_robot.hex`；
7. 点击 `Download` / `Program`；
8. 等待 Verify 成功；
9. 确认 **BOOT 已经松开**；
10. 按一下 `RST`，让新固件正常从 Flash 启动。

Windows 设备管理器中，进入 DFU 后通常会看到类似 `STM32 BOOTLOADER` 的设备。

### 8.5.3 USB 列表为空怎么办

按顺序排查：重新做一次 BOOT/RST → 点 `Refresh` → 换确认能传数据的 USB 线 → 换电脑本体 USB 口 → 看设备管理器驱动。

如果驱动异常，在 STM32CubeProgrammer 安装目录的 `Drivers\DFU_Driver\` 中，以管理员权限运行 `STM32 Bootloader.bat`，然后重新插 USB、重新进入 DFU。

如果能 `Connect` 但 `Download` 失败，把 CubeProgrammer 下方**从连接开始到报错结束的完整 Log**发给研发。

### 8.5.4 如果手里只有 BIN

烧 `JINGFANG_robot.bin` 时 Start Address 必须设置为：

```text
0x08000000
```

完全小白如果不知道地址框在哪里，**不要猜，直接向研发索要 `.hex`**。

### 8.5.5 完整 DFU 教程和详细故障排查

详见：[Docs/dfu_download.md](Docs/dfu_download.md)

如果研发已经提供验证好的 `JINGFANG_robot.hex`，客户可以跳过 CMake/Ninja/Arm GCC，只安装 STM32CubeProgrammer，然后按本节 DFU 步骤烧录。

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
6. 通信 UART（默认 USART3）；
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
USART3（默认：PB10 TX、PB11 RX；UART8 PE1/PE0 仅保留备用）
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
| `0x15` | `CMD_MANUAL_CONTROL` | 遥控摇杆/方向键 |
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

`0x84 TELEM_BATTERY` 已接入 PF13 电池 ADC，每 30 s 发送电压、3S 电压估算 SOC
和告警；未测量的电流/温度使用未知哨兵，充放电状态仍为未知。健康判断必须检查
ONLINE/SAMPLE_FAULT，不能只看收到帧。详见 [主线电池监测](Docs/battery_monitor.md)。

---

## 11. 正确让底盘进入运动的流程

> 当前正式完整版已将 `APP_MOTION_OUTPUT_ENABLED` 设为 `1U`；首次实车仍必须架空轮、限流供电并准备急停。

推荐顺序：

1. 当前配置的通信 UART 建立连接；
2. 上位机开始解析基础遥测；
3. 遥控建图先发送零轴、零按钮的 `CMD_MANUAL_CONTROL`；
4. 再发送 `CMD_MODE = MANUAL`（正式运动门禁打开后才会使能）；
5. 持续发送新的手动控制帧，松杆发送零轴/零按钮帧；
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

### 12.1 CMD_MANUAL_CONTROL 遥控建图

`TYPE=0x15`，payload 固定 12 字节；MANUAL 接受正常输入，STANDBY 仅接受用于
切换前预装的新鲜零速中立帧：

| 偏移 | 字段 | 类型 | 说明 |
| --- | --- | --- | --- |
| 0 | `linear_axis` | int16 | -1000..1000，正值前进 |
| 2 | `angular_axis` | int16 | -1000..1000，正值左转 |
| 4 | `speed_scale` | uint16 | 0..1000，1000 为满速 |
| 6 | `ttl_ms` | uint16 | 0 使用默认 250 ms 超时 |
| 8 | `flags` | uint8 | 与 `CMD_CHASSIS_TWIST` 相同 |
| 9 | `buttons` | uint8 | bit0 前进、bit1 后退、bit2 左转、bit3 右转 |
| 10 | `reserved` | uint16 | 必须为 0 |

摇杆模式令 `buttons=0`；方向键模式令两个轴均为 0，两种模式都使用
`speed_scale=0..1000` 连续设置速度比例。纯摇杆轴的 ±50 范围会按中位死区归零。
方向键允许前进/后退与
左转/右转组合，但不能同时按下同一轴的相反方向。速度换算为：

```text
vx = linear_axis  × APP_MAX_LINEAR_MM_PER_S  × speed_scale / 1,000,000
wz = angular_axis × APP_MAX_ANGULAR_MRAD_PER_S × speed_scale / 1,000,000
```

例如 `linear_axis=1000, angular_axis=0, speed_scale=700` 为 70% 前进；右转
按钮为 `buttons=0x08`。遥控端应以 20~50 Hz 周期发送，松杆发送全零帧；不要
等待 TTL 自然超时才停车。STANDBY 只接受零速中立帧，收到中立帧后再发送
`CMD_MODE=MANUAL`；非零控制只能在 MANUAL 接受。该命令不会绕过 ToF、急停、
故障和运动输出门禁。

正式固件还会按轮式里程计周期发送 `TELEM_MOTOR_DIAG(0x8A)`，其中包含左右轮
目标/实测 milli-rpm、PID 请求占空比、输出层接受占空比和逐层状态位。该帧用于
区分“命令没形成目标”“PID 没输出”“安全闸门拒绝”和“软件已写 PWM 但硬件没转”。
完整偏移和状态位定义见 `Docs/uart_protocol_v2.md`。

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
#define APP_CONFIG_VERSION       5U
#define APP_HARDWARE_REVISION    20260801U
```

`APP_CONFIG_VERSION` 在配置字段含义发生变化时递增，`APP_HARDWARE_REVISION` 用于防止把旧板参数误用于新板。该文件只放产品策略、标定值和功能选择；引脚、复用功能、DMA、中断及时钟必须同步修改 `JINGFANG_robot.ioc` 和相应 `*_board.c/h`。文件末尾带有编译期检查，非法的超时、PID 限幅、反馈源选择或 ToF 滞回配置会直接导致编译失败。

### 14.1 新板资源分配

当前 `main` 使用 2026-08-01 新板资源：

| 功能 | 外设与引脚 | 说明 |
| --- | --- | --- |
| 上位机协议（默认） | USART3：PB10 TX、PB11 RX | 921600 8N1；RX DMA1 Stream3、TX Stream4 |
| 上位机协议（备用） | UART8：PE1 TX、PE0 RX | 921600 8N1；RX DMA1 Stream5、TX Stream6；默认不承载业务 |
| IMU | USART2：PD5 TX、PD6 RX | 固定 921600；RX DMA |
| 扩展串口 | USART1：PA9 TX、PA10 RX | 仅保留初始化，不启用 DMA/IRQ |
| 左轮 MT6701 | SPI1：PA5 SCK、PB4 MISO、PA4 CS | 可选轮速反馈 |
| 右轮 MT6701 | SPI2：PA12 SCK、PB14 MISO、PA11 CS | 可选轮速反馈 |
| 默认 AB 霍尔 | 左轮 PD12 A/PD13 B；右轮 PC6 A/PC7 B | 与 MT6701 二选一 |
| 左轮 RZ7889 | PA7 DRV1_FI、PA6 DRV1_BI | TIM3，5 kHz |
| 右轮 RZ7889 | PA3 DRV2_FI、PA2 DRV2_BI | TIM2，5 kHz |
| 升降杆 DRV3 | PA1 DRV3_FI、PA0 DRV3_BI | GPIO 高低电平，默认双低 |
| 中前 VL53L1X | I2C4：PF14 SCL、PF15 SDA；PD10 XSHUT | TOF1，400 kHz |
| 左前 VL53L0X | I2C2：PF1 SCL、PF0 SDA；PG4 XSHUT | TOF2，400 kHz |
| 右前 VL53L0X | I2C1：PB6 SCL、PB7 SDA；PG2 XSHUT | TOF3，400 kHz |
| 左侧 VL53L0X | I2C5：PC11 SCL、PC10 SDA；PD14 XSHUT | TOF4，400 kHz |
| 右侧 VL53L0X | I2C3：PA8 SCL、PC9 SDA；PD15 XSHUT | TOF5，400 kHz |

通信/IMU DMA 缓冲放在 RAM_D2，不得迁入 DTCM；该 32 KB 区域已通过 MPU 配置为共享、不可缓存、禁止执行。系统使用 25 MHz HSE，经 PLL1 输出 550 MHz SYSCLK。`APP_COMMUNICATION_UART` 统一选择上位机 RX/TX 和回调绑定，默认 USART3；UART8 仅保留为备用硬件资源。五颗 ToF 各自独占一条 I2C 总线并保留默认地址 `0x29`。当前装配映射假定 TOF2/3 为左前/右前、TOF4/5 为左侧/右侧；若机械装配编号不同，只调整 `tof_board.c` 的板级绑定表。雷达只在板上过渡，不连接 MCU。旧板的 CubeMX 和板级引脚绑定只保留在 `old` 分支。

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
#define APP_WHEEL_SPEED_CONTROLLER_KI 20
#define APP_WHEEL_SPEED_CONTROLLER_KD 0
```

注释定义实际增益需要除以 10000。

当前对应实际增益 `Kp=0.1`、`Ki=0.002`、`Kd=0`，左右轮共用该组默认值。

### 14.4 航向保持

```c
#define APP_HEADING_HOLD_ENABLED true
```

只有命令带 `HOLD_YAW` 且 IMU 航向有效时才会参与。

### 14.5 AB 霍尔 / MT6701 选择

```c
#define APP_WHEEL_FEEDBACK_SOURCE APP_WHEEL_FEEDBACK_AB_HALL
```

```text
APP_WHEEL_FEEDBACK_AB_HALL = AB 霍尔
APP_WHEEL_FEEDBACK_MT6701 = MT6701
```

当前新板正式固件默认选择两路 AB 霍尔。改为 `APP_WHEEL_FEEDBACK_MT6701` 并完成
SPI、磁编码器方向与轮周长实测后，正式 App 会切换到两路 MT6701 反馈。

### 14.6 AB 霍尔备用标定

当前源码：

```c
#define APP_ENCODER_POLE_PAIRS 12U
#define APP_ENCODER_GEAR_RATIO 56U
#define APP_ENCODER_COUNTS_PER_REVOLUTION \
  (APP_ENCODER_POLE_PAIRS * 4U * APP_ENCODER_GEAR_RATIO)
```

因此：

```text
12 × 4 × 56 = 2688 count / 车轮机械圈
```

注意：这里不是“电机轴一圈”的计数，而是当前 56:1 减速之后的**车轮机械圈**计数基线。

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
前方停止     50 mm
前方释放     51 mm（即 >50 mm）
侧方停止     50 mm
侧方释放     51 mm（即 >50 mm）
```

前方阈值同时用于左前、中前、右前三路；侧方阈值用于最外侧两路。五路均在距离 `≤50 mm` 时进入阻挡，`>50 mm` 时解除阻挡。

### 14.9 遥测周期

```text
基础状态      100 ms
轮速/里程计    20 ms
IMU             20 ms
ToF             50 ms
```

### 14.10 正式运动门禁

```c
#define APP_MOTION_OUTPUT_ENABLED 1U
```

当前同时启用了建图调试策略：

```c
#define APP_IMU_HEALTH_BLOCKS_MOTION   false
#define APP_TOF_HEALTH_BLOCKS_MOTION   false
#define APP_TOF_OBSTACLE_BLOCKS_MOTION false
```

IMU/ToF 仍会初始化、采样、发送遥测并记录故障位，但离线或 ToF 检测到障碍物时
不再阻止人工遥控。急停、250 ms 命令超时、编码器反馈、硬件/控制故障仍不可
绕过；遥控端应持续发送控制帧，不能依靠延长超时掩盖断链。

---

## 15. 左右驱动电机独立测试

### 15.1 开启目标

第一次从正式固件切到测试固件前，建议先清掉旧 Debug 构建目录：

```powershell
if (Test-Path .\build\Debug) { Remove-Item -Recurse -Force .\build\Debug }
```

然后：

```powershell
cmake --preset Debug -DBUILD_MOTOR_TEST_FIRMWARE=ON
```

### 15.2 编译

```powershell
cmake --build --preset Debug --target JINGFANG_motor_test --parallel
```

构建后会自动生成 `.elf` 和 `.hex`。

当前 `JINGFANG_motor_test` 默认是底盘持续 PID 前进测试：不启动升降杆，DRV3 保持双低，两路 AB 相霍尔编码器提供轮速反馈，左右轮使用 40 rpm 目标和增量式 PID 持续向前，输出上限为 70%。霍尔接线为左轮 PD12(A)/PD13(B)、右轮 PC6(A)/PC7(B)。烧录前必须悬空左右轮、连接霍尔编码器和电机动力电源，并准备立即断电。将 `Tests/MotorTest/Inc/motor_test_config.h` 中的 `MOTOR_TEST_RZ7889_SKIP_LIFT` 改为 0，同时把 `MOTOR_TEST_SEGMENT_MS` 改为 7000，才会恢复“升降杆上升 32 秒 + PID 直行 7 秒”的组合流程。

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

建议先清除旧 Debug 缓存：

```powershell
if (Test-Path .\build\Debug) { Remove-Item -Recurse -Force .\build\Debug }
```

然后：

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

## 17. 独立实机测试固件

编码器、MT6701、IMU、五路 ToF、USART3 文本/压力、ADC、回仓红外、RZ7889 PID、TB6612 和升降杆的操作已经统一到：

[《实机测试与编译手册》](Docs/实机测试与编译手册.md)

该手册给出了每个目标的准确名称、当前引脚、配置命令、生成文件位置、预期日志和恢复正式固件的方法。本文不再复制目标清单，避免两处参数随代码演进后不一致。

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

# 21. 常见问题排查：先匹配报错文字，不要乱改源码

> [!IMPORTANT]
> 如果是“编译不过”，请客户把**从命令开始到报错结束的完整终端文字**复制给研发，不要只发最后一行，也不要只说“编译失败”。

## 21.1 `'cmake' 不是内部或外部命令`

原因：

```text
CMake 没安装
或
CMake 没进入 PATH
```

检查：

```powershell
where.exe cmake
cmake --version
```

处理：

1. 重新按 3.3 节安装 CMake；
2. 确认 PATH；
3. **关闭旧 PowerShell / VS Code 后重新打开**；
4. `cmake --version` 成功后再继续。

不要通过修改 `CMakeLists.txt` 解决这个问题。

## 21.2 `cmake --preset Debug` 提示 preset 找不到

可能看到：

```text
Could not read presets
```

或没有 `Debug` preset。

检查：

```powershell
Get-Location
Get-ChildItem CMakePresets.json
cmake --version
cmake --list-presets
```

常见原因：

- PowerShell 不在仓库根目录；
- ZIP 解压后进入错了一层目录；
- CMake 太旧；
- `CMakePresets.json` 不完整或被删除。

正确目录里必须同时存在：

```text
CMakeLists.txt
CMakePresets.json
```

## 21.3 CMake 找不到 Ninja

典型报错：

```text
CMake was unable to find a build program corresponding to "Ninja"
```

或者：

```text
CMAKE_MAKE_PROGRAM is not set
```

检查：

```powershell
ninja --version
where.exe ninja
```

如果失败：

1. 按 3.4 节下载 Ninja；
2. 确认 `ninja.exe` 已经解压，不是还在 ZIP 里面；
3. 把包含 `ninja.exe` 的目录加入 PATH；
4. 关闭旧终端，重新打开；
5. 再执行 `ninja --version`；
6. 删除旧配置缓存：

```powershell
if (Test-Path .\build\Debug) { Remove-Item -Recurse -Force .\build\Debug }
```

7. 重新：

```powershell
cmake --preset Debug
```

## 21.4 找不到 `arm-none-eabi-gcc`

常见表现：

```text
arm-none-eabi-gcc: command not found
```

Windows 也可能提示：

```text
'arm-none-eabi-gcc' 不是内部或外部命令
```

或 CMake 提示编译器找不到。

先执行：

```powershell
where.exe arm-none-eabi-gcc
arm-none-eabi-gcc --version
```

### 情况 A：两条都失败

说明：

```text
Arm GNU Toolchain 没装
或
Toolchain 的 bin 没进 PATH
```

回到第 3.5、3.7 节处理。

### 情况 B：电脑装了 Arm 工具链，但根本没有 `arm-none-eabi-gcc.exe`

很可能下载错包。

请检查是不是错误下载了：

```text
aarch64-none-elf
arm-none-linux-gnueabihf
aarch64-none-linux-gnu
```

本工程要求：

```text
arm-none-eabi
```

### 情况 C：现在 `gcc --version` 已经成功，但 CMake 仍报之前的错误

这是非常常见的 CMake 缓存问题。

如果第一次执行 `cmake --preset Debug` 时编译器还没装，CMake 已经把失败结果写进 `build/Debug`。

安装好编译器后直接继续 build，旧缓存可能仍然干扰。

处理：

```powershell
if (Test-Path .\build\Debug) { Remove-Item -Recurse -Force .\build\Debug }
cmake --preset Debug
cmake --build --preset Debug --parallel
```

## 21.5 `arm-none-eabi-objcopy` 找不到

现象：

```text
arm-none-eabi-objcopy: command not found
```

这说明 Arm Toolchain 仍未完整进入 PATH。

检查：

```powershell
where.exe arm-none-eabi-objcopy
arm-none-eabi-objcopy --version
```

`gcc` 和 `objcopy` 正常情况下应该来自同一套 Arm GNU Toolchain 的 `bin` 目录。

不要从网上单独随便下载一个 `objcopy.exe` 拼进去。

## 21.6 `ninja: error: loading 'build.ninja'`

常见原因：

- 没先执行 `cmake --preset Debug`；
- 配置阶段失败；
- `build/Debug` 被手工删了一部分；
- 当前目录/缓存混乱。

处理：

```powershell
if (Test-Path .\build\Debug) { Remove-Item -Recurse -Force .\build\Debug }
cmake --preset Debug
cmake --build --preset Debug --parallel
```

## 21.7 `CMakeCache.txt` 来自另一个目录 / 另一个电脑

如果看到 CMake 提示 cache 路径不一致，或者工程是别人直接把 `build` 文件夹一起打包给你的：

**不要修缓存路径。直接删构建目录。**

```powershell
if (Test-Path .\build\Debug) { Remove-Item -Recurse -Force .\build\Debug }
cmake --preset Debug
cmake --build --preset Debug --parallel
```

工程真正需要保存的是源码，不是别人的 `build/Debug`。

## 21.8 `No such file or directory` / 找不到某个工程文件

先确认：

```powershell
Get-Location
Get-ChildItem CMakeLists.txt
Get-ChildItem CMakePresets.json
Get-ChildItem Firmware
```

如果工程放在 OneDrive、超长目录或特殊字符很多的目录里，并且错误明显和路径有关，建议把**完整源码重新放到**：

```text
C:\Work\JINGFANG_robot
```

再从头配置。

不要只移动 `build` 文件夹。

## 21.9 PowerShell 里命令明明装好了，但 VS Code 终端还是找不到

原因通常是：

```text
VS Code 在修改 PATH 之前就已经启动
```

处理：

1. 关闭所有 VS Code 窗口；
2. 关闭所有 PowerShell；
3. 重新打开 VS Code；
4. 新建终端；
5. 再执行：

```powershell
where.exe arm-none-eabi-gcc
where.exe ninja
```

只点终端里的“+”不一定能刷新整个应用进程继承的环境变量。

## 21.10 `where.exe arm-none-eabi-gcc` 出现多个路径

例如：

```text
C:\ToolchainA\bin\arm-none-eabi-gcc.exe
C:\ToolchainB\bin\arm-none-eabi-gcc.exe
```

说明系统装了多套 Arm GCC。

先记录：

```powershell
arm-none-eabi-gcc --version
where.exe arm-none-eabi-gcc
```

把完整输出发给研发确认。

不要在不知道区别的情况下随机删除工具链文件。

## 21.11 编译输出中出现 warning 要不要管

`warning:` 不等于编译失败。

先看最终是否生成：

```text
build\Debug\JINGFANG_robot.elf
```

如果有大量新 warning，仍应把完整日志交给研发，但不要因为看到一个 warning 就反复重装所有软件。

真正导致失败的通常会看到：

```text
error:
FAILED:
ninja: build stopped
CMake Error
```

## 21.12 编译成功但不知道固件在哪

正式 Debug：

```text
build/Debug/JINGFANG_robot.elf
```

正式 Release：

```text
build/Release/JINGFANG_robot.elf
```

查找：

```powershell
Get-ChildItem .\build -Recurse -Filter *.elf
Get-ChildItem .\build -Recurse -Filter *.hex
```

测试固件也可以用目标名搜索。

## 21.13 测试固件能编译，下一次为什么还在编译 Tests

因为 `-DBUILD_...=ON` 会进入 CMake 缓存。

恢复正式构建：

```powershell
if (Test-Path .\build\Debug) { Remove-Item -Recurse -Force .\build\Debug }
cmake --preset Debug
cmake --build --preset Debug --parallel
```

## 21.14 烧录成功但车不动

第一件事检查：

```c
#define APP_MOTION_OUTPUT_ENABLED 1U
```

如果是 0，正式应用不运动是预期行为；当前完整版正式配置为 1。

如果已经为 1，再检查：

1. Twist 是否持续发送；
2. 是否 ACTIVE/MANUAL；
3. `robot_state`；
4. `active_faults`；
5. `motion_inhibits`；
6. `motion_allowed`；
7. ESTOP；
8. 编码器反馈；
9. 当前建图策略宏是否与预期一致；
10. 电机电源。

## 21.15 一使能就停

常见原因：

- 250 ms 命令超时；
- 上位机只发了一帧速度；
- 编码器反馈超时；
- RobotState FAULT；
- 编码器或硬件/通信故障。

当前建图配置下，单纯的 IMU/ToF 离线或 ToF blocked 只用于诊断，不会造成停车。

不要先把超时改成几秒掩盖问题。

## 21.16 左右轮方向不对

`main` 当前：

```c
APP_MOTOR_LEFT_DIRECTION_INVERTED  = true
APP_MOTOR_RIGHT_DIRECTION_INVERTED = false
```

这是已经实测过的当前基线。

如果更换电机、驱动接线或机械方向，必须重新悬空验证。

## 21.17 轮子方向正确但编码器符号错

当前：

```c
APP_ENCODER_LEFT_DIRECTION_INVERTED  = false
APP_ENCODER_RIGHT_DIRECTION_INVERTED = false
```

必要时只修改对应编码器方向，不要通过上位机乘负号掩盖。

## 21.18 里程计比例明显不对

默认使用 AB 霍尔时检查左右 A/B 相接线、方向、计数分辨率和轮周长；如果显式切换为 MT6701，再检查：

```text
APP_ENCODER_POLE_PAIRS = 12
APP_ENCODER_GEAR_RATIO = 56
APP_ENCODER_COUNTS_PER_REVOLUTION = 2688
```

同时检查轮周长：

```text
408 mm
```

## 21.19 UART 完全无数据

检查：

- 使用的 UART 与 `APP_COMMUNICATION_UART` 一致（默认 USART3：PB10 TX、PB11 RX）；
- 921600；
- 8N1；
- TX/RX 交叉；
- 共地；
- 上位机发的是二进制字节，不是 ASCII 十六进制字符串；
- CRC16-Modbus；
- 小端；
- LEN 只统计 payload。

## 21.20 一直收到 NACK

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

## 21.21 PARAM_SET 为什么掉电失效

当前没有实现非易失参数存储。

运行时参数重启后会回到编译配置。

`SAVE` 被拒绝是当前设计行为。

## 21.22 电池遥测和电量估算

主线每 30000 ms 发送 `TELEM_BATTERY(0x84)`；电压来自 PF13/ADC2，充电输入
来自 PF10/ADC3。SOC 为三串锂电的电压估算，低电/欠压初值为 10.8/10.2 V，
连续确认且只告警。电流、温度和实际充放电状态尚无测量依据，明确标为未知。
主线已自动控制 PG6 充电 MOS：对接后切到 STANDBY，输入电压达标、车轮静止
且采样正常后导通；运动前关闭并等待 50 ms。配置 v17 每充电 180 s 断开 MOS，至少静置 2 s，
采集两批新稳定数据后更新电压/SOC（正常约 3.3 s）；充电中保留上次断充测量及时间戳，缓存最大 210 s；充电期间每 30 s 遥测 SOC 以连续断充基线正趋势外推（不参与控制，最高99.9%，实际估算100%除外）。
断充下 ≥12.55 V 且新批次持续有效 30 s 后锁存停充（估算，非实测充满），拔掉输入有效确认 500 ms 后解锁。
本次只改内部实现，串口帧、字段、参数 ID 和状态位保持兼容，现有上位机无需适配。
详见 [充电通路控制](Docs/charging_control.md)。
参数、异常处理及实车验收见 [主线电池监测](Docs/battery_monitor.md)。

## 21.23 LiftTest 烧进去左右轮为什么没反应

这是正常的。

`JINGFANG_lift_test` 故意不运行左右底盘电机控制，只验证 DRV3 升降杆。

测试后请重新烧回正式固件。

## 21.24 客户遇到编译问题时，一次性执行这些诊断命令

如果不知道是哪类问题，让客户在**仓库根目录**依次执行，并把完整输出发给研发：

```powershell
Get-Location
git --version
cmake --version
ninja --version
arm-none-eabi-gcc --version
arm-none-eabi-g++ --version
arm-none-eabi-objcopy --version
where.exe git
where.exe cmake
where.exe ninja
where.exe arm-none-eabi-gcc
where.exe arm-none-eabi-objcopy
Get-ChildItem CMakeLists.txt
Get-ChildItem CMakePresets.json
cmake --list-presets
```

如果使用 Git 克隆，再加：

```powershell
git branch --show-current
git log -1 --oneline
git status
```

研发拿到这些信息后，通常能直接区分：

```text
没装软件
PATH 错
下载错 Arm 工具链
CMake 太旧
Ninja 缺失
目录错误
旧缓存
源码版本不一致
真正的源码编译错误
```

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

- [ ] 默认 USART3（PB10/PB11）921600 8N1；若明确修改固件宏，才使用备用 UART8（PE1/PE0）；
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

### 第一次正式 Debug

```powershell
cmake --version
ninja --version
arm-none-eabi-gcc --version
cmake --preset Debug
cmake --build --preset Debug --parallel
```

### 转 HEX

```powershell
arm-none-eabi-objcopy -O ihex .\build\Debug\JINGFANG_robot.elf .\build\Debug\JINGFANG_robot.hex
```

### Release

```powershell
cmake --preset Release
cmake --build --preset Release --parallel
```

### 恢复干净 Debug 构建

```powershell
if (Test-Path .\build\Debug) { Remove-Item -Recurse -Force .\build\Debug }
cmake --preset Debug
cmake --build --preset Debug --parallel
```

### RZ7889 电机测试

```powershell
if (Test-Path .\build\Debug) { Remove-Item -Recurse -Force .\build\Debug }
cmake --preset Debug -DBUILD_MOTOR_TEST_FIRMWARE=ON
cmake --build --preset Debug --target JINGFANG_motor_test --parallel
```

### 升降杆测试

```powershell
if (Test-Path .\build\Debug) { Remove-Item -Recurse -Force .\build\Debug }
cmake --preset Debug -DBUILD_LIFT_TEST_FIRMWARE=ON
cmake --build --preset Debug --target JINGFANG_lift_test --parallel
```

### AB 编码器测试

```powershell
if (Test-Path .\build\Debug) { Remove-Item -Recurse -Force .\build\Debug }
cmake --preset Debug -DBUILD_HARDWARE_TEST_FIRMWARES=ON
cmake --build --preset Debug --target JINGFANG_encoder_hw_test --parallel
```

### MT6701 测试

```powershell
if (Test-Path .\build\Debug) { Remove-Item -Recurse -Force .\build\Debug }
cmake --preset Debug -DBUILD_HARDWARE_TEST_FIRMWARES=ON
cmake --build --preset Debug --target JINGFANG_mt6701_hw_test --parallel
```

### IMU 测试

```powershell
if (Test-Path .\build\Debug) { Remove-Item -Recurse -Force .\build\Debug }
cmake --preset Debug -DBUILD_HARDWARE_TEST_FIRMWARES=ON
cmake --build --preset Debug --target JINGFANG_imu_hw_test --parallel
```

### ToF 测试

```powershell
if (Test-Path .\build\Debug) { Remove-Item -Recurse -Force .\build\Debug }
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

- [实机测试与编译手册](Docs/实机测试与编译手册.md)
- [UART V2 协议](Docs/uart_protocol_v2.md)
- [控制层说明](Firmware/Control/README.md)
- [设备层说明](Firmware/Devices/README.md)
- [AB 编码器说明](Firmware/Devices/Encoder/README.md)
- [MT6701 说明](Firmware/Devices/MT6701/README.md)
- [ToF 说明](Firmware/Devices/ToF/README.md)
- [升降杆 LiftTest](Tests/LiftTest/README.md)

---

## 28. 出问题时请先收集这些信息

反馈给研发时不要只说“车不动”“串口不行”或“编译不行”。

### 编译问题至少提供

```powershell
Get-Location
cmake --version
ninja --version
arm-none-eabi-gcc --version
where.exe cmake
where.exe ninja
where.exe arm-none-eabi-gcc
cmake --list-presets
```

并提供：

- 从执行命令开始到报错结束的**完整终端日志**；
- 当前源码获取方式：Git / ZIP；
- 当前 Git commit（如果使用 Git）。

### 固件/硬件问题至少提供

1. 当前 Git commit；
2. 当前分支（正式新板应为 `main`）；
3. `app_config.h` 是否修改；
4. `APP_MOTION_OUTPUT_ENABLED` 当前值；
5. 烧录文件完整文件名；
6. 完整编译日志；
7. 通信 UART 宏、对应引脚和 921600 参数；
8. `TELEM_BASE_STATE` 的 state/faults/inhibits/motion_allowed；
9. 上位机最后发送的 TYPE/SEQ/payload；
10. 如果是运动问题，说明是否已经做悬空轮测试；
11. 如果是里程计问题，说明当前反馈源；MT6701 检查安装和方向，AB 霍尔检查 12 极对、56:1、2688 count/轮圈；
12. 如果是升降杆问题，说明烧录的是正式固件还是 `JINGFANG_lift_test`。

这些信息通常足以快速判断问题属于：

```text
编译环境
PATH
CMake/Ninja
Arm Toolchain
旧构建缓存
源码版本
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
