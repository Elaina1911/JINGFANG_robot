# JINGFANG Robot USB DFU 固件下载教程

> 面向第一次接触 STM32 的客户。核心板带独立 **BOOT** 和 **RST** 按键时，日常固件升级不需要 ST-LINK，使用 USB + STM32CubeProgrammer 即可。

---

## 1. 你需要准备什么

电脑端准备：

```text
Windows 10 / 11
STM32CubeProgrammer
一根确认可以传输数据的 USB 线
JINGFANG_robot.hex
```

推荐客户优先使用：

```text
JINGFANG_robot.hex
```

不要优先给完全小白客户 `.bin`。

原因：HEX 文件已经包含烧录地址；BIN 没有地址，烧录时还需要手动填写 `0x08000000`，更容易出错。

如果客户自己编译，Debug HEX 可以这样生成：

```powershell
arm-none-eabi-objcopy -O ihex .\build\Debug\JINGFANG_robot.elf .\build\Debug\JINGFANG_robot.hex
```

确认：

```powershell
Get-Item .\build\Debug\JINGFANG_robot.hex
```

如果研发已经直接提供验证好的 `JINGFANG_robot.hex`，客户不需要安装 CMake、Ninja、Arm GCC，直接从第 2 节开始烧录即可。

---

## 2. 安装 STM32CubeProgrammer

ST 官方工具：

<https://www.st.com/en/development-tools/stm32cubeprog.html>

安装完成后打开：

```text
STM32CubeProgrammer
```

DFU 是“烧录方式”，不是“编译方式”。

如果只是烧别人已经编译好的 HEX，只安装 CubeProgrammer 就够了。

---

## 3. 第一次使用：确认 DFU 驱动

正常安装 STM32CubeProgrammer 后，Windows 一般已经带有相应 STM32 DFU 驱动。

如果后面进入 DFU 后出现以下情况：

```text
设备管理器显示未知 USB 设备
CubeProgrammer 的 USB 列表一直为空
设备旁边有黄色感叹号
```

找到 STM32CubeProgrammer 安装目录中的：

```text
Drivers\DFU_Driver\
```

以管理员权限运行：

```text
STM32 Bootloader.bat
```

然后：

1. 拔掉 USB；
2. 等 2~3 秒；
3. 重新插 USB；
4. 重新按第 4 节进入 DFU。

不要从第三方网站随便下载所谓“STM32 DFU 驱动包”。

---

## 4. 核心板进入 DFU：BOOT + RST 按键顺序

先把核心板的 USB 数据口连接到电脑。

然后严格按下面顺序：

```text
1. 按住 BOOT，不要松手
2. BOOT 仍然按住时，按下 RST
3. 松开 RST
4. 最后松开 BOOT
```

简写：

```text
按住 BOOT
   ↓
按 RST
   ↓
松 RST
   ↓
松 BOOT
```

完成后 STM32 应进入芯片内部 System Memory Bootloader，而不是继续运行旧的 JINGFANG 固件。

如果顺序按错，不会把芯片按坏；重新从“按住 BOOT”开始做一次即可。

---

## 5. Windows 怎么判断 DFU 已经成功

打开 Windows 设备管理器。

进入成功后，通常可以看到类似：

```text
STM32 BOOTLOADER
```

名称可能随驱动版本略有变化。

判断重点：

- 电脑应该出现新的 USB 设备；
- 不应该只有普通 COM 串口；
- 不应该是带黄色感叹号的未知设备；
- STM32CubeProgrammer 的 USB 页面应该能刷新到设备。

如果电脑完全没有任何设备变化，先换 USB 数据线，再检查 BOOT/RST 顺序。

---

## 6. CubeProgrammer 连接 USB DFU

1. 打开 STM32CubeProgrammer；
2. 在右侧连接方式中选择：

```text
USB
```

3. 点击：

```text
Refresh
```

4. 正常应出现类似：

```text
USB1
```

5. 选中该 USB 设备；
6. 点击：

```text
Connect
```

连接成功后，CubeProgrammer 会显示目标 STM32 信息。

如果 USB 列表为空，不要继续点 Download，回到第 4 节重新进 DFU。

---

## 7. 推荐：烧录 `JINGFANG_robot.hex`

连接成功后点击打开固件文件，选择：

```text
JINGFANG_robot.hex
```

如果是自己 Debug 编译，常见位置：

```text
C:\Work\JINGFANG_robot\build\Debug\JINGFANG_robot.hex
```

烧录前再次检查文件名。

正式产品固件应该是：

```text
JINGFANG_robot.hex
```

不要误选：

```text
JINGFANG_motor_test.hex
JINGFANG_lift_test.hex
JINGFANG_encoder_hw_test.hex
JINGFANG_mt6701_hw_test.hex
JINGFANG_imu_hw_test.hex
JINGFANG_tof_hw_test.hex
```

除非研发明确要求，否则测试固件不能作为正式产品固件长期运行。

选择 HEX 后点击：

```text
Download
```

某些 CubeProgrammer 版本按钮可能显示为：

```text
Program / Download
```

等待进度结束。

应看到成功/Verify 通过的信息。

只要日志出现红色 Error，就不要把它当作成功。

---

## 8. 如果只有 BIN：地址必须是 `0x08000000`

如果研发提供：

```text
JINGFANG_robot.bin
```

BIN 文件本身没有记录目标地址。

本项目 STM32 应用 Flash 起始地址为：

```text
0x08000000
```

所以烧 BIN 时必须把 Start Address 填为：

```text
0x08000000
```

如果客户不知道在哪里填写，**不要猜，直接让研发提供 HEX。**

---

## 9. 烧完以后怎么运行新固件

烧录完成后：

```text
1. 确认 BOOT 已经松开
2. 可点击 Disconnect
3. 按一下 RST
4. 松开 RST
5. 等待正式固件启动
```

如果按 RST 后电脑又进入 `STM32 BOOTLOADER`，首先检查 BOOT 是否还按着、卡着或者保持有效。

正常运行正式固件时，不应该一直停在 DFU Bootloader。

---

## 10. 客户最短版：只记这 10 步

拿到已经验证的 `JINGFANG_robot.hex` 后：

```text
1. USB 连接核心板和电脑
2. 按住 BOOT
3. 按一下 RST
4. 松开 RST
5. 松开 BOOT
6. 打开 STM32CubeProgrammer
7. 右侧选择 USB → Refresh → Connect
8. 打开 JINGFANG_robot.hex
9. 点击 Download，等待 Verify 成功
10. 确保 BOOT 松开，再按一下 RST 启动新固件
```

第 7 步 USB 列表为空时，不要继续第 8 步。

---

## 11. DFU 识别不到：按顺序排查

### 11.1 重新按一次 BOOT / RST

```text
按住 BOOT
→ 按 RST
→ 松 RST
→ 松 BOOT
→ CubeProgrammer 点 Refresh
```

### 11.2 换 USB 数据线

很多 USB 线只能充电，不能传数据。

典型现象：

```text
板子有电
电脑完全没有新 USB 设备
```

换一根确认能传文件的 USB 线。

### 11.3 换电脑 USB 口

第一次排查优先直接插电脑本体 USB 口。

先不要经过：

```text
廉价 USB Hub
显示器 USB Hub
键盘 Hub
很长的延长线
```

### 11.4 看设备管理器

进入 DFU 后观察设备管理器有没有刷新。

如果出现未知设备/黄色感叹号，按第 3 节重新安装 STM32 DFU 驱动。

### 11.5 重开 CubeProgrammer

如果软件开了很久：

```text
关闭 CubeProgrammer
拔 USB
重新插 USB
重新进 DFU
重新打开 CubeProgrammer
Refresh
```

### 11.6 一直启动旧程序

通常是 BOOT/RST 顺序不对。

再做一次：

```text
BOOT 一直按住
→ RST 按下并松开
→ 最后才松 BOOT
```

### 11.7 能 Connect，但 Download 失败

检查：

- 文件是否选对；
- BIN 地址是否 `0x08000000`；
- USB 线是否松动；
- 下载过程中有没有按 RST；
- 是否同时开了多个 CubeProgrammer；
- 日志中真正的 Error 是什么。

把 CubeProgrammer 下方 Log 区域从连接开始到报错结束的完整文字发给研发。

不要只发最后一句报错。

---

## 12. DFU 和 ST-LINK 怎么选

| 场景 | USB DFU | ST-LINK / SWD |
| --- | --- | --- |
| 客户日常升级 | **推荐** | 可以 |
| 是否需要额外下载器 | 不需要 | 需要 ST-LINK |
| 是否需要 BOOT/RST | 需要 | 通常不需要 |
| 烧 HEX | 支持 | 支持 |
| 固件跑坏后重新烧 | 通常可以 | 可以 |
| 断点/单步调试 | 不支持 | **支持** |
| 研发深度调试 | 不推荐 | **推荐** |

客户只负责升级固件时，优先使用 DFU。

研发需要断点、寄存器调试、SWD 救砖时使用 ST-LINK。

---

## 13. DFU 和编译不是一回事

完整流程：

```text
CMake + Ninja + arm-none-eabi-gcc
          ↓
     生成 HEX
          ↓
STM32CubeProgrammer + USB DFU
          ↓
     写入 STM32
```

如果研发直接给客户验证好的 HEX：

```text
不需要客户编译
不需要客户安装 Arm GCC
只需要 CubeProgrammer + USB DFU
```

这也是推荐的客户交付方式。

---

## 14. 官方参考

- STM32CubeProgrammer：<https://www.st.com/en/development-tools/stm32cubeprog.html>
- STM32CubeProgrammer 在线文档：<https://dev.st.com/stm32cube-docs/prog/>
- STM32 System Memory Boot Mode / AN2606：在 ST 官方 STM32H723/733 文档页中查阅。
