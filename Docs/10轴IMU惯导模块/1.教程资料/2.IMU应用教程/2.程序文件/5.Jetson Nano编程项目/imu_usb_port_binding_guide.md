# IMU USB 端口绑定部署教程
# IMU USB Port Binding Deployment Guide

本文档用于在 Jetson、树莓派等 Linux 设备上，把可能随插拔顺序变化的 `/dev/ttyUSB0`、`/dev/ttyUSB1` 或 `/dev/ttyACM0`，绑定为固定设备名：
This guide binds `/dev/ttyUSB0`, `/dev/ttyUSB1`, or `/dev/ttyACM0`, whose numbers may change after reconnecting, to a stable device name on Linux devices such as Jetson and Raspberry Pi:

```text
/dev/imu_usb
```

完成绑定后，IMU 驱动和 ROS launch 文件统一使用 `/dev/imu_usb`，不要长期写死 `/dev/ttyUSB0`、`/dev/ttyUSB1` 或 `/dev/ttyACM0`。
After binding, use `/dev/imu_usb` consistently in the IMU driver and ROS launch files. Do not hard-code `/dev/ttyUSB0`, `/dev/ttyUSB1`, or `/dev/ttyACM0`.

## 1. 准备文件
## 1. File preparation

发布资料中包含以下三个文件，请将它们复制到同一个目录：
The release package contains the following three files. Copy them into one directory:

```text
imu_usb_port_binding_guide.md
bind_usb.sh
imu_usb.rules
```

本文以 `~/IMU` 为示例目录：
This guide uses `~/IMU` as the example directory:

Linux 用户目录通常是 `/home/用户名`。例如登录用户名为 `ubuntu` 时，`~/IMU` 实际路径是 `/home/ubuntu/IMU`；用户名为 `nvidia` 时则是 `/home/nvidia/IMU`。先确认当前用户目录：
A Linux home directory is usually `/home/username`. For example, `~/IMU` is `/home/ubuntu/IMU` for user `ubuntu` and `/home/nvidia/IMU` for user `nvidia`. First confirm the current home directory:

```bash
whoami
echo "$HOME"
```

```bash
mkdir -p ~/IMU
cd ~/IMU
pwd
ls -l ~/IMU/imu_usb_port_binding_guide.md \
      ~/IMU/bind_usb.sh \
      ~/IMU/imu_usb.rules
```

用户名为 `ubuntu` 时，`pwd` 应输出 `/home/ubuntu/IMU`。教程命令中的 `~` 会自动对应当前用户目录，不要把 `/home/ubuntu` 未经确认地照抄到其他板卡。
For user `ubuntu`, `pwd` should print `/home/ubuntu/IMU`. The `~` in the commands automatically refers to the current user's home directory, so do not copy `/home/ubuntu` to another board without checking it.

`bind_usb.sh` 会根据脚本自身所在位置寻找同目录的 `imu_usb.rules`，因此可以在任意工作目录执行，例如：
`bind_usb.sh` locates `imu_usb.rules` beside the script, so it can be run from any working directory, for example:

```bash
cd ~/IMU
pwd
~/IMU/bind_usb.sh list
```

不要把 `bind_usb.sh` 与 `imu_usb.rules` 分开放置，否则脚本无法生成或安装正确的规则文件。
Keep `bind_usb.sh` and `imu_usb.rules` together. Otherwise the script cannot generate or install the correct rule file.

## 2. 基础准备
## 2. Basic preparation

安装脚本需要的系统工具：
Install the system tools required by the script:

```bash
sudo apt update
sudo apt install -y udev coreutils findutils gawk
```

如果需要使用本文的 Python 串口测试，再安装：
If you want to run the Python serial-port test in this guide, also install:

```bash
sudo apt install -y python3-serial
```

给脚本添加执行权限并检查语法：
Add execute permission to the script and check its syntax:

```bash
chmod +x ~/IMU/bind_usb.sh
bash -n ~/IMU/bind_usb.sh
```

`bash -n` 没有输出表示语法检查通过。
No output from `bash -n` means that the syntax check passed.

确认当前用户有 `sudo` 权限：
Confirm that the current user has `sudo` permission:

```bash
whoami
sudo -v
```

规则将设备权限设置为 `MODE="0660", GROUP="dialout"`。把运行 IMU 程序的当前用户加入 `dialout` 组：
The rule sets device permissions to `MODE="0660", GROUP="dialout"`. Add the user running the IMU program to the `dialout` group:

```bash
sudo usermod -aG dialout "$USER"
```

用户组变更需要退出当前登录会话后重新登录，也可以在完成全部配置后重启系统。重新登录后用以下命令确认输出中包含 `dialout`：
Changing groups requires logging out and logging in again. You can also reboot after completing the configuration. After logging in again, confirm that the output contains `dialout`:

```bash
groups
```

## 3. 推荐绑定流程
## 3. Recommended binding workflow

推荐流程固定为：
Use this fixed recommended sequence:

```text
list → make-rule → install → verify
```

该流程使用设备的实际 VID、PID 和物理端口 `ID_PATH` 生成规则，适用于 CH340/CH341、CP210x、CDC ACM 等能够被系统识别为 `ttyUSB` 或 `ttyACM` 的设备，也能避免多个同型号串口设备争用 `/dev/imu_usb`。
This workflow generates a rule from the device VID, PID, and physical-port `ID_PATH`. It supports devices such as CH340/CH341, CP210x, and CDC ACM devices identified as `ttyUSB` or `ttyACM`, and prevents same-model serial devices from competing for `/dev/imu_usb`.

### 3.1 list：确认 IMU 的实际设备节点
### 3.1 list: Identify the actual IMU device node

先不要连接 IMU，执行：
Do not connect the IMU yet. Run:

```bash
~/IMU/bind_usb.sh list
```

插入 IMU 后再次执行：
Connect the IMU and run the command again:

```bash
~/IMU/bind_usb.sh list
```

对比两次结果，新增的 `/dev/ttyUSB数字` 或 `/dev/ttyACM数字` 通常就是 IMU。也可以拔出再插入一次进行确认。
Compare the two results. The newly added `/dev/ttyUSB<number>` or `/dev/ttyACM<number>` is usually the IMU. You can also unplug and reconnect it to confirm.

典型输出类似：
Typical output:

```text
Current serial devices:
  /dev/ttyUSB0
    VID:PID : 1a86:7523
    serial  : none
    ID_PATH : platform-70090000.xusb-usb-0:2.3:1.0
    by-id   : none
    by-path : /dev/serial/by-path/...
```

以上 VID、PID 和 `ID_PATH` 只是示例，必须以当前机器的实际输出为准。CH340/CH341 常见的 VID:PID 为 `1a86:7523`，但 CP210x、CDC ACM 等设备会显示不同的值。
The VID, PID, and `ID_PATH` above are examples; use the actual output from the current machine. CH340/CH341 commonly use VID:PID `1a86:7523`, but CP210x, CDC ACM, and other devices show different values.
如果列表中有多个设备，必须通过拔插前后对比确认 IMU，不能仅根据 `ttyUSB0` 的编号猜测。
If multiple devices are listed, identify the IMU by comparing the list before and after reconnecting it. Do not guess from the `ttyUSB0` number alone.

### 3.2 make-rule：根据实际设备生成规则
### 3.2 make-rule: Generate a rule from the actual device

假设刚才确认 IMU 是 `/dev/ttyUSB0`，执行：
Assume the IMU identified above is `/dev/ttyUSB0`. Run:

```bash
~/IMU/bind_usb.sh make-rule /dev/ttyUSB0
```

如果 IMU 实际是 `/dev/ttyACM0`，则执行：
If the actual IMU node is `/dev/ttyACM0`, run:

```bash
~/IMU/bind_usb.sh make-rule /dev/ttyACM0
```

脚本只接受格式严格正确且实际存在的 `/dev/ttyUSB数字` 或 `/dev/ttyACM数字` 节点，并自动完成以下工作：
The script accepts only correctly formatted, existing `/dev/ttyUSB<number>` or `/dev/ttyACM<number>` nodes and then:

- 从 udev 属性读取设备真实的 VID、PID 和 `ID_PATH`；
- reads the real VID, PID, and `ID_PATH` from udev properties;
- 根据输入设备生成 `KERNEL=="ttyUSB*"` 或 `KERNEL=="ttyACM*"`；
- generates `KERNEL=="ttyUSB*"` or `KERNEL=="ttyACM*"` for the input device;
- 将规则写入脚本同目录的 `imu_usb.rules`；
- writes the rule to `imu_usb.rules` beside the script;
- 使用物理 USB 端口限定规则，避免相同芯片互相抢占固定设备名。
- restricts the rule to the physical USB port so identical chips do not claim the same stable name.

如果 VID、PID 或 `ID_PATH` 为空，脚本会直接报错，不会套用默认 CH340 参数。此时不要手写或猜测规则，应先检查设备、USB 转串口芯片和系统 udev 信息。
If VID, PID, or `ID_PATH` is empty, the script fails instead of applying default CH340 values. Do not hand-write or guess the rule; first check the device, the USB-serial chip, and the system udev information.

生成后的规则类似：
The generated rule looks like:

```udev
SUBSYSTEM=="tty", KERNEL=="ttyUSB*", ATTRS{idVendor}=="1a86", ATTRS{idProduct}=="7523", ENV{ID_PATH}=="platform-70090000.xusb-usb-0:2.3:1.0", GROUP="dialout", MODE="0660", TAG+="uaccess", SYMLINK+="imu_usb"
```

这里的设备类型、VID、PID 和 `ID_PATH` 都由脚本读取，实际内容可能与示例不同。
The device type, VID, PID, and `ID_PATH` are read by the script, so the actual values may differ from the example.

物理端口规则生效后，IMU 应一直连接在生成规则时使用的 USB 口或 USB Hub 口。换到其他物理接口后，需要重新执行 `list → make-rule → install → verify`。
After a physical-port rule takes effect, keep the IMU connected to the USB port or hub port used to generate it. If you change ports, run `list → make-rule → install → verify` again.

### 3.3 install：安装并加载规则
### 3.3 install: Install and load the rule

执行：
Run:

```bash
~/IMU/bind_usb.sh install
```

脚本会把同目录的 `imu_usb.rules` 安装到：
The script installs the `imu_usb.rules` beside it to:

```text
/etc/udev/rules.d/99-imu-usb.rules
```

随后通过 `udevadm` 重新加载规则并触发 tty 设备。安装时需要输入当前用户的 `sudo` 密码。
It then reloads the rules with `udevadm` and triggers tty devices. The current user's `sudo` password is required.

如果脚本提示规则已安装但 `/dev/imu_usb` 尚未创建，请拔出并重新插入 IMU，再继续验证。
If the script says the rule is installed but `/dev/imu_usb` does not exist, unplug and reconnect the IMU, then continue verification.

### 3.4 verify：验证绑定结果
### 3.4 verify: Verify the binding result

依次执行：
Run the following commands in order:

```bash
ls -l /dev/imu_usb
readlink -f /dev/imu_usb
ls -l "$(readlink -f /dev/imu_usb)"
groups
```

正常情况下，第一条命令会显示 `/dev/imu_usb` 是一个符号链接，例如：
Normally, the first command shows that `/dev/imu_usb` is a symbolic link, for example:

```text
lrwxrwxrwx 1 root root 7 Jul 11 10:00 /dev/imu_usb -> ttyUSB0
```

`readlink -f` 会显示当前真实设备节点，例如：
`readlink -f` shows the current real device node, for example:

```text
/dev/ttyUSB0
```

真实设备的权限应包含用户组读写权限，类似：
The real device permissions should include group read/write access, for example:

```text
crw-rw---- 1 root dialout ... /dev/ttyUSB0
```

规则中各权限字段的含义如下：
The rule permission fields mean:

- `GROUP="dialout"`：设备归属 `dialout` 用户组；
- `GROUP="dialout"`: the device belongs to the `dialout` group;
- `MODE="0660"`：设备所有者和 `dialout` 组可读写，其他用户无权访问；
- `MODE="0660"`: the device owner and `dialout` group can read and write; other users cannot access it;
- `TAG+="uaccess"`：兼容采用动态访问授权的桌面登录环境。
- `TAG+="uaccess"`: supports desktop login environments that use dynamic access authorization.

真实设备编号以后即使从 `ttyUSB0` 变成 `ttyUSB1`，应用程序仍然只使用 `/dev/imu_usb`。
Even if the real node later changes from `ttyUSB0` to `ttyUSB1`, applications continue to use `/dev/imu_usb`.

## 4. 两种规则使用方式
## 4. Two rule usage modes

### 方式 A：物理端口规则（推荐）
### Method A: Physical-port rule (recommended)

无论电脑上有一个还是多个 USB 串口设备，均推荐使用：
Use this method whether the computer has one or multiple USB serial devices:

```bash
~/IMU/bind_usb.sh list
~/IMU/bind_usb.sh make-rule /dev/ttyUSB0
~/IMU/bind_usb.sh install
```

把 `/dev/ttyUSB0` 替换为 IMU 当前的实际 `ttyUSB` 或 `ttyACM` 节点。该方式同时匹配实际 VID/PID 与 `ID_PATH`，绑定关系最明确。
Replace `/dev/ttyUSB0` with the IMU's actual `ttyUSB` or `ttyACM` node. This method matches both the real VID/PID and `ID_PATH`, giving the clearest binding.

### 方式 B：默认 CH340/CH341 规则（仅限快捷部署）
### Method B: Default CH340/CH341 rule (quick deployment only)

资料自带的初始 `imu_usb.rules` 只匹配：
The initial `imu_usb.rules` included with the package matches only:

```text
ttyUSB*，VID:PID 1a86:7523
```

它适合“机器上只有一个 CH340/CH341 USB 串口设备”的快捷部署：
It is suitable for quick deployment when the machine has only one CH340/CH341 USB serial device:

```bash
~/IMU/bind_usb.sh install
```

默认规则不限制物理 USB 口。如果同时接入多个 VID:PID 为 `1a86:7523` 的设备，它们可能争用 `/dev/imu_usb`。遇到以下任一情况，必须改用方式 A：
The default rule does not restrict the physical USB port. Multiple devices with VID:PID `1a86:7523` may compete for `/dev/imu_usb`. Use Method A in any of these cases:

- 同时连接多个 CH340/CH341 串口设备；
- multiple CH340/CH341 serial devices are connected;
- IMU 使用 CP210x、CDC ACM 或其他 USB 串口芯片；
- the IMU uses CP210x, CDC ACM, or another USB-serial chip;
- 需要把固定设备名绑定到指定物理 USB 口。
- the stable device name must be tied to a specific physical USB port.

执行 `make-rule` 会改写同目录的 `imu_usb.rules`，将默认快捷规则替换为当前设备的物理端口规则。
Running `make-rule` rewrites the local `imu_usb.rules`, replacing the default quick rule with a physical-port rule for the current device.

## 5. 脚本安装过程与手动安装
## 5. Script installation and manual installation

`bind_usb.sh install` 实际执行的核心操作为：
The core operations performed by `bind_usb.sh install` are:

```bash
sudo install -m 0644 ~/IMU/imu_usb.rules /etc/udev/rules.d/99-imu-usb.rules
sudo udevadm control --reload-rules
sudo udevadm trigger --subsystem-match=tty
```

通常直接运行脚本即可。如果需要手动安装规则，可执行同样的命令，然后拔插一次 IMU：
Normally, run the script directly. To install the rule manually, run the same commands and reconnect the IMU once:

```bash
sudo install -m 0644 ~/IMU/imu_usb.rules /etc/udev/rules.d/99-imu-usb.rules
sudo udevadm control --reload-rules
sudo udevadm trigger --subsystem-match=tty
```

安装后再次执行第 3.4 节的四条验证命令。
After installation, run the four verification commands in section 3.4 again.

## 6. 测试串口访问
## 6. Test serial-port access

确认 `/dev/imu_usb` 存在、当前用户已加入 `dialout` 且已经重新登录后，可测试串口能否打开：
After confirming that `/dev/imu_usb` exists, the current user is in `dialout`, and you have logged in again, test whether the serial port can be opened:

```bash
python3 - <<'PY'
import serial

port = '/dev/imu_usb'
ser = serial.Serial(port, 115200, timeout=1)
print('opened:', ser.name)
ser.close()
PY
```

正常输出类似：
Typical output:

```text
opened: /dev/imu_usb
```

`115200` 是本套 ROS1 IMU 源码使用的默认波特率。它必须与模块当前上电配置一致；如果模块已被配置为其他波特率，应同步修改测试命令和驱动参数。
`115200` is the default baud rate used by this ROS1 IMU source. It must match the module's current startup configuration. If the module uses another baud rate, update the test command and driver parameters together.

此测试只证明设备节点存在且当前用户能够打开串口，不代表 IMU 数据帧和驱动协议已经验证通过。
This test only proves that the device node exists and the current user can open the serial port; it does not validate IMU data frames or the driver protocol.

## 7. ROS1 使用方式
## 7. ROS1 usage

启动当前 `imu_usb` ROS1 驱动：
Start the current `imu_usb` ROS1 driver:

```bash
roslaunch imu_usb imu_usb.launch port:=/dev/imu_usb baudrate:=115200
```

启动驱动并打开 RViz：
Start the driver and open RViz:

```bash
roslaunch imu_usb imu_usb_rviz.launch port:=/dev/imu_usb baudrate:=115200
```

如果两个 launch 文件已经把 `port` 默认值配置为 `/dev/imu_usb`，可以省略 `port:=/dev/imu_usb`。不要使用不存在的旧 launch 名称。
If both launch files already default `port` to `/dev/imu_usb`, you can omit `port:=/dev/imu_usb`. Do not use obsolete launch names that do not exist.

## 8. ROS2 与 Docker 使用说明
## 8. ROS2 and Docker usage

### 8.1 ROS2

udev 绑定与 ROS 版本无关，ROS2 程序同样可以使用 `/dev/imu_usb`。本项目的 ROS2 源码位于 `~/IMU/ROS2源码`，复制到 `~/ROS2_IMU_ws` 后，使用实际工程中的 launch 文件：
udev binding is independent of the ROS version, so ROS2 programs can also use `/dev/imu_usb`. The ROS2 source is in `~/IMU/ROS2源码`; after copying it to `~/ROS2_IMU_ws`, use the launch files from the actual workspace:

```bash
source /opt/ros/humble/setup.bash
source ~/ROS2_IMU_ws/install/setup.bash
ros2 launch imu_usb imu_usb.launch.py \
  port:=/dev/imu_usb baudrate:=115200 \
  device_type:=10axis algorithm:=9axis \
  baro_auto_calibration:=false report_flags_mode:=default_by_device
```

需要 RViz2 时使用：
Use this when RViz2 is needed:

```bash
ros2 launch imu_usb imu_usb_rviz.launch.py \
  port:=/dev/imu_usb baudrate:=115200 \
  device_type:=10axis algorithm:=9axis \
  baro_auto_calibration:=false report_flags_mode:=default_by_device
```

IIC 方式对应 `imu_iic` 包和 `imu_iic.launch.py`、`imu_iic_rviz.launch.py`；总线参数使用 `bus_id:=1 address:=0x50`。六轴、九轴、十轴的参数组合以 Jetson 教程 6.6.1 节为准。
The I2C method uses the `imu_iic` package and `imu_iic.launch.py` or `imu_iic_rviz.launch.py`; use `bus_id:=1 address:=0x50`. Use section 6.6.1 of the Jetson guide for six-axis, nine-axis, and ten-axis parameter combinations.

### 8.2 Docker

udev 规则应安装在宿主机。先在宿主机确认绑定结果：
Install udev rules on the host. First verify the binding on the host:

```bash
ls -l /dev/imu_usb
readlink -f /dev/imu_usb
```

创建容器时映射固定设备：
When creating the container, map the stable device:

```bash
docker run --device=/dev/imu_usb:/dev/imu_usb ...
```

如果容器不能通过符号链接访问真实设备，可以把真实节点一同映射：
If the container cannot access the real device through the symlink, map the real node as well:

```bash
REAL_DEV="$(readlink -f /dev/imu_usb)"
docker run --device=/dev/imu_usb:/dev/imu_usb --device="$REAL_DEV:$REAL_DEV" ...
```

修改宿主机 udev 规则不会自动更新已经运行的容器；需要按项目的容器启动方式重新创建容器并加入设备映射。
Changing host-side udev rules does not update a running container automatically. Recreate the container using the project startup method and add the device mapping.

## 9. 为什么使用 ID_PATH
## 9. Why use ID_PATH

可以用以下命令查看设备的 udev 属性：
Use the following command to view the device udev properties:

```bash
udevadm info --query=property --name /dev/ttyUSB0 | sort
```

将 `/dev/ttyUSB0` 替换为实际设备。也可以使用脚本查看详细信息：
Replace `/dev/ttyUSB0` with the actual device. You can also use the script to view details:

```bash
~/IMU/bind_usb.sh info /dev/ttyUSB0
```

`ID_PATH` 是 udev 为设备提供的物理连接路径。`make-rule` 直接读取这个完整属性并写入规则，可以避免手工从多层父设备属性中拼装匹配条件。不同 Linux 主机、USB 控制器和 Hub 的路径都可能不同，因此不要复制其他机器上的示例路径。
`ID_PATH` is the physical connection path supplied by udev. `make-rule` reads this complete property and writes it into the rule, avoiding manual assembly from multiple parent-device properties. Paths differ between Linux hosts, USB controllers, and hubs, so do not copy an example path from another machine.

如果当前设备没有可用的 `ID_PATH`，脚本会拒绝生成物理端口规则。请先检查系统是否正确识别设备，或在确认只有一个 CH340/CH341 串口设备时使用默认快捷规则。
If the current device has no usable `ID_PATH`, the script refuses to generate a physical-port rule. First check device detection, or use the default quick rule only after confirming that there is one CH340/CH341 serial device.

## 10. 常见问题排查
## 10. Troubleshooting

### 10.1 没有识别到 `ttyUSB` 或 `ttyACM` 设备
### 10.1 No `ttyUSB` or `ttyACM` device detected

检查内核消息和设备列表：
Check kernel messages and the device list:

```bash
dmesg | tail -n 50
ls -l /dev/ttyUSB* /dev/ttyACM* 2>/dev/null
~/IMU/bind_usb.sh list
```

如果完全没有新增串口节点，应先检查 USB 线、供电、接口和 USB 转串口驱动；此时安装 udev 规则无法解决设备未识别问题。
If no new serial node appears, check the USB cable, power, connector, and USB-serial driver first. Installing a udev rule cannot fix an undetected device.

### 10.2 没有生成 `/dev/imu_usb`
### 10.2 `/dev/imu_usb` was not created

检查本地规则与已安装规则：
Check the local rule and the installed rule:

```bash
gedit ~/IMU/imu_usb.rules
sudo -H gedit /etc/udev/rules.d/99-imu-usb.rules
```

重新安装后拔插 IMU：
After reinstalling, unplug and reconnect the IMU:

```bash
~/IMU/bind_usb.sh install
ls -l /dev/imu_usb
```

如果使用的是物理端口规则，确认 IMU 插在生成规则时使用的同一个 USB 口。换口后重新执行完整推荐流程。
With a physical-port rule, confirm that the IMU is connected to the same USB port used when generating the rule. If you change ports, repeat the complete recommended workflow.

### 10.3 提示 `Permission denied`
### 10.3 `Permission denied` is reported

检查真实设备权限与用户组：
Check the real-device permissions and user groups:

```bash
readlink -f /dev/imu_usb
ls -l "$(readlink -f /dev/imu_usb)"
groups
```

确认规则包含 `GROUP="dialout", MODE="0660"`，再将当前用户加入用户组：
Confirm that the rule contains `GROUP="dialout", MODE="0660"`, then add the current user to the group:

```bash
sudo usermod -aG dialout "$USER"
```

退出并重新登录后再测试。不要通过向所有用户开放读写权限来绕过正确的串口用户组配置。
Log out and log in again before testing. Do not bypass the correct serial-group configuration by granting read/write access to every user.

### 10.4 `/dev/imu_usb` 指向错误设备
### 10.4 `/dev/imu_usb` points to the wrong device

这通常是使用默认 CH340/CH341 规则且同时连接了多个同型号设备导致的。拔插确认 IMU 的实际节点，然后生成物理端口规则：
This usually occurs when the default CH340/CH341 rule is used with multiple same-model devices. Reconnect the IMU to identify its actual node, then generate a physical-port rule:

```bash
~/IMU/bind_usb.sh list
~/IMU/bind_usb.sh make-rule /dev/ttyUSB0
~/IMU/bind_usb.sh install
```

把 `/dev/ttyUSB0` 替换为实际节点，最后按第 3.4 节验证。
Replace `/dev/ttyUSB0` with the actual node, then verify it as described in section 3.4.

### 10.5 VID:PID 不是 `1a86:7523`
### 10.5 VID:PID is not `1a86:7523`

这表示设备不是默认 CH340/CH341，或系统识别到的是其他串口设备。不要修改默认规则中的数字后直接猜测；使用脚本读取当前设备的实际 VID、PID 和 `ID_PATH`：
This means the device is not the default CH340/CH341 or the system detected another serial device. Do not guess by editing the numbers in the default rule; use the script to read the actual VID, PID, and `ID_PATH`:

```bash
~/IMU/bind_usb.sh list
~/IMU/bind_usb.sh make-rule /dev/ttyACM0
~/IMU/bind_usb.sh install
```

把示例节点替换为实际设备。只要属性完整，脚本会自动生成匹配 `ttyUSB*` 或 `ttyACM*` 的规则。
Replace the example node with the actual device. If all properties are present, the script generates a rule matching `ttyUSB*` or `ttyACM*` automatically.

### 10.6 `make-rule` 提示 VID、PID 或 `ID_PATH` 为空
### 10.6 `make-rule` reports an empty VID, PID, or `ID_PATH`

脚本为避免生成不可靠规则会主动停止。先执行：
The script stops to avoid generating an unreliable rule. Run this first:

```bash
~/IMU/bind_usb.sh info /dev/ttyUSB0
udevadm info --query=property --name /dev/ttyUSB0 | sort
```

如果设备节点填错，请换成实际节点；如果属性确实缺失，应检查设备识别和 udev 数据，不要继续安装旧规则冒充当前设备。
If the device node is wrong, replace it with the actual node. If the properties are genuinely missing, check device detection and udev data instead of installing an old rule as a substitute.

## 11. 新机器快速部署命令
## 11. Quick deployment commands for a new machine

假设资料位于 `~/IMU`，并且拔插确认 IMU 当前是 `/dev/ttyUSB0`：
Assume the files are in `~/IMU` and reconnecting the IMU confirmed `/dev/ttyUSB0` as the current node:

```bash
chmod +x ~/IMU/bind_usb.sh
bash -n ~/IMU/bind_usb.sh
~/IMU/bind_usb.sh list
~/IMU/bind_usb.sh make-rule /dev/ttyUSB0
~/IMU/bind_usb.sh install
ls -l /dev/imu_usb
readlink -f /dev/imu_usb
ls -l "$(readlink -f /dev/imu_usb)"
sudo usermod -aG dialout "$USER"
```

如果实际设备是 `/dev/ttyACM0` 或其他编号，必须替换命令中的设备节点。退出并重新登录后，最终验证：
If the actual device is `/dev/ttyACM0` or another number, replace the device node in the commands. After logging out and logging in again, perform the final verification:

```bash
ls -l /dev/imu_usb
readlink -f /dev/imu_usb
groups
```

之后所有 IMU 程序统一使用：
All IMU programs should use this stable path afterward:

```text
/dev/imu_usb
```
