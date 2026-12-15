# STM32H7 ↔ RK3576 底盘链路协议 V2（实现版）

## 背景

现有 `AA 55` 图传帧协议已经退役，只保留回归测试，不作为任何底盘产品协议。
新的串口链路必须同时覆盖：

- RK3576/ROS2 向 STM32H7 下发连续速度指令；
- STM32H7 回传编码器里程计、IMU、ToF、电量、故障与控制状态；
- 低频模式切换、高风险动作和参数读写；
- 最新值控制，不允许命令 FIFO 堆积；
- 与 `cmd_vel`、`odom`、`imu` 和故障状态的 ROS2 对接。

图像上传继续走 RK3576 → HTTP → 客户服务器，不进入这条底盘串口链路。

## 设计目标

- 语义清晰：控制命令、状态遥测、事件上报、参数管理分开；
- 最新值：速度命令只保留最新一条，不排队；
- 可扩展：消息头固定，payload 按版本扩展；
- 低开销：STM32 侧可零拷贝解析，字段按小端定长编码；
- 安全优先：心跳超时立即停车，故障后不自动恢复；
- ROS 友好：上位机只负责导航与规划，底盘只吃 `Twist` 和少量模式命令。

## 物理层建议

- 传输：UART + DMA circular + idle/HT/TC 唤醒
- 编码：二进制小端
- 校验：CRC16-Modbus
- 推荐波特率：
- 当前配置：921600（USART3，PB10/PB11，8N1）
- 兼容低速调试：115200（只适合紧凑遥测）

当前发送基础状态、odom、IMU、ToF、电机/升降诊断及每 30 s 一帧电池遥测；故障事件
目前不主动发送，故障从基础状态读取。921600 为当前链路配置，能为 DMA 抖动和后续字段
保留余量。

## 帧头

```text
0      1      2      3      4      5      6      7      8..n   n+1  n+2
+------+------+------+------+------+------+------+------+------+------+
| 0xAA | 0x55 | VER  | TYPE | SEQ  | FLAGS| LEN_L| LEN_H| PAYLOAD  | CRC |
+------+------+------+------+------+------+------+------+------+------+
```

- `VER`：协议版本，当前建议 `0x02`
- `TYPE`：消息类型
- `SEQ`：序号，便于丢包/乱序诊断
- `FLAGS`：保留位，后续可放压缩、加密、分片等
- `LEN`：payload 长度，单位字节
- `CRC`：对 `VER..PAYLOAD` 做 CRC16-Modbus

## 消息分类

### 上位机 → STM32H7

| Type | 名称 | 用途 |
| --- | --- | --- |
| `0x10` | `CMD_CHASSIS_TWIST` | 速度闭环主命令 |
| `0x11` | `CMD_MODE` | 使能、停机、故障复位、回仓/人工模式切换 |
| `0x12` | `CMD_PARAM_SET` | 运行参数写入 |
| `0x13` | `CMD_PARAM_GET` | 运行参数查询 |
| `0x14` | `CMD_TIME_SYNC` | 可选时间同步 |
| `0x15` | `CMD_MANUAL_CONTROL` | 遥控摇杆/方向键速度 |
| `0x16` | `CMD_LIFT_CONTROL` | 升降杆停止/上升/下降 latest-value 控制 |
| `0x1F` | `CMD_ESTOP` | 急停/急停释放，最高优先级 |

### STM32H7 → 上位机

| Type | 名称 | 用途 |
| --- | --- | --- |
| `0x80` | `TELEM_BASE_STATE` | 状态、模式、故障、抑制、命令年龄 |
| `0x81` | `TELEM_WHEEL_ODOM` | 编码器里程计、轮速、累计计数、车体速度 |
| `0x82` | `TELEM_IMU` | 姿态、角速度、加速度、温度 |
| `0x83` | `TELEM_TOF` | 左侧到右侧五路测距与有效标志 |
| `0x84` | `TELEM_BATTERY` | 电压、电流、电量、充电状态 |
| `0x85` | `EVENT_FAULT` | 故障/恢复事件 |
| `0x86` | `ACK` | 仅用于模式/参数/急停等低频命令确认 |
| `0x87` | `NACK` | 命令拒绝或解析失败 |
| `0x88` | `PARAM_VALUE` | 参数查询/校验结果 |
| `0x89` | `TELEM_LIFT_STATE` | 升降杆请求、实际输出和停机原因 |
| `0x8A` | `TELEM_MOTOR_DIAG` | 轮速目标、反馈、PID 占空比和输出接受状态 |

## 命令语义

### 1. `CMD_CHASSIS_TWIST`

这是 RK3576 ROS2 `geometry_msgs/Twist` 的串口化版本，但只使用差速底盘真正需要的字段：

- `linear.x` → 纵向速度 `vx`
- `angular.z` → 偏航角速度 `wz`
- 其余 4 个自由度应为 0 或被桥接节点显式忽略

建议 payload：

| 字段 | 类型 | 单位 | 说明 |
| --- | --- | --- | --- |
| `vx_mm_s` | `int16`/`int32` | mm/s | 前进为正 |
| `wz_mrad_s` | `int16`/`int32` | mrad/s | 左转为正 |
| `ax_mm_s2` | `int16`/`int32` | mm/s² | 可选，限加速度 |
| `aw_mrad_s2` | `int16`/`int32` | mrad/s² | 可选，限角加速度 |
| `ttl_ms` | `uint16` | ms | 命令有效期，STM32 侧仍保留 250 ms 硬超时 |
| `mode` | `uint8` | - | 速度/回仓/手动/停机等 |
| `flags` | `uint8` | bit | 使能、航向保持、软停、故障恢复等 |

建议：

- 速度命令走 latest-value mailbox，不允许排队；
- 仅最新序号命令生效；
- 旧序号控制帧拒绝执行，不允许覆盖更新的控制意图；
- 与最近接受命令相同的 `SEQ` 视为重传：不重复执行、不刷新命令 TTL；
  若设置 `ACK_REQ`，下位机可补发成功 ACK；
- 命令过期必须停车；
- 直行时可设置航向保持标志，由 STM32 用 IMU 做 yaw hold。
- `CMD_CHASSIS_TWIST` 只表达连续速度，不表达按钮语义；遥控 UI 可使用下面的
  `CMD_MANUAL_CONTROL` 便捷输入，但下位机最终仍统一转换为连续速度。

遥控建图时使用 `CMD_MANUAL_CONTROL`，它是对上述连续速度命令的便捷输入，不是
另一条控制链。下位机在 `MANUAL` 模式接受正常输入；在 `STANDBY` 只接受零速
中立帧，用于安全建立新鲜命令后再切换模式。选择 `MANUAL` 只建立会话，不立即
使能电机：第一帧非零手动命令自动申请使能，中立帧立即撤销使能但保留 MANUAL
会话。它仍使用相同的 latest-value 邮箱、8 位序号、TTL、加速度限制、ToF/急停
安全闸门。

### 1.1 `CMD_MANUAL_CONTROL`

payload 固定 12 字节。摇杆轴和方向键二选一：当 `buttons != 0` 时，两个轴必须
为 0；当 `buttons == 0` 时使用轴值。轴值范围为 -1000..1000，`speed_scale`
范围为 0..1000，最终速度按产品硬上限缩放。纯摇杆输入在 ±50 范围内归零，
避免手柄中位噪声造成低速爬行。

| 偏移 | 字段 | 类型 | 单位 | 说明 |
| --- | --- | --- | --- | --- |
| 0 | `linear_axis` | `int16` | -1000..1000 | 正值前进，负值后退 |
| 2 | `angular_axis` | `int16` | -1000..1000 | 正值左转，负值右转 |
| 4 | `speed_scale` | `uint16` | 0..1000 | 总速度比例，1000 为 100% |
| 6 | `ttl_ms` | `uint16` | ms | 0 使用默认通信超时 |
| 8 | `flags` | `uint8` | bit | 与 `CMD_CHASSIS_TWIST` 相同 |
| 9 | `buttons` | `uint8` | bit | 方向键位 |
| 10 | `reserved` | `uint16` | - | 必须为 0 |

`buttons` 位定义：

- bit0 `FORWARD`；
- bit1 `REVERSE`；
- bit2 `LEFT`；
- bit3 `RIGHT`；
- 同一轴的相反方向不能同时置位；前进/后退可与左/右组合实现弧线运动。

例如 70% 前进：`linear_axis=1000, angular_axis=0, speed_scale=700`；右转：
`buttons=RIGHT, speed_scale=500`。松杆必须立即发送一帧轴值 0、按钮 0 的中立帧，
随后空闲时无需持续发送零速；不能把 TTL 到期当作正常停车手段。

### 2. `CMD_MODE`

用于低频状态切换，不参与高频控制：

- `STANDBY`
- `ACTIVE`
- `FAULT_RESET`
- `ESTOP_ASSERT`
- `ESTOP_RELEASE`
- `DOCK_ASSIST`

### 3. `CMD_PARAM_SET/GET`

用于调参与标定，不走高频链路。
例如：

- 轮距、轮周长、方向反转；
- 轮速 PID；
- 航向保持 PID；
- ToF 阈值；
- 电量/告警阈值。

## 遥测建议

### 1. `TELEM_BASE_STATE`

建议包含：

- `robot_state`
- `active_faults`
- `motion_inhibits`
- `motion_allowed`
- `current_mode`
- `last_cmd_seq`
- `last_cmd_age_ms`
- `control_active`

### 2. `TELEM_WHEEL_ODOM`

这帧是上位机做里程计/融合的核心输入。建议包含：

- 左/右轮累计计数
- 左/右轮速度（milli-rpm）
- 左/右轮最近边沿时间/周期（可选）
- 车体线速度 `vx`
- 车体角速度 `wz`
- 可选的本地死 reckoning 位姿 `x_mm / y_mm / yaw_mdeg`
- 采样时间戳 `stamp_ms` 或单调 tick

说明：

- STM32 侧的主输出应是原始轮速/累计计数和必要诊断；
- RK3576 侧把它和 IMU 做融合，再喂给 ROS2 的 `/odom` 和 TF；
- 如果后续希望上位机自己融合，MCU 仍可只回传原始轮速/累计计数，不回传位姿。

### 3. `TELEM_IMU`

建议包含：

- `roll_mdeg / pitch_mdeg / yaw_mdeg`
- `gx_mdps / gy_mdps / gz_mdps`
- `ax_mg / ay_mg / az_mg`
- 温度、时间戳、有效标志
- 采样时间戳 `stamp_ms` 或单调 tick

这帧和轮式里程计一起回传，给 ROS2 做融合或航向约束。

### 4. `TELEM_TOF`

固定包含：

- 左侧、左前、中前、右前、右侧距离
- 有效/阻挡/不可用标志
- 传感器健康状态

### 5. `TELEM_BATTERY`

建议包含：

- 电压、电流、SOC、充电状态、欠压/低电标志

### 6. `EVENT_FAULT`

建议用于异步上报：

- 新故障置位
- 故障清除
- 传感器失联/恢复
- 急停/急停释放

## ROS2 映射建议

### 下发

- `cmd_vel` → `CMD_CHASSIS_TWIST`
- 手动/自动模式切换 → `CMD_MODE`
- 急停按钮 → `CMD_ESTOP`
- 升降按钮/摇杆 → `CMD_LIFT_CONTROL`（运行期间持续刷新）

### 回传

- `TELEM_WHEEL_ODOM` + `TELEM_IMU` → ROS2 `odom` / TF / 融合定位
- `TELEM_BASE_STATE` → 机器人状态面板
- `TELEM_TOF` → 近距离避障与回仓策略
- `TELEM_BATTERY` → 电量与告警
- `EVENT_FAULT` → 故障弹窗和日志
- `TELEM_LIFT_STATE` → 升降方向、命令 TTL 和停机原因；不能当作高度反馈

## 上位机控制下位机实操教程

本节描述当前正式主线固件的真实控制流程。上位机不能只发送一帧非零速度后等待
电机动作：正式固件不会因速度帧自动使能，而且运动命令默认在 250 ms 后失效。
建议先用本节流程完成裸串口联调，再接入 ROS2 节点。

### 0. 对接边界与最短成功路径

上位机只发送车体目标，不发送左右轮 PWM，也不在 RK3576 重复实现轮速 PID：

```text
导航器 /cmd_vel
    │  linear.x、angular.z
    ▼
唯一 UART bridge：单位换算、SEQ、编码、ACK 事务、重连
    │  0x10 CMD_CHASSIS_TWIST + 0x11 CMD_MODE
    ▼
STM32：状态机、安全门、差速运动学、双轮 PID、PWM
    │
    └─ 0x80/0x81/0x82/0x83/0x89/0x8A 遥测返回上位机
```

导航模式最短成功路径固定为：

1. 收到合法 `0x80`，证明 MCU TX、波特率和上行解析正常；
2. 从 `0x80.last_cmd_seq` 同步全局下行 SEQ；
3. 发送零 `0x10` 并确认 ACK；
4. 发送 `0x11 mode=ACTIVE(1), source=ROS(1)` 并确认 ACK；
5. 以 20~50 Hz 连续发送非零 `0x10`；
6. 同时确认 `0x80.motion_allowed=1`，并用 `0x8A` 检查目标、PID 和最终输出；
7. 导航取消、`/cmd_vel` 超时、串口异常或进程退出时立即发送零 `0x10`，再请求
   STANDBY。

任何一步失败都停在零速，不允许跳过 ACK/状态确认后继续发非零目标。

### 1. 串口和接线

当前正式上位机通信口为 `USART3`：

| 项目 | 配置 |
| --- | --- |
| STM32 TX | `PB10`，连接 USB 转串口的 RX |
| STM32 RX | `PB11`，连接 USB 转串口的 TX |
| 地 | STM32 GND 与 USB 转串口 GND 共地 |
| 波特率 | `921600` |
| 数据格式 | `8N1`，无硬件流控 |
| 电平 | 3.3 V TTL，不能连接 RS-232 电平 |

上电后下位机会主动发送 `0x80/0x81/0x82/0x83/0x89/0x8A` 等二进制遥测。
这些字节不是文本，直接用串口助手的文本窗口查看会显示“乱码”，应使用 HEX 模式或
协议解析程序。看到周期性 `AA 55 02 ...` 只能证明下位机 TX 正常，不能证明它已经
接受上位机命令。

Linux 首次对接建议先确认稳定设备路径和独占关系：

```bash
PORT=/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0
readlink -f "$PORT"                 # 例如 /dev/ttyUSB1
ls -l "$PORT"
sudo fuser -v "$PORT"              # 有输出表示已被进程占用
stty -F "$PORT" 921600 cs8 -cstopb -parenb raw -echo
timeout 3s cat "$PORT" | xxd -g 1 -l 128
```

抓包前必须停止 `uart_mcu_bridge`、串口助手和其他测试脚本。正常裸接收应看到重复的
`aa 55 02`；3 秒完全没有字节时，不要继续查 ROS service，应先查端口是否选错、
PB10/PB11 是否交叉、是否共地、MCU 是否运行，以及冷启动后是否必须复位。只看到
`Connected UART V2 transport` 仅证明 Linux 成功打开设备文件，不证明 MCU 有回包。

若多个转换器都使用相同 VID/PID，`by-id` 名字仍可能不足以区分，应结合
`udevadm info --query=property --name "$PORT"` 的 `ID_PATH` 绑定物理 USB 口，不能长期
依赖 `/dev/ttyUSB0`、`/dev/ttyUSB1` 的枚举顺序。

### 2. 上位机必须实现的帧打包

一帧由 `AA 55`、6 字节固定头、payload 和 2 字节 CRC 组成。下面的 Python 函数
可以作为上位机实现的参考；正式程序可使用 C++/Rust 实现相同逻辑。

```python
import struct

SOF = b'\xAA\x55'
VERSION = 0x02
FLAG_ACK_REQ = 0x01

def crc16_modbus(data: bytes) -> int:
    crc = 0xFFFF
    for value in data:
        crc ^= value
        for _ in range(8):
            crc = (crc >> 1) ^ 0xA001 if (crc & 1) else (crc >> 1)
    return crc & 0xFFFF

def build_frame(msg_type: int, seq: int, flags: int,
                payload: bytes) -> bytes:
    if len(payload) > 64:
        raise ValueError('payload too long')
    body = struct.pack('<BBBBH', VERSION, msg_type, seq & 0xFF,
                       flags & 0xFF, len(payload)) + payload
    return SOF + body + struct.pack('<H', crc16_modbus(body))
```

CRC 输入从 `VER` 开始，到 payload 最后一个字节结束，不包含 `AA 55`；CRC 初值为
`0xFFFF`，多项式为 `0xA001`，结果低字节先发送。不要对 Python/C 结构体内存直接
计算 CRC，因为结构体填充和端序可能不同。

#### 2.1 接收端必须是增量流解析器

UART 的一次 `read()` 不等于一帧，实际会出现半包、粘包、一个字节一个字节到达，
以及错误字节后紧跟合法帧。上位机接收器必须维护持久缓冲区并循环执行：

1. 搜索 `AA 55`；找不到时最多保留末尾一个 `AA`；
2. 至少收到 8 字节后读取 `LEN`，`LEN > 64` 时丢一个字节重新搜头；
3. 等待 `10 + LEN` 字节，不足时保留缓冲区等待下一次 `read()`；
4. 校验版本、固定 TYPE 对应长度和 CRC；失败时从当前候选头之后重新同步；
5. 一次 read 含多帧时必须全部解析，不能只处理第一帧；
6. 分别累计有效帧、CRC、长度、版本、丢弃字节和序号空洞。

禁止用“读到 `AA55` 后再阻塞读固定长度”的临时写法：断线或错 LEN 会长期卡住唯一
reader。仓库的 `Tools/serial_diagnostic/protocol.py::StreamParser` 是可测试参考实现。

#### 2.2 推荐线程与队列模型

- 只有一个 reader 持有串口读路径并驱动增量解析器；
- 只有一个 writer 从有界队列取帧并写串口；所有业务命令都经过它分配全局 SEQ；
- 高频速度采用 latest-value 槽，新的 `/cmd_vel` 覆盖尚未发送的旧值，禁止 FIFO
  积压历史速度；
- 模式、急停、参数等控制面命令走独立低频事务队列，按 `ref_type/ref_seq` 等待响应；
- reader 只解析和投递快照，ROS 发布、日志落盘等耗时工作不能阻塞串口读取；
- 队列满、写超时、设备拔出均进入统一断链路径：撤销非零目标、清空待发送速度、
  尝试零速/停机并关闭失效句柄。

### 3. 全局 SEQ 管理

除幂等查询 `CMD_PARAM_GET` 外，所有上位机命令共用一个 8 位递增序号。底盘速度、
模式、急停和升降杆不能各自维护独立 SEQ。

```python
class CommandSequence:
    def __init__(self, last_seq: int):
        self.value = last_seq & 0xFF

    def next(self) -> int:
        self.value = (self.value + 1) & 0xFF
        return self.value
```

串口节点启动或重连时，先读取一帧 `TELEM_BASE_STATE(0x80)`，取其
`last_cmd_seq` 低 8 位作为 `last_seq`，下一条命令统一使用
`(last_seq + 1) & 0xFF`。`last_cmd_age_ms=65535` 既可能表示本次启动后从未接受命令，
也可能表示旧命令年龄已经饱和到 `uint16` 上限，不能单凭该字段改从 0 开始计数。
从未接受命令时 `last_cmd_seq` 上报 0，从 1 开始仍是合法新序号。这样可避免上位机
进程重启后误把仍在运行的下位机已有序号当成空状态。

- 新序号：相对最近序号前进 `1..127`，接受；
- 相同序号：只作为重传，不重复执行，也不会刷新运动 TTL；
- 相对最近序号落后 `128..255`：拒绝；
- 只有一处代码可以写串口；遥控节点、导航节点和升降节点必须通过同一发送仲裁器
  取得 SEQ 并排队发送。

#### 典型错误：话题与服务各自计数

例如 bridge 先把 `/cmd_vel` 的零速编码成 `SEQ=2` 并被底盘接受，随后
`/chassis/set_mode` 又把 ACTIVE 编码成 `SEQ=1`。此时下位机返回：

```text
status=3 (BAD_STATE)
detail=2
```

这里 `detail=2` 是下位机最近接受的全局命令序号，说明被拒绝的 `SEQ=1` 已经过期；
它不是 ROS 2 service 的参数错误，也不是 ToF 或电机故障。修复位置应在 bridge：
`cmd_vel` 订阅回调、模式/急停/参数 service 和升降控制必须把“待发送命令”交给同一个
writer，由 writer 在真正出队发送时分配 SEQ。不能在各回调中提前取号，否则并发回调
即使共享一个原子计数器，也可能以 `SEQ=2 -> SEQ=1` 的顺序写入串口。

若现场已经出现该错误，应等待最新 `0x80`，从其 `last_cmd_seq + 1` 恢复；不要把
ACTIVE 原样重复发送，因为相同的旧 SEQ 仍会被拒绝。

`PARAM_GET(0x13)` 是例外：它是幂等查询，不推进 MCU 的状态命令序号窗口。它可以
使用任意帧头 SEQ，但仍建议由统一 writer 发出并按 `PARAM_VALUE.param_id` 关联，避免
多个调用方争抢响应。

### 4. 人工遥控建图的正确启动流程

当前正式固件采用“MANUAL 会话 + 按需运动使能”。必须先建立会话，再发送非零
控制：

1. 等待并解析 `TELEM_BASE_STATE(0x80)`，确认串口方向和协议版本正确；
2. 在 `STANDBY` 发送一帧零速 `CMD_MANUAL_CONTROL(0x15)`，建议请求 ACK；
3. 使用更大的全局 SEQ 发送 `CMD_MODE(0x11)`，`mode=MANUAL(2)`、
   `source=REMOTE(6)`，并请求 ACK；
4. 收到该 MODE 的成功 ACK，或从 `0x80` 确认 `robot_state=STANDBY(1)`、
   `mode=MANUAL(2)` 且无阻断故障；
5. 按下期间以 20~50 Hz 连续发送非零 `CMD_MANUAL_CONTROL`；第一帧会自动申请
   运动使能，随后 `0x80` 应显示 `robot_state=ACTIVE(2)`、`motion_allowed=1`；
6. 松开摇杆时立即发送一帧中立命令；固件撤销使能并回到 STANDBY，空闲期间无需
   继续发送零速；
7. 退出遥控时先发送零速，再发送 `CMD_MODE(mode=STANDBY)`。

推荐状态机：

```text
等待 0x80
   │
   ▼
发送零速 0x15 + ACK_REQ ──NACK/超时──> 保持零速并重连诊断
   │ ACK(OK)
   ▼
发送 MANUAL 模式 0x11 + ACK_REQ
   │ ACK(OK) 且 0x80=MANUAL/STANDBY
   ▼
按住：20~50 Hz 非零 0x15 ──松杆──> 一帧零速 ──> MANUAL/STANDBY
               └────断链/超时────> FAULT 并停车
```

构造函数示例：

```python
TYPE_MODE = 0x11
TYPE_MANUAL = 0x15

def manual_frame(seq, linear_axis=0, angular_axis=0,
                 speed_scale=0, ttl_ms=150, control_flags=0,
                 buttons=0, ack=False):
    payload = struct.pack('<hhHHBBH', linear_axis, angular_axis,
                          speed_scale, ttl_ms, control_flags,
                          buttons, 0)
    return build_frame(TYPE_MANUAL, seq, FLAG_ACK_REQ if ack else 0,
                       payload)

def mode_frame(seq, mode, source=6, mode_flags=0, ack=True):
    payload = struct.pack('<BBBB', mode, source, mode_flags, 0)
    return build_frame(TYPE_MODE, seq, FLAG_ACK_REQ if ack else 0,
                       payload)
```

速度由 `speed_scale=0..1000` 连续决定比例。方向键和摇杆轴二选一，不能同时
非零；末尾 `reserved` 必须为 0。

### 5. ROS 导航控制流程

ROS2 导航使用 `CMD_CHASSIS_TWIST(0x10)`，上位机发送车体线速度和角速度，下位机
完成差速轮速换算与两轮 PID，不要把左右 PWM 或已经换算好的左右轮速塞进该消息。

1. 等待 `0x80` 并同步 SEQ；若当前不是 STANDBY，先请求 STANDBY 并等待 ACK；
2. 用新 SEQ 发送零 `CMD_CHASSIS_TWIST`，设置 `ACK_REQ`；
3. 收到与该 TYPE/SEQ 匹配的 ACK 后，用更大 SEQ 发送
   `CMD_MODE(mode=ACTIVE, source=ROS)`；
4. 收到 MODE ACK 后才允许消费非零 `/cmd_vel`；按 20~50 Hz 转成 `vx_mm_s` 和
   `wz_mrad_s`，高频帧通常不请求逐帧 ACK；
5. `0x80` 应转为 `robot_state=ACTIVE(2)`、`mode=ACTIVE(1)`、`source=ROS(1)`、
   `motion_allowed=1`；若没有，保持零速并按第 10 节诊断；
6. `/cmd_vel` 超时、导航取消、串口断开或节点退出时，立即发送零 Twist；
7. 对正常退出，零 Twist 可请求 ACK，确认后再切回 `STANDBY`。

单位换算必须在上位机显式完成：

```python
vx_mm_s = round(cmd_vel.linear.x * 1000.0)       # m/s -> mm/s
wz_mrad_s = round(cmd_vel.angular.z * 1000.0)   # rad/s -> mrad/s
```

当前固件限制为 `|vx| <= 250 mm/s`、`|wz| <= 1000 mrad/s`。超范围值不要依赖
下位机静默裁剪，上位机应先限幅并记录告警。MODE 只需在进入运行模式时发送一次，
但 Twist 必须持续刷新。

推荐桥接参数如下：

| 参数 | 推荐值 | 原因 |
| --- | --- | --- |
| 串口 | 921600、8N1、无流控 | 与正式 USART3 固件一致 |
| Twist 发送频率 | 20 Hz（可提高到 50 Hz） | 低于 150 ms TTL，且调度余量充足 |
| 帧内 `ttl_ms` | 150 ms | 丢失约 3 个 20 Hz 周期后停车 |
| `/cmd_vel` 输入超时 | 100~150 ms | 上游停止时主动零速，不等待 MCU 硬超时 |
| ACK 超时 | 100 ms | 低频事务使用；最多重传 2 次 |
| 串口读超时 | 10~30 ms | 兼顾快速退出和低 CPU 占用 |

以 `0x80.last_cmd_seq=0x10` 为例，完整导航启动/停车帧如下，可用于串口助手 HEX
发送或单元测试黄金向量：

```text
# SEQ=0x11：零 Twist，ACK_REQ
AA 55 02 10 11 01 0C 00 00 00 00 00 00 00 00 00 96 00 00 00 F1 41

# SEQ=0x12：ACTIVE + source=ROS(1)，ACK_REQ
AA 55 02 11 12 01 04 00 01 01 00 00 D0 30

# SEQ=0x13：前进 200 mm/s，ttl=150 ms，不逐帧 ACK
AA 55 02 10 13 00 0C 00 C8 00 00 00 00 00 00 00 96 00 00 00 53 BE

# SEQ=0x14：零 Twist，ACK_REQ
AA 55 02 10 14 01 0C 00 00 00 00 00 00 00 00 00 96 00 00 00 32 12

# SEQ=0x15：STANDBY + source=ROS(1)，ACK_REQ
AA 55 02 11 15 01 04 00 00 01 00 00 90 2A
```

这些 SEQ 只是示例，正式程序必须从刚收到的 `0x80.last_cmd_seq` 接续，不能硬编码。
可先用仓库单文件 `Tools/linux_uart_drive.py` 脱离 ROS 验证同一条 `0x10 + ACTIVE`
链路：

```bash
python3 -m pip install pyserial
python3 linux_uart_drive.py \
  --port /dev/serial/by-id/usb-1a86_USB_Serial-if00-port0 \
  --action forward --speed 200 --duration 2
```

该脚本中的 `--speed 200` 就是 `200 mm/s = 0.2 m/s`，不使用 `0x15 MANUAL`。

### 6. TTL、刷新频率和“只动一下”问题

下位机采用下面两个超时中的较小值：

```text
effective_timeout = min(固件命令超时 250 ms, 帧内非零 ttl_ms)
```

`ttl_ms=0` 表示使用固件默认的 250 ms，不表示永久有效。非零速度帧建议填写
`ttl_ms=150` 并以 20~50 Hz 发送。不要只在摇杆值变化时发送：持续按住不动时也必须
刷新新 SEQ 的速度帧。MANUAL 松手时发送一帧中立命令立即撤销运动使能，之后空闲无需
保活；ACTIVE/Twist 和正在运动的 MANUAL 若只发送单帧，正式固件会在超时后立即
滑行停车。这与无超时的专项电机测试固件行为不同。

### 7. ACK/NACK 的使用方法

- 模式切换、急停、故障复位、首次零速和单次升降 STOP：设置 `ACK_REQ`；
- 20~50 Hz 的连续速度帧、升降杆保持帧：通常不设置 `ACK_REQ`；
- 判断应答对象要看 ACK/NACK payload 中的 `ref_type` 和 `ref_seq`，不能使用响应帧
  自己的头部 SEQ；
- CRC、版本或固定长度错误不会返回 NACK，因为下位机不能信任损坏帧的身份；
- `BAD_STATE` 常见于未按顺序切模式、命令已超时、处于故障/急停或发送了旧 SEQ；
- `BAD_RANGE` 常见于轴值越界、保留字段非零或方向键冲突。

建议低频命令等待 ACK 的超时设为 100 ms，最多重传 2 次。重传必须使用原 SEQ；
如果仍失败，停止发送非零速度并进入重连诊断，不能不断生成新 SEQ 掩盖问题。

ACK/NACK 帧头自己的 SEQ 是 MCU 的上行序号，不能拿它匹配请求。必须解码 12 字节
payload 中的 `ref_type` 和 `ref_seq`。等待表建议使用 `(ref_type, ref_seq)` 作为键；
超时重传原始字节串，不能重新分配 SEQ，否则一次事务可能被执行两次。

协议状态码只有 `0..7`。ROS service 返回的 `status=129`、消息
`chassis response timeout` 是 bridge 本地超时，不是 STM32 NACK；它表示 bridge 在期限
内没有匹配到响应，应继续区分“MCU 完全无上行字节”“有遥测但命令无 ACK”和“ACK
已到但 bridge 关联错误”。

### 8. 命令超时、故障和重连恢复

ACTIVE 运动期间速度命令超时会锁存 `COMMAND_TIMEOUT` 并使状态进入 `FAULT`；
MANUAL 中立帧会先主动撤销使能，因此待命期间没有持续命令也不会超时。新的、通过序号和
字段校验的**零速** `CMD_CHASSIS_TWIST` 或中立 `CMD_MANUAL_CONTROL` 会清除这一项
超时故障；非零速度帧不会清除任何锁存故障。这样既能用明确的零速握手恢复，又不会
在链路恢复瞬间沿用旧动作。推荐恢复顺序为：

1. 停止产生非零目标；
2. 使用更大的新 `SEQ` 发送零速命令；该帧只自动清除 `COMMAND_TIMEOUT`；
3. 从 `0x80` 确认状态已经回到 `STANDBY`；
4. 重新发送 `CMD_MODE(MANUAL/ACTIVE)`；
5. 确认 `motion_allowed=1` 后恢复周期速度流。

如果还存在其他可清故障，可在第 2 步前先发送
`CMD_MODE(mode=FAULT_RESET, flags=CLEAR_FAULTS)`；急停仍必须走明确的急停解除流程。

如果 `active_faults` 中仍有通信、调度、控制、硬件或内部故障，FAULT_RESET 可能无法
恢复到可运动状态；上位机应保持零速并显示位图，不能循环清故障强行使能。当前固件
暂不主动发送 `EVENT_FAULT(0x85)`，故障判断以周期 `TELEM_BASE_STATE(0x80)` 为准。

串口断开重连后不要立即发送缓存中的最后一条非零速度。应重新读取 `0x80`、同步
全局 SEQ，并从上述零速和模式握手流程重新开始。

#### 8.1 冷启动、重连和进程退出的判定

必须分别测试“按复位启动”和“整机断电再上电”。如果冷启动 3 秒无任何 `AA 55 02`
而按复位后立即出现遥测，问题位于 MCU 电源/复位/晶振或固件启动阶段，不应在 ROS
脚本里加 sleep 掩盖。建议保留以下现场证据：稳定设备路径、原始 128 字节、上电方式、
按复位前后对比和 bridge 日志。

重连状态机至少包含：

```text
CONNECTED
  ├─ 读/写异常、遥测超时 ─> DISCONNECTED：停止速度定时器、清空非零 latest-value
  └─ 正常退出 ───────────> 发送零速 + STANDBY（有时间时等待 ACK）

DISCONNECTED
  └─ 重新打开设备 ───────> WAIT_BASE：禁止发送缓存速度

WAIT_BASE
  └─ 收到 0x80 ──────────> 同步 SEQ，再走零速 → MODE 握手
```

操作系统已拔掉设备时，最终零速可能无法发出，因此 MCU 的 TTL/250 ms 超时仍是最后
一道保护；但这不能替代上位机在正常退出路径主动停车。

### 9. 升降杆控制

升降杆可以在 `STANDBY` 独立运行，不需要先进入 ACTIVE/MANUAL。发送 UP/DOWN 后
必须每 100 ms 用新全局 SEQ 刷新，松开按钮立即发送 STOP。升降命令与底盘命令
共享 SEQ，但升降 TTL 不会刷新底盘的 250 ms 运动看门狗，反之亦然。

上位机应同时读取 `TELEM_LIFT_STATE(0x89)`：ACK 只表示命令被接受，
`actual_action` 才表示 MCU 当前输出的方向。升降杆没有位置传感器，不能根据运行时间
把 `actual_action` 解释成真实高度。

### 10. 用遥测定位“命令发了但电机不转”

必须按下面顺序判断，不要只看 `0x81` 的轮速是否为零：

| 检查 | 正常值 | 异常说明 |
| --- | --- | --- |
| `0x80.link_status.CMD_RX_ALIVE` | 1 | 0 表示下位机尚未接受任何合法命令 |
| `0x80.last_cmd_age_ms` | 持续小于有效 TTL | 65535 表示从未接受或年龄已饱和；持续增大表示上位机未刷新 |
| `0x80.robot_state` | ACTIVE | STANDBY 表示没有成功使能；FAULT/ESTOP 先处理故障 |
| `0x80.mode` | MANUAL 或 ACTIVE | 模式与命令来源不匹配 |
| `0x80.motion_allowed` | 1 | 0 表示最终安全状态不允许输出 |
| `0x8A` bit0 `COMMAND_READ` | 1 | 控制周期没有取得命令快照 |
| `0x8A` bit1/2 | 均为 1 | 轮速快照读取失败或双轮反馈未就绪 |
| `0x8A` bit3 `CONTROLLER_OK` | 1 | 命令 TTL、运动学或轮速控制没有完成 |
| `0x8A` target | 非零 | 为零说明上位机输入、模式或 TTL 尚未形成运动目标 |
| `0x8A` controller_duty | 非零 | 为零说明控制器没有请求电机动作 |
| `0x8A` accepted_duty | 非零 | 为零说明安全闸门或板级输出拒绝 |
| `0x81` ticks/rpm | 运动后变化 | accepted_duty 非零但长期不变才检查电机、PWM和霍尔 |

`0x81.status_flags=0x0F、source_flags=0x03` 表示两路 AB 霍尔服务快照有效且完成
运动学换算；轮速为零本身只表示当前没有检测到运动，不能单独推导为霍尔初始化失败。

建议按以下分层顺序定位，避免把所有问题都归因于 ToF：

| 现象 | 所在层级 | 下一步 |
| --- | --- | --- |
| 设备文件无法打开 | Linux 权限/占用/枚举 | `ls -l`、`groups`、`fuser -v`、`readlink -f` |
| 打开成功但无任何字节 | MCU TX/接线/冷启动 | 裸 `cat | xxd`，对比上电与复位 |
| 有 `0x80`，但 CRC 大量错误 | 波特率/电平/接地/解析 | 确认 921600 8N1、3.3 V、CRC 覆盖范围 |
| 遥测正常，命令没有 ACK | MCU RX/SEQ/命令格式 | 检查 PB11、固定 payload 长度、SEQ 和 CRC |
| 收到 NACK `status=3`，`detail` 大于被拒绝的 `ref_seq` | bridge 写入顺序倒退 | `detail` 是最近接受的 SEQ；检查是否零速 `SEQ=2` 后又发送 ACTIVE `SEQ=1`，将所有发送收口到单 writer 出队取号 |
| MODE ACK 成功但 `motion_allowed=0` | 状态机/安全门 | 解码阻断掩码、急停和关键故障，不只看 raw faults |
| `0x8A target=0` | 命令/模式/TTL | 检查单位、发送频率、ACTIVE/source |
| target 非零、controller duty 为 0 | PID/反馈/控制器 | 检查 `0x81` 有效位和反馈年龄 |
| accepted duty 非零、轮不转 | 电机硬件 | 检查驱动、电源、PWM、方向和电机线 |

当前建图策略中 ToF/IMU 故障仍会出现在 `active_faults` 便于诊断，但配置为非阻断时
不会进入最终 blocking mask。不能仅凭 `active_faults=0x20` 推导“运动一定被 ToF
禁止”，必须结合 `motion_inhibits`、策略配置和 `motion_allowed`。

### 11. 上位机最小验收清单

1. 能从任意分片位置搜索 `AA 55`，支持半包、粘包、错头和 CRC 错误重同步；
2. 连续运行 5 分钟，所有合法遥测 CRC 均通过且接收缓存不持续增长；
3. 按“零速 → MODE → 连续非零速度”流程使 `motion_allowed` 变为 1；
4. 停止发送后 250 ms 内下位机停车；恢复发送不会自动解除 FAULT/ESTOP；
5. 松杆零速、进程退出、串口断开和 ROS `/cmd_vel` 超时均主动发零速；
6. 所有命令由一个全局 SEQ 分配器和一个串口写线程发送；
7. 能显示 NACK 的 `ref_type/ref_seq/status/detail`，并保存 `0x80/0x8A` 用于现场诊断；
8. 升降杆按住时持续刷新、松开立即 STOP，且不把 `0x89` 当作高度反馈。
9. 冷启动和按复位启动均能在 3 秒内收到 `0x80`，无需人工二次复位；
10. bridge 进程重启后从 `last_cmd_seq + 1` 恢复，不因 `last_cmd_age_ms=65535`
    错误回到 SEQ 0；
11. 500 Hz 零 Twist + 逐帧 ACK 压测至少 60 秒，ACK/NACK、CRC、长度、版本、序号
    空洞和最大延迟均有统计，结束后确认 STANDBY；
12. ROS 测试脚本只有在 MODE `success=true` 后才进入非零步骤，失败立即退出；后台
    零速 publisher 必须在非零 publisher 启动前停止，禁止两个发布者互相覆盖。

## 实现版帧定义

### 通用约定

- 所有多字节字段均为小端；
- 所有整数字段均为有符号/无符号定长整数，不传 C 结构体填充；
- `LEN` 只统计 `PAYLOAD` 字节数；
- `LEN_MAX` 建议为 `64`，超出则直接拒绝；后续扩展需升级协议版本；
- `CRC16-Modbus` 覆盖 `VER..PAYLOAD`，CRC 低字节先发；
- `SEQ` 为 8 位递增序号，发送方自行回绕；
- 下位机按模 256 半范围比较序号：差值 `1..127` 为新命令，`0` 为重复，
  `128..255` 为旧命令；`PARAM_GET` 是幂等查询，不占用该状态命令窗口；
- 解析失败、CRC 错误、长度不匹配：直接丢弃并计数，不回 `NACK`；
- 语义错误、越界、状态不允许：在 `ACK_REQ=1` 时回 `NACK`。

### 1. 帧头

```text
0      1      2      3      4      5      6      7      8..n   n+1  n+2
+------+------+------+------+------+------+------+------+------+------+ 
| 0xAA | 0x55 | VER  | TYPE | SEQ  | FLAGS| LEN_L| LEN_H| PAYLOAD  | CRC |
+------+------+------+------+------+------+------+------+------+------+
```

`FLAGS` 位定义：

- bit0：`ACK_REQ`，请求对方回 `ACK/NACK`
- bit1：`RESPONSE`，本帧是响应帧
- bit2：`URGENT`，高优先级，优先解析
- bit3：`VOLATILE`，仅当前生效，不落盘
- bit4..7：保留

### 2. 上位机 → STM32H7

#### 2.1 `CMD_CHASSIS_TWIST` `0x10`

底盘主控制命令，等价于 `Twist` 的差速子集。

| 偏移 | 字段 | 类型 | 单位 | 说明 |
| --- | --- | --- | --- | --- |
| 0 | `vx_mm_s` | `int16` | mm/s | 车体前向速度，正为前进 |
| 2 | `wz_mrad_s` | `int16` | mrad/s | 车体角速度，正为左转 |
| 4 | `ax_mm_s2` | `int16` | mm/s² | 纵向加速度限制，0 表示用默认值 |
| 6 | `aw_mrad_s2` | `int16` | mrad/s² | 角加速度限制，0 表示用默认值 |
| 8 | `ttl_ms` | `uint16` | ms | 指令有效期，0 表示用默认超时 |
| 10 | `flags` | `uint8` | bit | 控制标志 |
| 11 | `reserved` | `uint8` | - | 必须为 0 |

`flags` 位定义：


- bit0：`HOLD_YAW`，直行时锁航向
- bit1：`SOFT_STOP`，一次性请求柔性减速停机
- bit2：`RESET_INTEGRATOR`，清零控制积分
- bit3..7：保留

#### 2.2 `CMD_MODE` `0x11`

低频模式切换命令。

| 偏移 | 字段 | 类型 | 说明 |
| --- | --- | --- | --- |
| 0 | `mode` | `uint8` | 目标模式 |
| 1 | `source` | `uint8` | 来源：UI / ROS / Safety / Test |
| 2 | `flags` | `uint8` | 辅助标志 |
| 3 | `reserved` | `uint8` | 必须为 0 |

`mode` 枚举：

| 值 | 名称 |
| --- | --- |
| `0` | `STANDBY` |
| `1` | `ACTIVE` |
| `2` | `MANUAL` |
| `3` | `DOCK_ASSIST` |
| `4` | `FAULT_RESET` |
| `5` | `ESTOP_ASSERT` |
| `6` | `ESTOP_RELEASE` |
| `7` | 保留 |

`flags` 位定义：

- bit0：`CLEAR_FAULTS`
- bit1：`REQUIRE_SAFE_STOP`
- bit2：`FORCE`
- bit3..7：保留

`source` 建议值：

| 值 | 来源 |
| --- | --- |
| `0` | `UI` |
| `1` | `ROS` |
| `2` | `SAFETY` |
| `3` | `SCRIPT` |
| `4` | `TEST` |
| `5` | `MAINTENANCE` |
| `6` | `REMOTE` |
| `7` | 保留 |

#### 2.3 `CMD_PARAM_SET` `0x12`

标定和调参命令，仅支持 32 位标量。

| 偏移 | 字段 | 类型 | 说明 |
| --- | --- | --- | --- |
| 0 | `param_id` | `uint16` | 参数 ID |
| 2 | `value_type` | `uint8` | 取值类型 |
| 3 | `flags` | `uint8` | 写入行为 |
| 4 | `value_raw` | `uint32` | 原始值位模式 |

`value_type` 枚举：

| 值 | 类型 |
| --- | --- |
| `0` | `U8` |
| `1` | `I8` |
| `2` | `U16` |
| `3` | `I16` |
| `4` | `U32` |
| `5` | `I32` |
| `6` | `F32` |
| `7` | `BOOL` |

`flags` 位定义：

- bit0：`SAVE`，写入后保存到非易失存储
- bit1：`APPLY_NOW`，立即生效
- bit2：`VERIFY`，要求下位机回读确认
- bit3..7：保留

当前固件的参数能力边界：

- 仅支持 `0x0050..0x0053` 四个运行时参数写入，类型固定为 `U16`；
- 运行时写入始终立即生效，因此不设置 `APPLY_NOW` 也不会进入暂存状态；
- 当前没有非易失参数存储，设置 `SAVE` 会返回 `NACK(status=DENIED)`，不会伪报 `PERSISTED`；
- 设置 `VERIFY` 后返回 `PARAM_VALUE` 回读当前值；未设置时只返回常规 `ACK`（如果请求了 `ACK_REQ`）；
- 轮距、轮半径、方向、ToF 阈值、电池阈值 `0x0040/0x0041` 及 ADC/充电诊断 `0x0042..0x004B` 仅可读；PID 尚未注册到主线参数服务。

#### 2.4 `CMD_PARAM_GET` `0x13`

| 偏移 | 字段 | 类型 | 说明 |
| --- | --- | --- | --- |
| 0 | `param_id` | `uint16` | 参数 ID |
| 2 | `value_type_hint` | `uint8` | 0 表示不关心 |
| 3 | `reserved` | `uint8` | 必须为 0 |

#### 2.5 `CMD_TIME_SYNC` `0x14`

| 偏移 | 字段 | 类型 | 说明 |
| --- | --- | --- | --- |
| 0 | `unix_ms` | `uint64` | UTC 毫秒时间戳 |

#### 2.6 `CMD_MANUAL_CONTROL` `0x15`

遥控建图专用的 12 字节速度输入。下位机在 `MANUAL` 接受正常输入；`STANDBY`
只允许预装一帧经过 ±50 死区处理后为零的中立命令，非零输入返回
`NACK(status=BAD_STATE)`。其他模式一律拒绝。MANUAL 第一帧非零命令会申请运动
使能，中立命令会撤销运动使能并保留 MANUAL 模式。该命令不自动切换模式，也不绕过
`APP_MOTION_OUTPUT_ENABLED`、急停、关键故障或命令超时。当前建图调试版本中 IMU/ToF
离线和 ToF 障碍只上报诊断，不阻断人工遥控。

| 偏移 | 字段 | 类型 | 有效范围/单位 | 说明 |
| --- | --- | --- | --- | --- |
| 0 | `linear_axis` | `int16` | -1000..1000 | 正值前进，负值后退 |
| 2 | `angular_axis` | `int16` | -1000..1000 | 正值左转，负值右转 |
| 4 | `speed_scale` | `uint16` | 0..1000 | 速度比例，1000 为 100% |
| 6 | `ttl_ms` | `uint16` | ms | 0 使用默认超时；建议 100~200 |
| 8 | `flags` | `uint8` | bit0..2 | 与 Twist 的 HOLD_YAW/SOFT_STOP/RESET_INTEGRATOR 相同 |
| 9 | `buttons` | `uint8` | bit0..3 | 方向键；与轴值二选一 |
| 10 | `reserved` | `uint16` | 0 | 必须为 0 |

`buttons` 定义：`0x01=FORWARD`、`0x02=REVERSE`、`0x04=LEFT`、`0x08=RIGHT`。
同一轴的相反按键不能同时置位；前进/后退可以与左/右组合形成弧线。轴模式
要求 `buttons=0`，按钮模式要求两个轴都是 0。两种模式都使用连续的
`speed_scale=0..1000`，末尾 `reserved` 必须为 0。速度换算如下，其中产品硬上限
当前为 `APP_MAX_LINEAR_MM_PER_S=250`、`APP_MAX_ANGULAR_MRAD_PER_S=1000`：

```text
vx_mm_s = linear_axis  * 250  * speed_scale / 1,000,000
wz_mrad_s = angular_axis * 1000 * speed_scale / 1,000,000
```

例如 70% 前进为 `linear_axis=1000, angular_axis=0, speed_scale=700`；
30% 原地右转为 `linear_axis=0, angular_axis=0, speed_scale=300, buttons=RIGHT`。
遥控端在按住/非零期间应以 20~50 Hz 发送，松杆必须立即发送一帧全零命令；该帧
会主动停车并回到待命，松手后无需继续发送零速，也不要依赖 TTL 到期才停车。

连续 30% 方向键前进完整示例（TTL 150 ms，无逐帧 ACK）：

```text
# speed_scale=300，SEQ=0x30
AA 55 02 15 30 00 0C 00 00 00 00 00 2C 01 96 00 00 01 00 00 88 AB
```

推荐启动时序：

1. 在 `STANDBY` 发送零轴、零按钮的 `CMD_MANUAL_CONTROL`；
2. 使用更大的新 `SEQ` 发送 `CMD_MODE(mode=MANUAL, source=REMOTE)`；
3. 收到成功 ACK 或在 `TELEM_BASE_STATE` 看到 `MANUAL/STANDBY` 后，才发送非零轴；
4. 按住期间 20~50 Hz 连续发送，所有控制命令共用同一个单调递增的 8 位 `SEQ`；
5. 松杆立即发一帧零控制，随后停止发送；下次非零帧会自动重新使能；
6. 退出遥控时先发零控制，再切 `STANDBY`。

上位机打包建议（Python）：

```python
payload = struct.pack(
    '<hhHHBBH',
    linear_axis, angular_axis, speed_scale, ttl_ms,
    control_flags, buttons, 0,
)
```

所有字段小端。CRC 输入从 `VER` 开始，包含 `TYPE/SEQ/FLAGS/LEN/PAYLOAD`，不包含
`AA 55`，CRC 结果低字节先发送。高频手动帧通常不设置帧头 `ACK_REQ`，避免每帧
应答占用调度；零速预装、模式切换和急停建议设置 `ACK_REQ`。

下面给出可直接用于串口助手核对的完整帧，均按 CRC16-Modbus 计算：

```text
# 1. STANDBY 中预装零速：SEQ=0x10，scale=700，ttl=150 ms，ACK_REQ
AA 55 02 15 10 01 0C 00 00 00 00 00 BC 02 96 00 00 00 00 00 3B DF

# 2. 切换 MANUAL：SEQ=0x11，source=REMOTE(6)，ACK_REQ
AA 55 02 11 11 01 04 00 02 06 00 00 21 A0

# 3. 70% 前进：SEQ=0x12，不逐帧请求 ACK
AA 55 02 15 12 00 0C 00 E8 03 00 00 BC 02 96 00 00 00 00 00 17 DB

# 4. 松杆零速：SEQ=0x13
AA 55 02 15 13 00 0C 00 00 00 00 00 BC 02 96 00 00 00 00 00 BA 2E

# 5. 方向键半速原地右转：SEQ=0x14，buttons=0x08
AA 55 02 15 14 00 0C 00 00 00 00 00 F4 01 96 00 00 08 00 00 4F 48
```

对接时特别注意：

- `SEQ` 是整个“上位机 → 下位机命令流”共用的序号，不是每种 TYPE 各自计数；
- 重复 `SEQ` 只视为重传，不会刷新 TTL；旧序号返回 `BAD_STATE`；
- 建图遥控节点和 ROS 导航节点必须在上位机侧仲裁，不能各自独立写同一串口；
- `speed_scale=0` 永远得到零速；超范围轴、保留位、冲突按键均返回 `BAD_RANGE`；
- 模式错误、STANDBY 中非零控制、运动门禁关闭均返回 `BAD_STATE`；
- 收到模式 ACK 之前不得发送非零速度；收到 NACK 时发送一次中立命令后停止发送，
  进入重连诊断。

#### 2.7 `CMD_LIFT_CONTROL` `0x16`

升降杆 DRV3 的 latest-value 控制命令，payload 固定 4 字节。正式硬件输出为
`PA1/DRV3_FI`、`PA0/DRV3_BI`；上位机只发送动作，不直接控制 GPIO。

| 偏移 | 字段 | 类型 | 说明 |
| --- | --- | --- | --- |
| 0 | `action` | `uint8` | `0=STOP`、`1=UP`、`2=DOWN` |
| 1 | `source` | `uint8` | 来源编号，与 MODE 的 source 建议值相同 |
| 2 | `hold_ms` | `uint16` | UP/DOWN 有效期；STOP 必须为 0 |

`UP/DOWN` 的 `hold_ms=0` 会使用固件默认值 300 ms；显式值必须为 50~1000 ms。
上位机建议每 100 ms 刷新一次运行命令，每帧使用整个命令流中递增的新 `SEQ`。
重复 `SEQ` 只视为重传，不会刷新升降 TTL。松开按键必须立即发送 `STOP`，不能
只等待超时。

输出映射：

| action | PA1/FI | PA0/BI | 含义 |
| --- | --- | --- | --- |
| `STOP` | 低 | 低 | coast/停止 |
| `UP` | 高 | 低 | 上升 |
| `DOWN` | 低 | 高 | 下降 |

固件禁止 FI/BI 同时为高。UP 与 DOWN 直接换向时，先保持一个 10 ms App 周期的
双低，再应用反方向。上电默认双低；TTL 到期、急停、调度/控制/硬件/通信/内部
故障都会双低。安全条件解除后不会恢复旧命令，必须收到新的升降命令。

该命令不刷新底盘 `CMD_CHASSIS_TWIST` 的 250 ms 看门狗，也不要求底盘处于
ACTIVE，因此在 STANDBY 可独立操作升降杆。IMU/ToF 离线不阻断升降杆。

若请求 ACK，成功响应的 `detail` 布局为：bit0..7=实际接受的 action、
bit8..15=source、bit16..31=实际 hold_ms（可用于确认默认值展开结果）。ACK 只
表示命令已被接收；是否因安全条件保持 STOP 必须读取 `TELEM_LIFT_STATE`。

Python payload 打包：

```python
payload = struct.pack('<BBH', action, source, hold_ms)
```

可直接用于串口助手核对的完整帧：

```text
# 上升，REMOTE(6)，300 ms，SEQ=0x20，ACK_REQ
AA 55 02 16 20 01 04 00 01 06 2C 01 18 0C

# 停止，REMOTE(6)，SEQ=0x21，ACK_REQ
AA 55 02 16 21 01 04 00 00 06 00 00 05 3C

# 下降，REMOTE(6)，300 ms，SEQ=0x22，不请求逐帧 ACK
AA 55 02 16 22 00 04 00 02 06 2C 01 89 51
```

#### 2.8 `CMD_ESTOP` `0x1F`

| 偏移 | 字段 | 类型 | 说明 |
| --- | --- | --- | --- |
| 0 | `action` | `uint8` | `0=ASSERT`, `1=RELEASE` |
| 1 | `source` | `uint8` | 来源 |
| 2 | `reason` | `uint8` | 原因码 |
| 3 | `reserved` | `uint8` | 必须为 0 |

`reason` 建议值：

| 值 | 原因 |
| --- | --- |
| `0` | `MANUAL` |
| `1` | `NAVIGATION` |
| `2` | `OBSTACLE` |
| `3` | `LOW_BATTERY` |
| `4` | `FAULT` |
| `5` | `WATCHDOG` |
| `6` | `TEST` |
| `7` | 保留 |

### 3. STM32H7 → 上位机

#### 3.1 `TELEM_BASE_STATE` `0x80`

| 偏移 | 字段 | 类型 | 说明 |
| --- | --- | --- | --- |
| 0 | `stamp_ms` | `uint32` | 本地单调时基 |
| 4 | `robot_state` | `uint8` | 实际状态 |
| 5 | `mode` | `uint8` | 当前模式 |
| 6 | `source` | `uint8` | 当前控制来源 |
| 7 | `motion_allowed` | `uint8` | 0/1 |
| 8 | `motion_inhibits` | `uint16` | 抑制位图 |
| 10 | `reserved0` | `uint16` | 必须为 0 |
| 12 | `active_faults` | `uint32` | 故障位图 |
| 16 | `last_cmd_seq` | `uint16` | 最近指令序号 |
| 18 | `last_cmd_age_ms` | `uint16` | 最近指令年龄 |
| 20 | `estop_latched` | `uint8` | 0/1 |
| 21 | `control_active` | `uint8` | 0/1 |
| 22 | `link_status` | `uint8` | 链路状态位 |
| 23 | `reserved1` | `uint8` | 必须为 0 |

`active_faults` 和 `motion_inhibits` 是完整诊断位图，不保证每个置位项都会阻断
当前固件运动。2026-08-24 建图调试配置中，IMU/ToF 离线以及 ToF 前方阻挡仍会
置诊断位，但不会阻止人工遥控。上位机判断底盘当前能否输出时应以
`motion_allowed`/`control_active` 为准，同时仍展示这些传感器告警；急停、命令
超时、通信、调度、控制、硬件和内部故障始终是阻断项。

`link_status` 位定义：

- bit0：`CMD_RX_ALIVE`
- bit1：`TELEM_TX_ALIVE`
- bit2：`TIME_SYNC_VALID`
- bit3：`IMU_VALID`
- bit4：`ODOM_VALID`
- bit5：`TOF_VALID`
- bit6：`BATTERY_VALID`
- bit7：保留

`robot_state` 枚举：

| 值 | 名称 |
| --- | --- |
| `0` | `BOOT` |
| `1` | `STANDBY` |
| `2` | `ACTIVE` |
| `3` | `FAULT` |
| `4` | `ESTOP` |
| `5` | `DOCK_ASSIST` |
| `6` | 保留 |

#### 3.2 `TELEM_WHEEL_ODOM` `0x81`

底盘原始轮速/计数遥测，供上位机做 `robot_localization` 融合。

| 偏移 | 字段 | 类型 | 说明 |
| --- | --- | --- | --- |
| 0 | `stamp_ms` | `uint32` | 本地单调时基 |
| 4 | `left_ticks` | `int32` | 左轮累计计数 |
| 8 | `right_ticks` | `int32` | 右轮累计计数 |
| 12 | `left_mrpm` | `int32` | 左轮转速 |
| 16 | `right_mrpm` | `int32` | 右轮转速 |
| 20 | `vx_mm_s` | `int32` | 车体线速度 |
| 24 | `wz_mrad_s` | `int32` | 车体角速度 |
| 28 | `sample_period_us` | `uint32` | 本次估计窗口 |
| 32 | `status_flags` | `uint16` | 质量/诊断位图 |
| 34 | `source_flags` | `uint16` | 反馈源位图 |

`status_flags` 位定义：

- bit0：轮速反馈快照读取成功；
- bit1：左右两轮反馈均有效；
- bit2：左右轮反馈成功换算为底盘线速度和角速度；
- bit3：反馈时间戳距离本次发送不超过一个轮速遥测周期；
- bit4..15：保留。

`source_flags` 建议位定义：

- bit0：左轮 AB 霍尔有效
- bit1：右轮 AB 霍尔有效
- bit2：左轮 MT6701 有效
- bit3：右轮 MT6701 有效
- bit4：左轮方向反转
- bit5：右轮方向反转
- bit6：本地积分位姿有效
- bit7：保留

#### 3.3 `TELEM_IMU` `0x82`

IMU 原始融合输入，按四元数 + 角速度 + 加速度 + 磁力计发布。

| 偏移 | 字段 | 类型 | 说明 |
| --- | --- | --- | --- |
| 0 | `stamp_ms` | `uint32` | 本地单调时基 |
| 4 | `qw_q14` | `int16` | 四元数，Q14 |
| 6 | `qx_q14` | `int16` | 四元数，Q14 |
| 8 | `qy_q14` | `int16` | 四元数，Q14 |
| 10 | `qz_q14` | `int16` | 四元数，Q14 |
| 12 | `gx_mdps` | `int32` | 角速度 |
| 16 | `gy_mdps` | `int32` | 角速度 |
| 20 | `gz_mdps` | `int32` | 角速度 |
| 24 | `ax_mg` | `int32` | 加速度 |
| 28 | `ay_mg` | `int32` | 加速度 |
| 32 | `az_mg` | `int32` | 加速度 |
| 36 | `mx_uT10` | `int16` | 磁场，0.1 µT |
| 38 | `my_uT10` | `int16` | 磁场，0.1 µT |
| 40 | `mz_uT10` | `int16` | 磁场，0.1 µT |
| 42 | `temp_cdeg` | `int16` | 温度，0.01 ℃ |
| 44 | `status_flags` | `uint16` | IMU 质量位图 |

`status_flags` 位定义：

- bit0：`QUAT_VALID`
- bit1：`GYRO_VALID`
- bit2：`ACC_VALID`
- bit3：`MAG_VALID`
- bit4：`TEMP_VALID`
- bit5：`CALIBRATED`
- bit6：`FRESH`
- bit7：保留

#### 3.4 `TELEM_TOF` `0x83`

固定 payload 为 26 字节。五个槽位按车体视场从左到右排列；该定义替代早期
20 字节的三路草案，上位机必须按本节长度和位图重新实现。

| 偏移 | 字段 | 类型 | 说明 |
| --- | --- | --- | --- |
| 0 | `stamp_ms` | `uint32` | 本地单调时基 |
| 4 | `left_side_mm` | `uint16` | 正对左侧距离 |
| 6 | `left_front_mm` | `uint16` | 左前方距离 |
| 8 | `front_center_mm` | `uint16` | 中前方 L1X 距离 |
| 10 | `right_front_mm` | `uint16` | 右前方距离 |
| 12 | `right_side_mm` | `uint16` | 正对右侧距离 |
| 14 | `left_side_status` | `uint8` | 原始量测状态 |
| 15 | `left_front_status` | `uint8` | 原始量测状态 |
| 16 | `front_center_status` | `uint8` | 原始量测状态 |
| 17 | `right_front_status` | `uint8` | 原始量测状态 |
| 18 | `right_side_status` | `uint8` | 原始量测状态 |
| 19 | `valid_mask` | `uint8` | 有效位图 |
| 20 | `blocked_mask` | `uint8` | 阻挡位图 |
| 21 | `unavailable_mask` | `uint8` | 不可用位图 |
| 22 | `health_mask` | `uint8` | 健康位图 |
| 23 | `flags` | `uint8` | 分区汇总标志 |
| 24 | `reserved` | `uint16` | 必须为 0 |

四个位图使用相同槽位：

- bit0：左侧；
- bit1：左前；
- bit2：中前；
- bit3：右前；
- bit4：右侧；
- bit5..7：保留。

`*_status` 是厂商量测状态，不是 I2C/API 返回码；非零状态下距离仅供诊断。
例如 `front_center_mm=516`、`front_center_status=4`、`unavailable_mask=5`
可同时出现：bit0 左侧、bit2 中前不可用；不能据此推断接线损坏，或断定 516 是旧值。
成功读到无效量测时距离/状态会一起更新；API 读错或未就绪时可能保留上次值。
导航使用距离必须检查对应 valid/health 位及 unavailable 位，收到遥测帧不代表测距有效。

2026-11-09 起，已启动单路持续未就绪达到样本超时（主线 150 ms）时进入 XSHUT
单路退避恢复，包含启动成功后从未出数的情况。持续返回无效量测不等于停止出数，
不会仅因量测状态非零反复复位。该修复不能替代对电源、光学环境和 I2C 的现场检查。
同日补充中前 L1X 硬件 StreamCount 检查：同一结果块中的序号未变化时，
即便 I2C 成功、data-ready 有效也不刷新样本时间，持续超时后进入上述单路恢复。
距离相同但序号变化仍是新量测；序号不通过 UART 扩展字段发送，0x83 布局不变。
若序号在变化而距离不可信，此检查不能证明冻结，需结合实物目标验证。

`flags` 位定义：

- bit0：前方扇区触发，左前/中前/右前任一路 blocked；
- bit1：左侧触发；
- bit2：右侧触发；
- bit3：ToF 导致全局运动抑制，即前方扇区触发或任一路 unavailable；
- bit4..7：保留

中前出数/恢复诊断可通过只读 U32 参数 `0x0060..0x0067` 查询，
位布局、计数重置范围和现场步骤见 [ToF 运行诊断](tof_runtime_diagnostics.md)。

#### 3.5 `TELEM_BATTERY` `0x84`

主线每 30000 ms 发送。电压来自 PF13/ADC2，SOC 为用户确认的三串锂电电压估算。
PF10/ADC3 用于充电输入存在检测。无效时仍发送状态帧，必须检查 ONLINE 和
SAMPLE_FAULT；`stamp_ms` 保留真实电池采样时间，失败不冒充新采样。

| 偏移 | 字段 | 类型 | 说明 |
| --- | --- | --- | --- |
| 0 | `stamp_ms` | `uint32` | 本地单调时基 |
| 4 | `voltage_mv` | `uint16` | 毫伏，无效为 0 |
| 6 | `current_ma` | `int16` | 毫安；当前未测量，-32768=未知 |
| 8 | `soc_x10` | `uint16` | 0.1%，65535=未知；检查 SOC_ESTIMATED；v16 充电时可为趋势外推 |
| 10 | `battery_state` | `uint8` | 充放电状态 |
| 11 | `battery_flags` | `uint8` | 告警位图 |
| 12 | `temp_cdeg` | `int16` | 电池温度，0.01 ℃；当前未测量，-32768=未知 |
| 14 | `reserved` | `uint16` | 必须为 0 |

`battery_state` 建议值：

- `0`：未知
- `1`：放电
- `2`：充电
- `3`：电压达标停充（估算、锁存），非芯片确认充满；旧版仅命名为满电，须更新显示
- `4`：故障

`battery_flags` 位定义：

- bit0：`LOW`
- bit1：`CRITICAL`
- bit2：`CHARGING`，PG6 充电通路软件使能（GPIO 回读成功），非电流确认
- bit3：`ONLINE`
- bit4：`BMS_FAULT`
- bit5：`INPUT_PRESENT`，充电输入有电，不代表实际充电
- bit6：`SAMPLE_FAULT`，任一路 ADC 未就绪、采样失败或过期
- bit7：`SOC_ESTIMATED`，电量是电压估算，非库仑计结果

PG6 通路使能时 `battery_state=2`、CHARGING 置位；v12 电压达标停充锁存时为 3、CHARGING 清零，
其余为 0（未知，故障为 4）；BMS_FAULT
不置位，无法确认实际充电电流、满电或 BMS 状态。ONLINE 仅表示电池通道有效，充电通道出错时可同时有 ONLINE 与
SAMPLE_FAULT。低电/欠压试车初值为 10800/10200 mV，连续 3 批确认；恢复回差
300 mV，只告警。采样超过 2000 ms 失效。基础帧 link_status.bit6 同步电池有效性。
完整策略和标定步骤见 [主线电池监测](battery_monitor.md)。新增 bit5..7 和未知值
哨兵需要上位机适配；帧编号、长度、原字段偏移和 reserved=0 保持兼容。
自动导通、关断互锁及 `0x0048` 位图见 [充电通路控制](charging_control.md)。
v12 默认 ≥12550 mV 连续 30000 ms 关闭 PG6，电压回落不重启，移除输入有效确认 500 ms 后
解除 RAM 锁存；重启后重新判定。SOC 不强制为 100%。三个初值由只读参数 0x0049..0x004B 查询，
0x0049 的 type_hint=2（U16），0x004A/0x004B 的 type_hint=4（U32）。
配置 v13～v15 仅调整内部采样策略，不改变上述协议：v15 每充电 180 s 关闭 MOS，至少静置 2 s 后用新稳定批次
更新电压/SOC，充电期间保留最近合格值及其 `stamp_ms`，缓存达到 210 s 沿用未知值/有效位语义。
v16 仅在充电使能时由两次连续断充基线外推 SOC，最长一个周期且不外推至100%；电压和 stamp_ms 仍为真实断充采样，SOC_ESTIMATED 沿用，不新增字段。退出充电（正常断充窗口除外）或采样异常清除历史，断充期间上报实测估算值。
12.55 V/30 s 确认只在断充且新批次持续有效时进行；断充测量期间 CHARGING 清零、state=0，
等待稳定/测量失败分别沿用既有 QUALIFYING/SAMPLE_INVALID；没有增加帧、字段、参数 ID 或状态位。
v18 无充电输入时，已断充并静置完成的正常 ADC 批次不因负载波动而失去 ONLINE；未达到稳定门限的电量批次不能参与充电确认或既有告警判定。真实 ADC 故障、过期仍按未知哨兵处理。
原始 ADC 继续按原周期更新（含 0x0046 原始批次年龄），可能与缓存电量的时间、电压不同。
充电 GPIO 错误或维护周期过期时 `battery_state=4`，不能据此推断 BMS 故障。

#### 3.6 `EVENT_FAULT` `0x85`

该类型为后续上位机故障中心预留。当前主线固件暂不主动发送 `EVENT_FAULT`，
故障仍保留在下位机内部状态中，并可通过 `TELEM_BASE_STATE.active_faults` 诊断。
上位机完成适配前，不应依赖收到该事件；重新启用时需补充事件去重和恢复语义。

| 偏移 | 字段 | 类型 | 说明 |
| --- | --- | --- | --- |
| 0 | `stamp_ms` | `uint32` | 本地单调时基 |
| 4 | `event_type` | `uint8` | 置位/清除/恢复 |
| 5 | `source` | `uint8` | 故障来源 |
| 6 | `fault_id` | `uint16` | 单项故障 ID |
| 8 | `active_faults` | `uint32` | 当前故障位图 |
| 12 | `detail` | `uint16` | 附加信息 |
| 14 | `reserved` | `uint16` | 必须为 0 |

`event_type` 建议值：

- `0`：SET
- `1`：CLEAR
- `2`：LATCHED
- `3`：INFO

`source` 建议值：

- `0`：通信
- `1`：电机
- `2`：编码器
- `3`：IMU
- `4`：ToF
- `5`：电量
- `6`：急停
- `7`：应用层

#### 3.7 `ACK` `0x86` / `NACK` `0x87`

| 偏移 | 字段 | 类型 | 说明 |
| --- | --- | --- | --- |
| 0 | `stamp_ms` | `uint32` | 本地单调时基 |
| 4 | `ref_type` | `uint8` | 被应答帧类型 |
| 5 | `ref_seq` | `uint8` | 被应答帧序号 |
| 6 | `status` | `uint8` | 应答状态码 |
| 7 | `reserved` | `uint8` | 必须为 0 |
| 8 | `detail` | `uint32` | 详细错误/参数 ID |

`status` 建议值：

- `0`：OK
- `1`：BAD_LENGTH
- `2`：BAD_RANGE
- `3`：BAD_STATE
- `4`：BUSY
- `5`：DENIED
- `6`：UNKNOWN_TYPE
- `7`：INTERNAL

#### 3.8 `PARAM_VALUE` `0x88`

| 偏移 | 字段 | 类型 | 说明 |
| --- | --- | --- | --- |
| 0 | `stamp_ms` | `uint32` | 本地单调时基 |
| 4 | `param_id` | `uint16` | 参数 ID |
| 6 | `value_type` | `uint8` | 取值类型 |
| 7 | `flags` | `uint8` | 结果标志 |
| 8 | `value_raw` | `uint32` | 原始值位模式 |

`flags` 位定义：

- bit0：`PERSISTED`
- bit1：`APPLIED`
- bit2：`READ_ONLY`
- bit3..7：保留

#### 3.9 `TELEM_LIFT_STATE` `0x89`

固定 12 字节，与 `TELEM_BASE_STATE` 一起按基础状态周期发送。升降杆没有外部
位置或限位输入，`actual_action` 只表示 MCU 当前写入 DRV3 的方向，不能据此
断言已经到顶、到底或处于某个高度。

| 偏移 | 字段 | 类型 | 说明 |
| --- | --- | --- | --- |
| 0 | `stamp_ms` | `uint32` | 本地单调时基 |
| 4 | `actual_action` | `uint8` | 当前实际 GPIO 输出动作 |
| 5 | `requested_action` | `uint8` | 最近一次上位机请求动作 |
| 6 | `source` | `uint8` | 最近命令来源 |
| 7 | `status_flags` | `uint8` | 状态与停机原因位图 |
| 8 | `command_age_ms` | `uint16` | 最近命令年龄；未收到过命令为 65535 |
| 10 | `hold_ms` | `uint16` | 最近运行命令的实际有效期 |

`status_flags`：

- bit0 `INITIALIZED`：升降服务和双低初始化完成；
- bit1 `COMMAND_SEEN`：至少收到过一条合法升降命令；
- bit2 `COMMAND_FRESH`：UP/DOWN 命令仍在 TTL 内；
- bit3 `TIMEOUT_STOP`：因升降 TTL 到期停止；
- bit4 `SAFETY_STOP`：因急停/关键故障停止，旧命令已作废；
- bit5 `DRIVER_ERROR`：板级写入失败并执行双低兜底；
- bit6 `MAILBOX_ERROR`：无锁命令快照连续读取失败并执行双低兜底；
- bit7：保留。

#### 3.10 `TELEM_MOTOR_DIAG` `0x8A`

固定 32 字节，跟随 `TELEM_WHEEL_ODOM` 周期发送，用于定位“命令已收到但电机
不转”的具体层级。`accepted_duty` 仅表示下位机安全闸门通过且 MotorBoard 写入
函数返回成功，不是引脚电平或 PWM 波形的硬件回读。

| 偏移 | 字段 | 类型 | 说明 |
| --- | --- | --- | --- |
| 0 | `stamp_ms` | `uint32` | 对应控制周期本地时间戳；尚无快照时为 0 |
| 4 | `left_target_mrpm` | `int32` | 左轮闭环目标，milli-rpm |
| 8 | `right_target_mrpm` | `int32` | 右轮闭环目标，milli-rpm |
| 12 | `left_measured_mrpm` | `int32` | 左轮反馈，milli-rpm |
| 16 | `right_measured_mrpm` | `int32` | 右轮反馈，milli-rpm |
| 20 | `left_controller_duty` | `int16` | 左轮 PID 请求，-10000..10000 |
| 22 | `right_controller_duty` | `int16` | 右轮 PID 请求，-10000..10000 |
| 24 | `left_accepted_duty` | `int16` | 左轮输出层接受值；拒绝/coast 为 0 |
| 26 | `right_accepted_duty` | `int16` | 右轮输出层接受值；拒绝/coast 为 0 |
| 28 | `status_flags` | `uint16` | 控制链诊断位图 |
| 30 | `sample_age_ms` | `uint16` | 发送时快照年龄；无快照为 65535 |

`status_flags`：

- bit0 `COMMAND_READ`：本周期成功读取命令邮箱；
- bit1 `FEEDBACK_READ`：本周期成功读取轮速快照；
- bit2 `FEEDBACK_BOTH_VALID`：左右轮反馈均有效；
- bit3 `CONTROLLER_OK`：控制器完成计算；
- bit4 `OUTPUT_ACCEPTED`：MotorOutput 和 MotorBoard 接受本次占空比；
- bit5 `MOTION_ALLOWED`：计算结束时安全状态允许运动；
- bit6 `COAST_REQUESTED`：本周期因前置失败或输出拒绝请求滑行停机；
- bit7..15：保留。

典型诊断：

- 目标为 0：上位机命令、模式或命令 TTL 尚未形成有效目标；
- 目标非 0、PID 为 0：检查反馈有效性和控制器状态位；
- PID 非 0、`OUTPUT_ACCEPTED=0`：安全闸门或板级写入拒绝；
- `accepted_duty` 非 0、轮速长期为 0：检查 PWM 引脚、驱动器、电机供电和霍尔；
- 单侧反馈长期为 0：重点检查该侧霍尔供电、A/B 引脚和机械连接。

### 4. 参数 ID 建议

| ID | 名称 | 类型 | 说明 |
| --- | --- | --- | --- |
| `0x0001` | `wheel_base_mm` | `I16/U16` | 轮距，当前固件默认 300 mm |
| `0x0002` | `wheel_radius_mm` | `I16/U16` | 轮半径，当前固件默认 65 mm（轮径 130 mm） |
| `0x0003` | `left_drive_invert` | `BOOL` | 左轮方向反转 |
| `0x0004` | `right_drive_invert` | `BOOL` | 右轮方向反转 |
| `0x0010` | `wheel_pid_kp` | `F32` | 轮速 PID P |
| `0x0011` | `wheel_pid_ki` | `F32` | 轮速 PID I |
| `0x0012` | `wheel_pid_kd` | `F32` | 轮速 PID D |
| `0x0013` | `wheel_pid_out_max` | `F32` | 轮速 PID 限幅 |
| `0x0020` | `yaw_hold_kp` | `F32` | 航向保持 P |
| `0x0021` | `yaw_hold_ki` | `F32` | 航向保持 I |
| `0x0022` | `yaw_hold_kd` | `F32` | 航向保持 D |
| `0x0030` | `tof_front_stop_mm` | `U16` | 前向停车阈值 |
| `0x0031` | `tof_front_release_mm` | `U16` | 前向释放阈值 |
| `0x0032` | `tof_side_stop_mm` | `U16` | 侧向停车阈值 |
| `0x0033` | `tof_side_release_mm` | `U16` | 侧向释放阈值 |
| `0x0040` | `battery_low_mv` | `U16` | 低电阈值，当前 10800 mV，只读 |
| `0x0041` | `battery_critical_mv` | `U16` | 欠压阈值，当前 10200 mV，只读 |
| `0x0042` | `battery_adc_raw` | `U16` | 电池 ADC2 原始去极值均值，只读，65535=无效 |
| `0x0043` | `charge_adc_raw` | `U16` | 充电 ADC3 原始去极值均值，只读，65535=无效 |
| `0x0044` | `adc_reference_mv` | `U16` | 配置参考电压，只读，当前 3300 mV，非实测 |
| `0x0045` | `battery_adc_status` | `U16` | 高字节 valid_mask、低字节 battery_flags，只读 |
| `0x0046` | `battery_sample_age_ms` | `U16` | 电池样本年龄，只读，65535=未知/无效 |
| `0x0047` | `charge_voltage_mv` | `U16` | 充电输入滤波电压，只读，65535=未知/无效 |
| `0x0048` | `charge_control_status` | `U16` | 充电通路控制状态，只读，位图见充电控制文档 |
| `0x0049` | `charge_voltage_stop_mv` | `U16` | 电压估算停充门限，只读，当前 12550 mV |
| `0x004A` | `charge_voltage_confirm_ms` | `U32` | 电压达标连续确认，只读，当前 30000 ms |
| `0x004B` | `charge_input_removal_reset_ms` | `U32` | 移除输入解锁确认，只读，当前 500 ms |
| `0x0050` | `command_timeout_ms` | `U16` | 指令超时 |
| `0x0051` | `telemetry_period_ms` | `U16` | 遥测周期 |
| `0x0052` | `wheel_odom_period_ms` | `U16` | 轮速上报周期 |
| `0x0053` | `imu_period_ms` | `U16` | IMU 上报周期 |

### 5. 解析规则

1. 帧头必须是 `AA 55`；
2. `LEN` 必须等于对应 `TYPE` 的固定长度；
3. `CRC` 错误直接丢弃；
4. `CMD_CHASSIS_TWIST`、`CMD_MANUAL_CONTROL` 和 `CMD_LIFT_CONTROL` 分别覆盖各自执行器的 latest-value；
5. `CMD_MODE`、`CMD_PARAM_SET`、`CMD_MANUAL_CONTROL`、`CMD_LIFT_CONTROL`、`CMD_ESTOP` 和 `CMD_TIME_SYNC` 可以回 `ACK/NACK`；
6. 遥测帧不需要对方确认；
7. 任何超过 `LEN_MAX` 的帧直接丢弃并重同步。

### 6. 资源预算建议

下面是按当前帧长估算的常用节拍。这里的“总帧长”已经包含帧头和 CRC。

| 帧 | 总长 | 建议频率 | 约占带宽 |
| --- | --- | --- | --- |
| `CMD_CHASSIS_TWIST` | 22 B | 20~50 Hz | 3.5~8.8 kbps |
| `CMD_MANUAL_CONTROL` | 22 B | 20~50 Hz | 3.5~8.8 kbps |
| `CMD_LIFT_CONTROL` | 14 B | 运行时建议 10 Hz | 1.1 kbps |
| `TELEM_WHEEL_ODOM` | 46 B | 20~50 Hz | 7.4~18.4 kbps |
| `TELEM_MOTOR_DIAG` | 42 B | 20~50 Hz | 6.7~16.8 kbps |
| `TELEM_IMU` | 56 B | 20~50 Hz | 9.0~22.4 kbps |
| `TELEM_TOF` | 36 B | 10~20 Hz | 2.9~5.8 kbps |
| `TELEM_BASE_STATE` | 34 B | 5~10 Hz | 1.4~2.7 kbps |
| `TELEM_LIFT_STATE` | 22 B | 5~10 Hz | 0.9~1.8 kbps |
| `TELEM_BATTERY` | 26 B | 1/30 Hz | 0.87 B/s |

当前 USART3 固定为 921600、8N1；若临时降到 115200，只应保留紧凑状态和低频遥测，
不能据此验收正式吞吐指标。

## 安全规则

1. 速度命令只保留最新一条；
2. 超过 250 ms 没有新命令，STM32 立即停车；
3. 急停及通信、调度、控制、硬件、内部等关键故障优先级高于速度命令；当前建图
   调试版本将 IMU/ToF 离线与 ToF 障碍配置为仅诊断，不阻断人工遥控；
4. 故障恢复后不得自动恢复旧速度，只能重新下发命令；
5. 直行航向保持只做“修正”，不替代轮速闭环；
6. 图像传输完全不属于这条底盘链路，底盘串口只承载控制、遥测、事件和参数。
7. 升降杆运行命令最长只保持 1000 ms；上位机失联、急停或关键故障后自动双低，解除后不恢复旧动作。

## 迁移建议

1. 旧图传协议只保留回归测试壳，不再作为任何新功能的承载层；
2. 新建底盘链路协议解析器，按上述消息类型实现；
3. RK3576 上写一个 ROS2 串口桥接节点：
   - 订阅 `cmd_vel`
   - 发布 `odom` / `imu` / `state`
4. STM32 侧把控制核心输出改成：
   - 命令邮箱 → `ChassisController`
   - `ChassisController` → `MotorOutput`
   - 轮式里程计/IMU/ToF/电量 → 遥测帧
