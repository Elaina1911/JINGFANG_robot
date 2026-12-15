# JINGFANG 轮式机器人固件推进记录

最后更新：2026-12-15

## 使用方式

本文件是工程推进的事实记录。每次完成框架、接口、配置或验证工作后，
同步更新已完成项、关键决策、验证结果、遗留风险和下一步，避免依赖对话上下文。

## 当前基线

- MCU：STM32H723ZGTx，CubeMX + HAL + CMake/Ninja。
- RTOS：FreeRTOS，使用 CMSIS-RTOS2 接口。
- HAL 时基：TIM6；SysTick 留给 FreeRTOS。
- 主机通信：由 `APP_COMMUNICATION_UART` 选择，默认 USART3（PB10/PB11），备用
  UART8（PE1/PE0）；两者均为 921600、8N1、无硬件流控，分别使用 DMA1
  Stream5/6 与 Stream3/4，未选中的实例不启动通信 DMA。
- 串口 IMU：USART2（PD5/PD6），固定 921600，250 Hz 主动上报，`RETURNSET=0x1F`，
  DMA circular + idle/HT/TC + ring cursor 零拷贝解析。
- 测距总线：中前 L1X 使用 TOF1/I2C4（PF14/PF15）/PD10；左前/右前 L0X
  使用 TOF2/I2C2（PF1/PF0）/PG4、TOF3/I2C1（PB6/PB7）/PG2；左侧/右侧
  L0X 使用 TOF4/I2C5（PC11/PC10）/PD14、TOF5/I2C3（PA8/PC9）/PD15。
  五路均为 400 kHz、独占总线、默认地址 `0x29`，XSHUT 上电低。
- CAN：当前项目不使用。
- I/D-cache：已启用；`RAM_D2` 由 MPU 配置为共享不可缓存 DMA 区，普通数据仍使用
  D-cache，DMA 缓冲不做逐帧 cache 维护。
- 控制安全：命令 250 ms 超时，超时后禁止运动并进入故障状态。
- 任务优先级：系统安全任务 High；通信、避障和 IMU 任务 AboveNormal。
- 底盘几何：两动力轮差速转向，轮径 130 mm，轮距 300 mm，控制和里程计按该基线换算。
- 两轮电机：RZ7889，DRV1 左轮 PA7/PA6、DRV2 右轮 PA3/PA2，5 kHz 双输入 PWM；
  DRV3 升降杆使用 PA1/PA0 GPIO，默认双低；正式 App 通过 `CMD_LIFT_CONTROL(0x16)`
  非阻塞控制，并以 50~1000 ms 独立 TTL 防止断链持续输出。
- 两路 AB 霍尔为当前正式默认反馈：DRV1 `A=PD12/B=PD13`、DRV2
  `A=PC6/B=PC7`，由 `APP_WHEEL_FEEDBACK_SOURCE` 选择；引脚依据
  `Docs/hardware/主控板_2026-08-17.pdf`。
- 新板保留两路 MT6701：左轮 SPI1 `SCK=PA5/DO=PB4/CSN=PA4`，右轮 SPI2
  `SCK=PA12/DO=PB14/CSN=PA11`；正式 App 默认使用两路 AB 霍尔，磁编码器通过
  `APP_WHEEL_FEEDBACK_SOURCE` 显式切换。

## 已完成

| 日期 | 内容 | 验证 |
| --- | --- | --- |
| 2026-12-15 | 配置升为 v19：按用户要求将断充测量周期调整为 60 s、遥测恢复 1 s、缓存有效期 90 s；保留 v18 未充电负载波动修复、SOC 外推、12.55 V/30 s 停充及原硬件配置。 | v18 CI 34/34 及 Debug/Release 通过；v19 测试已引用配置宏，完整主线构建结果以本次 Actions 为准；不伪造真实采样时间戳，客户上位机的测量年龄判定仍需适配。尚未实板验证。 |
| 2026-12-15 | 配置升为 v18：现场未充电出现 0x40/65535/0V，修复正常 ADC 在无充电输入时因严格充电稳定门限而误报离线；以真实断充去极值均值更新遥测，但未达门限不作为充电基线或既有告警判据。保留180s断充、30s上报、SOC外推与故障无效语义。 | 增加真实监测器负载波动、插入电源、真实 ADC 故障及恢复/过期回归；实际现场根因仍需 ADC 诊断确认，实板未验证。 |
| 2026-12-15 | 配置升为 v17：电池 0x84 遥测周期改为 30 s，180 s 断充周期、210 s 缓存和 SOC 外推保持不变；外推连续基线时间范围独立于遥测周期，调度回归跟随配置宏。 | v16 的完整主线 Actions 两次在无步骤日志时失败，未取得构建产物；v17 需独立确认构建及实板结果。 |
| 2026-12-15 | 配置升为 v16：180 s 断充测量不变；遥测层使用两个连续充电窗口断充基线做正斜率定点 SOC 外推，最长一周期、上限99.9%，不回写控制数据；原协议、电压、时间戳及停充判定不变。 | 新增真实0x84组包回归覆盖首次无历史、跨tick回绕、趋势、停充/运动、错误和上限；编译/测试结果以对应提交 Actions 为准，未实板验证。 |
| 2026-12-15 | 配置升为 v15：按用户要求将连续充电窗口由 150 s 延长至 180 s，断充缓存同步由 180 s 调整至 210 s；保留 12.55 V/30 s 断充估算停充、SOC 曲线、运动互锁及原协议。 | 相关集成测试已引用配置宏，无需重复修改；本提交尚未独立编译、运行测试或实板验证。 |
| 2026-12-15 | 配置升为 v14：现场反馈电量约 81.2%（断充 12.037～12.039 V），日志显示 PG6 仍周期使能，无主动停充锁存。连续充电窗口由 30 s 改为 150 s，断充缓存由 60 s 改为 180 s，减少 IP2365 输入断电频率；保留 2 s 静置、稳定批次、12.55 V/30 s 断充估算停充、运动互锁及原协议。 | 同步实际采样与 App 联测的周期预期；本提交尚未独立执行编译和测试，需验证 150 s 实板电压、充电电流与实际满电表现。 |
| 2026-12-11 | 配置升为 v13：修复充电抬压进入停充/SOC 判定，内部每充电 30 s 断开 PG6、至少静置 2 s 后采两批新稳定数据；原子开关代号隔离跨转换/跨批污染。断充电压 ≥12.55 V 且持续有合格新批次 30 s 才锁存，未达标重新确认导通，10 s 无合格数据保持关闭。充电中保留断充电量及时间戳，缓存 60 s 后失效；按用户要求不增加任何协议字段、参数 ID 或状态位 | 旧代码由充电抬压测试复现误停充；固件主机 34/34、上位机原有 59/59 及 Debug/Release 编译通过，Release Flash 86,532 B。覆盖真实 App、真实充电+采样联测、最后一个转换跨开关、噪声/漂移、冻结快照、错误代号、超时、运动打断及 tick 回绕。未烧录，断充衰减、稳定门限及对充电芯片的影响待实板验证 |
| 2026-11-17 | 配置升为 v12：修复电压阶跃慢的问题，移除 32 点均值之后额外 1/8 IIR，保持低电连续确认；按用户接受的电压估算增加 ≥12.55 V/30 s 主动关闭 PG6 及停充锁存，移除输入有效确认 500 ms 后解锁。新增 0x0049..0x004B 只读配置，0x84 state=3 明确为估算停充；上位机 r3 同步类型及状态解析 | 阶跃测试在旧实现先失败；固件 33/33、上位机 59/59 测试及 Debug/Release 编译通过，Release Flash 85,416 B。覆盖真实 App、门限/时间边界、采样失效、回落锁存、输入短跌落、tick 回绕及 RC 运动互锁。未烧录；绝对电压、栅极/充电电流及实际停充仍待实机验收 |
| 2026-11-09 | 根据现场278次启动、4次结果/3次重复及979 ms轮询间隔报告，修正判新前提：序号变化或确认ready完整周期均可接受；传播极性读取错误；将阻塞初始化从AboveNormal轮询隔离到Low恢复任务，原子状态交接且不共享正在初始化的器件，配置升为v11 | 新场景在旧实现失败后验证修复；固件33个主机测试目标及Debug/Release编译通过，覆盖1 s慢初始化、旧ready卡住、新ready同序号、线程创建失败清理、初始化交接及tick回绕。未烧录，实板稳定性、堆/栈水位仍待验收 |
| 2026-11-09 | 修正 ToF 诊断按钮混用 pack/grid 导致位置错误，统一 grid 并固定在连接按钮下方；窗口标题标记 r2，默认 EXE 与带版本名 EXE 同步更新 | 上位机57项测试通过，包含最小窗口100%/110%/150%控件缩放布局回归；实际打包代码窗口验证按钮可见；本次只更换上位机 |
| 2026-11-09 | 解码现场 573 帧（60 条 ToF），CRC/帧序号正常；中前原始状态全0但49条不可用，呈约150 ms有效/周期恢复。增加0x0060..0x0067只读证据及上位机一键复制，记录实际序号/重复计数/ready/API错误/启动次数/轮询间隔，区分序号停滞、读取失败与调度停顿 | 固件33项、上位机56项测试及Debug/Release编译通过；未调整150 ms和恢复策略，尚待新诊断实板回读，未宣称根因修复 |
| 2026-11-09 | 补齐 I2C 成功但重复读取同一 L1X 结果的分支：在同一结果块读取硬件 StreamCount、距离及状态；重复序号返回 NOT_READY，不刷新样本时间并接入单路超时恢复。保持相同距离的新序号有效，不以邻路变化或距离不变推断硬件损坏 | 固件主机测试 33/33、Debug/Release 编译通过；新增真实 wrapper + ST 解码器寄存器桩回归，覆盖 ready 卡住/重复序号、距离相同的新测量、序号回绕、无效光学量测、读/清中断失败及重初始化；现场是否序号停滞仍需实测，未烧录 |
| 2026-11-09 | 排查运行后 ToF 不恢复：发现持续 NOT_READY 仅被标为不可用、未进入恢复的缺口；增加距启动/上次完整量测 150 ms 无出数后的单路 XSHUT 退避恢复。明确量测状态与 I2C/API 错误的区别，无效量测不触发反复复位 | 固件主机测试 32/32、Debug/Release 编译通过；针对性回归覆盖 516/status=4/不可用位图5、正常等待边界、运行停滞、启动后从未出数、恢复后重新有效及其他四路不受复位影响；现场触发原因仍待确认，未烧录 |
| 2026-11-05 | 用户确认此前约 7.8 V 原因为电池损坏；主线 PID 改为 1000/20/0；接入 PG6 自动充电通路、输入欠压快速退出、运动前 50 ms RC 关断互锁、故障关断钩子及 0x0048 诊断；归档最新主控/功率板原理图 | 固件主机测试 32/32、上位机测试 54/54、窗口构建及 Debug/Release 编译通过，Release BIN 83,820 B；包含真实 App 电机/升降互锁回归；实机栅极、充电电流、充满终止及关断时序仍待验收，未烧录 |
| 2026-10-27 | 针对主线电池稳定显示约 7.8 V，补充 0x0042..0x0047 只读 ADC 诊断及上位机一键回读/复制；核对用户新原理图的 100k/33k 分压，保持换算系数 | 固件主机测试 30/30、上位机测试 52/52、窗口构建及 Debug/Release 编译通过，Release Flash 82,480 B；现场原因仍需原始均值与实板电压确认，未烧录 |
| 2026-10-27 | 针对“冷上电可收遥测但无法遥控、RST 后正常”增加只读遥控诊断报告、拒绝时快照冻结和中文原因；单独打包冷启动诊断 EXE | RobotState 回归确认通信故障锁存后不会被零速握手清除；上位机 49 项测试和窗口构建通过。现场未提供故障位，实际根因尚未确认，未修改固件故障清除策略 |
| 2026-10-27 | 主线接入 PF13/PF10 电压采样、低优先级任务、3S 电压估算 SOC、低电/欠压连续确认与回差、采样重试及过期诊断；启用 1 Hz 电池遥测、基础 BATTERY_VALID、只读电池阈值；诊断上位机适配未知值和扩展位 | 固件主机测试 30/30、Python 诊断测试 43/43；Debug/Release 构建通过，Release Flash 82,272 B；待万用表校准和主线实机充放电验收。参数和限制见 `Docs/battery_monitor.md` |
| 2026-09-10 | 将正式主线左右轮轮速 PID 默认参数更新为 `2000/40/0`，实际增益为 `0.2/0.004/0` | 左右轮继续共用同一组参数，不改变 45% 起步前馈、±100% 输出限幅和反馈安全策略 |
| 2026-09-10 | 修复电机 PID 测试固件 USART3 文本命令接收：从 10 ms 单字节寄存器轮询改为 256 字节 ReceiveToIdle circular DMA 环，并补齐错误恢复与覆盖丢弃；增加 VOFA+ JustFloat 四通道 50 Hz 目标/实际轮速波形；更新发布 HEX | J-Link 证实旧版 RX 寄存器收到首字符但整行在 921600 下 overrun；修复后 COM29 实板通过 `show`、PID 改参回读、`speed 5` 目标生效、`stop` 归零、6 条命令单次连续写入及 JustFloat 帧解码测试 |
| 2026-09-09 | 补全 UART V2 上位机/ROS bridge 对接教程：串口独占与冷启动、流式解析、全局 SEQ、导航模式握手、ACK 事务、断线恢复、黄金帧和分层排障；增加 Linux 裸串口导航脚本与 Windows 500 Hz 压测工具 | 明确复现并定位 bridge 先发零速 `SEQ=2`、后发 ACTIVE `SEQ=1` 的跨回调乱序，固件按全局序号窗口返回 `BAD_STATE/detail=2` 符合协议；本机 COM29 500 Hz/10 s 压测约 5000 个逐帧 ACK 且错误项全为 0；固件主机测试 27/27、Python 测试 40/40、Debug/Release 全目标构建通过 |
| 2026-09-08 | 建立 `stable-2026-09-08` 稳定基线：TIM4/TIM8 AB 霍尔、USART3 命令链、IMU 数据链和 Windows 串口诊断上位机 | 实板确认 IMU、左右霍尔及串口命令均正常；左轮编码器反馈层启用方向反相；固件 Debug/Release 构建通过，固件主机测试 27/27、上位机测试 27/27 通过 |
| 2026-09-07 | 按 2026-08-17 主控板修正 AB 霍尔资源：左轮 PD12/PD13、右轮 PC6/PC7；由 TIM7 GPIO 轮询迁移为 TIM4/TIM8 Encoder Mode TI12 | CubeMX CLI 成功加载并生成；正式固件及全部硬件测试目标编译通过；主机测试 27/27 通过；实板确认右轮前进为正、后退为负，左轮反馈方向需反相，正式配置已启用左编码器方向反相 |
| 2026-07-25 | 建立 `App/Platform/Services/Control/Devices` 分层骨架 | 主机测试、目标编译 |
| 2026-07-25 | 引入 FreeRTOS CMSIS-RTOS2，系统任务周期 10 ms | CubeMX 再生成、目标编译 |
| 2026-07-25 | HAL tick 迁移到 TIM6，RTOS 可调用中断优先级设为 5 | CubeMX 再生成 |
| 2026-07-25 | 建立机器人安全状态机和 250 ms 指令超时 | `robot_state_test` |
| 2026-07-25 | 确认本机 Arm GCC 14.2.1 工具链并完成固件链接 | Flash 58,408 B，DTCM 38,568 B（变更前） |
| 2026-07-25 | 增加 Git 忽略规则 | 构建目录不进入版本库 |
| 2026-07-25 | 配置 H723 硬件 CRC16-Modbus，增加 Platform/Protocol 封装 | CubeMX 再生成、协议向量测试、目标编译 |
| 2026-07-25 | USART1 ReceiveToIdle 循环 DMA、零拷贝环形解析和通信任务 | 4 项主机测试、RAM_D2 映射、目标编译 |
| 2026-07-25 | 按 ST API 平台分层移植 VL53L0X PAL 与 VL53L1X ULD，增加 HAL I2C/RTOS 总线互斥及连续测距封装 | 目标编译、原有 4 项主机测试 |
| 2026-07-25 | I2C1/I2C2 统一调整为 400 kHz Fast-mode | CubeMX 时序计算、目标编译 |
| 2026-07-25 | 配置 PC0/PC1/PC2 XSHUT，完成双 L0X 顺序启动与 `0x30/0x31` 地址分配 | CubeMX 再生成、目标编译 |
| 2026-07-25 | 新增统一避障任务、时间戳快照、迟滞、不可用判定、故障恢复和运动抑制 | 5 项主机测试、目标编译 |
| 2026-07-25 | 修复光学无效帧复用上一有效时间戳/距离的问题；系统任务提升为 High | 边界测试、CubeMX 再生成、干净编译 |
| 2026-07-30 | 按原理图接入两路 RZ7889，配置 TIM2/TIM3 四路 20 kHz PWM，增加解耦驱动、板级绑定与唯一安全输出闸门 | RZ7889/安全闸门测试、7 项主机测试、CubeMX 再生成、目标编译 |
| 2026-07-30 | 接入两路 AB 霍尔测速，配置 PA4/PA5/PC4/PC5 上拉输入和 TIM7 20 kHz 采样，增加四状态解码、无 RTOS ISR、速度估计与 10 ms 快照服务 | 11 项主机测试、目标编译 |
| 2026-07-31 | 补 MT6701 SSI 磁编码器驱动核心、两路 SPI1/SPI4 板级绑定和磁编码服务适配；完成 CRC6、帧解析、解圈和 speed 估算主机测试 | 12 项主机测试、目标编译 |
| 2026-07-31 | 串口 IMU 通过 USART2/PD5/PD6 接入，高性能 DMA 环形接收 + 空闲/半传输/全传输唤醒，Hiwonder 10 轴协议解析、固定 `921600` 运行时配置和 latest snapshot 服务完成 | `hiwonder_imu_test`、目标编译 |
| 2026-07-31 | 补底盘纯软件控制核心：`chassis_kinematics` 完成车体速度与双轮 setpoint 换算，`chassis_controller` 完成命令时效检查、运动学转换和轮速控制编排 | `chassis_kinematics_test`、`chassis_controller_test` |
| 2026-07-31 | 补最新值底盘命令邮箱 `chassis_command_mailbox`，后续通信层可直接发布速度指令而不堆积队列 | `chassis_command_mailbox_test` |
| 2026-07-31 | 给底盘控制核心补安全层：绝对速度限幅和斜坡限速，避免命令突跳直接灌进轮速闭环 | `chassis_controller_test` |
| 2026-07-31 | 给底盘控制核心接入 IMU 航向保持：直行时锁定当前 yaw，靠 PID 自动修正左右轮差速 | `chassis_controller_test` |
| 2026-07-31 | 将无编码器电机实机点动测试移出正式固件，放入 `Tests/MotorTest/`，新增独立 `JINGFANG_motor_test` 目标 | 独立目标编译、默认正式固件编译 |
| 2026-07-31 | 扩展主机测试：增加 UART DMA 环形/双 span/覆盖恢复、通信编解码与命令序列号回绕、AB 霍尔/MT6701/IMU/ToF 服务快照测试；新增中文 Doxygen 测试桩和边界注释 | 23/23 主机测试通过 |
| 2026-07-31 | 增加独立传感器实机测试固件：AB 霍尔、双路 MT6701、USART2 IMU、三路 ToF；复用正式板级驱动但隔离正式 App/控制/电机输出 | 四个 `JINGFANG_*_hw_test.elf` 独立目标编译通过，后续统一说明见 `Docs/实机测试与编译手册.md` |
| 2026-07-31 | 接通唯一底盘主链：命令邮箱 → 二选一轮速反馈/IMU 航向 → 差速控制器 → MotorOutput；邮箱改为非阻塞一致性读取，首条命令也受斜坡限速保护 | 正式固件编译、底盘控制和邮箱测试 |
| 2026-07-31 | 删除历史图片/文件分片解析器，保留 `ProtocolByteSpan`/`ProtocolStreamSource` 双 span 基础接口；停止发送无采样依据的电池占位遥测 | 协议回归测试、正式固件编译 |
| 2026-07-31 | 完成 H7 DMA 内存与缓存策略：RAM_D2 32 KB 配置为 MPU 共享不可缓存区，启用 I/D-cache；USART1/2 RX DMA 提升为 HIGH，TX 保持 LOW，避免逐帧 cache 维护和控制面饥饿 | 正式固件、四个实机测试目标编译通过 |
| 2026-08-01 | 将独立外接电机测试收敛为 TB6612：PWMA/PWMB 使用 PA7/PA3，AIN/BIN 使用 PA6/PA0/PA2/PA1，STBY 外部固定 5 V；驱动核心和板级绑定不进入正式固件 | `tb6612_test` 主机测试、TB6612/RZ7889 两个实机目标编译通过 |
| 2026-08-01 | 将 TB6612 独立电机测试扩展为带 AB 编码器诊断：保留 PC4/PC5/PA4/PA5 编码器输入，方向脚调整为 PA6/PA0/PA2/PA1；启动 TIM7 20 kHz 采样并通过 USART1 输出 count、milli-rpm 和非法跳变统计；动作序列改为前进、后退、左转、右转 | 两路独立实机目标重新编译；待实板核对 1440 wheel count/rev、方向符号和转速 |
| 2026-07-31 | 完成首轮传感器实板联调：1 路 VL53L1X、1 路 VL53L0X 测距通过；IMU 手动配置 921600 后可稳定收数 | 确认 IMU 接插件丝印按模块信号命名，外部 TX-TX/RX-RX 对应板内 PD6_RX/PD5_TX |
| 2026-08-01 | 修复重复 Twist 刷新运动 TTL、控制失败输出残留和 `INT32_MIN` 绝对值溢出；序号窗口明确 NEW/DUPLICATE/STALE 三态，并收敛电机、限速、ToF 与 PID 配置重复校验 | 24/24 主机测试、正式固件编译通过 |
| 2026-08-01 | 修复 ACTIVE 被健康 IMU/ToF 回调误改为 STANDBY、8 字节 PARAM_SET 越界读取、非法 MODE 清故障副作用、IMU DMA overrun 解析顺序和 UART DMA 注册失败假初始化；IMU 固定 921600，不再切换波特率 | 25/25 主机测试、正式固件和硬件测试固件编译通过 |
| 2026-08-01 | 协议 TYPE 改为 256 项只读直接索引表；IMU 报告长度/字段掩码和量程换算改为查表，保留具体物理量解码分支 | 25/25 主机测试、正式固件和硬件测试固件编译通过；Flash 增加约 900 B |
| 2026-08-01（新版图临时验证） | 新增 USART1 PB14/PB15 独立收发压力测试：512 字节 DMA TX、USART1 RX circular ring 双 span 零拷贝 CRC/序号/payload 校验、overrun/UART 错误恢复、ring 峰值和任务栈水位统计；不接入正式通信和底盘主线 | `JINGFANG_uart_stress_hw_test.elf/.hex` 编译通过，25/25 主机测试通过；随后完成板内物理回环实测 |
| 2026-08-01（新版图临时验证） | 使用 J-Link 对 PB14/PB15 板内物理回环进行 USART1 压力实测；连续运行期间 TX/RX 帧持续增长，CRC、格式、payload、序号、overrun、UART 错误和恢复失败均保持 0 | 约 15438 帧 TX、15391 帧 RX、512 字节峰值积压；差值来自每 2 s 报告窗口主动清场，不是链路错误；无 HardFault/BusFault |
| 2026-08-01 | 接入 CH343（COM29）完成两轮 5 分钟原始字节回显；首轮发现 FE 会让 HAL 终止 DMA RX，平台层补齐 PE/NE/FE/ORE/DMA/RTO 统一恢复；修复版复测期间 RX DMA 未停止 | 修复版无 UART 错误、DMA dropped 和恢复失败，但 PC 回显平均约 84.7 kB/s，低于 921600 理论 92.16 kB/s，导致 CH343/Windows 侧丢字节并出现 CRC/重同步错误；问题在主机回显吞吐，不是 MCU DMA ring 溢出 |
| 2026-08-02 | 串行化 RobotState 故障位图与状态转换，补齐双 span 数量上限、通信读取空指针防护；Platform_Panic 增加板级 PWM 停机钩子，并将 Flash 初始化数组标记为只读以消除 RWE LOAD 告警 | 25/25 主机测试、正式固件和全部硬件测试固件编译通过；正式 ELF LOAD 段为 `RE/ RW`，无 `RWE` |
| 2026-08-17 | 按新板原理图将避障扩为五路：中前 L1X、左右前和左右侧共四路 L0X；启用 I2C3/I2C5 与 TOF4/5，前方三路统一进入硬停车扇区；`TELEM_TOF` 从三路 20 B 草案更新为五路 26 B payload | 25/25 主机测试通过，正式固件与 `JINGFANG_tof_hw_test.elf/.hex` 编译通过；Flash 149,668 B，DTCM 43,576 B，RAM_D2 2,144 B |
| 2026-08-19 | 新增 `CMD_MANUAL_CONTROL(0x15)`：支持归一化摇杆或前后左右方向键，统一转换到既有 Twist/latest-value 控制链；增加中位死区、MANUAL 模式约束、STANDBY 零速预装、序号/TTL/冲突按键校验和上位机完整帧示例 | 25/25 主机测试通过，正式固件编译通过；Flash 150,692 B，DTCM 43,576 B，RAM_D2 2,144 B |
| 2026-08-19 | 正式 App 开启 `APP_MOTION_OUTPUT_ENABLED=1`；新增 `APP_WHEEL_FEEDBACK_SOURCE` 宏，在 `APP_WHEEL_FEEDBACK_MT6701` 与 `APP_WHEEL_FEEDBACK_AB_HALL` 间切换，控制、里程计和遥测统一跟随 | 主机测试、正式固件编译通过；运动仍受 RobotState、ToF、急停、命令超时和最终 PWM 安全闸门约束 |
| 2026-08-24 | 增加建图调试运动策略：IMU/ToF 离线和 ToF 前方阻挡保留诊断与遥测但不再阻断人工遥控；急停、250 ms 命令超时、AB 霍尔反馈和硬件/控制故障继续强制生效 | 新增状态机策略回归；25/25 主机测试与正式固件构建通过；发布于 `Releases/2026-08-24-mapping-ab-hall/` |
| 2026-08-24 | 正式接入 DRV3 升降杆串口控制：新增 `CMD_LIFT_CONTROL(0x16)`、`TELEM_LIFT_STATE(0x89)`、PA1/PA0 板级驱动和非阻塞 latest-value 服务；上电双低，TTL/急停/关键故障停机，换向跨周期双低，安全解除不恢复旧命令 | `lift_actuator_test`、协议/命令边界测试；26/26 主机测试和正式固件编译通过 |
| 2026-09-07 | 新增 `TELEM_MOTOR_DIAG(0x8A)`：按轮速遥测周期发布目标/实测 milli-rpm、PID 请求占空比、MotorOutput 接受值和逐层状态位；控制与通信之间使用无阻塞原子快照 | 协议长度与快照单元测试、正式固件构建 |
| 2026-09-07 | `CMD_MANUAL_CONTROL` 在保持 12 B 帧长兼容的基础上启用 `speed_gear`：0 为原连续比例，1/2/3 由下位机映射到 30%/60%/100%，上位机只发送档位和方向/摇杆 | 手动命令比例、三档和非法组合测试 |
| 2026-09-08 | 按 K7 上位机现有实现恢复 `CMD_MANUAL_CONTROL` 原始 `<hhHHBBH>` 布局，移除 `speed_gear`，速度统一由 `speed_scale=0..1000` 连续表达；MANUAL 改为按需使能，松手只发一帧中立命令并回待命 | 原始帧兼容、连续比例、保留字段、MANUAL 按需使能与单次停车测试 |
| 2026-08-24 | 上位机通信 UART 改为 `APP_COMMUNICATION_UART` 可选，默认 UART8 PE1/PE0 921600，保留 USART3 PB10/PB11 921600；补齐 UART8 DMA1 Stream5/6；系统时钟改为 25 MHz HSE；RAM_D2 32 KB MPU 非缓存配置同步到生成代码 | 26/26 主机测试；正式固件 Flash 151,952 B、DTCM 43,704 B、RAM_D2 2,144 B；发布于 `Releases/2026-08-24-mapping-ab-hall-uart8-hse25/` |
| 2026-08-24 | 清理 SPI 生成层维护风险：删除 CubeMX 无法重建的 `SPI_CommonInit()`，SPI1/SPI2 恢复为各自完整的标准 `MX_SPIx_Init()`，长期说明仅放在 `USER CODE` 区；`.ioc` 继续作为模式、时序、分频和引脚的唯一配置源 | 默认 UART8 与备用 USART3 正式固件均编译通过；26/26 主机测试通过；发布 HEX/BIN 已重生成 |
| 2026-09-06 | 将 PF13 电池采样 ADC2、PF10 充电采样 ADC3 和 PG6 充电 MOS 使能全部迁入 CubeMX 配置；PG6 上电默认低，ADC 校准成功后由 ADC 测试拉高；测试不再手写 RCC/GPIO/ADC 初始化，并修正旧 `.ioc` 中 ADC1 转换数量字段以兼容当前 CubeMX 再生成 | CubeMX 命令行再生成核对、ADC 实机测试固件与正式固件编译、主机回归测试 |
| 2026-09-06 | 统一正式 App 和全部独立实机测试的诊断/协议串口为 USART3 PB10/PB11、921600 8N1；UART8 继续保留 CubeMX 初始化和 DMA 资源，仅作为显式切换时的备用链路 | 主线、全部硬件测试固件编译和主机回归测试 |
| 2026-09-07 | 正式主线轮速 PI 与实车测试参数统一为 `Kp=0.05`、`Ki=0.001`；增加 45% 起步/换向前馈及零速 PI 清零，解决低速命令起步不足和停车残留输出问题 | 26/26 主机测试；J-Link + CH343 裸板验证 USART3 命令进入 ACTIVE/MANUAL、TIM2/TIM3 产生 5 kHz PWM且停车后四路 CCR 归零；发布于 `Releases/2026-09-07-main-ab-hall-usart3-pid-live-verified/` |
| 2026-09-07 | 修复 RobotState 单核 RTOS 自旋锁优先级反转死锁；IMU latest snapshot 改为无锁双缓冲，UART DMA ISR/任务共享游标和错误状态改用原子同步，并统一处理异步时间戳轻微超前 | 27/27 主机测试、正式固件编译；实板 IMU 30 s 1500/1500 帧有效，60 s/500 Hz 通信与 IMU 联合压力无 CRC、DMA overrun 或时间戳倒退 |

## 已废弃：串口图片协议

用户已确认现有《上位机串口通讯协议》内容错误。可配置通信 UART DMA 环形接收、CRC
封装、`ProtocolByteSpan`/`ProtocolStreamSource` 双 span 流接口作为可复用传输
框架保留；历史图片帧、ACK/NACK 约定、分片存储解析器和状态机均已删除，不能
作为后续接口依据。
底盘串口协议已转向 `cmd_vel` + 遥测 + 事件 + 参数，不再承载图像传输。

## 已完成待实板：两轮 RZ7889 电机输出基线

- 已核对 RZ7889 规格书：`FI/BI=00` 为输出高阻停止，`10` 前进，`01`
  后退，`11` 刹车；逻辑输入频率上限 30 kHz。
- 仅使用两个轮子：DRV1 暂定左轮，`FI=PA7/TIM3_CH2`、
  `BI=PA6/TIM3_CH1`；DRV2 暂定右轮，`FI=PA3/TIM2_CH4`、
  `BI=PA2/TIM2_CH3`。
- TIM2/TIM3 输入时钟均为 275 MHz，预分频 4、ARR 10999，PWM 精确为
  5 kHz；四路初始比较值均为 0。
- `rz7889` 只负责真值表、方向反转和归一化占空比，不依赖 HAL；
  `motor_board` 集中维护定时器/通道映射，换引脚不需要改驱动核心。
- `MotorOutput` 是非零 PWM 的唯一软件入口，每次写入前后均检查
  `RobotState_IsMotionAllowed()`；系统任务每 10 ms 再执行一次安全清零。
- 上电、STANDBY、故障、命令超时和避障 inhibit 均使用 `FI=BI=0` 滑行，
  这是失电一致的安全默认。刹车接口已保留，但不会被故障路径自动使用。
- 正式 App 当前已有 10 ms `systemTask` 验证闭环：命令邮箱 → 二选一轮速/IMU
  反馈 → `ChassisController` → `MotorOutput`。当前 `APP_MOTION_OUTPUT_ENABLED=1`，
  建图策略下 IMU/ToF 故障和 ToF inhibit 仅诊断；运动仍需满足新鲜命令、无急停、
  AB 霍尔反馈有效且无通信/调度/控制/硬件/内部故障等最终安全条件。
  左右方向反转配置暂为 false，必须悬空车轮实测后再定。
- 后续 500-1000 Hz 独立控制任务必须整体迁移这条现有主链；不得新增第二个任务
  并行调用控制器或写 `MotorOutput`。迁移完成前，10 ms 循环是唯一控制执行者。

## 已完成待实板：两路 AB 霍尔测速基线

- 当前只做两轮：DRV1 左轮，`A=PD12`、`B=PD13`；DRV2 右轮，
  `A=PC6`、`B=PC7`。
- 四个输入在 CubeMX 中配置为定时器复用输入 + internal pull-up。原理图未明确
  Hall 输出类型，实板必须确认是推挽还是开漏，以及是否已有外部上拉。
- 左轮使用 TIM4_CH1/CH2、右轮使用 TIM8_CH1/CH2 的硬件 Encoder Mode TI12，
  不再使用 TIM7 20 kHz GPIO 轮询中断。
- TIM4/TIM8 使用 16 位自由运行计数；服务每 10 ms 用有符号模差扩展为 32 位
  累计位置，正常回绕不会丢计数；方向反转在板级扩展时统一处理。
- 硬件模式不再运行软件四状态解码，因此 `invalid_transition_count` 暂固定为 0；
  原始 AB 电平和累计边沿数仍保留用于接线诊断。
- `encoder_board` 集中维护当前引脚和 TIM4/TIM8 绑定；换引脚只改 CubeMX 和
  `encoder_board.c`。
  - `WheelSpeedEstimator` 按 12 极对、x4 解码和 30:1 减速比换算 `1440 wheel count/rev`，高速时使用
  窗口计数平均，低速单边沿时使用边沿周期，超过 1000 ms 无边沿报 0 rpm。
- `Encoder` service 不创建新 RTOS 任务，由现有 systemTask 每 10 ms 发布
  快照：累计 count、milli-rpm、edge count、最近边沿时间/周期、AB 状态和
  invalid transition 计数。
- 控制层新增增量式 PID 与 `WheelSpeedController`：它吃统一的
  `WheelSpeedFeedbackSnapshot`，AB 霍尔和磁编码都可以通过同一 source
  contract 喂给它；目前还没接到自动非零 PWM 输出。
  - 当前按用户确认的 12 对极、四倍频和 30:1 减速比配置 1440 wheel count/rev；
  实板仍需用一圈车轮机械转动验证计数，若霍尔在减速器后则应去掉减速比因子。

## 已完成待实板：两路 MT6701 磁编码基线

- 2026-08-01 新板两路 SPI 外接座：左轮 SPI1，`SCK=PA5`、
  `DO/MISO=PB4`、`CSN=PA4`；右轮 SPI2，`SCK=PA12`、
  `DO/MISO=PB14`、`CSN=PA11`。
- MT6701 SSI 只需要 `CSN/CLK/DO` 三根线；MOSI 不引出。STM32 HAL 仍用
  全双工 dummy transmit 产生时钟。
- SPI 使用 CPOL=0、CPHA=2EDGE：MT6701 在上升沿改变 DO，MCU 在下降沿
  采样。两路均使用手动 CS 和 3 字节阻塞短帧读取，暂不上 DMA。
- `mt6701` core 不依赖 HAL，负责 24 bit 帧解析、CRC6 校验、磁场/按压/
  超速状态解析、14 bit 绝对角度跨零解圈和 milli-rpm 估算。
- CRC 失败、磁场过强/过弱或超速样本会记录诊断计数，但不会作为有效轮速
  反馈发布。
- `MagneticEncoder` service 已能转换成 `WheelSpeedFeedbackSnapshot`，
  与增量 PID 轮速控制器兼容；应用启动链路暂未启用它，避免未接传感器时
  影响当前 AB 霍尔基线。

## 已完成待实板：ToF 避障服务

- 已导入 ST VL53L0X PAL 1.0.2（STSW-IMG005 API 系列）和 VL53L1X ULD
  3.5.0（STSW-IMG009 API 系列）。
- 按教程的移植边界保留 ST core，只替换 platform；工程使用 H723 硬件 I2C，
  不使用教程中的 GPIO 软件模拟 I2C。
- I2C1-I2C5 注册为带递归互斥的独立总线，所有 HAL 事务有有限超时，禁止 ISR
  中调用阻塞式 I2C。
- VL53L0X 使用 8 位寄存器地址，VL53L1X 使用 16 位寄存器地址；数据字按
  ST API 要求使用大端传输。
- 两个型号均已有设备级初始化、连续测距、非阻塞读取和停止接口。
- VL53L1X 官方 ULD 初始化中的无界数据就绪等待已改为有界轮询并传播 I2C
  错误，避免传感器故障永久卡死任务。
- `tof_board` 已用单一板级绑定表管理五路 XSHUT、总线、空间方向和器件型号；
  每颗器件独占总线，均保持默认地址 `0x29`。
- `App_Run()` 已启动单一 `obstacleTask`；未接传感器不会 panic，系统和通信
  继续运行，但机器人保持传感器故障和运动禁止。
- 避障任务每 10 ms 轮询；L0X 测量预算 33 ms，L1X 为 Long 模式、33 ms
  预算、40 ms 测量间隔。
- 快照包含初始化、有效、阻挡、不可用 mask，以及距离、range status、状态和
  测量时间。数据超过 150 ms 或最新光学测量无效时判为 unavailable。
- 连续三次总线/API 读取错误后关闭单颗传感器；500 ms 起步指数退避，最大 5 s。
- 五路 ToF 统一在 `≤50 mm` 时触发、`>50 mm` 时解除；前方三路和左右正侧向均发布方向状态。
  当前建图调试策略下 ToF 障碍仅上报，不自动禁止运动。

当前底盘串口协议与 RX 框架事实如下：

- 上位机通信 UART 由 `APP_COMMUNICATION_UART` 选择，默认 USART3；RX 使用 1024 字节循环 DMA，DMA 区位于 `RAM_D2`，ISR 不复制数据。
- HT、TC、IDLE 回调只推进生产游标并唤醒通信任务；RX DMA HT 中断不能关闭。
- 解析器可直接读取 DMA 环形区，跨尾部时使用两个只读 span；span 只在同步
  回调期间有效。
- 底盘协议 V2 使用 `AA 55 VER TYPE SEQ FLAGS LEN PAYLOAD CRC16-Modbus`，
  最大 payload 64 字节；硬件 CRC 通过 `"123456789" = 0x4B37` 自检。
- 解析器覆盖半包、粘包、错头、超长、CRC 错误、DMA 回绕、重复和旧序号命令；
  payload 通过一到两个只读 span 解码，不复制完整帧。
- 已实现速度、模式、急停、参数、时间同步、ACK/NACK、基础状态、轮式里程计、
  IMU 和五路 ToF；协议不包含图片分片、图片存储或图传状态机。

## 验证清单

| 项目 | 状态 | 说明 |
| --- | --- | --- |
| CubeMX CRC16-Modbus 后端及再生成 | 完成 | 当前后端参数正确；新协议仍需重新确认 CRC 规格 |
| CRC 标准检查值 `0x4B37` | 完成 | 主机测试 + MCU 每次启动自检，仅验证后端 |
| 底盘协议 V2 回归向量 | 完成 | 覆盖流解析、字段长度、序号、ACK/NACK 与错误路径 |
| 主机单元测试 | 完成 | 27/27 通过，覆盖 UART DMA、通信编解码/序列号、RZ7889、MotorOutput、AB 解码、增量 PID、磁编码、MT6701、IMU、ToF、升降杆服务及 TB6612 |
| STM32H723 Debug 目标干净编译 | 完成 | 2026-08-24 UART8/25 MHz HSE/RAM_D2 MPU 配置编译通过；Flash 151,840 B，DTCM 43,704 B，RAM_D2 2,144 B |
| 通信 UART RX DMA 模式 | 完成 | UART8/USART3 均具备 DMA；选中实例使用 `DMA_CIRCULAR` + ReceiveToIdle + HT/TC/IDLE |
| 实板 CRC 与串口联调 | 未开始 | 需要硬件连接 |
| VL53L0X/VL53L1X API、板级管理与避障服务编译 | 完成 | 驱动、板级生命周期和任务均已进入最终 ELF |
| ToF 实板识别、初始化和连续测距 | 部分完成 | 1 路 L1X 和 1 路 L0X 已通过；其余 3 路 L0X 及五路同时运行仍待验证 |
| TIM2/TIM3 四路 PWM 与 RZ7889 驱动编译 | 完成 | 5 kHz，DRV1/DRV2，启动比较值为 0 |
| 两轮方向、PWM 波形和空载转动 | 未开始 | RZ7889/TB6612 均必须先架空轮子并限占空比验证 |
| TB6612 独立实机测试固件 | 旧板兼容 | PWMA=PA7、AIN1/2=PA6/PA0，PWMB=PA3、BIN1/2=PA2/PA1；AB=PC5/PC4/PC7/PC6 |
| AB 霍尔解码与测速算法主机测试 | 完成 | 正反转、无变化、错跳、方向反转、计数回绕、12 极对换算、低速周期、高速窗口、停转超时 |
| TIM4/TIM8 AB 硬件编码器目标编译 | 待验证 | 左轮 PD12/PD13、右轮 PC6/PC7，Encoder Mode TI12，无采样 IRQ |
| AB 霍尔实板脉冲、方向和 PPR 验证 | 未开始 | 需要架空轮子/手转一圈，核对 1440 wheel count/rev 与左右符号 |
| WheelSpeedController / IncrementalPid 主机测试 | 完成 | 增量式 PID、磁编码源兼容、stale / missing feedback |
| MT6701 SSI core 主机测试 | 完成 | CRC6、帧解析、CRC 错误、跨零解圈、方向反转、状态异常和传输失败 |
| 传感器/串口实机测试固件编译 | 完成 | 编码器、IMU、五路 ToF、串口、ADC、回仓红外、电机和升降杆目标的烧录与接线步骤统一见 `Docs/实机测试与编译手册.md` |
| 传感器实板接线、波形、测距和串口稳定性 | 部分完成 | 已用 J-Link 在无外设条件下完成 MCU 初始化、寄存器、任务调度和故障路径检查；真实传感器波形/数据仍待连接 |

## 遗留风险

- `RAM_D2` 0x30000000/32 KB 已由 MPU 配置为共享、不可缓存、禁止执行；新增 DMA 缓冲仍必须链接到该区域。
- 两轮驱动接口已确认，但左右电机正方向、接插件实际左右对应、低占空比死区、
  刹车机械冲击和急停电气路径仍未实板确认。
- PD10/PG4/PG2 XSHUT 为开漏且无内部上拉，必须在实板确认外部上拉接到正确的
  传感器 I/O 电压；不能直接假设 MCU 3.3 V 与模块 XSHUT 电平兼容。
- 400 kHz I2C 时序已配置，但仍需用实板上拉、电容和示波器确认上升时间。
- VL53L1X 平台层当前绑定一路 I2C 总线；若未来有多颗 VL53L1X 分布在不同
  I2C 控制器，需要把 ST ULD 的全局总线绑定扩展为实例路由。
- 左右传感器阻挡目前不做全局停车；接入底盘前必须确定方向速度门控规则。
- `MotorOutput` 已是唯一软件 PWM 输出入口，但仍缺独立硬件急停/驱动电源关闭
  路径。
- RZ7889 没有独立 EN/FAULT 引脚；当前硬件故障只能将 FI/BI 拉低。若急停要求
  独立于 MCU，电源板需要切断驱动电源或增加外部逻辑门控。
- 系统任务的 10 ms 安全清零只是控制任务接入前的兜底，不替代未来 500-1000 Hz
  控制周期和硬件保护路径。
- 旧板 AB 霍尔测试输入使用内部上拉；若 Hall 输出已外部推挽，通常无害，但若
  模块电平或上拉电压不符合 MCU 规格，必须先用示波器确认。
- 旧板 TIM7 20 kHz 采样对 1440 wheel count/rev 有较大余量，但最终最高轮速、线缆噪声和
  边沿抖动仍需实测；`invalid_transition_count` 应作为线束/采样裕量诊断指标。
- 编码器方向反转配置暂为 false，必须和电机正方向一起实测；不要靠图纸直接
  认定左右符号。
- IMU `USART2/921600` 收包和接插件线序已实板确认；模块由上位机手动固定配置到
  921600，固件不再执行临时波特率切换或自动 SAVE。250 Hz 长时间 DMA 稳定性和
  所有 `0x1F` 字段仍需单独验证。
- 仓库当前跟踪的 `tmp/` PDF/渲染资料与 CubeMX CMake 生成器使用的同名临时文件
  冲突；本次通过生成时临时移走并恢复该目录完成干净再生成。后续应把这些资料
  迁入 `Docs/`，否则直接生成会记录 `FileNotFoundException`，即使主要代码仍会生成。
- ST VL53L0X 原厂代码存在若干未使用参数等编译告警，不修改 Vendor core；
  工程自身代码当前无新增编译错误。

## 旧板历史：无外设 J-Link 实板调试（2026-08-01）

本节记录切换新板前的旧引脚实测，不作为 2026-08-01 新板资源配置依据。

- 使用 J-Link V8.24、`STM32H723ZG`、SWD 4 MHz、目标电压约 3.26-3.29 V，依次烧录四个独立硬件测试 ELF；未烧录正式运动固件，也未连接电机/传感器。
- AB 霍尔：PA4/PA5、PC4/PC5 保持输入上拉；TIM7 `PSC=274`、`ARR=49`、`CR1=1`、`DIER=1`，20 kHz 采样运行；无输入时计数和转速保持 0，任务数 3，systemTask 栈最低剩余约 1192 B。
- MT6701：SPI1（`0x40013000`）和 SPI4（`0x40013400`）均完成主机配置；PF5/PE4 片选均保持高电平；无设备时读取无效但任务不阻塞，任务数 3，systemTask 栈最低剩余约 1120 B。
- IMU：USART2 `921600/8N1`，DMA1_Stream2 为 peripheral-to-memory、circular、high priority，`NDTR=1024`，RX ring 位于 `0x30000000`；无数据时 parser 计数保持 0，更新后 `ROBOT_FAULT_IMU_SENSOR=0x40`，固定波特率运行时配置不切换链路；任务数 4，systemTask/imuTask 栈最低剩余约 984/1240 B。
- ToF：I2C1/I2C2 均使能并配置 400 kHz；无设备时三路 XSHUT 最终保持低电平，`initialized=0`、`unavailable=0x07`、`ROBOT_FAULT_OBSTACLE_SENSOR=0x20`、避障运动禁止位有效；任务数 4，systemTask/obstacleTask 栈最低剩余约 1168/3364 B。
- 四个目标均未进入 HardFault/BusFault，调度器保持运行；DTCM 中的任务栈和控制数据、D2 SRAM 中的 DMA ring 分区符合预期。
- 修正 IMU 无设备路径：无合法报告先置 IMU 故障；固定 921600 链路不再执行临时波特率自动配置。主机测试 25/25 通过，正式固件和硬件测试固件重新编译通过。

### 正式主线无外设启动检查

- 正式 `JINGFANG_robot` 已通过 J-Link 烧录并运行约 2.5 s；系统任务、通信任务、IMU 任务和避障任务均创建，调度器运行，任务数为 6（含 Idle/Timer）。
- 历史无运动命令检查时 TIM2/TIM3 全部 CCR 为 0；当前完整版已将
  `APP_MOTION_OUTPUT_ENABLED=1`，实际输出仍需满足命令、反馈和安全闸门。
- USART1/USART2 均为 921600，USART1 RX/USART2 RX circular DMA 的 NDTR 均为 1024，ring 分别位于 `0x30000000/0x30000400`；USART1 TX 缓冲位于 `0x30000800`。
- 当前建图策略下，无 IMU/ToF 时对应故障位和 ToF 禁止位仍会出现在遥测中，但
  不再把状态推入 FAULT，也不阻止人工遥控；无 HardFault/BusFault。
- 主线任务栈最低剩余：system 1204 B、communication 3388 B、imu 1344 B、obstacle 3364 B，当前没有栈水位风险。
- USART1 未接上位机时观察到少量 UART/DMA 错误计数，这是悬空 RX 线的预期抗干扰路径；接入 CH343 后应再次确认错误计数不持续增长。

### USART1 DMA 板内回环压力实测（2026-08-01）

- 使用 J-Link V8.24、J-Link V9 硬件、`STM32H723ZG`、SWD 4 MHz，目标电压
  约 3.27-3.28 V；只烧录独立 `JINGFANG_uart_stress_hw_test`，未触碰正式
  底盘固件。
- PA9（USART1_TX）与 PA10（USART1_RX）建立板内物理回环，USART1 保持
  921600/8N1；RX DMA1 Stream0 circular 的 1024 字节 ring 位于
  `0x30000000`，TX DMA1 Stream1 使用 `0x30000400` 的 512 字节缓冲。
- 按 TX 字节量和 921600/8N1 线速折算约 86 s 的累计运行窗口内读取统计：TX `15438` 帧、`789C00` 字节，发送失败
  `0`；RX `15391` 帧、`783E00` 字节；CRC、格式、错头重同步、序号错误、
  payload 错误、ring dropped、UART 错误、恢复次数和恢复失败均为 `0`；ring
  峰值积压 `512` 字节。
- TX/RX 帧数差值来自每 2 s 文本报告窗口主动停止发帧并清理回环输入，随后
  重新建立接收序号基准，不应解读为物理链路丢帧。
- J-Link 读取 USART1 `CR1=0x1D`、`CR3=0xC1`，DMA Stream1 保持内存到外设
  配置；`CFSR/HFSR` 为 0，未观察到 HardFault/BusFault。该结果证明 DMA
  ring、双 span 解析、CRC 和回环链路在当前板上可持续运行；长时间 EMI、
  CH343 外部回显和正式通信并行场景仍需另测。

### CH343 921600 回显结果（2026-08-01）

- CH343 枚举为 `COM29`；串口助手不能作为回显器，只会把二进制压力帧显示为
  乱码。测试使用 Python 原始字节回显，端口打开、读取和写入均无软件异常。
- 修复版 300 s 窗口内，PC 端回显 `25,419,776` 字节，平均约 `84.7 kB/s`；
  固件 TX 累计 `53809` 帧（`27,550,208` 字节），RX 解析 `44521` 帧。
- 固件统计：`uart_error_events=0`、`recovery_count=0`、`recovery_failures=0`、
  `dropped_bytes=0`；但是 `crc_errors=4532`、`resync_bytes=2395598`、
  `sequence_errors=2306`、`payload_errors=179`，ring 峰值 `1023`。
- 这些错误与 PC 回显吞吐不足相符：CH343/USB 接收缓冲或 Python 回显队列
  无法持续跟上 921600 线速，主机侧丢字节后 MCU 解析器正确拒绝并重同步；
  MCU 自身没有 DMA ring overrun 或 UART 错误。要做无损 CH343 回环，应使用
  原生高吞吐回显程序，或把压力测试波特率/发送速率降到主机能稳定跟上的范围；
  串口助手显示乱码不应作为链路质量判断依据。

### USART1 ASCII 文本测试（2026-08-01）

- 已烧录独立 `JINGFANG_uart_text_hw_test.hex`，目标为 `STM32H723ZG`，J-Link
  连接电压约 3.28 V，USART1 使用 921600、8N1。
- CH343 枚举为 `COM29`。在串口助手/pyserial 以 ASCII 模式读取约 6 s，收到
  600 字节，内容均为正常可读文本，例如：
  `UART_TEXT seq=29 hello=JINGFANG_ROBOT baud=921600`；统计行显示
  `tx=35 fail=0`、`err=0`，确认 MCU TX、波特率和 CH343 接收链路正常。
- 当前未短接 PA9/PA10，因此 `UART_TEXT_REPORT` 中 `rx=0` 是预期结果；若要
  验证 DMA circular RX 和行解析，再用跳线短接 PA9(TX) 与 PA10(RX)。

## 通信参数服务收敛（2026-07-31）

- 已确认当前参数服务只实现四个运行时可写项：`0x0050..0x0053`。
- `0x0001..0x0004` 和 `0x0030..0x0033` 保留为只读硬件/安全配置查询。
- 修正 `CMD_PARAM_SET` 标志位解释：`SAVE/APPLY_NOW/VERIFY` 分别对应 bit0/bit1/bit2。
- 当前没有非易失存储，带 `SAVE` 的写请求明确返回 `DENIED`；不会伪报 `PERSISTED`。
- 运行时参数统一要求 `U16`，写入立即生效；`VERIFY` 请求才回读 `PARAM_VALUE`。
- 通信服务已按职责拆为 `communication_rx.c`、`communication_command.c`、
  `communication_parameters.c`、`communication_telemetry.c` 和保留公共入口的
  `communication.c`；任务、邮箱和协议帧语义保持不变。

## 2026-08-01 新板资源基线与分支合并（2026-08-17）

- `old` 分支继续保留 2026-07-27 旧板引脚用于历史实测；`main` 合并其升降杆、
  5 kHz 轮 PWM、方向标定和组合测试功能，但不继承旧板 SPI/UART 引脚。
- 上位机协议 UART 可在编译期选择：默认 USART3 PB10/PB11（DMA1 Stream3/4），
  备用 UART8 PE1/PE0（DMA1 Stream5/6），两者均为 921600 8N1；USART2
  PD5/PD6 继续服务固定 921600 IMU，USART1 PA9/PA10 仅保留扩展初始化。
- 系统时钟改用板载 25 MHz HSE：PLL1 输出 550 MHz SYSCLK，PLL2 输出
  32.25 MHz ADC 时钟；RAM_D2 32 KB 已通过 MPU 设为共享、不可缓存 DMA 区。
- 两路 MT6701 按新图恢复为左轮 SPI1（PA5/PB4/PA4）和右轮 SPI2
  （PA12/PB14/PA11）；正式 App 默认选择
  `APP_WHEEL_FEEDBACK_SOURCE=APP_WHEEL_FEEDBACK_AB_HALL`，需要磁编码时再切换宏。
- 轮驱动为 DRV1 PA7/PA6、DRV2 PA3/PA2，TIM3/TIM2 均为 5 kHz；实测左轮
  安装方向反相继续保留。DRV3 PA1/PA0 为 GPIO，默认双低；FI 高/BI 低上升。
- 五路 ToF 固定为 TOF1/I2C4 中前 L1X、TOF2/I2C2 左前 L0X、TOF3/I2C1
  右前 L0X、TOF4/I2C5 左侧 L0X、TOF5/I2C3 右侧 L0X，平台层注册五条总线；
  雷达过渡线路不连接 MCU。
- 独立 `JINGFANG_motor_test` 已适配为两路 MT6701 反馈：升降杆上升 32 s 后，
  双轮 40 rpm 弱参数 PID 直行 7 s；独立升降杆、传感器、通信 UART 文本/压力
  测试目标均完成编译。
- `.ioc`、CubeMX 生成层、平台层、正式服务、测试固件和文档使用同一资源表；
  2026-08-17 主机测试 25/25，正式固件及全部相关实机测试目标编译通过。

## 下一步

1. 先烧录 `JINGFANG_mt6701_hw_test`，手转两轮确认 SPI1/SPI2 两路 CRC、角度连续性
   和正方向；只通过 `APP_ENCODER_*_DIRECTION_INVERTED` 或测试目标对应配置修正符号。
2. 单独验证 `JINGFANG_lift_test` 的上升方向、32 s 超时和双低停止，再架空两轮、
   限流供电运行 `JINGFANG_motor_test` 组合序列；确认四路轮 PWM 为 5 kHz、PID
   反馈有效且任一错误会立即停止。
3. 测量起转死区、空载电流、堵转趋势和刹车冲击，再决定零速使用滑行还是刹车；
   正式固件已允许 ACTIVE/MANUAL，首次整车验证必须架空车轮、限流供电并保持急停可用。
4. 实板确认 TOF1-TOF5 XSHUT 外部上拉、电压兼容和 I2C1-I2C5 Fast-mode 波形。
5. 依次验证五条总线上设备的默认地址 `0x29`、型号 ID、初始化时间、连续测距
   频率和 range status，并确认 TOF2/3/4/5 的机械方位与板级绑定表一致。
6. 验证近距离遮挡、无目标、黑色表面、斜面和强光，依据实测调整阈值和
   150 ms 超时，不凭桌面数据定最终参数。
7. 验证拔线、单颗复位、总线错误和恢复退避，确认故障恢复后只回 STANDBY，
   不会自动恢复 ACTIVE。
8. MT6701 主反馈实板通过后，用已知距离推动底盘校验 `position_count` 到 130 mm
   轮径里程的换算误差，并记录左右轮有效滚动半径。
9. AB 霍尔正式反馈需核对 1440 wheel count/rev、方向和 A/B 相；切换磁编码反馈时
   修改 `APP_WHEEL_FEEDBACK_SOURCE` 为 `APP_WHEEL_FEEDBACK_MT6701`，并完成 SPI/方向实测。
10. 编码器实板验证通过后，将现有 10 ms `App_RunControlCycle()` 整体迁移到
    500-1000 Hz 定时器通知控制任务，再将 systemTask 收敛为状态、安全和看门狗；
    迁移期间不得保留两条控制主链。确认电机、急停和闭环测试通过后，才显式打开
    `APP_MOTION_OUTPUT_ENABLED=1`。
11. 增加 IWDG、任务心跳、栈高水位与控制周期超时监测；链接脚本的 Flash
    段权限收紧已完成，后续只需在工具链升级后回归检查 ELF program headers。
12. 使用默认 USART3（或显式切换备用 UART8）实测现有底盘协议命令、ACK、里程计/IMU/多路 ToF 遥测；协议
    不包含图片字段，ROS 侧按轮速/速度闭环接口联调。
13. 串口 IMU 已确认 921600 基本收包和接插件线序；继续验证
    250 Hz 长时间无 DMA 溢出和 `0x1F` 全字段。
14. 单独烧录正式 `JINGFANG_robot` 做无外设系统级检查：确认运动输出编译门禁、
    TIM2/TIM3 PWM 初始 0、FreeRTOS 任务调度/栈水位、通信 UART/USART2 DMA、I2C/SPI
    初始化和传感器故障汇聚；未完成架空轮和急停验证前不得发送运动命令。
