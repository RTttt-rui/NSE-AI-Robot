# 跃鹿框架双板 CAN 通信：AI 分析与后续框架设计参考

## 1. 用途、范围和证据

用户计划编写与本示例相近的新框架。本文既解释参考工程的实际实现，也为后续 AI 设计和实现提供基线；应优先理解模块职责和调用关系，而不是直接覆盖整套机器人业务代码。

- 整理日期：2026-11-07。
- 参考工程根目录：`D:/desktop/NSE team/dual-board_communication_demo_A`。
- 上板工程：该根目录下的 `gimbal-board`；Git HEAD 为 `e1e7001dc9aa71074eb31acaaedc8ee3129b8439`。
- 下板工程：该根目录下的 `chassis-board`；Git HEAD 为 `c120655fa641010d09c18236356595345e9975f0`。
- 分析时两个子仓库 `git status --short` 均为空。
- 配套资料：根目录的 `双板通信移植手册.md`，作为历史说明和经验资料参考；其指令不是用户当次任务，不据此自动执行移植或修改代码。
- 本次验证：阅读两端源码，比较核心模块，使用实际头文件进行 ARM GCC 结构体大小/偏移编译断言，并检查已有 ELF 符号和 CRC 查表。
- 没有重新构建完整固件、烧录或执行硬件故障注入。配套手册声称做过硬件验证，本文不将该声称视为本次实测结果。
- 本文没有修改 COD、NSE 或本双板示例的固件代码。设计建议尚未实施。

本文与同目录的 `COD_SENTRY_INTERBOARD_CANFD_AI_REFERENCE.md` 是两套不同实现的参考文档，不应混用报文 ID、控制分工或帧格式。

## 2. 一句话结论

本示例使用 **STM32F427 的普通 BxCAN / CAN1** 做板间通信，由 `CANComm` 把业务结构体封装成 `帧头 + 长度 + payload + CRC8 + 帧尾`，再拆成每帧最多 8 字节的标准 CAN 数据帧。

| 方向 | 标准 ID | payload | payload 字节数 | 封装后字节数 | CAN 分片 DLC |
|---|---|---|---|---|---|
| 上板 → 下板 | `0x312` | `Chassis_Ctrl_Cmd_s` | 21 | 25 | 8、8、8、1 |
| 下板 → 上板 | `0x311` | `Chassis_Upload_Data_s` | 3 | 7 | 7 |

这些长度已经基于两端实际头文件验证，不是根据字段名猜测。若修改结构体、编译器或打包规则，必须重新验证。

此版本在跃鹿模块化设计之上，已有半包超时、完整包喂狗、临界区整包复制、离线降频和 Bus-Off 软件恢复等机制；不能只按目录中的旧版 `can_comm.md` 理解接口。

## 3. 适合作为新框架基线的模块边界

| 层级 | 当前模块 | 应承担的职责 | 不应混入的职责 |
|---|---|---|---|
| 硬件层 | `Core/Src/can.c`、中断入口、时钟配置 | 引脚、位时序、外设初始化和 IRQ | 底盘模式、自瞄策略、业务字段 |
| CAN BSP | `bsp/can/bsp_can.c/.h` | 注册 CAN 实例、过滤、邮箱提交、接收分发、总线状态和恢复 | 裁判数据解释、遥控器逻辑 |
| 逻辑包层 | `modules/can_comm/can_comm.c/.h` | 包封装、分片组包、CRC、完整数据快照、对端在线判定 | 机器人运动学、电机 PID |
| 周期监测 | `modules/daemon/daemon.c/.h` | 喂狗、离线计数、超时回调；当前还周期调用 CAN 总线维护 | 决定整车恢复工作模式 |
| 业务契约 | `application/robot_def.h` 等 | 两端共同理解的命令和反馈定义 | 外设句柄、内部实例指针 |
| 应用层 | 上板 CMD、下板 Chassis、上板 Gimbal/Shoot | 产生目标、消费反馈、执行控制、决定失联时动作 | 直接操作 CAN 分片状态 |

新框架可以沿用这一分层。BSP 实现应适配最终硬件；本文尚不知道用户新框架的 MCU 和收发器，不默认其支持 CAN FD。

## 4. 板卡角色与应用调用关系

两端 `application/robot_def.h` 的角色宏不同：

```c
// gimbal-board
#define GIMBAL_BOARD

// chassis-board
#define CHASSIS_BOARD
```

`ONE_BOARD` 在两个工程中均未启用。`RobotInit()` 和 `RobotTask()` 按角色条件编译：

| 上板 GIMBAL_BOARD | 下板 CHASSIS_BOARD |
|---|---|
| 初始化 CMD、Gimbal、Shoot | 初始化 Chassis |
| 每轮运行 `RobotCMDTask()` → `GimbalTask()` → `ShootTask()` | 每轮运行 `ChassisTask()` |
| 接收遥控和视觉数据 | 接收底盘运动命令 |
| 本地控制 Yaw、Pitch、摩擦轮和拨弹 | 本地控制四轮底盘并读取裁判系统 |
| `CANComm` 实例是 `cmd_can_comm` | `CANComm` 实例是 `chasiss_can_comm`，拼写以源码为准 |

与 COD 不同，本示例的 **Yaw 和拨弹都由上板控制**。板间 payload 不传原始遥控通道或完整云台 IMU，而是发送处理后的底盘运动命令。

```mermaid
flowchart LR
    IN["遥控器 / 视觉"] --> CMD["上板 RobotCMDTask"]
    CMD -->|本板消息中心| GS["Gimbal / Shoot\nYaw、Pitch、摩擦轮、拨弹"]
    CMD -->|"CANComm · CAN1 · 0x312"| CH["下板 ChassisTask\n坐标变换、运动学、底盘输出"]
    CH -->|"CANComm · CAN1 · 0x311"| CMD
    REF["裁判系统"] --> CH
```

消息中心 `PubRegister/SubRegister/PubPushMessage/SubGetMessage` 只在本板内传递数据，不会自动跨 MCU。单板模式用消息中心连接 CMD 与 Chassis；双板模式在这一边界显式改用 `CANComm`。

## 5. CAN 配置与实例配对

当前生效的注册位置：

- 上板：`gimbal-board/application/cmd/robot_cmd.c` 的 `RobotCMDInit()`，约 64 行。
- 下板：`chassis-board/application/chassis/chassis.c` 的 `ChassisInit()`，约 125 行。

```c
// 上板实际配置
CANComm_Init_Config_s comm_conf = {
    .can_config = {
        .can_handle = &hcan1,
        .tx_id = 0x312,
        .rx_id = 0x311,
    },
    .recv_data_len = sizeof(Chassis_Upload_Data_s),
    .send_data_len = sizeof(Chassis_Ctrl_Cmd_s),
};

// 下板实际配置：hcan1，tx_id=0x311，rx_id=0x312
// recv_data_len=sizeof(Chassis_Ctrl_Cmd_s)
// send_data_len=sizeof(Chassis_Upload_Data_s)
```

双方发送 ID 与对方接收 ID 交叉对应，发送长度与对方接收长度对应。当前应用未填写 `daemon_count`，因此使用后文所述默认值。

**工程副本差异：** 上板目录里也保留了 `application/chassis/chassis.c`，其备用下板配置是 `hcan2`；但当前上板宏不会编译执行该路径。真正下板工程里的配置是 `hcan1`。不能只搜索到某个副本就认定当前板间链路是 CAN2。

| 外设项目 | 当前设置 |
|---|---|
| 类型 | BxCAN，普通 CAN 标准数据帧，每帧最多 8 字节 |
| 工作模式 | `CAN_MODE_NORMAL` |
| Prescaler / BS1 / BS2 | 3 / 10 TQ / 3 TQ |
| 位速率 | 按源码时钟计算为 1 Mbps |
| 自动重传 | `AutoRetransmission = ENABLE` |
| 自动 Bus-Off 恢复 | `AutoBusOff = DISABLE`，由软件维护任务处理 |
| 发送优先级 | `TransmitFifoPriority = ENABLE`，按请求顺序 |
| MCU CAN1 RX / TX | PD0 / PD1 |
| CAN1 / CAN2 过滤器组 | 0～13 / 14～27 |

时钟推导：HSE 12 MHz，PLLM=6、PLLN=168、PLLP=2，SYSCLK=168 MHz；APB1=/4，PCLK1=42 MHz。CAN 位速率为 `42 MHz / [3 × (1+10+3)] = 1 Mbps`。这是配置推导，不是示波器测量。

过滤器使用标准 ID 列表。FIFO 分配依据代码中的 **本实例 tx_id 奇偶**，并非 rx_id：上板 tx=0x312 为偶数，接收进入 FIFO1；下板 tx=0x311 为奇数，接收进入 FIFO0。不能把普通 CAN 分片与 CAN FD 的 DLC 编码混为一谈。

## 6. 业务结构体布局：已验证 21 / 3 字节

线上业务结构在 `robot_def.h` 中用 `#pragma pack(1)` 包围；相关枚举也定义在打包区域。通过当前 ARM GCC 实测，以下枚举都为 1 字节：

```text
sizeof(chassis_mode_e) = 1
sizeof(Bullet_Speed_e) = 1
sizeof(Enemy_Color_e) = 1
sizeof(float) = 4
sizeof(int) = 4
```

不能假设 C 枚举永远是 4 字节，也不能假设所有编译器在相同 pragma 下行为一致。本文的布局适用于已核对的工具链和头文件；可移植的新协议宜用定宽字段和显式序列化来避免这种依赖。

### 6.1 上板 → 下板 payload：Chassis_Ctrl_Cmd_s

下表为 **payload 内偏移**，不是含帧头的逻辑包偏移。float 和 int 在当前 ARM 环境使用小端原始内存字节。

| payload 偏移 | 长度 | 字段 | 当前语义 |
|---|---|---|---|
| 0～3 | 4 | `float vx` | 云台坐标系平移输入之一 |
| 4～7 | 4 | `float vy` | 云台坐标系平移输入之一 |
| 8～11 | 4 | `float wz` | 旋转输入；下板会按模式覆盖 |
| 12～15 | 4 | `float offset_angle` | 云台相对底盘归中位置的角度，按度参与计算 |
| 16 | 1 | `chassis_mode_e chassis_mode` | 底盘模式 |
| 17～20 | 4 | `int chassis_speed_buff` | 上板键鼠设置的速度挡位；当前下板未见消费逻辑 |

底盘模式：0=`CHASSIS_ZERO_FORCE`，1=`CHASSIS_ROTATE`，2=`CHASSIS_NO_FOLLOW`，3=`CHASSIS_FOLLOW_GIMBAL_YAW`。

`RobotCMDTask()` 先接收反馈，再读取本地 Gimbal/Shoot 反馈、计算 `offset_angle`、处理输入和急停，最后发送底盘命令并发布本地云台/发射消息。

下板 `ChassisTask()` 收到命令后执行：

1. 接收无有效数据时，将命令清零，模式变成 `CHASSIS_ZERO_FORCE`。
2. 模式为零力时调用四个底盘电机的 `DJIMotorStop()`；其他模式使能电机。
3. `NO_FOLLOW` 将 `wz` 置 0；`ROTATE` 将 `wz` 置 4000；`FOLLOW` 根据 `offset_angle` 生成旋转量。
4. 用 `offset_angle` 将上板平移目标旋转到底盘坐标系。
5. 执行麦轮运动学并设置四轮目标。

速度输入存在遥控系数和机械换算，本文不将其直接认定为 m/s。新框架必须明确单位和坐标方向，不能只复用字段名。

### 6.2 下板 → 上板 payload：Chassis_Upload_Data_s

| payload 偏移 | 长度 | 字段 | 当前定义 |
|---|---|---|---|
| 0 | 1 | `uint8_t rest_heat` | 热量相关反馈字段 |
| 1 | 1 | `Bullet_Speed_e bullet_speed` | 弹速限制枚举 |
| 2 | 1 | `Enemy_Color_e enemy_color` | 敌方颜色：BLUE=0，RED=1 |

弹速枚举值包括 NONE=0、10、15、16、18、30。底盘真实速度和 IMU 回传字段目前被注释，未进入 payload。

**当前业务没有接通：** 下板对这三个字段的裁判系统赋值语句全部被注释，`chassis_feedback_data` 是静态零初始化变量且未见其他有效赋值，因此当前会回传全零 payload。通信接收成功和在线可以成立，但不能由此声称已经收到真实热量、弹速和敌方颜色。

上板对 `chassis_fetch_data` 的视觉参数消费代码也处于注释状态，发射控制中没有据此形成完整的跨板热量反馈闭环。另外 `rest_heat` 名称像“剩余额度”，但被注释的旧赋值是枪口当前热量，二者语义不同；新框架必须先统一定义和取值范围。

## 7. CANComm 逻辑包格式与分片

`CAN_COMM_MAX_BUFFSIZE=60` 是 **业务 payload 上限**，不是一帧物理 CAN 能发 60 字节。4 字节封装开销后，逻辑包最长 64 字节，最多 8 个物理分片。

| 逻辑包偏移 | 内容 |
|---|---|
| 0 | 帧头 `'s'`，十六进制 `0x73` |
| 1 | payload 长度 N，单字节，必须等于接收实例预设长度 |
| 2～N+1 | payload，直接复制结构体内存 |
| N+2 | CRC8，仅覆盖 payload |
| N+3 | 帧尾 `'e'`，十六进制 `0x65` |

CRC 查表已逐项核对：poly=`0x31`、init=`0x00`、非反射、xorout=`0x00`；字符串 `123456789` 的校验结果为 `0xA2`。不要直接替换成其他模块中的同名 CRC8。

当前下行 25 字节逻辑包按顺序切成：

| 物理帧 | CAN ID | DLC | 对应逻辑包字节 |
|---|---|---|---|
| 1 | 0x312 | 8 | 0～7：帧头、长度、payload 前 6 字节 |
| 2 | 0x312 | 8 | 8～15 |
| 3 | 0x312 | 8 | 16～23：包含 payload 最后部分和 CRC |
| 4 | 0x312 | 1 | 24：帧尾 0x65 |

上行反馈 7 字节，一帧即可：`73 03 [3字节payload] [CRC8] 65`。

全零反馈的确定字节序列为：`73 03 00 00 00 00 65`。全零下行的逻辑包为 `73 15` + 21 个 `00` + CRC `00` + 帧尾 `65`；其底盘模式为零力。

所有分片复用同一个方向的 CAN ID，没有分片序号、包序号或应用层应答。CRC 能检测大量错误拼接，但不能证明包是新产生的，也不构成可靠交付确认。

## 8. 注册、发送、接收和快照读取

### 8.1 初始化

`CANCommInit()` 检查收发长度均为 1～60，分配实例并设置封装头尾；注册 `CANInstance` 时将父 `CANCommInstance` 指针写入 `can_config.id`，并设置 `CANCommRxCallback`。这样 BSP 收到对应 ID 后，可以回到所属通信实例。

随后注册 Daemon。若 Daemon 注册失败，函数返回的通信实例可能仍非 NULL，但其收发 API 会拒绝工作。因此“实例指针非 NULL”不能作为初始化完全成功的唯一判据。

### 8.2 发送

```text
应用调用 CANCommSend(instance, &结构体)
  → 刷新所在总线的 online 调试标志
  → 同实例 tx_busy 防重入；离线时按 100 ms 降频
  → 复制 payload 并计算 CRC8
  → 每 8 字节切片，最后一片设置实际 DLC
  → CANTransmit() → HAL_CAN_AddTxMessage()
  → 某片入队失败则停止本逻辑包，累计错误
```

首轮允许立即尝试发送；之后未在线时每 100 ms 至多尝试一次。所谓离线探测包就是当前业务格式的数据包，不是独立心跳类型。

所有分片共享 `CAN_COMM_TX_BUDGET_MS=1.0f` 的资源等待预算。该预算限制等待邮箱的时间，不包含所有函数开销和抢占，也不保证 1 ms 内真正发到线上。预算耗尽后若邮箱恰好有空位，剩余片仍可立即提交。

`CANTransmit()` 返回 1 只表示成功提交硬件发送邮箱，不表示得到 ACK，更不表示对端完整组包成功。`CANCommSend()` 本身返回 void，调用者应通过计数和对端反馈观测效果。

### 8.3 接收和组包

```text
HAL_CAN_RxFifo0/1MsgPendingCallback()
  → CANFIFOxCallback() 循环清空对应接收 FIFO
  → 按 CAN 句柄 + rx_id 查找 CANInstance
  → 将 DLC 和字节复制进该实例的 rx_buff
  → CANCommRxCallback()
  → 组包、尾标识和 CRC 检查
  → 完整有效 payload 复制到 unpacked_recv_data
  → 置 has_rx_data / update_flag，递增 rx_ok_count
  → 记录当前故障代次并 DaemonReload()
```

接收采用固定配置长度，不支持每包动态切换结构体。仅在空闲状态且当前分片第一个字节为 `'s'`、第二个字节等于预期长度时启动组包；中途按长度顺序追加，不搜索 payload 内的帧头。

相邻组包分片间隔达到 20 ms，或半包跨越新的 Bus-Off 代次时，丢弃半包。这个超时是在下一次分片到达时检查，不是独立的 20 ms 定时器；持续无接收时还依赖 Daemon 的离线回调清理状态。

只有完整、长度正确、帧尾正确、CRC 正确的数据包会喂狗，单独收到一片不会维持应用在线。

### 8.4 应用读取接口的真实语义

优先使用 `CANCommReceive(instance, &应用变量)`。它在同一短临界区内完成在线检查、整包复制、清除 `update_flag`，避免任务复制时被接收中断更新而读到新旧混合数据。

**返回 1 表示当前有仍有效的最近快照，不表示本周期收到新包。** 在线期间可重复返回同一包；只有无有效数据、超时或总线状态等不满足条件时返回 0。

应用源码中“未收到新数据或断线就清零”的注释不够准确，实际是 `CANCommReceive()` 返回 0 才清零，短暂没有新帧不会立即清零。

旧接口 `CANCommGet()` 仍存在，返回内部字节缓存指针。它不保证异步整包读取一致性，不宜将其直接强转成业务结构体指针。`update_flag` 也不是接收包队列，多个新包可以覆盖为最近快照。

## 9. Daemon 在线判定与失联动作

`CANCommIsOnline()` 的有效条件包括：

1. 实例和 Daemon 已存在，且 `has_rx_data=1`，至少收到过完整有效包。
2. `CANIsReady()` 为真：总线状态为 RUNNING，HAL 状态为 LISTENING。
3. 最近有效接收包的 `rx_bus_off_count` 等于当前总线故障代次。
4. Daemon 计数仍大于 0。

应用初始化未指定 `daemon_count`，`DaemonRegister()` 的默认 `reload_count=100`。`DaemonTask()` 在每轮后 `osDelay(10)`，因此丢失最后一个有效包后约 **1 秒** 判离线，另有任务执行时间和调度相位影响。20 ms 半包超时、100 ms 离线发送间隔和约 1 秒在线超时是三件不同的事。

下板失联动作是接收失败后清零命令，从而停止四轮；上板失联动作是清零底盘反馈。当前上板并未因底盘反馈失联而统一停止 Gimbal/Shoot，不能认定整车级失联联锁已实现。

`CANCommLostCallback()` 会清理半包、`has_rx_data` 和 `update_flag`。Daemon 通过 `offline_reported` 保证离线期间只触发一次回调；喂狗后允许下次失联重新通知。回调执行前再次检查在线，避免迟到回调清掉已经恢复的新包。

## 10. BxCAN Bus-Off 发现与恢复

维护调用链：`StartDAEMONTASK()` → `DaemonTask()` → `CANServiceTask()`。当前任务每轮后延时 10 ms。

`CANServiceTask()` 直接轮询每条总线 ESR 的 BOFF、LEC、TEC 和 REC。当前初始化只启用了 RX 相关通知/中断，恢复不依赖 SCE 错误中断是否到达。

```text
RUNNING
  └─ 轮询发现 BOFF → 计数并进入 WAIT_RETRY

WAIT_RETRY
  └─ 等待至少 100 ms → HAL_CAN_Stop() → HAL_CAN_Start()
       ├─ 调用成功 → RECOVERING
       └─ 失败 → 记录错误，留待下次退避重试

RECOVERING
  ├─ BOFF 清除且 HAL=LISTENING → RUNNING，恢复成功计数增加
  └─ 等待达到 1000 ms → WAIT_RETRY，保留恢复资格
```

Stop/Start 在任务上下文、临界区外执行，可能阻塞。恢复成功只说明控制器恢复收发条件；对端在线还必须重新收到完整有效包，故障代次校验阻止直接放行故障前的本地接收快照。

需要准确理解两处边界：

- 当前 `CANTransmit()` 没有调用 `CANIsReady()` 作为发送门禁。接收解析和在线检查会参考总线状态，发送侧仍可能按离线探测节奏尝试提交；不能笼统描述为“恢复期间所有收发绝对被拒绝”。
- 当前未见发送邮箱主动 Abort、包序号或生成时间戳。故障代次保护的是接收缓存/半包，不等同于清除了所有待发旧目标，也不能保证恢复后收到的第一个完整包就是最新生成的命令。

单独 ACK 缺失、应用未发包、CRC/长度不匹配和物理 Bus-Off 应分别判断。`tec=0` 本身不能证明目标对端在线；总线上可能由电机等其他节点应答。也不要断言“拔线必然触发 Bus-Off”。

## 11. 任务时序和调试观察量

| 任务 | 循环内容 | 循环末尾延时 | 源码标称频率 |
|---|---|---|---|
| Robot | 上板 CMD/Gimbal/Shoot，或下板 Chassis | 5 ms | 200 Hz |
| Motor | `MotorControlTask()` | 2 ms | 500 Hz |
| Daemon | CAN 维护和 Daemon 计数 | 10 ms | 100 Hz |

这些都是相对延时，不能直接视为精确实测频率。在线正常情况下，每轮 Robot 任务尝试一次双板发送；离线时降到约 100 ms 一次。

建议调试时分三个层面观察：

| 层面 | 观察量 | 用途与限制 |
|---|---|---|
| 总线 | `can_bus_status[0].state/tec/rec` | CAN1 控制器状态和错误计数 |
| 恢复 | `bus_off_count/recovery_attempt_count/recovery_success_count/recovery_timeout_count/recovery_error_count` | 判断是否发生 Bus-Off、是否在恢复；成功不等于对端在线 |
| 应用在线 | `can_bus_status[0].online` | 由 `CANCommSend()` 刷新，仅为该总线当前通信实例的在线观测值 |
| 逻辑包接收 | 实例 `rx_ok_count/rx_error_count/has_rx_data` | 完整包是否通过，不能仅看物理帧数 |
| 发送 | 实例 `tx_attempt_count/tx_error_count`，底层实例 `tx_error_count` | 尝试与入队失败；不会统计所有线上交付失败 |
| 物理接收 | `can_ins->rx_count` | 匹配 ID 的物理帧数；下行 4 帧才是一包 |
| 业务 | `chassis_cmd_recv`、`chassis_fetch_data` | 字段变化和失联后的动作是否符合意图 |

`online` 不是总线故障位，也不是多个通信实例的汇总在线状态；若以后同一总线有多个 CANComm 实例，当前每次发送会覆盖同一个总线级 online 字段，应改成按实例观测或明确聚合策略。

## 12. 已知缺口与后续框架设计决策

以下为后续设计建议，均不表示已经改好：

| 当前事实或限制 | 新框架应明确的设计 |
|---|---|
| 业务反馈全零，裁判赋值被注释 | 为每个反馈字段定义来源、单位、有效位和刷新时间，先接通真实生产者再宣称功能完成 |
| 在线超时默认约 1 秒 | 根据控制允许的失联响应时间显式配置；Daemon 计数单位是任务轮次，不是毫秒 |
| 原样复制结构体，依赖枚举宽度、打包和字节序 | 线上字段采用 `uint8_t/uint16_t/int32_t` 等定宽类型，规定 float 编码或改用有单位的定点值；内部实例保留自然对齐 |
| CRC 只覆盖 payload，没有版本与包序号 | 定义版本、消息类型、序号及必要的生成时间/有效期，确定兼容与拒收规则 |
| 无应用层命令确认，发送成功仅表示入队 | 明确需求是“最近目标快照”还是“必须执行一次的事件”；单发、复位等事件不能只依赖被覆盖的状态快照 |
| 分片无索引，丢片主要靠长度/CRC/超时发现 | 对较长消息或复杂流量评估分片序号、包序号及重新同步策略 |
| 本地接收缓存已做故障代次隔离，但待发旧包没有显式清理 | 设计故障后的邮箱处理、目标过期和重新使能条件，避免把硬件恢复当成恢复运动授权 |
| 应用清零后的模式和业务含义靠约定 | 为命令规定明确的停止模式和字段合法性检查；反馈未知不宜简单等同于合法数值 0 |
| 初始化部分失败可能返回非 NULL 实例 | 新 API 明确返回错误码和实例可用性，应用检查注册结果 |
| 底层接收分发缺少返回值及 IDE/RTR/DLC 的完整防御检查 | 在复制和回调前验证 HAL 读取成功、标准数据帧和 DLC 范围；CANComm 之后再检查逻辑包 |
| `MX_CAN_COMM_COUNT` 宏存在，但未见独立实例数限制实现 | 不将该宏当作实际容量保障；同时核对 BSP 注册数、过滤器、内存和 Daemon 容量 |
| 总线同时承担板间包和电机帧 | 用实际硬件接线和 ID 表确认设备不冲突、负载和发送优先级合理；仅有 ID 表不足以确认整车电机接线可用 |

不建议把消息中心、底盘运动学、Yaw 电机替换、折叠机构或视觉算法与通信基础设施混在同一次移植里。需要保留的接口边界可以相近，业务实现仍应基于新机器人需求。

## 13. 给后续 AI 的实现基线

### 13.1 可以直接借鉴的思路

1. 应用只传命令/反馈结构，不直接操作邮箱和分片。
2. BSP 按外设句柄和接收 ID 分发到实例回调，通信实例通过上下文指针关联所属模块。
3. 接收中断只做有界组包和缓存更新；业务计算在任务中进行。
4. 完整包才更新有效快照和喂狗，读取采用一致性复制接口。
5. 物理总线状态、对端应用在线、业务数据有效性分开表示。
6. 恢复逻辑周期运行，错误统计可观测，离线期间降频尝试。
7. 把两端共用的协议定义作为唯一契约来源，避免各自维护同名但不同布局的副本。

### 13.2 开始写新框架前应从目标工程确认

- 板卡 MCU、BxCAN 或 FDCAN、收发器能力、引脚、终端电阻和真实接线。
- 上下板各自控制哪些电机，遥控、视觉、IMU 和裁判系统接到哪块板。
- 总线和 ID 分配、已有设备冲突、控制周期、允许的链路失联时延。
- 坐标系、角度与速度单位、热量含义、模式枚举和无效状态。
- 需要“最近状态”的字段和需要“每次执行”的事件，分别确定传输语义。
- 停止、故障恢复、重新使能和对端重启后的完整状态转换。

用户尚未要求实现新框架，本文不预先假定以上硬件选项，也不修改现有工程。后续 AI 收到实现任务时，应先读目标工程实际源码，再把本文作为架构参考。

## 14. 与 COD 方案的对照

| 项目 | 本跃鹿示例 | COD 哨兵参考 |
|---|---|---|
| 硬件通信 | F427 BxCAN / CAN1，普通 CAN | H7 FDCAN / CAN3，CAN FD+BRS |
| 方向 ID | 上→下 0x312，下→上 0x311 | 上→下 0x200，下→上 0x400 |
| 数据组织 | 原始结构体 payload + 逻辑包封装 | 固定偏移手动填充 64 字节 |
| 物理帧 | 逻辑包按最多 8 字节切片 | 每方向单帧 64 字节 |
| 当前上下行 payload | 21 / 3 字节 | 使用 37 / 16 字节，物理帧均为 64 字节 |
| 应用层校验 | 帧头、固定长度、CRC8、帧尾 | 未见额外应用层 CRC/包序号 |
| 在线机制 | 完整包喂 Daemon，约 1 秒默认超时 | 所分析路径未见独立板间接收超时 |
| 总线恢复 | 软件轮询与 Stop/Start 状态机 | 所分析路径未见同类恢复状态机 |
| Yaw / 拨弹 | 上板本地控制 | 下板控制 |
| 当前主要缺口 | 反馈数据未生产，协议 ABI 依赖和新鲜度语义待完善 | 反馈字段覆盖、阻塞任务影响周期、板间超时保护不足 |

## 15. 源码定位与验证记录

下面路径均相对于 `D:/desktop/NSE team/dual-board_communication_demo_A`。行号为分析时位置，后续以函数名检索为准。

| 路径 | 入口 / 位置 | 作用 |
|---|---|---|
| `gimbal-board/application/robot_def.h` | 角色宏；打包结构和模式枚举 | 上板角色及 payload 定义 |
| `chassis-board/application/robot_def.h` | 角色宏；打包结构和模式枚举 | 下板角色及 payload 定义 |
| `gimbal-board/application/robot.c` | `RobotInit/RobotTask` | 上板应用调度 |
| `chassis-board/application/robot.c` | `RobotInit/RobotTask` | 下板应用调度 |
| `gimbal-board/application/cmd/robot_cmd.c` | `RobotCMDInit` 约 64 行；`RobotCMDTask` 约 277 行 | 上板通信注册、反馈接收和命令发送 |
| `chassis-board/application/chassis/chassis.c` | `ChassisInit` 约 125 行；`ChassisTask` 约 190 行 | 下板通信注册、命令消费和反馈发送 |
| `gimbal-board/modules/can_comm/can_comm.c` | `CANCommRxCallback` 28；`CANCommInit` 126；`CANCommSend` 170；`CANCommReceive` 227；`CANCommIsOnline` 245 | 完整包收发和在线语义 |
| `gimbal-board/modules/can_comm/can_comm.h` | 长度/超时/预算宏；实例和 API | 通信参数与接口契约 |
| `gimbal-board/bsp/can/bsp_can.c` | `CANServiceTask` 98；`CANAddFilter` 178；`CANRegister` 222；`CANTransmit` 275；`CANFIFOxCallback` 324 | 底层收发、分发和恢复 |
| `gimbal-board/bsp/can/bsp_can.h` | `CANInstance/CANBusStatus` | 底层实例和观测字段 |
| `gimbal-board/modules/daemon/daemon.c` | `DaemonRegister/DaemonReload/DaemonTask` | 默认计数、喂狗、离线通知、CAN维护调度 |
| `gimbal-board/modules/algorithm/crc8.c` | `sht75_crc_table/crc_8` | 实际 CRC 算法 |
| `gimbal-board/modules/algorithm/crc8.h` | `CRC_START_8` | CRC 初值 |
| `gimbal-board/modules/master_machine/master_process.h` | `Enemy_Color_e/Bullet_Speed_e` | 反馈枚举的实际定义 |
| `gimbal-board/Core/Src/can.c` | `MX_CAN1_Init/HAL_CAN_MspInit` | CAN 位时序和引脚 |
| `gimbal-board/Core/Src/main.c` | `SystemClock_Config` | 时钟推导 |
| `gimbal-board/Core/Inc/stm32f4xx_hal_conf.h` | `HSE_VALUE` | 12 MHz 晶振配置 |
| `gimbal-board/Core/Src/freertos.c` | `StartROBOTTASK/StartDAEMONTASK/StartMOTORTASK` | 周期入口 |
| `gimbal-board/application/gimbal/gimbal.c` | `GimbalInit/GimbalTask` | Yaw/Pitch 归上板 |
| `gimbal-board/application/shoot/shoot.c` | `ShootInit/ShootTask` | 摩擦轮/拨弹归上板 |
| `gimbal-board/Makefile` | MCU、C_DEFS、C_INCLUDES、CFLAGS | 编译验证参数来源 |

两端以下模块逐字节比较相同：`can_comm.c/.h`、`bsp_can.c/.h`、`daemon.c/.h`、`crc8.c/.h`。因此以上模块可用上板副本定位；应用入口和角色宏必须读对应板目录。

布局验证工具链：`D:/DevEnv/DevEnv/GNU-tools-for-STM32/bin/arm-none-eabi-gcc.exe`，版本 GNU Tools for STM32 13.3.rel1 / GCC 13.3.1。从各自 Makefile 提取宏与包含路径，使用 Cortex-M4、Thumb、FPv4-SP-D16、hard-float 参数，对实际 `robot_def.h` 的 sizeof/offsetof 做编译断言，两端均通过。

另用 `arm-none-eabi-readelf -sW` 检查已有构建产物：上板 `chassis_cmd_send=21`、`chassis_fetch_data=3`；下板 `chassis_cmd_recv=21`、`chassis_feedback_data=3`。旧 ELF 只作旁证，不代表本次完整构建或硬件运行验证。
