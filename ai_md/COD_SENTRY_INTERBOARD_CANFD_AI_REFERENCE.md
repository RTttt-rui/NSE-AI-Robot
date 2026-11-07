# COD 哨兵上下板 CAN FD 通信：AI 代码参考

## 1. 文档范围与证据

- 整理日期：2026-11-07。
- 用途：让 AI 快速理解 COD 哨兵工程的上下板通信，定位源码，并为后续比较或移植提供依据。
- 分析对象：`D:/desktop/RM-learn/COD战队资料/rmcod2026_-sentry`。
- 分析时源仓库 HEAD：`5e94b3da7129f87dc6ee3ba4483aae73cbb02a9b`。
- 依据：该目录当时的工作区源码；仓库存在本地改动，因此 HEAD 仅用于定位背景，不代表完整工作区快照。
- 验证方式：静态阅读两端打包、解包、外设初始化及控制任务。没有编译、烧录或实机抓包验证。
- 本文描述的是 COD 参考工程，不表示 `NSE-AI-Roboat` 已经采用相同通信协议或控制分工。
- 本文只记录实现事实、局限和建议，不构成自动修改 NSE 或 COD 工程的任务授权。后续修改范围以用户当次请求为准。

源码变化后，应重新核对发送端和接收端；行号仅用于快速定位，函数名和字段名更稳定。

## 2. 核心结论

COD 使用两块 MCU 控制板，通过双方的 **CAN3 / CAN FD** 进行双向通信。

| 方向 | 标准 CAN ID | 主要内容 | 实际帧数据长度 |
|---|---|---|---|
| 云台上板 → 底盘下板 | `0x200` | 遥控数据、IMU Yaw 反馈、导航速度、自瞄目标、开火标志、热量额度 | 64 字节，当前使用 0～36 |
| 底盘下板 → 云台上板 | `0x400` | 裁判系统状态、血量、受击信息、弹丸初速度 | 64 字节，当前使用 0～15，存在字段冲突 |

协议采用固定偏移手动打包，没有额外的应用层帧头、帧尾、序号、协议版本或软件 CRC。CAN 帧本身由控制器处理。

重要区别：上下板通信传递反馈和控制目标；下板自行运行 Yaw、底盘及拨弹的控制逻辑，并非只执行上板传来的电机电流。

## 3. 两块板的控制分工和数据流

| 模块 | COD 工程中的归属与作用 |
|---|---|
| 遥控器输入 | 上板接收，选取部分通道和开关状态下发 |
| 云台 IMU | 上板提供 `INS_Info.Yaw_Angle` 和 `INS_Info.Yaw_Gyro`，供下板 Yaw 控制使用 |
| MiniPC | 通过上板 USB CDC 交换导航、自瞄和部分裁判信息 |
| Pitch 电机 | 上板 CAN2 控制 |
| 摩擦轮电机 | 上板 CAN1 控制 |
| Yaw 电机 | 下板 CAN1 控制，下板计算角度环、角速度环 |
| 拨弹电机 | 下板 CAN2 控制 |
| 底盘行走和舵向电机 | 下板控制 |
| 裁判系统 | 下板 USART1 接收和发送；部分接收信息通过 CAN3 回传上板 |

```mermaid
flowchart LR
    PC["MiniPC 导航 / 自瞄"] <-->|USB CDC| U["上板 gimbal\n遥控、云台 IMU、Pitch、摩擦轮"]
    U -->|"CAN3 · 0x200\n遥控、姿态、导航、自瞄"| L["下板 chassis\n底盘、Yaw、拨弹"]
    L -->|"CAN3 · 0x400\n裁判信息、弹速"| U
    R["裁判系统"] <-->|USART1| L
```

`CAN1` 上控制电机的 `0x200` 与 `CAN3` 板间通信的 `0x200` 位于不同总线。定位报文时必须同时确认总线实例和 ID。

## 4. CAN3 外设配置

两端 CAN3 的主要配置一致：

| 项目 | 配置 |
|---|---|
| 模式 | `FDCAN_MODE_NORMAL` |
| 外设帧格式 | `FDCAN_FRAME_FD_BRS` |
| 发送帧格式 | `FDCAN_FD_CAN`，`FDCAN_BRS_ON` |
| ID 类型 | `FDCAN_STANDARD_ID`，11 位标准 ID |
| 发送长度字段 | `.Header.DataLength = 15` |
| 真实数据长度 | 64 字节 |
| 自动重传 | `AutoRetransmission = DISABLE` |
| 接收 FIFO | RX FIFO1，4 个元素，每元素支持 64 字节 |
| 发送 FIFO | 4 个元素，每元素支持 64 字节 |
| 接收通知 | `FDCAN_IT_RX_FIFO1_NEW_MESSAGE` |
| 标准 ID 过滤 | Mask 模式，ID 和 Mask 都为 0，接收标准 ID 后由软件判断业务 ID |
| MCU RX / TX | PD12 / PD13 |
| 发送延迟补偿 | 启用，`HAL_FDCAN_ConfigTxDelayCompensation(&hfdcan3, 14, 14)` |

**不要将 `DataLength = 15` 理解为 15 字节。** 本工程自带 HAL 的 `FDCAN_DLC_BYTES_64` 为 `0x0F`，内部 `DLCtoBytes[15]` 为 64。这一写法依赖当前 HAL 对 DLC 的表示方式，迁移到其他 HAL 版本时应优先使用对应宏并核对定义。

按工程配置推导：

```text
HSE = 24 MHz
PLL2 M = 24，N = 200，Q = 2
FDCAN 时钟 = 24 MHz / 24 × 200 / 2 = 100 MHz

仲裁段：Prescaler = 5，TimeSeg1 = 14，TimeSeg2 = 5
位速率 = 100 MHz / [5 × (1 + 14 + 5)] = 1 Mbps

数据段：Prescaler = 1，TimeSeg1 = 14，TimeSeg2 = 5
位速率 = 100 MHz / [1 × (1 + 14 + 5)] = 5 Mbps
```

上述速率为源码配置计算值，未用仪器测量。PD12/PD13 是 MCU 逻辑引脚；本文没有核实板外连接器位置、收发器型号或终端电阻。

## 5. 上板发给下板：0x200

发送函数：上板 `CAN_Task()`。

发送缓冲区是局部数组 `uint8_t CAN_FD_Tx_Buffer[64] = {0}`，在无限循环外初始化，循环内按固定下标更新。发送调用为：

```c
FDCAN3_TxFrame.Header.Identifier = 0x200;
HAL_FDCAN_AddMessageToTxFifoQ(
    FDCAN3_TxFrame.hcan,
    &FDCAN3_TxFrame.Header,
    CAN_FD_Tx_Buffer
);
```

所有偏移从 0 开始，区间包含首尾字节。

| 字节偏移 | 长度 | 上板来源 | 下板解析目标 | 编码 |
|---|---|---|---|---|
| 0 | 1 | `remote_ctrl.rc_lost`、`remote_ctrl.rc.s[0/1]` | `REMOTO_CTRL.rc_lost`、`REMOTO_CTRL.rc.s[0/1]` | 位打包，见下文 |
| 1～2 | 2 | `remote_ctrl.rc.ch[3]` | `REMOTO_CTRL.rc.ch[3]` | 有符号 16 位，大端 |
| 3～4 | 2 | `remote_ctrl.rc.ch[2]` | `REMOTO_CTRL.rc.ch[2]` | 有符号 16 位，大端 |
| 5～6 | 2 | `remote_ctrl.rc.ch[0]` | `REMOTO_CTRL.rc.ch[0]` | 有符号 16 位，大端 |
| 7～8 | 2 | `remote_ctrl.rc.ch[4]` | `REMOTO_CTRL.rc.ch[4]` | 有符号 16 位，大端 |
| 9～12 | 4 | `INS_Info.Yaw_Angle` | `Gimbal.Yaw_Angle` | float32，小端内存字节 |
| 13～16 | 4 | `INS_Info.Yaw_Gyro` | `Gimbal.Yaw_Gyro` | float32，小端内存字节 |
| 17～20 | 4 | `MiniPc_Auto.Vx_test[0..3]` | `MiniPc_Receive_Auto.Vx` | float32 原始字节 |
| 21～24 | 4 | `MiniPc_Auto.Vy_test[0..3]` | `MiniPc_Receive_Auto.Vy` | float32 原始字节 |
| 25～28 | 4 | `MiniPc_Rx_Vision.Yaw_test[0..3]` | `MiniPc_Receive_Auto.Vision_Yaw` | float32 原始字节 |
| 29 | 1 | `MiniPc_Rx_Vision.Vision_Grap` | `MiniPc_Receive_Auto.Vision_Grap` | 目标有效标志 |
| 30 | 1 | `MiniPc_Rx_Vision.Fire_Switch` | `MiniPc_Receive_Auto.Fire` | 开火允许标志 |
| 31～34 | 4 | `Shoot_Info.Shoot_HeatCtrl.Qres` | `Shoot_Info.HeatCtrl.Qres` | float32，小端内存字节 |
| 35 | 1 | `Control_Info.Symbol.Auto_to_Vision` | `MiniPc_Receive_Auto.Auto_to_Vision` | 自瞄切换标志 |
| 36 | 1 | `MiniPc_Rx_Vision.Fire_Switch_Spin` | `MiniPc_Receive_Auto.Fire_Switch_Spin` | 距离相关的发射/旋转策略标志 |
| 37～63 | 27 | 未写入 | 未使用 | 当前保持初始化的 0 |

第 0 字节的打包与解包：

```c
// 上板
buf[0] = (uint8_t)((rc_lost << 4) | (s[0] << 2) | s[1]);

// 下板当前实现
rc_lost = buf[0] >> 4;
s[0] = (buf[0] >> 2) & 0x03;
s[1] = buf[0] & 0x03;
```

bit4 为掉线标志，bit3～2 为 `s[0]`，bit1～0 为 `s[1]`；高 3 位当前没有定义用途。下板对 `rc_lost` 没有额外 `& 0x01`，以后扩展高位时要同步调整解析。

业务语义补充：

- `Vision_Grap` 的拼写以源码为准，不要在单端擅自改名或改变其含义。上板当前根据 `Distance != -1` 判断目标有效。
- `Fire_Switch` 在上板 `Shoot.c` 中通过 `IsOnTarget()` 等逻辑计算，不能简单理解为 USB 原始开火字节直接透传。
- `Fire_Switch_Spin` 当前在 `MiniPC.c` 中按 `Distance <= 2.2` 置 1。它不是一个独立定义的角速度命令。
- Yaw 角度参与下板 ±180° 环绕处理；理解为角度制。`Yaw_Gyro` 直接参与下板速度环；严格单位应继续追踪 IMU 解算和 PID 参数，不能只根据字段名断言。
- 导航 `Vx/Vy` 在下板自动模式中经 `2233.866` 等比例和坐标变换使用。本文不将这个系数当作通用单位换算，不假定 NSE 使用相同坐标系或机械参数。
- `Qres` 确实被传输和解析，但下板当前有效的热量计算使用本地裁判系统数据；将接收 `Qres` 用于 `SYS_Qres` 的代码是注释状态，不能据此宣称跨板热控融合已启用。
- `ch[1]`、导航 `Vz`、自瞄 `Pitch` 没有放进这帧有效载荷。Pitch 由上板自身控制。

## 6. 下板发给上板：0x400

发送函数：下板 `CAN_Task()`，使用独立的 `CAN_FD_Tx_Buffer[64]`，发送 ID 为 `0x400`。

| 字节偏移 | 长度 | 下板最终发送内容 | 上板当前解释 | 状态 |
|---|---|---|---|---|
| 0 | 1 | `(rfid_status >> 19) & 1` | `Rfid.Zone_Status` | 代码注释为补给区状态 |
| 1 | 1 | `(rfid_status >> 23) & 1` | `Rfid.Area_Status` | 代码注释为得分点状态 |
| 2 | 1 | `(event_data >> 23) & 3` | `Even_Data.Even_Data` | 代码注释为中心增益点占领状态 |
| 3 | 1 | 自定义防守判断结果 | `Even_Data.Mode_Defense` | 条件存在疑点，见已知问题 |
| 4～5 | 2 | `robot_status.current_HP`，大端 | `Robot_HP.Current_HP` | 一致 |
| 6 | 1 | `hurt_data.armor_id` | 与字节 7 合并为 `Robot_HP.Robot_1_HP` | **冲突** |
| 7 | 1 | `hurt_data.HP_deduction_reason` | 与字节 6 合并为 `Robot_HP.Robot_1_HP` | **冲突** |
| 8～9 | 2 | 己方 3 号机器人血量，大端 | `Robot_HP.Robot_3_HP` | 一致 |
| 10～11 | 2 | 己方 7 号机器人血量，大端 | `Robot_HP.Robot_7_HP` | 一致 |
| 12～15 | 4 | `shoot_data.initial_speed`，float32 原始字节 | `Shoot_Info.Shoot.initial_speed` | 一致 |
| 16～63 | 48 | 未写入 | 未使用 | 当前保持初始化的 0 |

血量阵营选择逻辑：`robot_id == 107` 时取蓝方血量，`robot_id == 7` 时取红方血量。若未进入这两个分支，分支内字段不会刷新；缓冲区仅在循环外清零一次，后续可能保留旧值。

RFID 和事件位含义来自该工程的注释与用法。本文没有对照外部赛季规则核验，不能据此推定其他赛季协议位定义相同。

上板收到后：

1. 把状态和血量写入 `MiniPc_Tx_Auto_Decision`。
2. `MiniPC_Task()` 将本机当前血量、RFID 和事件状态等部分数据通过 USB CDC 发给 MiniPC；队友血量的相关发送语句当前被注释，并非全部裁判信息都会转发。
3. 把弹速写入 `Shoot_Info.Shoot.initial_speed`，上板 `Shoot.c` 用于摩擦轮速度自适应。

## 7. 接收调用链和字节转换

两端接收链路相同：

```text
CAN3 接收帧进入 RX FIFO1
  → FIFO1 新消息中断
  → HAL_FDCAN_RxFifo1Callback()
  → HAL_FDCAN_GetRxMessage(..., CAN_RX_Buffer)
  → FDCAN3_RxFifo1RxHandler(...)
  → 判断 Identifier：下板收 0x200，上板收 0x400
  → 固定下标解包并更新全局结构
  → 各控制任务读取更新后的字段
```

注意：`FDCAN3_RxFifo1RxHandler()` 的形参写着 `uint8_t Data[8]`，但 C 函数形参中的数组会退化为指针，这不表示板间帧只有 8 字节。当前 CAN3 实际接收目标是独立的全局 `CAN_RX_Buffer[64]`，处理函数直接访问这个全局数组。

通用 `FDCAN_RxFrame_TypeDef.Data[8]` 也不能作为板间帧长度依据。当前 FIFO1 使用该结构的 `Header`，而数据读取到独立 64 字节缓冲区；后续重构时不要把 64 字节帧改读进 8 字节数组。

浮点发送通过 `(uint8_t *)&value` 逐字节复制；接收通过 `bit8TOfloat32_commit()` 内的 `union { float float32; uint8_t byte[4]; }` 还原。

这是一套混合字节序协议：16 位整数使用高字节在前，float32 使用当前 STM32 环境的小端内存顺序。实现 PC 解析器时，对整数和浮点字段必须分别指定字节序。

## 8. 周期与数据新鲜度

两端 FreeRTOS tick 均配置为 1000 Hz，CAN 任务都在循环末尾调用 `osDelay(1)`。这表示每轮执行后相对延时约 1 ms，不等于固定周期 1 ms，更不等于实测双向 1 kHz。

- 上板循环还包含 Pitch 和摩擦轮报文发送。
- 下板循环还包含底盘、Yaw、拨弹和超电报文发送，以及 `Referee_System_Sentry()`。
- `Referee_System_Sentry()` 在同一个任务里调用 `HAL_UART_Transmit(&huart1, ..., 19, 20)`。
- USART1 为 115200、8N1，19 字节在线路上约需 `19 × 10 / 115200 ≈ 1.65 ms`。
- 因此下板每轮还要承担阻塞 UART 发送耗时，不能按 1 ms 周期假设其反馈速率；准确频率和抖动需要实测。

`CAN_Task_SysTick` 记录本机任务执行 tick，没有写入板间载荷，不是对端帧时间戳，也不是板间心跳。

`REMOTO_CTRL.rc_lost` 是对端发送过来的遥控器状态，不能代替 CAN 链路掉线检测。当前接收解析路径未见独立的板间接收时间戳和超时置无效处理；断线后可能继续使用最后一帧值。

## 9. 已知问题与后续修改建议

本节区分当前事实和建议，所有建议均尚未实施。

| 问题 | 当前代码事实与影响 | 后续可采用的处理 |
|---|---|---|
| `0x400` 字节 6～7 被覆盖 | 下板先写 1 号血量，随后覆盖为受击字段；上板仍按 16 位血量解析 | 统一两端协议，为受击字段分配独立偏移，或明确废除 1 号血量字段 |
| `Mode_Defense` 条件疑似复制错误 | 红蓝分支均重复判断 `red_1_robot_HP < 30` 两次 | 先确认策略意图和应检查的对象，再修改；不能自行猜测是其他机器人或前哨站 |
| 无板间接收超时保护 | 遥控掉线标志依赖通信仍正常；CAN 断线时可保留旧目标 | 分别维护两方向最后有效帧时间，定义过期后的控制策略 |
| 接收完整性检查不足 | 业务处理只判断 ID，未检查 DLC/帧格式或 `HAL_FDCAN_GetRxMessage()` 返回值；短帧可能留下缓冲区旧尾部 | 在更新状态前检查总线、返回值、帧格式和预期数据长度 |
| 发送失败未处理 | 发送调用没有检查返回值，CAN3 自动重传关闭 | 统计 FIFO 满、发送错误等状态，按目标控制时延制定处理方式 |
| 反馈周期受阻塞任务影响 | 裁判 UART 阻塞发送和 CAN 发包在同一任务 | 考虑将 UART 发送移入独立任务或 DMA，并测量实际周期 |
| 缺少协议版本和序号 | 固定偏移无法自行发现两端固件定义不一致，也不能识别丢帧序列 | 如需扩展，在保留区统一定义版本、序号等字段；两端同步实现 |

不能把上述问题写成已修复；本文没有修改源工程通信代码。

## 10. 源码定位清单

表中路径相对于源工程根目录 `D:/desktop/RM-learn/COD战队资料/rmcod2026_-sentry`。检索时优先找函数名或字段名。

| 相对路径 | 分析时位置 | 作用 |
|---|---|---|
| `gimbal/Task/Src/CAN_Task.c` | `CAN_Task()`，约 41 行；打包 47～100 行 | 上板发送 `0x200` |
| `chassis/COD_H7_Template/BSP/Src/bsp_can.c` | `FDCAN3_RxFifo1RxHandler()`，约 182 行 | 下板解析 `0x200` |
| `chassis/COD_H7_Template/Task/Src/CAN_Task.c` | 约 124～175 行 | 下板发送 `0x400`；171～172 行覆盖字段 |
| `gimbal/BSP/Src/bsp_can.c` | `FDCAN3_RxFifo1RxHandler()`，约 176 行 | 上板解析 `0x400` |
| 两端 `BSP/Src/bsp_can.c` | `FDCAN3_TxFrame`、`BSP_FDCAN_Init()`、`HAL_FDCAN_RxFifo1Callback()` | 帧头、过滤器、接收入口 |
| 两端 `BSP/Inc/bsp_can.h` | `FDCAN_*Frame_TypeDef`；下板 `MiniPc_Receive_Auto_Typedef` | 数据结构 |
| 两端 `Core/Src/fdcan.c` | `MX_FDCAN3_Init()`、`HAL_FDCAN_MspInit()` | 位时序、FIFO、引脚、重传配置 |
| 两端 `Core/Src/main.c` | `PeriphCommonClock_Config()` 中 PLL2 和 FDCAN 时钟选择 | FDCAN 内核时钟来源 |
| 两端 `Core/Inc/stm32h7xx_hal_conf.h` | `HSE_VALUE` | 24 MHz 外部晶振配置 |
| 两端 `Core/Inc/FreeRTOSConfig.h` | `configTICK_RATE_HZ` | RTOS tick 频率 |
| `chassis/COD_H7_Template/Task/Src/Control_Task.c` | 约 351、453、461、489、603、665 行附近 | 接收姿态/目标的消费、坐标变换、热控、Yaw PID |
| `gimbal/Task/Src/MiniPC_Task.c` | `MiniPC_Task()`，约 63～92 行 | 部分裁判信息发往 MiniPC |
| `gimbal/Components/Device/Src/MiniPC.c` | `MiniPC_Recvive_Info()` | USB 导航和视觉数据解析 |
| `gimbal/USB_DEVICE/App/usbd_cdc_if.c` | `CDC_Receive_HS()` | USB 接收后调用 MiniPC 解析 |
| `gimbal/Task/Src/Shoot.c` | 约 80、95～102、200 行 | 开火标志、弹速自适应、热量额度计算 |
| `chassis/COD_H7_Template/Task/Src/CAN_Task.c` | `Referee_System_Sentry()`，约 185 行 | 与 CAN 共任务的阻塞 UART 发送 |
| `chassis/COD_H7_Template/Core/Src/usart.c` | `MX_USART1_UART_Init()` | 裁判 UART 波特率 |
| 两端 `Drivers/STM32H7xx_HAL_Driver/Inc/stm32h7xx_hal_fdcan.h` | `FDCAN_DLC_BYTES_64` | DLC 15 对应 64 字节 |
| 两端 `Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_fdcan.c` | `DLCtoBytes[]` | HAL 的实际长度转换 |

## 11. AI 使用本文进行比较或移植时的边界

1. 先读取目标工程实际代码，确认 MCU、CAN/CAN FD 能力、总线占用、控制任务和现有板间协议。
2. 上述控制分工属于 COD；不要默认 NSE 的 Yaw、拨弹、裁判系统和 MiniPC 接线相同。
3. 本文没有验证 NSE 的硬件是否支持 CAN FD 和 5 Mbps 数据段，也没有核实 NSE 的物理接线。
4. 复制固定偏移前必须先解决收发冲突，并统一整数字节序、浮点格式、字段单位和坐标系。
5. 新字段的打包与解包应成对修改；不能仅修改发送端、接收端或其中一个结构体。
6. 根据目标系统明确遥控掉线、MiniPC 失联和板间失联三类状态，不能将它们混用。
7. “已传输”“已解析”“已用于控制”是不同事实；例如 `Qres` 不能仅凭存在解析代码就认定热控融合启用。
8. 对时序或稳定性的结论应注明证据：源码推导、编译检查、台架测试、抓包测量分别说明，不能相互替代。
