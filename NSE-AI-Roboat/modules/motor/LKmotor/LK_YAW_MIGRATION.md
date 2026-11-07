# LK 电机 YAW 控制链路与移植方案

> 本文最初是“先分析、后移植”的设计记录。实施结论（2026-09-16）：目标工程已改为 LK MF9025V2 单电机 `0x141/0xA1` 链路并通过 `make -j24`；文中涉及 `0x280` 的内容仅作旧实现/协议对照，不是当前运行方案。

## 1. 结论先说

旧工程的 LK 控制是“应用层自己组 CAN 帧 + 应用层自己做双环 PID”的实现：

```text
遥控器/模式状态
    -> gimbal_task()
    -> pid_yaw（位置环）
    -> pid_yaw_spd（速度环）
    -> send_lkmotor_current()
    -> CAN 标准帧 0x141，命令字 0xA1
    -> LK 电机
```

旧工程的 `info_get.c` 并不是 LK 反馈驱动。它的 `motor_info_get()` 按 DJI 风格的 8192 线编码器报文解析；旧 CAN 回调也只分发 `0x201~0x207`。因此，不能把旧 `info_get.c` 直接复制到新工程作为 LK 接收逻辑。

目标工程已经有一层 `LKmotor` 模块，且 `MotorControlTask()` 已经调用 `LKMotorControl()`。推荐的最终链路是：

```text
RobotCMDTask()
    -> gimbal_cmd 话题（yaw 目标）
    -> GimbalTask()
    -> LKMotorSetRef()/LKMotorEnable()/LKMotorStop()
    -> MotorControlTask()
    -> LKMotorControl()（PID + 0x141/0xA1 单电机转矩帧）
    -> CAN 总线
    -> LK 电机反馈 0x141
    -> CAN 接收回调
    -> LKMotorDecode()
    -> yaw_motor->measure
    -> 下一周期 PID
```

现有 `LK9025.c` 的闭环和协议问题已经在本次迁移中修正；原问题清单保留用于代码审查追溯。

## 2. 本次对比的文件

旧工程（实际文件名没有下划线）：

- `D:\desktop\NSE team\哨兵底盘_2026\APP\info_send.c`
- `D:\desktop\NSE team\哨兵底盘_2026\APP\info_get.c`
- 关联链路：`APP\gimbal.c`、`APP\info_send.h`、`APP\info_get.h`、`Core\Src\can.c`、`Core\Src\freertos.c`

目标工程：

- `D:\desktop\NSE team\NSE-AI-Roboat\NSE-AI-Roboat\modules\motor\LKmotor\LK9025.c`
- `D:\desktop\NSE team\NSE-AI-Roboat\NSE-AI-Roboat\modules\motor\LKmotor\LK9025.h`
- `D:\desktop\NSE team\NSE-AI-Roboat\NSE-AI-Roboat\modules\motor\motor_task.c`
- `D:\desktop\NSE team\NSE-AI-Roboat\NSE-AI-Roboat\application\gimbal\gimbal.c`
- `application\robot.c`、`application\robot_task.h`、`application\cmd\robot_cmd.c`

协议依据：

- `modules\motor\LKmotor\LK-TECH电机CAN协议说明V2_3.pdf`

## 3. 旧工程 `_send.c` 的实际逻辑

### 3.1 公共发送对象

`info_send.c` 使用三个全局对象：

- `CAN_TxHeaderTypeDef hcan1_TxHeader`
- `uint8_t hcan1_TxData[8]`
- `HAL_CAN_AddTxMessage(&hcan1, ..., CAN_TX_MAILBOX0)`

每个发送函数都重复填写：标准帧、数据帧、DLC=8、CAN1，然后立即发送。没有发送队列、超时返回值、邮箱失败处理或按电机实例封装。

### 3.2 底盘发送

`send_chassis_current(cha1, cha2, cha3, cha4)` 使用标准 ID `0x200`，将 4 个 `int16_t` 按高字节在前的顺序放入 8 字节：

```text
DATA[0:1] = cha1（高、低）
DATA[2:3] = cha2（高、低）
DATA[4:5] = cha3（高、低）
DATA[6:7] = cha4（高、低）
```

这部分是 DJI/C620 类底盘协议，与 LK YAW 不应混用。

### 3.3 LK 单电机命令

旧代码把 LK 电机 ID 固定为 1，因此所有命令 ID 都是 `0x140 + 1 = 0x141`。整帧均为标准帧、DLC=8。

| 旧函数 | 命令字 | DATA[1..3] | DATA[4..7] | 语义 |
|---|---:|---|---|---|
| `send_lkmotor_current(int16_t iqcontrol)` | `0xA1` | `0,0,0` | `iqcontrol` 小端 | 转矩/电流闭环，范围通常为 `-2000~2000` |
| `send_lkmotor_speed(int32_t speedcontrol)` | `0xA2` | `0,0,0` | `speedcontrol` 小端 | 速度闭环，协议单位为 `0.01 dps/LSB` |
| `send_lkmotor_angle(dir,maxspeed,anglecontrol)` | `0xA6` | `dir,maxspeed_L,maxspeed_H` | 代码写入 `anglecontrol*100` 的 4 个字节 | 旧实现意图是单圈位置闭环，但与协议的 `A6` 2 字节角度字段不一致，不能直接移植 |
| `send_lkmotor_close()` | `0x80` | 全 0 | 全 0 | 关闭电机 |
| `send_lkmotor_open()` | `0x88` | 全 0 | 全 0 | 从停止状态恢复运行 |
| `send_lkmotor_stop()` | `0x81` | 全 0 | 全 0 | 停止，保留停止前控制方式 |

旧代码对 `speedcontrol`、`anglecontrol`、`iqcontrol` 使用裸指针逐字节取值。在 STM32 little-endian 上与协议的小端排列一致，但可移植性和类型安全较差；新模块应使用明确的 `uint8_t` 拼包或 `memcpy`，并先做范围限制。

其中 `send_lkmotor_angle()` 还有两个独立问题：代码先将参数乘以 100，却把 32 位结果写入 `DATA[4..7]`；厂家协议的 `0xA6` 位置命令规定 `DATA[4..5]` 是 `uint16_t` 单圈角度，`DATA[6..7]` 保留为 0。旧函数不能作为位置命令的协议模板；若需要位置命令，应按具体的 `0xA5`/`0xA6` 格式重新封装。

### 3.4 旧工程真正执行的 YAW 链路

`APP\gimbal.c` 中的模式分发是：

```text
GIMBAL_INIT   -> gimbal_init_control()
GIMBAL_FOLLOW -> 只发送 send_lkmotor_open()
GIMBAL_GLOBAL -> gimbal_global_control()
GIMBAL_STOP   -> 只发送 send_lkmotor_close()
```

`gimbal_global_control()` 的核心是：

1. 目标角度固定为 0，反馈为 `-yaw_angle`。
2. `pid_yaw` 计算位置误差，输出作为速度目标。
3. 对 IMU Z 轴角速度做一阶低通，作为 `pid_yaw_spd.get`。
4. `pid_yaw_spd` 计算速度误差。
5. 通过 `send_lkmotor_current(pid_yaw_spd.out)` 发 `0x141/0xA1`。

`gimbal_init_control()` 会先做一次位置/速度 PID，再发送一次 `0xA2` 速度命令和一次 `0x81` 停止命令；角度误差小于约 5° 后切到 FOLLOW。

需要特别注意：`gimbal_follow_control()` 虽然计算了位置环和速度环，但在当前 `gimbal_task()` 中没有被调用；`GIMBAL_FOLLOW` 只发送 `0x88`，并不会持续发送控制量。这是旧实现的行为，不应原样移植为新框架的正常 YAW 控制。

## 4. 旧工程 `_get.c` 的实际逻辑

### 4.1 `info_get_task()` 做什么

旧 `info_get_task()` 每周期只调用：

- `mpu_get_data()`
- `mode_info_get()`

遥控器 DBUS 解包由 `remote_info_get()` 完成，模式由 `mode_info_get()` 根据 `rc.sw1/rc.sw2` 更新 `gimbal_mode` 与 `chassis_mode`。

### 4.2 `motor_info_get()` 不是 LK 解码器

旧函数的字段假设为：

```text
DATA[0:1] -> 8192 线编码器 ecd
DATA[2:3] -> speed_rpm
DATA[4:5] -> given_current
```

它还用 `4096` 判断 DJI 编码器过零，并用 `8192/360` 转角度。

而 LK A1/A2 等反馈帧的协议格式是：

```text
DATA[0]   -> 命令字（例如 0xA1）
DATA[1]   -> 温度
DATA[2:3] -> 转矩电流 iq，小端
DATA[4:5] -> 电机速度，小端，单位 dps/LSB
DATA[6:7] -> 编码器，小端
```

所以把 LK 反馈交给旧 `motor_info_get()` 会产生整体错位：命令字会被当成编码器高字节，温度会被当成编码器低字节，速度和电流字段也会错位。

### 4.3 旧 CAN 接收回调也没有 LK 分支

`Core\Src\can.c` 的 `HAL_CAN_RxFifo0MsgPendingCallback()` 只处理：

- `0x201~0x204`：4 个底盘 DJI 电机
- `0x205`：`yaw_motor`
- `0x206`：`pit_motor`
- `0x207`：`trigger_motor`

没有 `0x141`（LK ID=1）分支。也就是说，旧工程中“发 LK 命令”和“读回 LK 反馈”并没有形成一个完整、可验证的闭环；`yaw_motor` 的结构和解码仍是 DJI 风格。这是移植时必须重构的地方，而不是复制 `_get.c`。

## 5. 目标工程已有的 LK 框架

### 5.1 CAN 注册和反馈路径

目标 `LKMotorInit()` 的意图是：

1. 分配并清零 `LKMotorInstance`。
2. 保存控制设置、初始化三组 PID。
3. 设置接收回调 `LKMotorDecode`。
4. 根据配置的电机 ID 设置反馈 ID：`rx_id = 0x140 + ID`。
5. 调用 `CANRegister()`，由 BSP 统一配置过滤器和接收回调。
6. 将第一个 LK 电机作为发送实例，发送多电机转矩帧。

当 YAW 的 ID 为 1 时，反馈帧应由 CAN BSP 按 `0x141` 匹配并回调 `LKMotorDecode()`；应用层不应再自己重写 `HAL_CAN_RxFifo0MsgPendingCallback()`。

### 5.2 当前 `LKMotorDecode()` 的字段映射

当前代码按下面的布局解析：

```text
rx_buff[7:6] -> ecd
rx_buff[5:4] -> speed（转成 rad/s）
rx_buff[3:2] -> real_current
rx_buff[1]   -> temperature
```

这个位置布局与厂家 A1/A2 反馈帧一致；它忽略 `rx_buff[0]` 命令字也是可以接受的，只要过滤器只把对应电机反馈交给该实例。

### 5.3 旧版 `LKMotorControl()` 的发送路径（已停用）

迁移前控制函数遍历所有已经注册的 LK 实例：

1. 读取 `pid_ref`。
2. 根据配置计算角度环、速度环、电流环。
3. 将结果转成 `int16_t`。
4. 按 `(motor_can_ins->tx_id - 0x280) * 2` 填入发送缓冲区。
5. 停止状态时将对应槽位置零。
6. 通过第一个 LK CAN 实例调用 `CANTransmit()`。

该路径是迁移前的多电机广播方案，现已放弃。当前代码为每个实例独立发送：CAN ID=`0x140+ID`，DATA[0]=`0xA1`，DATA[4:5] 为小端 `iqControl`。

## 6. 推荐的移植边界

### 6.1 当前采用目标框架的单电机转矩发送

当前只控制一个 YAW，并继续采用目标框架的统一接口：

- LK 电机 ID 配置为 1。
- LK Motor Tool 使用单电机模式，CAN 1 Mbps。
- `LKMotorInit()` 注册反馈 `0x141`。
- `LKMotorControl()` 每周期发 `0x141/0xA1`，DATA[4:5] 为小端转矩值。
- 应用层只调用 `LKMotorSetRef()`、`LKMotorEnable()`、`LKMotorStop()`。

这样可以复用目标工程已有的 `CANRegister()`、过滤器、Daemon 在线监测、PID 任务和消息中心；不再从 gimbal 应用直接调用 `HAL_CAN_AddTxMessage()`。

### 6.2 单电机命令的扩展边界

当前已经实现 `0xA1` 单电机转矩命令。只有以下需求出现时，才继续增加其他单电机命令：

- 需要使用 `0xA2`、`0xA4/A6` 等 LK 内置闭环命令；或
- 需要上电/停机阶段严格执行 `0x80/0x81/0x88` 的单机命令。

这时应把命令封装到 `LKmotor` 模块内部，使用 `CANInstance` 和统一超时处理，不能把 `send_lkmotor_*()` 原样放回 `gimbal.c`。单机模式和多机模式不能在同一电机配置上混用，切换前要先确认电调配置和总线行为。

## 7. 目标 LK 驱动的历史问题与修正记录

以下是迁移前对 `modules/motor/LKmotor/LK9025.c` 的静态检查结果。本次已经修正这些问题，条目保留用于审查追溯。

### 7.1 已确认的实现问题

1. `LKMotorInit()` 连续调用了两次 `malloc()`，第一次分配的地址立即丢失，形成内存泄漏。
2. `LKMotorInit()` 没有把 `speed_feedforward_ptr`、`current_feedforward_ptr` 从初始化配置复制到实例；开启前馈时会访问未初始化指针。
3. 角度环使用 `MOTOR_FEED` 时，当前代码把 `measure->real_current` 当作角度反馈；应使用 `measure->total_angle` 或明确定义的角度反馈。
4. 速度环判断反馈来源时使用了 `angle_feedback_source`，应检查 `speed_feedback_source`。
5. 速度环 PID 计算调用了 `angle_PID`，应确认是否应改为 `speed_PID`。
6. 速度前馈和电流前馈的使用条件与指针保存不完整，必须在配置和运行时都做空指针保护。
7. 多电机发送缓冲区没有在每次控制周期开始时明确清零；若以后减少已注册电机或动态停用电机，可能残留旧槽位值。当前只有一个 YAW 时风险较小，但建议补上。
8. 发送实例通过修改 `sender_instance->tx_id` 表示 `0x280`，而 BSP 真正发送使用的是 `txconf.StdId`；ID=1 首次注册时两者恰好一致，其他注册顺序可能不一致，建议统一维护 `txconf.StdId`。
9. 当前 `Gimbal_Upload_Data_s.yaw_motor_single_round_angle` 定义为 `uint16_t`，而 LK 测量角度是 `float`；直接赋值会截断小数。若底盘跟随需要角度精度，应改成明确的浮点字段或约定缩放整数，并同步修改 `robot_cmd.c` 的换算。
10. 协议规定多电机转矩控制值通常为 `-2000~2000`，现有控制函数没有在发送前统一钳位；应在协议适配层做最终限幅，不能只依赖某个 PID 的 `MaxOut` 配置。

### 7.2 编码器解析以厂家示例为准

当前头文件定义：

```text
ECD_ANGLE_COEF_LK = 360 / 65536
```

LK 厂家示例直接将 `DATA[6]` 作为低字节、`DATA[7]` 作为高字节组合成 `uint16_t encoderValue`，当前 `LKMotorDecode()` 与示例完全一致。V2.36 协议还明确说明状态反馈支持 14 bit、15 bit 和 16 bit 编码器；本车采用 16 bit `0~65535` 反馈，因此角度系数使用 `360/65536`，环绕半圈阈值使用 `32768`。

工程内 `LK-TECH电机CAN协议说明V2_3.pdf` 的 14 bit `0~16383` 描述仅作为旧版本资料保留，不用于覆盖厂家示例和 V2.36 定义。`40280` 是合法的 16 bit 原始计数，并由本车机械标定为 YAW 对齐零位。

同理，目标驱动输出的 `speed_rads` 是 rad/s；IMU `Gyro[]` 也是弧度制，而 `YawTotalAngle` 是角度制。PID 参数必须按“角度环：deg，速度环：rad/s，转矩输出：LK 原始 iq”统一标定，不能直接照抄旧 PID 数值。

### 7.3 目标驱动与旧协议的差异

旧 `send_lkmotor_current()` 发的是：

```text
ID 0x141，DATA[0]=0xA1，DATA[4:5]=iq
```

目标 `LKMotorControl()` 现在发的是：

```text
ID 0x141，DATA[0]=0xA1，DATA[4:5]=ID1 的 iq（小端）
```

当前链路已经与旧 `send_lkmotor_current()` 对齐。调试时仍须用 CAN 工具确认总线 ID、字节序和正负方向，不能只观察“电机有无动作”。

## 8. 目标工程的具体接入位置（后续改代码时）

### 8.1 `application/gimbal/gimbal.c`

后续应将 YAW 实例从 `DJIMotorInstance *` 换成 `LKMotorInstance *`，并在 `GimbalInit()` 中注册：

```text
CAN 总线       -> 按硬件实际选择 hcan1/hcan2
电机 ID        -> 1（对应反馈 0x141、四槽多机帧的第 1 槽）
motor_type     -> LK9025
外层闭环       -> ANGLE_LOOP
闭环集合       -> ANGLE_LOOP | SPEED_LOOP（旧链路对应位置+速度双环）
角度反馈       -> OTHER_FEED，指向 INS 的 YawTotalAngle
速度反馈       -> OTHER_FEED，指向 INS 的 Gyro[2]
```

若最终决定使用 LK 内置位置/速度闭环命令，则外部 PID 配置应改为对应的开环/转矩模式，避免“主控 PID”和“电机内部 PID”重复串级。

### 8.2 `application/robot.c`

当前工程的 `GimbalInit()` 和 `GimbalTask()` 都被注释掉了；因此即使 `LK9025.c` 已编译，YAW 也不会注册、不会接收 `gimbal_cmd`、不会更新参考值。后续启用 YAW 时需要同时恢复：

```text
RobotInit() -> GimbalInit()
RobotTask() -> GimbalTask()
```

不能只改电机模块而忘记应用入口。

### 8.3 `modules/motor/motor_task.c`

该文件已经包含 `LK9025.h` 并调用 `LKMotorControl()`；不需要另建一个“LK 电机任务”。现有 `StartMOTORTASK()` 每 1 ms 调一次 `MotorControlTask()`，因此 LK 控制频率约 1 kHz。若实机 CAN 负载或电机反馈频率不允许 1 kHz，应统一调整任务周期，而不是在 YAW 应用中再开一个发送线程。

### 8.4 `application/cmd/robot_cmd.c` 与反馈话题

`robot_cmd.c` 已通过 `gimbal_cmd` 发布 YAW 目标，并从 `gimbal_feed` 读取 `yaw_motor_single_round_angle` 计算底盘跟随角。移植后应继续保持这个消息接口：

```text
robot_cmd 只产生目标
gimbal    只负责 LK 电机实例和反馈
motor     只负责 PID/CAN
```

不要让 `robot_cmd.c` 或 `gimbal.c` 直接访问 `CAN_HandleTypeDef` 和 CAN 帧缓存。

## 9. 建议的实施顺序

### 阶段 A：先修正并验证 LK 模块

1. 确认 LK9025 的反馈编码器分辨率、速度单位、转矩电流范围。
2. 修正第 7 节列出的初始化、PID 选择、前馈和发送 ID 问题。
3. 用单个测试实例验证：注册成功、收到 `0x141`、`DaemonIsOnline()` 变为在线、编码器/速度/电流随手动转动变化。
4. 验证 `0x141/0xA1` 单电机转矩帧，确认 DATA[4:5] 为小端且电机未打开广播模式。

### 阶段 B：接入 YAW 应用

1. 在 `GimbalInit()` 注册 LK YAW。
2. 将 IMU YawTotalAngle/Gyro[2] 作为外部反馈，完成单位和方向标定。
3. 在 `GimbalTask()` 将旧的 `DJIMotorStop/Enable/SetRef` 换成 LK 对应 API。
4. 恢复 `RobotInit()`/`RobotTask()` 中的 Gimbal 初始化和任务调用。
5. 保持 `MotorControlTask()` 统一发送，删除应用层直接发 CAN 的依赖。

### 阶段 C：分层测试

| 测试层 | 观察项 | 通过标准 |
|---|---|---|
| CAN 物理层 | 波特率、标准帧、ID、DLC | 1 Mbps，反馈/控制均为 `0x141`，控制命令 `0xA1` |
| 反馈解码 | ecd、单圈角、总角、速度、电流、温度 | 手动转动时方向和单位正确，无跳变 |
| 输出层 | `LKMotorControl()` DATA[4:5] | 目标为 0 时值为 0；正负号与实机方向一致 |
| 单环 | 速度环 | 小速度目标能稳定跟踪，不积分发散 |
| 双环 | 角度+速度 | 目标角附近无持续振荡，断开 IMU 时进入安全状态 |
| 模式层 | ZERO_FORCE/FREE/GYRO | 停止、使能、参考值切换均不绕过 MotorTask |
| 系统层 | 底盘跟随 | `gimbal_feed.yaw_motor_single_round_angle` 与底盘 offset 方向一致 |

## 10. 暂不应直接照搬的内容

- 不要把旧 `info_get.c` 的 `motor_measure_t` 当成 LK 的测量结构。
- 不要把旧 `send_lkmotor_*()` 直接复制进新 `gimbal.c`。
- 不要在新工程再次重载 `HAL_CAN_RxFifo0MsgPendingCallback()`；应使用 `CANRegister()` 的模块回调。
- 不要在 `GimbalTask()` 中每次模式切换都直接发 `0x80/0x81/0x88`，除非已经决定使用单电机协议且对命令重复发送、状态机和 ACK 行为有明确设计。
- 不要同时启用 LK 单机命令和多机命令。
- 不要直接沿用旧 PID 数值；旧速度反馈是人工换算的 IMU 值，目标 LK 模块的速度测量为 rad/s，控制器结构也不同。

## 11. 最终建议

本次移植的主线应是“协议解析和 CAN 收发下沉到 `LKmotor`，YAW 应用只管理目标和模式，`MotorControlTask` 统一执行”，而不是把旧 `_send.c` 搬到新工程。

最小可行方案为：

```text
LK Motor Tool：ID=1，单电机模式，CAN 1 Mbps
LKMotorInit：注册 0x141 收发
GimbalTask：LKMotorSetRef/Enable/Stop
MotorControlTask：LKMotorControl，发送 0x141/0xA1
LKMotorDecode：更新 YAW 测量值
gimbal_feed：发布单圈角给 robot_cmd
```

编码器字节序和分辨率已经按厂家示例及 V2.36 确认为 16 bit，使用 `360/65536` 解析；电机手册中的“内部 18 bit 编码器”不等同于 CAN 状态字段宽度，不能改成 `360/262144`。实机仍需确认的只有旋转正方向和本车固定机械零位 `40280`。
