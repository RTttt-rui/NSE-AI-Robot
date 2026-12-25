# 新版 SP 协议使用 USART + DMA 的迁移可行性报告

## 1. 结论摘要

新版协议可以使用当前板上的普通 USART1 进行通信，不需要 USB CDC，也不需要改变原有物理通信方式。

建议保留：

- USART1；
- `115200` 波特率；
- `8N1`：8 数据位、无校验、1 停止位；
- 当前 USART1 的 TX/RX 引脚和 DMA 通道；
- DMA 接收和 DMA 发送机制。

需要改变的是协议适配层和控制层：

1. 把当前 `0xA5/0x5A` 的 48/28 字节协议替换为新版 `0x53 0x50`（`SP`）的 43/29 字节协议。
2. 接收端不能把一次 `ReceiveToIdle_DMA` 回调直接当成一整帧，必须保留半帧并做字节流重组。
3. `VisionAutoAimSet()` 不再从 `x/y/z` 计算目标 yaw/pitch，而是直接使用新版下行帧提供的 `yaw/pitch`，并接入 `yaw_vel/pitch_vel` 和可选的加速度字段。
4. 新版下行 `mode` 同时表达视觉控制和开火请求，需要映射到现有 `gimbal_cmd_send` 与 `shoot_cmd_send`。

总体判断：**可行，风险可控，建议分两阶段实施：先完成协议收发和计数验证，再替换控制逻辑。**

## 2. 新版协议与现有协议差异

### 2.1 新版协议帧

新版协议两端共用双字节帧头：

```text
0x53 0x50
'S'  'P'
```

下位机发送给视觉：43 字节。

```text
SP + mode + q[4] + yaw + yaw_vel + pitch + pitch_vel
   + bullet_speed + bullet_count + CRC16
```

视觉发送给下位机：29 字节。

```text
SP + mode + yaw + yaw_vel + yaw_acc
   + pitch + pitch_vel + pitch_acc + CRC16
```

CRC16 覆盖从 `0x53` 开始到 CRC 前一个字节，末尾两个字节按小端发送：

```text
crc_low
crc_high
```

### 2.2 与当前固定帧协议的差异

| 项目 | 当前协议 | 新版 SP 协议 |
|---|---|---|
| 帧头 | 单字节 `0xA5` / `0x5A` | 双字节 `0x53 0x50` |
| 视觉到 MCU | 48 字节，坐标和目标状态 | 29 字节，目标角度、速度、加速度、控制模式 |
| MCU 到视觉 | 28 字节，姿态和目标点 | 43 字节，模式、四元数、姿态、弹速、发弹计数 |
| 长度字段 | 无 | 无 |
| 命令字 | 无 | 无 |
| 帧尾 | 无 | 无 |
| CRC | CRC16，小端 | CRC16，小端，算法一致 |
| 控制输入 | MCU 根据 `x/y/z` 解算 | 视觉直接给 `yaw/pitch` 目标 |
| 单位 | 当前代码接收 yaw 后转角度 | 报告未明确新版角度单位，必须统一约定 |

新版协议没有长度字段和帧尾，所以可靠接收必须依赖：双字节帧头、固定方向长度和 CRC。

## 3. USART + DMA 兼容性

### 3.1 物理链路

新版文档中的 `/dev/gimbal` 是 USB CDC 设备名，不是新版协议本身的必要条件。协议只是一段二进制字节流，因此可以由普通 UART 传输。

MCU 端可以继续使用：

```text
USART1
115200 baud
8 data bits
no parity
1 stop bit
no flow control
DMA RX/TX
```

视觉主机的物理 UART 端也必须显式设置为同样的 `115200/8N1`。如果视觉端仍使用 USB CDC，则“波特率”只是串口 API 参数，通常不决定 USB 线上实际速率；但改成物理 UART 后必须真正匹配。

### 3.2 必须修正的接收模型

当前 BSP 使用：

```c
HAL_UARTEx_ReceiveToIdle_DMA(...)
```

该 HAL 接口会在两种情况下触发回调：

- DMA 收满配置长度；
- UART 检测到 IDLE。

因此一次回调可能只有半帧。新版协议的正确做法不是直接把 DMA 缓冲区强转成结构体，而是：

```text
DMA 回调收到 Size 字节
    -> 追加到协议接收缓存
    -> 滑动寻找 0x53 0x50
    -> 按方向等待 43 或 29 字节完整帧
    -> CRC 正确才提交结构体
    -> CRC 错误则丢 1 字节并继续找帧头
```

接收缓存至少建议 128 字节，最好保留 256 字节。必须保证：

- 不因一次 IDLE 提前回调而清掉半帧；
- 不把 `Size < 完整帧长` 的数据直接做整帧 CRC；
- 支持一回调包含半帧、整帧或多帧；
- 支持帧头跨越两次 DMA 回调；
- CRC 错误后可以重新同步。

这部分属于 DMA 使用方式的适配，不是把 USART 改成 USB CDC。

## 4. 建议的协议结构体

建议 MCU 侧使用显式定长、1 字节对齐的结构体，并在编译期确认大小：

```c
#pragma pack(push, 1)
typedef struct
{
    uint8_t head[2];
    uint8_t mode;
    float q[4];
    float yaw;
    float yaw_vel;
    float pitch;
    float pitch_vel;
    float bullet_speed;
    uint16_t bullet_count;
    uint16_t crc16;
} GimbalToVision_s;

typedef struct
{
    uint8_t head[2];
    uint8_t mode;
    float yaw;
    float yaw_vel;
    float yaw_acc;
    float pitch;
    float pitch_vel;
    float pitch_acc;
    uint16_t crc16;
} VisionToGimbal_s;
#pragma pack(pop)

_Static_assert(sizeof(GimbalToVision_s) == 43, "GimbalToVision size mismatch");
_Static_assert(sizeof(VisionToGimbal_s) == 29, "VisionToGimbal size mismatch");
```

这里的结构体只是协议线格式。不要把现有 `Gimbal_Ctrl_Cmd_s`、`Gimbal_Upload_Data_s` 或 `Command` 直接当成串口帧。

## 5. MCU 到视觉的 43 字节帧

当前 `VisionSetAltitude()` 只维护 roll/pitch/yaw，`VisionSetFlag()` 只维护颜色等旧协议字段。迁移后应改为维护新版上行帧：

| 新版字段 | MCU 数据来源建议 |
|---|---|
| `head[2]` | 固定 `0x53 0x50` |
| `mode` | 当前云台工作模式，例如空闲、自瞄、小符、大符 |
| `q[4]` | IMU 当前四元数；当前 `attitude_t` 没有直接暴露四元数，需要从 INS 模块提供 |
| `yaw` | `gimbal_fetch_data.gimbal_imu_data.Yaw` |
| `yaw_vel` | 当前结构体没有稳定暴露的 yaw 角速度字段，需要从 IMU gyro 或云台反馈补充 |
| `pitch` | 当前 pitch 反馈，需统一正负号和单位 |
| `pitch_vel` | 当前结构体没有稳定暴露的 pitch 角速度字段，需要补充 |
| `bullet_speed` | 优先使用裁判系统 `ShootData.bullet_speed`，而不是当前 `Bullet_Speed_e` 枚举 |
| `bullet_count` | 当前工程没有现成的累计发弹计数，需要在发射模块增加计数来源 |
| `crc16` | 对前 41 字节计算 |

这里有三个不能直接假设已经具备的数据：四元数、云台角速度、累计发弹数。若视觉算法暂时不依赖这些字段，可以先定义稳定的占位策略，但必须在报告和代码中明确。

## 6. 视觉到 MCU 的 29 字节帧

新版下行帧是控制命令，不再包含目标坐标：

| 字段 | 含义 | MCU 使用位置建议 |
|---|---|---|
| `mode=0` | 视觉不控制、不发射 | 退出视觉控制，关闭视觉触发的开火 |
| `mode=1` | 视觉控制云台、不发射 | 进入视觉云台模式，关闭视觉触发开火 |
| `mode=2` | 视觉控制云台、同时开火 | 进入视觉云台模式，产生受保护的发射请求 |
| `yaw` | 目标 yaw | 直接作为 yaw 目标或误差，必须先确认协议定义 |
| `yaw_vel` | 目标 yaw 速度 | 作为云台速度前馈或滤波输入 |
| `yaw_acc` | 目标 yaw 加速度 | 可选，用于加速度前馈；第一版可只记录不用 |
| `pitch` | 目标 pitch | 直接作为 pitch 目标或误差，必须先确认协议定义 |
| `pitch_vel` | 目标 pitch 速度 | 作为 pitch 速度前馈或滤波输入 |
| `pitch_acc` | 目标 pitch 加速度 | 可选，用于加速度前馈；第一版可只记录不用 |

### 6.1 必须先确认的单位和坐标语义

新版文档只明确字段是角度/角速度/角加速度，但没有完全明确以下内容：

- `yaw`、`pitch` 是弧度还是角度；
- 是相对当前云台的误差，还是世界坐标中的绝对目标角；
- 正方向是否与当前 `Gimbal_Ctrl_Cmd_s` 相同；
- `yaw_vel/pitch_vel` 是目标自身速度，还是云台指令速度；
- `mode=2` 的开火是否允许直接触发，还是只产生“允许开火”状态。

在这些问题确认前，不能直接把新版字段替换进控制函数，否则可能出现单位放大、方向反转或云台自转。

## 7. `VisionAutoAimSet()` 的主要控制改动

当前函数是“坐标型视觉输入”逻辑：

```text
Vision_Recv_s.tracking
    -> x/y/z
    -> atan2(y, x) 得到 yaw
    -> atan2(z, distance) 得到 pitch
    -> α-β 滤波和限步
    -> gimbal_cmd_send.yaw/pitch
```

新版是“角度命令型视觉输入”，建议改成：

```text
VisionToGimbal.mode
    -> 判断是否由视觉接管
    -> 读取 yaw/pitch
    -> 单位和符号转换
    -> 角度环绕/限幅
    -> 速度、加速度前馈（第一版可关闭）
    -> gimbal_cmd_send.yaw/pitch
```

### 7.1 模式判断

当前函数使用：

```c
if (snapshot_ok && vision_frame.tracking && VisionIsOnline())
```

迁移后应改为等价的新版判断：

```text
mode == 1 或 mode == 2：视觉控制有效
mode == 0：退出视觉控制，进入扫描或遥控回退
```

不要再依赖不存在的 `tracking` 位。

### 7.2 yaw/pitch 计算方式

当前这些代码不再适用：

```c
target_yaw_abs = atan2f(target_y, target_x) * RAD_TO_DEG;
dist_xy = sqrtf(x * x + y * y);
vis_pitch = atan2f(z, dist_xy) * RAD_TO_DEG;
```

新版中应直接读取：

```text
target_yaw   = rx.yaw
target_pitch = rx.pitch
```

如果新版字段是相对角度：

```text
目标命令 = 当前 IMU 角度 + 视觉误差
```

如果新版字段是绝对角度：

```text
目标命令 = 视觉给出的绝对目标角度
```

两者只能选一个，必须根据视觉端实现确认。

### 7.3 速度和加速度

第一阶段建议只接入角度字段，保留当前 α-β 滤波和限步逻辑；将 `yaw_vel/pitch_vel` 保存到接收结构体，用于观测但不立即叠加。

确认单位和效果后，再选择：

- 将 `yaw_vel/pitch_vel` 作为 `gimbal_cmd_send.yaw_speed_feedforward` 或等价速度前馈；
- 将 `yaw_acc/pitch_acc` 作为加速度前馈；
- 或使用新版速度字段替代 MCU 自己估计的 `yaw_velocity/pitch_velocity`。

不建议第一版同时保留 MCU α-β 速度估计、视觉速度前馈和视觉加速度前馈，否则容易重复补偿。

### 7.4 离线和回退

新版仍应保留当前安全行为：

- 超时未收到 CRC 正确帧，判定视觉离线；
- 视觉离线时清零接收数据并重启 USART DMA；
- 退出视觉控制时 yaw 保持当前方向；
- pitch 扫描仍受机械限位约束；
- 不因坏帧或非法 mode 直接驱动云台。

## 8. 开火控制改动

新版 `mode=2` 表示“视觉控制云台，同时开火”。当前工程的发射控制不是一个简单 bool，而是：

```text
shoot_mode
friction_mode
load_mode
lid_mode
bullet_speed
shoot_rate
```

因此不能只把 `mode=2` 直接映射成一个 `shoot=true`。建议分层处理：

1. `mode=0`：不产生视觉开火请求；
2. `mode=1`：视觉接管云台，不产生视觉开火请求；
3. `mode=2`：产生视觉开火请求；
4. 由安全状态、摩擦轮状态、弹舱盖状态、热量和弹速限制共同决定最终 `shoot_cmd_send`。

当前 `Shoot_Upload_Data_s` 为空结构体，尚无现成累计发弹反馈；新版上行 `bullet_count` 需要额外设计，不应直接从空反馈结构体读取。

## 9. 推荐迁移步骤

### 阶段一：只替换协议收发

- 新增 43 字节和 29 字节协议结构体；
- 保留 USART1、115200、DMA；
- 增加接收缓存和滑动重同步状态机；
- 统计完整帧、CRC 错误、帧头错误、非法 mode；
- 暂不改变 `VisionAutoAimSet()` 的控制行为；
- 用固定测试帧确认 MCU 能稳定收发。

### 阶段二：替换控制输入

- 确认新版角度单位、绝对/相对语义和正方向；
- 把 `VisionAutoAimSet()` 的 yaw/pitch 输入切换到新版字段；
- 先关闭速度和加速度前馈，只验证位置控制；
- 再单独加入速度前馈；
- 最后再评估加速度前馈和开火模式。

### 阶段三：接入上行状态

- 从 INS 提供四元数；
- 明确 yaw/pitch 角速度来源；
- 从裁判系统获取实际弹速；
- 在发射模块维护累计发弹数；
- 完成 43 字节上行帧的 CRC 和发送验证。

## 10. 验证标准

在真正接入云台控制前，建议满足以下条件：

- 连续接收 100 Hz、29 字节帧时，`valid_frame_count` 持续增加；
- 人为拆分一帧到多个 DMA IDLE 回调，仍能重组成功；
- 插入错误字节或错误 CRC 后，下一帧可以自动恢复；
- 视觉下行 `mode=0/1/2` 的计数和行为符合定义；
- MCU 上行 43 字节帧在视觉端 CRC 全部通过；
- 明确记录角度单位和方向后，再打开 yaw/pitch 控制；
- 视觉离线、非法 mode、CRC 错误时不会触发开火或异常转动。

## 11. 最终可行性判断

**可行。** 新版 SP 协议可以在原 USART1、115200、DMA 通信方式上实现。需要重写的是协议封装和接收重组，不是通信介质。

控制层不能只修改结构体名称：`VisionAutoAimSet()` 当前依赖 `tracking + x/y/z` 的坐标解算，而新版提供的是 `mode + yaw/pitch + 速度/加速度`。因此应将其改造成“模式判断、单位转换、直接角度目标、可选前馈、离线回退”的控制流程。

在确认新版 yaw/pitch 的单位及绝对/相对定义之前，不建议直接把新版帧接入电机控制。报告只描述可行方案，没有修改 C/C++ 源码，也没有提交代码。
