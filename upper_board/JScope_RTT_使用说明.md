# SEGGER J-Scope RTT 使用说明（STM32F407）

> **2026-11-14 当前实现：默认11路＋微秒时间戳，共48字节，8KiB缓冲，电机任务约1kHz。**
> 通道名为 `JScope_t4f4f4f4f4f4f4f4f4f4f4f4`。完整通道表、前馈单位、四路兼容模式及重新建采样会话步骤见[云台前馈与SP视觉联调说明](../ai_md/云台前馈与SP视觉联调_2026-11-14.md)。
>
> 下文保留为此前四路实现的历史说明与接口示例。扩展模式的`JScopeSend4()`会将后七列补零，发送完整48字节，不会混入20字节帧；不得把补零列当作电机实测值。

## 拨盘电机采样（当前上板默认配置）

当前 `NSEonLu/application/gimbal/gimbal.h` 的 `GIMBAL_JSCOPE_AXIS` 默认选择 `GIMBAL_JSCOPE_LOADER`。`GimbalInit()` 先清空回调，`ShootInit()` 创建拨盘电机后注册拨盘采样函数，因此 MotorControlTask 每个控制周期只发送拨盘这一组数据。该采样只读取控制结果，不改变拨盘启停、热量、归中或遥控条件。

J-Scope 使用 RTT Up 1 和通道名 `JScope_t4f4f4f4f4f4f4f4f4f4f4f4`，每帧 48 字节，字段顺序如下：

| 通道 | 内容 | 单位或取值 |
| --- | --- | --- |
| 0 | 拨盘速度目标 | deg/s |
| 1 | 拨盘速度反馈 | deg/s |
| 2 | 拨盘位置反馈 | deg，多圈累计角 |
| 3 | 速度 PID 输出 | 电机命令码 |
| 4 | 限幅前最终输出 | 电机命令码 |
| 5 | 限幅后 CAN 命令 | 电机命令码 |
| 6 | 电机实际电流反馈 | 电调原始值 |
| 7 | `load_mode` | 0停止，1单发，2三发，3连发 |
| 8 | `shoot_mode` | 0关闭，1开启 |
| 9 | `fire_authorized` | 0/1 |
| 10 | `shoot_rate` | 发/s |

通道 0、1、3、4、5 来自拨盘电机本周期 trace。拨盘处于 `MOTOR_STOP` 时，驱动会将 PID 相关通道置为 NaN、输出通道置零，这可直接区分“没有目标”与“电机被硬停”。RTT 文本通道同时查看 `[LOAD_STOP]`、`[SHOOT_BLOCK]`、`[LOAD_CMD]`，这些日志提供停止原因位、遥控输入、链路状态、授权、反馈在线状态、令牌和任务健康数据。

### 采样操作

1. 重新编译并下载上板固件，确认启动日志已经执行 `RobotInit() -> BSPInit() -> BSPJScopeInit()`。
2. 关闭占用同一 J-Link 的 RTT Viewer、Ozone 或其他 RTT 客户端，在 J-Scope 中选择 RTT Sampling。
3. 选择 RTT Up 1 的完整通道名，建立 11 个浮点数据列，并按上表重命名。
4. 复现拨盘停止时，保存 J-Scope 波形和 RTT 文本日志。先看通道 7 至 9 是否变化，再看通道 0、1、4、5 的目标、反馈和最终命令关系。

`GIMBAL_JSCOPE_AXIS` 被显式设置为 `GIMBAL_JSCOPE_PITCH` 或 `GIMBAL_JSCOPE_YAW` 时，仍保留对应云台采样。切回拨盘前需要重新编译下载，不能在同一运行实例中混用云台和拨盘的通道解释。

当前状态：拨盘 11 路采样与 RTT 通道配置已实现，上板 `gimbal` 工程已编译通过，离线帧格式和初始化回归已通过；尚未烧录或实机验证。

## 1. 当前报错的原因

弹窗中的：

```text
Failed to start RTT Sampling.
No RTT Up-Channel named "JScope_%Format%" found
```

表示 J-Scope 已经尝试使用 RTT 采样，但目标程序的 RTT 控制块里没有名称匹配的二进制 Up-Channel。

本工程原来只有 RTT 0 号通道 `Terminal`，它用于 `LOGINFO()` 等文本日志，不能直接当作 J-Scope 的二进制采样通道。`%Format%` 也不能原样写进 MCU 代码；必须替换为真实的数据格式。

工程现在增加了 1 号 RTT Up-Channel：

```text
JScope_t4f4f4f4f4
```

其一帧数据为：

```text
uint32_t timestamp_us
float signal0
float signal1
float signal2
float signal3
```

即 `t4 + f4 + f4 + f4 + f4`，每帧共 20 字节。

## 2. 工程中的代码

初始化已放入：

```c
void BSPInit(void)
{
    DWT_Init(168);
    BSPLogInit();
    BSPJScopeInit();
}
```

需要观察曲线时，在一个固定周期任务中调用：

```c
#include "bsp_jscope.h"

void YourControlTask(void)
{
    float target = 10.0f;
    float feedback = 9.5f;
    float error = target - feedback;
    float output = 123.0f;

    JScopeSend4(target, feedback, error, output);
}
```

推荐只在一个任务中调用，例如工程的 200 Hz `RobotTask()` 或 1 kHz 电机任务。不要在多个任务和中断中随意重复发送，否则样本顺序和采样周期不容易解释。

`JScopeSend4()` 使用 `SEGGER_RTT_MODE_NO_BLOCK_SKIP`：上位机没来得及读取时会丢弃这一帧，但不会阻塞控制循环。其返回值正常为 20；返回 0 表示该帧没有写入。

## 3. J-Scope 软件配置

本机可使用：

```text
C:\Program Files\SEGGER\JLink_V958\JScope.exe
```

建议步骤：

1. 先重新编译、下载并让 MCU 正常运行。
2. 打开 J-Scope，新建工程。
3. Device 选择 `STM32F407IG`，接口选择 `SWD`。
4. 数据源/采样方式选择 `RTT Sampling`（不是 HSS，也不是 RTT Plus）。
5. 普通 RTT Sampling 会自动寻找名称以 `JScope_` 开头且带真实格式的 Up-Channel。本工程提供的是：

   ```text
   JScope_t4f4f4f4f4
   ```

   如果当前界面或旧工程文件提供了通道名输入框，应填上面的完整名称；不要把 `%Format%` 当成通道名的一部分，也不要选择 0 号 `Terminal` 通道。
6. 普通 RTT Sampling 的数据布局由 MCU 端通道名决定，因此不需要 ELF 文件，也不会在 PC 端选择任意变量。只有 HSS 或 RTT Plus 才需要通过 ELF 选择符号。
7. 创建工程后启动采样。J-Scope 会按顺序生成四个未知名称的数据列，可在界面中将它们重命名为 `target`、`feedback`、`error`、`output`。

如果 J-Scope 仍然找不到通道，先确认程序已经运行过 `RobotInit() -> BSPInit() -> BSPJScopeInit()`，再停止并重新开始 RTT Sampling。

## 4. 与 RTT 文本日志的关系

两个功能可以同时存在：

- RTT Up 0：`Terminal`，供 `LOGINFO()`、RTT Viewer 使用。
- RTT Up 1：`JScope_t4f4f4f4f4`，供 J-Scope 二进制曲线使用。

但同一个 J-Link 被多个上位机程序占用时可能连接失败。遇到连接问题时，先关闭旧版 RTT Viewer、JLinkRTTClient、Ozone 或其他调试会话，再单独启动 J-Scope。

## 5. 修改采样变量数量或类型

J-Scope 的通道名称必须与发送的二进制结构逐字节对应：

- `t4`：4 字节时间戳，单位微秒。
- `f4`：4 字节 `float`。
- `i4`：4 字节有符号整数。
- `u4`：4 字节无符号整数。
- `i2` / `u2`：2 字节整数。
- `i1` / `u1`：1 字节整数。

例如要发送时间戳、两个浮点数和一个 `int32_t`：

```text
JScope_t4f4f4i4
```

对应结构体也必须按同样顺序和大小定义。修改格式后应使用 `_Static_assert(sizeof(frame) == 期望字节数, ...)` 检查编译器是否插入了填充字节。

## 6. 在 `GimbalTask()` 中观察云台电机数据

如果希望观察的数据属于云台控制器或电机实例，例如角度环、速度环、电流、编码器和 PID 输出，更适合在：

```text
application/gimbal/gimbal.c
```

的 `GimbalTask()` 中调用 `JScopeSend4()`。

这里所说的“打印”不是输出可读文本，而是把 4 路 `float` 二进制样本发送给 J-Scope，并显示为实时曲线。`GimbalTask()` 由当前约 5 ms 周期的 `RobotTask()` 调用，因此每周期发送一次时，采样率约为 200 Hz。

### 6.1 需要包含的头文件

以后实际修改代码时，可在 `gimbal.c` 的头文件区域加入：

```c
#include "bsp_jscope.h"
```

然后在 `GimbalTask()` 的末尾、`PubPushMessage()` 附近调用一次 `JScopeSend4()`。只需要选择下面一组示例，不要把所有示例同时加入。

### 6.2 推荐：同时观察 yaw 和 pitch 的目标值与反馈值

这是调试角度环时最常用的一组数据：

```c
/*
 * signal0: yaw 目标角度，单位 deg
 * signal1: yaw IMU 多圈反馈角度，单位 deg
 * signal2: pitch 目标角度，单位 deg
 * signal3: pitch 控制器实际使用的反馈角度，单位 deg
 */
JScopeSend4(gimbal_cmd_recv.yaw,
            gimba_IMU_data->YawTotalAngle,
            gimbal_cmd_recv.pitch,
            pitch_angle_feed);
```

建议放置位置：完成 `switch (gimbal_cmd_recv.gimbal_mode)` 后、发布云台反馈消息之前，例如：

```c
void GimbalTask()
{
    /* 获取命令、更新反馈、设置电机参考值等原有代码 */

    switch (gimbal_cmd_recv.gimbal_mode)
    {
        /* 原有各模式代码 */
    }

    JScopeSend4(gimbal_cmd_recv.yaw,
                gimba_IMU_data->YawTotalAngle,
                gimbal_cmd_recv.pitch,
                pitch_angle_feed);

    gimbal_feedback_data.gimbal_imu_data = *gimba_IMU_data;
    gimbal_feedback_data.yaw_motor_single_round_angle =
        yaw_motor->measure.angle_single_round;
    PubPushMessage(gimbal_pub, (void *)&gimbal_feedback_data);
}
```

这里 pitch 反馈推荐使用 `pitch_angle_feed`，而不是直接使用 `gimba_IMU_data->Roll`。原因是当前 pitch 电机角度环实际绑定的是：

```c
.other_angle_feedback_ptr = &pitch_angle_feed
```

并且每周期执行：

```c
pitch_angle_feed = gimba_IMU_data->Roll * GYRO2GIMBAL_DIR_PITCH;
```

因此 `pitch_angle_feed` 才是进入电机 PID 的实际反馈方向。若目标值和反馈值的方向明显相反，应优先检查 `GYRO2GIMBAL_DIR_PITCH`、目标角度的正方向定义以及电机反转配置，而不是仅为了让曲线重合就在 J-Scope 发送处临时取反。

### 6.3 观察单个电机的角度环和速度环

调试 yaw 串级 PID 时，可观察：

```c
/*
 * signal0: yaw 角度目标
 * signal1: yaw 角度反馈
 * signal2: 角度环输出，也就是速度环目标
 * signal3: yaw 实际角速度反馈
 */
JScopeSend4(gimbal_cmd_recv.yaw,
            gimba_IMU_data->YawTotalAngle,
            yaw_motor->motor_controller.angle_PID.Output,
            gimba_IMU_data->Gyro[2]);
```

调试 pitch 串级 PID 时，可观察：

```c
/*
 * signal0: pitch 角度目标
 * signal1: pitch 角度反馈
 * signal2: 角度环输出，也就是速度环目标
 * signal3: pitch 实际角速度反馈
 */
JScopeSend4(gimbal_cmd_recv.pitch,
            pitch_angle_feed,
            pitch_motor->motor_controller.angle_PID.Output,
            pitch_speed_feed);
```

`angle_PID.Output`、`speed_PID.Ref`、`speed_PID.Output` 等字段是在电机控制任务执行 `DJIMotorControl()` 时更新的。在 `GimbalTask()` 中读取它们得到的是最近一次电机控制计算结果，适合用于观察曲线，但不要在这里修改这些 PID 运行状态字段。

如果希望直接比较速度环目标与速度反馈，也可以使用：

```c
JScopeSend4(yaw_motor->motor_controller.speed_PID.Ref,
            yaw_motor->motor_controller.speed_PID.Measure,
            pitch_motor->motor_controller.speed_PID.Ref,
            pitch_motor->motor_controller.speed_PID.Measure);
```

四路曲线依次为 yaw 速度目标、yaw 速度反馈、pitch 速度目标和 pitch 速度反馈。

### 6.4 观察电机电流和最终控制输出

调试输出限幅、堵转、重力补偿或电机响应时，可以使用：

```c
/*
 * signal0: yaw 电机反馈电流
 * signal1: yaw 速度 PID 输出
 * signal2: pitch 电机反馈电流
 * signal3: pitch 速度 PID 输出 + 重力补偿前馈
 */
JScopeSend4((float)yaw_motor->measure.real_current,
            yaw_motor->motor_controller.speed_PID.Output,
            (float)pitch_motor->measure.real_current,
            pitch_motor->motor_controller.speed_PID.Output + pitch_gravity_comp);
```

注意：

- `measure.real_current` 是电机 CAN 反馈中的原始电流数值，不能在没有换算系数的情况下直接当成安培。
- 当前 yaw 没有电流环，其速度 PID 输出可视为主要电流控制量。
- 当前 pitch 使用 `CURRENT_FEEDFORWARD`，所以重力补偿 `pitch_gravity_comp` 会在速度 PID 输出之后叠加。
- 发送用于观察即可，不要为了画图修改 PID 输出。

### 6.5 观察电机编码器/CAN反馈

如果想确认电机反馈报文、编码器零位、总圈数或机械安装方向，可以发送单个电机的四项测量数据。例如 yaw：

```c
JScopeSend4(yaw_motor->measure.angle_single_round,
            yaw_motor->measure.total_angle,
            yaw_motor->measure.speed_aps,
            (float)yaw_motor->measure.real_current);
```

对应关系为：

1. 编码器单圈角度，单位 deg。
2. 编码器累计角度，单位 deg。
3. 电机反馈角速度，单位 deg/s。
4. 电机反馈原始电流值。

pitch 电机同理，只需把 `yaw_motor` 替换成 `pitch_motor`。

需要注意，当前云台角度环和速度环配置为 `OTHER_FEED`，实际闭环反馈来自 IMU，而不是 `measure.total_angle` 和 `measure.speed_aps`。因此编码器数据主要用于检查 CAN 反馈、机械运动方向和相对位置，不能直接代表 PID 当前使用的反馈值。

### 6.6 避免两个任务同时向同一 J-Scope 通道发送

当前工程已经在：

```text
application/cmd/robot_cmd.c
```

的 `RobotCMDTask()` 末尾调用了一次 `JScopeSend4()`。如果以后决定改为在 `GimbalTask()` 中发送，应该删除或注释 `RobotCMDTask()` 中原来的调用，只保留一个发送位置。

不要让 `RobotCMDTask()` 和 `GimbalTask()` 同时向 `JScope_t4f4f4f4f4` 发送不同含义的数据。虽然两者都在约 200 Hz 的 `RobotTask()` 中依次执行，但 J-Scope 会把所有帧当成同一种四通道数据，最终会出现：

- 实际采样率接近 400 Hz；
- 相邻帧的变量含义交替变化；
- 曲线跳变且无法正确解释；
- 调参时容易得到错误结论。

推荐原则是：一次调试只选择一组四路信号，并只在一个固定周期任务中调用 `JScopeSend4()`。

### 6.7 建议的调试顺序

云台调参时可按以下顺序更换四路数据：

1. **角度跟随**：yaw/pitch 的目标值与实际反馈值。
2. **串级环检查**：角度目标、角度反馈、角度环输出、速度反馈。
3. **速度环检查**：速度目标、速度反馈、速度 PID 输出、实际电流。
4. **输出与机械检查**：PID 输出、重力补偿、实际电流、编码器角度。

每次更换变量后，重新编译并下载程序，然后在 J-Scope 中根据当前代码重新命名四条曲线。RTT 通道格式没有变化，仍然是：

```text
JScope_t4f4f4f4f4
```
