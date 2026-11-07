# LK MF9025V2 YAW实时控制说明

本文档对应当前工程：

`D:\desktop\NSE team\NSE-AI-Roboat\NSE-AI-Roboat`

目标是把原来DJI GM6020的YAW轴替换为LK MF9025V2，并让遥控器控制满足：

- 打杆立即旋转
- 回中立即停止
- 反打立即反转
- 回中后使用IMU角度环保持当前位置
- 不使用LK广播控制帧，避免影响同一CAN总线上的DJI电机
- 已安装滑环，软件角度限位默认关闭，允许连续360度和多圈旋转

## 1. 修改过的核心文件

### application/robot_def.h

`Gimbal_Ctrl_Cmd_s`新增：

```c
float yaw_speed_cmd;
```

这个字段专门给LK YAW使用，表示遥控器或鼠标的实时输入量。它不再表示目标角度，也不会累计。

### application/cmd/robot_cmd.c

原DJI逻辑是：

```c
gimbal_cmd_send.yaw += 0.005f * rocker_l_;
```

这会把摇杆输入累计成目标角。电机如果没追上目标，摇杆回中后它仍然会继续追之前累计的角度，所以会出现“回中还不停”“到某个角度以后控制怪”的现象。

当前LK逻辑改为：

```c
gimbal_cmd_send.yaw_speed_cmd = (float)rc_data[TEMP].rc.rocker_l_;
```

也就是直接把左摇杆水平通道原始值传给云台任务。没有修改`rc_data`，死区和速度限幅都在电机控制侧完成。

在导航、空闲、急停等模式中，`yaw_speed_cmd`都会被清零，防止沿用上一帧命令。

### application/gimbal/gimbal.c

当前LK YAW控制链路是：

```text
遥控器左摇杆水平值
    -> gimbal_cmd_send.yaw_speed_cmd
    -> gimbal_cmd_recv.yaw_speed_cmd
    -> 死区判断
    -> 打杆：LK速度环，反馈使用IMU Gyro[2]
    -> 回中：捕获当前IMU YawTotalAngle
    -> LK角度环保持当前位置
```

这条链路不再从`gimbal_cmd_recv.yaw`的累计角度里反推出速度，因此回中时不会追赶旧目标角。

## 2. 当前关键宏

```c
#define LK_YAW_STARTUP_OUTPUT_LIMIT 400.0f
#define LK_YAW_STARTUP_SPEED_LIMIT_RAD_S 1.75f
#define LK_YAW_ANGLE_LIMIT_ENABLE 0U
#define LK_YAW_STARTUP_ANGLE_LIMIT_DEG 180.0f
#define LK_YAW_REMOTE_INPUT_MAX 660.0f
#define LK_YAW_REMOTE_DEADBAND 30.0f
#define LK_YAW_REMOTE_MAX_SPEED_RAD_S 1.40f
#define LK_YAW_ANGLE_KP 3.0f
#define LK_YAW_SPEED_KP 90.0f
```

含义：

- `LK_YAW_STARTUP_OUTPUT_LIMIT`：速度环最终输出限幅，限制LK转矩/电流指令，越大力越猛。
- `LK_YAW_STARTUP_SPEED_LIMIT_RAD_S`：角度环输出的最大速度目标。
- `LK_YAW_ANGLE_LIMIT_ENABLE`：角度限位开关。当前为`0U`，滑环模式允许多圈旋转。
- `LK_YAW_STARTUP_ANGLE_LIMIT_DEG`：重新打开角度限位时的相对上电角度范围。
- `LK_YAW_REMOTE_INPUT_MAX`：遥控器满杆输入标定，DBUS通常约为660。
- `LK_YAW_REMOTE_DEADBAND`：摇杆回中死区，小于这个值视为0。
- `LK_YAW_REMOTE_MAX_SPEED_RAD_S`：满杆对应的最大YAW速度。想让遥控更快，优先改这个。
- `LK_YAW_ANGLE_KP`：回中保持位置时的角度环比例。
- `LK_YAW_SPEED_KP`：速度环比例，影响打杆时跟随速度目标的力度。

## 3. 现在的遥控逻辑

以左摇杆水平通道为例：

- 摇杆右打：`yaw_speed_cmd`为正或负，取决于遥控器通道方向；LK进入速度环。
- 摇杆回中：`yaw_speed_cmd`进入死区，LK退出速度环，捕获当前`YawTotalAngle`作为保持角。
- 摇杆反打：如果速度目标符号变化，先`LKMotorStop()`清空PID积分，再用新的速度目标输出。
- 右侧拨杆/模式切换进入急停或无控制源时，`yaw_speed_cmd = 0`，LK进入零力或保持状态。

如果实机方向反了，不建议改遥控器通道值，优先在`gimbal.c`中改电机方向：

```c
.motor_reverse_flag = MOTOR_DIRECTION_NORMAL,
```

或在速度映射处统一取反。

## 4. 和DJI电机控制的区别

DJI GM6020原框架通常使用统一的DJI电机任务和分组发送报文，多个电机可通过同一组CAN ID集中发送控制量。云台YAW/PITCH常用角度目标累计控制：

```text
遥控器输入 -> 累计目标角 -> DJI角度环 -> DJI速度环 -> CAN电流/电压输出
```

LK MF9025V2当前使用的是单电机标准帧控制：

```text
物理ID 1 -> 标准帧 0x141
命令 0xA1 -> 单电机转矩/电流控制
反馈 0x141 -> LK反馈解析
```

主要差异：

- DJI更适合多电机分组控制；LK这里使用单ID控制，不使用广播。
- DJI旧代码通过累计角度目标让电机追位置；LK当前遥控改为速度控制，更适合滑环YAW连续旋转。
- DJI电机反馈常用编码器角度；当前LK YAW闭环主要使用板载IMU的`YawTotalAngle`和`Gyro[2]`。
- DJI和LK可以共用CAN总线，但LK不要使用会影响所有LK节点的广播帧；当前代码只发`0x141`，不会广播到总线其他电机。

## 5. 调试时建议监视的变量

在调试器中可以直接观察：

```c
LKMotorInstance *yaw_motor;
float yaw_remote_input;
float yaw_remote_speed_ref;
uint8_t yaw_remote_speed_active;
```

建议重点看：

- `yaw_remote_input`：摇杆原始输入是否实时回零。
- `yaw_remote_speed_ref`：速度目标是否随打杆立即变化。
- `yaw_remote_speed_active`：打杆时为1，回中后应变为0。
- `yaw_motor->measure`：LK反馈是否在线、角度和速度是否正常。
- `gimba_IMU_data->YawTotalAngle`：回中保持点是否来自当前IMU角度。

## 6. 后续调参顺序

1. 先确认方向：轻打摇杆，看YAW方向是否符合预期。
2. 调`LK_YAW_REMOTE_MAX_SPEED_RAD_S`：决定满杆最大转速。
3. 调`LK_YAW_STARTUP_OUTPUT_LIMIT`：决定电机最大输出力度，先小后大。
4. 调`LK_YAW_SPEED_KP`：决定速度响应快慢。
5. 调`LK_YAW_ANGLE_KP`：决定回中后保持当前位置的硬度。

如果出现回中后轻微漂移，先看`yaw_remote_input`是否在死区内；如果输入已经为0，再微调`LK_YAW_ANGLE_KP`和`LK_YAW_SPEED_KP`。
