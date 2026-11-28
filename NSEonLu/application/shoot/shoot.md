# Shoot 当前代码说明（2026-10-25）

核查版本：`d071c55`。以 `shoot.c`、`robot_cmd.c`、`robot.c` 和 DJI 驱动实现为准。

当前工作区已启用发射任务，摩擦轮default目标为10000 deg/s（约1667 rpm）。拨盘使用ID 3，C610硬件编号须同步设为3。C610/C620共用编号规则，拨盘若与右摩擦轮都设为CAN1 ID 2，就会重复注册0x202并停在初始化。CAN冲突日志现打印实际ID及总线，原日志的大数是误打印的字段地址。

## 当前是否执行发射

`RobotInit()` 调用 `ShootInit()`，注册三个电机及 `shoot_cmd` / `shoot_feed` 话题；`RobotTask()` 中的 `ShootTask()` 当前已启用，约每5 ms更新发射模式和参考值。`DJIMotorInit()` 默认使能电机，底层MotorControlTask计算控制输出并发送CAN帧；即使只注释ShootTask，电机初始化注册仍会发生，不能以此消除ID注册冲突。

## 电机和 CAN ID

全部使用 CAN1。配置的 `tx_id` 是电调逻辑编号，不是直接发送的 CAN 帧 ID。

| 部件 | 型号 | 电调编号 | 反馈帧 | 控制帧及字节 | 软件方向 |
| --- | --- | --- | --- | --- | --- |
| 左摩擦轮 | M3508 / C620 | 1 | 0x201 | 0x200，0～1 | NORMAL |
| 右摩擦轮 | M3508 / C620 | 2 | 0x202 | 0x200，2～3 | REVERSE |
| 拨盘 | M2006 / C610 | 3 | 0x203 | 0x200，4～5 | NORMAL |

每路命令是大端 int16，三个电机共享一帧8字节报文。摩擦轮和拨盘初始化为速度环串电流环，反馈速度为电机转子 deg/s。右轮的软件反向施加在参考值上，实际机械方向仍应按安装验证。

云台 yaw/pitch 同在 CAN1，GM6020 编号分别为1/2，反馈0x205/0x206，控制帧0x1FF；和发射的编号1/2不构成当前报文ID冲突。

## 发射命令

`Shoot_Ctrl_Cmd_s` 经内部 `shoot_cmd` 话题传递，包含总使能、拨盘模式、摩擦轮模式、弹舱模式、弹速及连发射频。

| 字段/值 | ShootTask 中的行为 |
| --- | --- |
| SHOOT_OFF=0 | 三电机Stop，驱动最终把对应CAN命令置零 |
| SHOOT_ON=1 | 三电机Enable，继续按各自模式计算 |
| LOAD_STOP=0 | 拨盘切速度外环，参考0 |
| LOAD_REVERSE=1 | 只切速度外环，未设置反转参考，会保留旧参考 |
| LOAD_1_BULLET=2 | 设角度外环，参考为当前转子累计角+36° |
| LOAD_3_BULLET=3 | 设角度外环，参考为当前转子累计角+108° |
| LOAD_BURSTFIRE=4 | 速度参考=shoot_rate×360×36/8；8发/s时为12960 deg/s，即转子2160 rpm |
| FRICTION_OFF=0 | 两摩擦轮速度参考为0，属于闭环制动，不是总急停 |
| FRICTION_ON=1 | bullet_speed=15/18/30时参考均为0；其他值（包括默认0）走10000 deg/s，约1667 rpm |
| LID_OPEN=0 / LID_CLOSE=1 | 只有空分支，未初始化或控制舵机 |

## 操作入口

- **左开关下：遥控。** 拨轮 `dial < -100` 开摩擦轮；`dial < -500` 设连发；射频赋值为8发/s。不是每秒1发，原注释已过时。
- **左开关中：视觉。** 先等待归中。视觉模式启用且归中完成后，摩擦轮持续预转，包括 `mode=1` 跟踪、无目标和控制帧超时；拨盘仍保持停止。有效且未超时的新视觉帧 `mode=2` 才请求8发/s连发，拨盘动作仍需独立开火授权和热量预算。控制帧时效为50 ms。
- **左开关上：键鼠。** E循环停止/单发/三发/连发；F切摩擦轮；Z循环弹速15/18/30；R切弹舱。当前没有用鼠标左键触发射击，鼠标按键字段没有进入发射判断。键鼠入口也不设置shoot_rate，可能继承此前的值。
- **急停。** `dial > 300` 或已有ROBOT_STOP时，将云台/底盘置零力矩，发射OFF、摩擦轮OFF、拨盘STOP。右开关上位可解除锁存；仍满足急停条件时，云台/底盘当周期仍被置零力矩。
- **未归中。** CMD每周期强制发射OFF、摩擦轮OFF、拨盘STOP、射频0，并停止底盘。遥控入口本身没有恢复SHOOT_ON的赋值；右开关上位才会通过EmergencyHandler写入SHOOT_ON，视觉入口也会写入。因此不能只看拨轮模式判断发射总使能。

状态：视觉模式摩擦轮持续预转已实现，已完成 `scripts/build.ps1 -Project gimbal` 编译，以及视觉、云台和发射任务离线回归（`python NSEonLu/AI/tests/test_vision_auto_aim.py`、`python scripts/test_gimbal.py`、`python tests/board_link/test_shoot.py`）。完整 `python scripts/test_board_link.py` 仍在未改动的下板云台回归 `tests/board_link/test_lower_yaw_return.py` 失败；尚未进行实机验证。

## 尚未完成的实现

1. **单发/三发的位置环没有真正接入。** loader的close_loop_type只有CURRENT_LOOP | SPEED_LOOP。DJIMotorOuterLoop仅改outer_loop_type，不会增加ANGLE_LOOP标志，DJI驱动会跳过角度PID，把角度目标当速度参考传给内环。
2. **单发/三发无去重。** 150/300 ms的休眠判断被注释，持续停在对应模式时每约5 ms又用当前角度重设一次目标。
3. **拨盘几何参数不统一。** NUM_PER_CIRCLE=10、ONE_BULLET_DELTA_ANGLE=36°描述输出盘，但连发公式写死`/8`；单发也未乘36:1减速比。若实物是10槽，单发转子应转1296°，8发/s的转子参考应为10368 deg/s。必须按实物确认后统一修改。
4. **摩擦轮弹速表尚未标定。** 常用弹速15/18/30的参考都是零；未配置弹速反而进入约1667 rpm默认分支。
5. **没有摩擦轮到速联锁、热量限制或卡弹恢复。** rest_heat未用于控制，LOAD_REVERSE没有反转实现，弹舱和反馈仍为空壳。

尚未进行实机弹速标定。
