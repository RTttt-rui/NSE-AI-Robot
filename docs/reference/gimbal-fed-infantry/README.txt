三连发逻辑提取说明

来源：https://github.com/wbz2006/gimbal-fed-infantry
版本：43bed8c75a1dfe515c8c695e0ecf1af95a64d8d3
提取文件：three_shot_extract.txt，包含原文件路径、行号和固定版本链接。
许可证：LICENSE.upstream.txt，保留上游 MIT 许可与版权声明。

一、核心实现

这套三连发以拨盘累计转角控制供弹，不是三个单发事件，也不检测实际出弹数量。
上游 RobotTask 先执行 RobotCMDTask，再执行 ShootTask。
当前图传分支在 E 键次数 % 4 == 2 时选择三连发；左键按下发送
LOAD_3_BULLET，松开发送 LOAD_STOP。其他档位依次为停止、单发和连续发射。
旧 MouseKeySet 也有三发赋值，但当前 RobotCMDTask 的图传分支调用的是
VideoTransmissionControlSet，不能混淆两个入口。

ShootTask 用静态 last_load_mode 和 loader_target_angle 保持状态：
1. 根据上一轮模式和本轮角度反馈计算 loader_busy：
   上轮模式是单发或三发，且绝对角度误差 > 5 度时为忙。
2. SHOOT_OFF 停用两个摩擦轮和拨盘，并将 last_load_mode 清为 LOAD_STOP。
3. 忙时跳过整个拨盘模式 switch，保持原来的位置目标。
   因而普通 LOAD_STOP、其他拨盘模式在动作中都不会替换原目标。
4. 空闲且当前命令为 LOAD_3_BULLET、last_load_mode 不是 LOAD_3_BULLET 时，
   切换 ANGLE_LOOP，并设置：
   target = loader->measure.total_angle
            + 3 * ONE_BULLET_DELTA_ANGLE * REDUCTION_RATIO_LOADER;
5. 仅在本轮入口计算的 loader_busy 为假且非 SHOOT_OFF 时更新 last_load_mode。
   注意不要在设置目标后重新计算 busy 再替换原来的更新条件，否则首次触发
   可能无法正确记录 LOAD_3_BULLET。
6. 到达容差内后，仍按住左键不会追加新的三发目标；需要空闲时处理过
   LOAD_STOP 或其他模式，之后再次收到 LOAD_3_BULLET 才能重新触发。
   若松开、再按下全过程发生在忙期间，STOP 不会被 last_load_mode 记住，
   这次点击可能被忽略；上游没有待发队列。
7. 完成后若命令仍为三发，继续保持位置环目标；若命令已为 STOP，切到
   SPEED_LOOP 并给零速度。这里只用角度误差判断完成，没有稳定时间或速度判据。

二、单位与依赖

上游单发拨盘输出轴转角为 45 度，减速比为 36，拨盘为八槽。
DJI measure.total_angle 是电机转子累计角度，单位为度，因此：
单发目标增量 = 45 * 36 = 1620 电机轴度；
三发目标增量 = 3 * 45 * 36 = 4860 电机轴度，等于拨盘输出轴 135 度；
完成容差 5 度也是电机轴角，等于输出轴约 0.139 度。
不能将 total_angle 替换为单圈编码器角度，或者对目标做 0 到 360 度取模。

依赖：math.h 的 fabsf、loader_mode_e、Shoot_Ctrl_Cmd_s、shoot_cmd 消息订阅、
三个已初始化的 DJIMotorInstance，以及 DJIMotorOuterLoop、DJIMotorSetRef、
DJIMotorEnable、DJIMotorStop。拨盘闭环配置启用了位置、速度和电流环，
初始外环是速度环，电机方向为 MOTOR_DIRECTION_NORMAL。

三、与当前工程的差异

本次仅提取参考资料，未接入或修改两板固件。
当前 NSEonLu 的有效配置为七槽，单发输出轴转角为 360/7 度；不能直接复制
上游八槽的 45 度。当前有效拨盘实现还使用反向配置与带方向的角度目标，
不能照抄上游正向目标计算。
当前上板逻辑要求撤销开火立即中断，上游则锁存到位置目标完成，行为不同。
当前的授权、开火事件编号、在线检查和故障处理不在本摘录的移植范围内。

上游这个三发分支没有卡弹超时、实际出弹计数或摩擦轮到速判定，
也不检查 friction_mode 后才允许拨盘动作。shoot_rate 只用于连续发射分支，
不会决定三连发的发间隔；三发动作速度由位置、速度和电流闭环共同决定。
上游热控调用只把 LOAD_BURSTFIRE 视为发射请求，三发分支不受该射频调节约束。
ShootTask 中的 SHOOT_OFF 可中断锁存动作，但上游 EmergencyHandler 有两个
独立 if，恢复分支可能在同轮覆盖 SHOOT_OFF，不能据此认定整条急停链已可靠。

四、验证状态

已实现：独立提取九段原始源码，保留固定版本定位和许可证。
已核对：摘录逐段与该版本原文件一致；调用入口、角度单位和状态更新条件已核对。
已编译：本次未编译；只新增参考文本，不涉及固件行为或构建输入变化。
已实机验证：无；未烧录，未驱动实机。
