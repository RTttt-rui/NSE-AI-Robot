# NSE 云台接口参考

仓库内正式说明：`ai_md/云台前馈与SP视觉联调_2026-11-14.md`、`ai_md/云台前馈辨识_motor666_2026-11-14.md`。使用该skill时先定位当前工作区，不依赖作者电脑绝对路径。

固件在`NSEonLu`，`NSE-AI-Roboat`是底盘，不能把两个同名模块互相覆盖。生效入口是`application/cmd/robot_cmd.c`、`application/gimbal/gimbal.c`、`modules/motor/DJImotor/dji_motor.c`；文件后部有默认关闭的历史代码，搜索命中不代表生效。

## 单位与控制

SP USB串口29字节下行：SP(2)、mode(1)、yaw/yaw_vel/yaw_acc/pitch/pitch_vel/pitch_acc(6个float)、CRC16(2)。角度rad、速度rad/s、加速度rad/s²。43字节上行包含wxyz、yaw/速度、pitch/速度、弹速m/s和累计发弹数。

小端紧凑float32；CRC16初值0xffff、反射多项式0x8408、无输出异或，结果小端，覆盖CRC前全部字节。参考上游`sp_vision_25`的串口`io::Gimbal`，不要误接旧`io::CBoard` CAN协议。

接收层保留旧deg运行时接口，进入速度/加速度前馈时恢复rad/s、rad/s²。Yaw左正，目标在归中零点的多圈坐标里夹±60°；Pitch抬枪正而视觉抬枪负。最终电机输出方向与传感器方向是不同变换。

Yaw `ω_loop_ref=ω_trajectory+P_angle(θ_error)`，`u=PID_speed(ω_loop_ref-ω_fb)+Kv*ω_trajectory+Ka*α_trajectory`，最后按方向映射和5000命令码限制。位置环输入deg、输出rad/s，其Kp数值不能直接按单位混用判错。当前GM6020是0x1FF/0x2FF电压命令，没有本板软件电流环；5000不是N·m。

motor_666的同负载联合拟合示例为Kv≈1685.7、Ka≈146.5；这只是2026-11-14本次对象的起点。名义1700/150乘倍率约0.9916/0.9768后得到该值。换负载、换轴或协议后重新确认。

## RTT 11路

CSV通常第一列为Timestamp微秒，此后数据0～10：

| 数据 | 含义 | 单位 |
|---:|---|---|
| 0/1 | 位置Ref/Measure，同周期零位 | deg |
| 2/3 | 速度Ref/Measure，Ref含位置修正 | rad/s |
| 4 | 目标速度前馈 | rad/s |
| 5 | 同帧目标加速度 | rad/s² |
| 6 | 输出侧模型前馈总量 | code |
| 7 | 速度PID输出，方向映射前 | code |
| 8 | 方向映射后、最终钳位前命令 | code |
| 9 | CAN槽位int16命令 | code |
| 10 | 所用视觉帧接收后龄期，无效=-1 | ms |

Pitch的第6路仍是原重力补偿。停机前四路NaN、输出0、龄期-1；NaN不能平滑填补。参数在采集期间保持一致，否则第4/5路不足以重构每种模型项贡献。CAN槽位不证明传输成功或物理输出。

RTT Up1，t4+11f4共48字节，约1kHz，8KiB缓冲，整帧非阻塞丢弃；`jscope_stats`记录丢帧。四路兼容模式只发前四路。不要把1kHz重复记录误当成视觉或电机新反馈率。

## SP规划器

对照版本`bd9f5e798fa3c6dd3b483ae6627796afb41c608d`：规划状态[角度,速度]，控制量加速度，DT=10ms，输出规划中点；加速度字段不是电压/电流。该版本规划器以参考轨迹初始化，实际电机执行误差在下位机闭环修正。

上游max_yaw_acc=50rad/s²示例仅加速度项就可能需要约7300码，超出本车5000。不要据此擅改用户输出限制或增加转速限制；用实际饱和数据判断规划可执行性。上位机high/low_speed_delay_time针对目标预测，不是电机时间常数。串口没有生成时间戳，板端龄期不能用来声称测出了全链路延迟。
