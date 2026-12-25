# Yaw 编码器 2600 归中与 IMU 零位

> 2026-11-16更新：机械零位已由2600改为2700，归中范围2677～2723；文件名及下文保留为历史对照。当前参数、轮扫和验证结果见[轮扫与IMU接管记录](../../../ai_md/2026-11-16_中档编码器轮扫与IMU接管.md)。

## 最终行为

Yaw 电机单圈编码器的 **2600** 定义为云台 **0°**。每次上电，在控制使能且反馈有效后先自动归中，完成后放行自由控制、陀螺仪模式和视觉模式。

- 未归中：忽略正常 yaw 目标和速度前馈，由归中流程接管 yaw；pitch、底盘和发射暂停。
- 已归中：角度误差与速度反馈继续使用 IMU，不持续用编码器修正 IMU 零位。
- 自由与视觉互相切换：沿用同一零位，不执行新的机械归中；新模式仍可以下发新的目标。
- 再次上电：重新执行归中。
- `GIMBAL_ZERO_FORCE` / 原有急停优先：不强制运动。归中未完成时急停，恢复正常使能后重新等待反馈并归中。
- 已取消15秒归中超时停止。未达标时继续归中；电机离线和急停仍停止电机。

## 2026-10-24：归中后遥控无响应的排查与修改

这次检查发现 `gimbal.c` 缺少归中状态更新和 `yaw_homed` 发布，而 `robot_cmd.c` 仍在等待这个标志。`RemoteControlSet()` 虽然算出了摇杆目标，随后 `RobotCMDTask()` 中的未归中分支又把 `gimbal_cmd_send.yaw` 每周期清零。这能直接解释“左拨杆下拨后，发送结构体的 yaw 始终为0”。

本次重新接通归中状态更新和反馈发布，并取消发布前对遥控目标的清零：CMD保留摇杆请求，归中时仅由gimbal应用接管实际电机目标，READY当周期交回正常控制。键鼠在自己的入口抑制归中期间的yaw累加，未归中时视觉仍等待；底盘和发射仍暂停。右开关上位和键鼠入口明确选择闭环模式，避免继承旧 `ZERO_FORCE`。

按用户接受上下约1°的要求，完成判据改为**编码器2577～2623（2600±23格）内连续100 ms**，直接比较整数编码器值，不再用IMU角速度大小限制完成。IMU仍须为有效有限值。达标后冻结零位，后续用IMU闭环自稳。保留容差内的残余误差补偿，2600仍对应数学零位。

本次保留现场实际PID配置：位置环 `5/0/0.05`、`MaxOut=1000`；速度环 `50/0/0`、输出上限5000。归中时位置环临时上限100，完成后恢复初始化时实际配置的1000。当前角度环只填了 `Derivative_LPF_RC=0.01`，其 `Improve` 未含 `PID_DerivativeFilter`，因此角度微分滤波尚未开启；此项不属于本次指令链路修复，未修改。

`gimbal_yaw_home.h` 已合并至 `gimbal.h` 并删除独立头文件，所有引用和测试均已更新；归中状态、几何转换和四元数函数都在 `gimbal.h` 内附有中文注释。

“上电归中”遵循现有控制使能：如果遥控器当前让云台处于零力矩，不会绕过零力矩状态自行运动。自由、陀螺仪或视觉控制启用后，归中流程自动运行。遥控器离线检测仍取决于项目原有逻辑，本次未新增遥控器看门狗。

## 2026-10-31：依据实测撤销错误的安装极性假设

用户确认：目标为0时，手拨到中点左侧电机继续推左，拨到右侧继续推右。现场日志为home=2、ready=1、ecd=3905、fb_yaw=65.361、yaw_out=-5000；说明已经退出机械归中，当前闭环把两侧偏差继续放大。此前基于“反向安装”而配置最终输出REVERSE、编码器映射-1，不能由安装描述直接确定，现依据向外施力的实测表现撤销。

恢复用户确认能归中的bb44372配置：

| 项目 | 当前值 |
| --- | --- |
| motor_reverse_flag（PID前目标反向） | NORMAL |
| feedback_reverse_flag（PID后最终输出反向） | NORMAL |
| GIMBAL_YAW_ENCODER_TO_IMU_DIR | +1 |
| 机械中心 | 2600 |

归中状态机、PID参数及视觉协议不变。SEEK仍以编码器计算IMU零位，READY后冻结零位并使用原始IMU角度/角速度。归中也经过统一驱动极性处理，没有遗漏反向的独立发送分支。遥控左右对应习惯应在负反馈恢复后从输入目标方向核对，不能用翻转最终驱动来调整。

配对反转最终输出与编码器映射，可以让静止起步命令与旧版相同，但运动中的速度负反馈会改变。因此静止归中命令一致不能证明整个闭环正确，也不能证明机械安装方向。实际PID/CAN回归对比中心两侧、现场ecd=3904和编码器跨零位置，检查当前命令与bb44372一致；在+CAN产生+IMU运动的模型中，当前配置抑制速度扰动，已撤销的反向配置则放大扰动。该模型由现场向外施力现象推断，测试不能替代实机方向和稳定性复测。

诊断保持2Hz：启动YAW_CFG应显示center=2600、enc_to_imu=1、ref_rev=0、output_rev=0。MOTOR_REF中的yaw_out为最终输出极性处理之前的速度PID输出，speed_yaw为编码器deg/s，并非内环使用的Gyro[2]。SEEK时新增YAW_PID，打印实际angle_err/angle_d、w_ref/w_fb及两个反向开关；低频字段不是同一1kHz周期的同步采样。

用户随后确认回中和纠偏已正常，遥控左右仍相反。现仅在robot_cmd.c的RemoteControlSet中，将左摇杆水平通道生成的yaw目标乘-1：CH2的-660/-330/0/+330/+660对应yaw的+60/+30/0/-30/-60度。两侧范围保持对称，回中仍为0；电机输出极性、编码器/IMU映射、归中及视觉目标不再反号。键鼠入口不经过该遥控映射。RC_YAW专用日志和曾尝试的底盘偏角修改当前均未保留。此前左右实际行程不对称的问题，如仍存在，应继续核对原始通道量程、目标与反馈。

核对[DJI官方GM6020 User Guide v1.4](https://rm-static.djicdn.com/tem/17348/RM%20GM6020%20%E4%BD%BF%E7%94%A8%E8%AF%B4%E6%98%8E%EF%BC%88%E8%8B%B1%EF%BC%8920231103.pdf)：正文第4页的正方向是电机输出轴顶部观察的逆时针，不能直接确定云台IMU与电机的安装极性。当前驱动0x1FF/0x2FF是电压控制报文，不切换为0x1FE/0x2FE电流控制；历史电流/力矩限幅命名不代表安培或牛米。

## 参数

统一在 `application/robot_def.h` 设置：

| 宏 | 当前值 | 含义 |
| --- | --- | --- |
| `GIMBAL_YAW_CENTER_ECD` | `2600u` | 上电归中位置，也是 yaw 的 0° |
| `YAW_CHASSIS_ALIGN_ECD` | 同上 | 底盘跟随偏角也使用同一机械零位 |
| `GIMBAL_YAW_ENCODER_TO_IMU_DIR` | `1.0f` | 恢复bb44372编码器到IMU映射，与最终输出NORMAL配对；依据现场向外施力诊断撤销旧反向假设 |
| `GIMBAL_YAW_HOME_TOLERANCE_ECD` | `23u` | 直接判断编码器2577～2623，保留残差补偿 |
| `GIMBAL_YAW_HOME_START_DELAY_MS` | `500.0f` | 有效反馈、正常使能连续保持的等待时间 |
| `GIMBAL_YAW_HOME_SETTLE_MS` | `100.0f` | 编码器在容差内的连续时间 |
| `GIMBAL_YAW_HOME_MAX_SPEED_REF` | `100.0f` | 仅归中期间的位置环输出上限，沿用现有 rad/s 增益尺度 |
| `GIMBAL_CONTROL_DEBUG_LOG` | `1` | 开启500 ms一次的控制状态日志；确认后可改0 |

归中走编码器的最短单圈角差，正确处理 8191/0 的边界。编码器只描述单圈位置，不能识别线束缠绕或判断最短路径上的机械阻挡。

当前正常位置环上限直接取 `gimbal.c` 初始化项的 `MaxOut=1000.0f`；`yaw_normal_max_out` 在初始化时保存，归中完成后恢复。`GIMBAL_YAW_MAX_SPEED_REF` 当前未被该初始化项引用，单改这个宏不会改变正常限幅。最终驱动上限由速度环约束；这些命令不能直接当作安培或牛米。

## 控制坐标

设原始 IMU 多圈角为 `imu_yaw`，编码器值为 `ecd`：

```c
encoder_relative_deg = wrap_encoder(ecd - 2600) * (360.0f / 8192.0f) * encoder_to_imu_dir;
imu_zero = imu_yaw - encoder_relative_deg;
```

归中过程中不断用编码器更新这个临时偏置，将目标设为 `imu_zero`；角度 PID 仍直接读取原始 IMU，多圈角速度环仍直接读取 `Gyro[2]`。因此位置误差由编码器的剩余归中距离确定，速度和微分使用原有 IMU 反馈。

达标后冻结 `imu_zero`，后续：

```c
yaw_relative = imu_yaw - imu_zero;
raw_imu_target = yaw_relative_target + imu_zero;
```

若完成时编码器在 2600±23 的容差内，仍保留残余编码器角差的补偿，不把当时的任意编码器格重新定义为精确零位。

电机角度反馈指针继续指向 `gimba_IMU_data->YawTotalAngle`，保留 1 kHz 反馈更新，不把 PID 反馈改成约 200 Hz 的应用层镜像。IMU 解算器和原始姿态没有被重置。归中完成后的 0° 是惯性参考：底盘随后转动时，不会持续追踪底盘上的编码器 2600。

## 自由控制和视觉

遥控摇杆回中对应相对零位 0°，不再把“首次进入手动时的 IMU 角度”另存成手动零位。键鼠累加和软件角度限位也使用同一相对坐标；目前 yaw 目标范围为 −60°～+60°。

云台发布的 `gimbal_imu_data.YawTotalAngle` 和单圈 `Yaw` 已减去归中偏置。`yaw_imu_zero` 单独携带原始 IMU 偏置；`yaw_homed` 表示已归中且反馈当前有效，`yaw_home_state` 说明归中阶段。

视觉上行先对原始 IMU 四元数作世界系 yaw 旋转：

```text
q_centered = Rz(-imu_zero) × q_raw
```

再沿用原有 `VisionSetIMUAltitude()` 安装坐标转换。四元数、上报 yaw 和电机参考共用 2600 零位；pitch、roll 和机体系 gyro 的物理含义保持一致。视觉下发的世界系 yaw 应对应这份上报姿态。归中结束首次进入视觉时，沿用现有逻辑等待新视觉帧，避免执行归中前缓存的目标。

JScope 四通道顺序保持：位置目标、位置反馈、速度目标、速度反馈；yaw 两个角度通道已减去归中偏置，正常控制时显示相对 2600 零位的角度。直接在调试器查看 PID 内部 `Ref/Measure` 则仍是原始 IMU 坐标，二者差值相同。

## 状态和停止

| `yaw_home_state` | 状态 | 行为 |
| --- | --- | --- |
| 0 | 等待 | 未使能、无有效反馈或等待 500 ms，电机停止 |
| 1 | 归中 | 正常目标被屏蔽，yaw 朝编码器 2600 回中 |
| 2 | 完成 | 使用冻结零位和 IMU 闭环，放行控制 |

收到过电机 CAN 反馈、守护在线、编码器合法且 IMU 姿态/角速度有效后才允许归中，避免把初始化内存中的编码器 0 当成真实位置。归中期间反馈丢失会停止，恢复后重新等待并归中；完成后反馈丢失也停止，恢复时保留已标定零位。

状态切换会在短临界区清除 yaw PID 历史并保留增益。pitch 在归中期间停止，完成放行前也会清除等待期间可能累积的 PID 积分。

RTT 日志：

```text
[YAW_HOME] start, ecd=... target=2600
[YAW_HOME] ready, ecd=..., IMU zero captured
[MOTOR_REF] home=2 ready=1 ecd=... mode=1 yaw_on=1 pitch_on=1 cmd_yaw=... ... yaw_out=...
```

`MOTOR_REF`每500 ms打印一次。正常归中完成后应为 `home=2 ready=1`，且非急停时 `yaw_on=1 pitch_on=1`。拨摇杆时 `cmd_yaw` 应改变，`pid_yaw` 为相同零位下的最终电机目标；`fb_yaw` 为相对零位的IMU反馈。`yaw_out` 是速度PID算出的驱动命令，只有 `yaw_on=1` 时才可能实际发送到电机，不能仅凭数值证明电机已输出力矩。

- `home=1` 长时间不变：仍未满足归中完成条件，先看 `ecd` 是否在2577～2623内连续保持100 ms，且反馈持续有效。
- `home=2 ready=0`：已归中但当前电机/IMU反馈无效，电机停止。
- `home=2 ready=1 yaw_on=0`：检查零力矩模式和急停。
- `home=2 ready=1 yaw_on=1` 且目标变化、反馈不跟随：补查最终CAN命令、实际电流/负载以及PID输出，不再归因于归中放行。

## 验证

已执行固件构建 `mingw32-make -j8`，生成 `build/basic_framework.elf/.hex/.bin`。构建工具链有 newlib-nano 的 `_close/_lseek/_read/_write` 系统调用占位链接警告，构建成功；本次没有烧录或驱动硬件。

主机回归覆盖：电机晚于开发板上电、使能等待、编码器连续达标（无需低速门槛）、越出容差重计时、急停恢复、反馈丢失恢复、长期归中不触发超时停止、跨编码器零点、方向反转、残余编码器误差补偿、完成后不被模式/编码器改写零位，以及非零 pitch/roll 时视觉四元数和角速度的一致性。

新增 `test_gimbal_handoff.py` 直接提取实际 `RobotCMDTask`、`RemoteControlSet`、急停/限位及 `GimbalTask` 函数，用模拟消息和电机I/O验证完整遥控分支不会再次清零yaw、归中期间请求保留但实际目标受接管，以及右开关三个位置的模式选择、归中达标当周期启用两轴、自由/陀螺仪/视觉目标放行、底盘/IMU扰动时原始目标保持不变并形成反向误差，以及急停/离线恢复。另运行现有姿态转换、视觉目标和软件限位测试。主机测试不替代实机自稳性能验证。

```powershell
gcc -std=c11 -O2 -Wall -Wextra -Werror AI/tests/test_yaw_home.c -lm -o build/test_yaw_home.exe
./build/test_yaw_home.exe
gcc -std=c11 -O2 -Wall -Wextra -Werror AI/tests/test_gimbal_frame.c -lm -o build/test_gimbal_frame.exe
./build/test_gimbal_frame.exe
python AI/tests/test_gimbal_limits.py
python AI/tests/test_gimbal_handoff.py
python AI/tests/test_vision_auto_aim.py
python AI/tests/test_yaw_mount.py
python AI/tests/test_remote_channels.py
```

上机待验证：从中心附近上电，在正常使能后确认误差向2600缩小并出现 `ready` 日志；再拨小幅摇杆观察目标改变，摇杆回中后转动底盘观察IMU误差和纠偏。分别从自由/视觉模式上电验证先归中，归中后切换模式验证不再额外归中。实际方向、机械可达性和自稳性能仍需要实机确认；归中长期未完成时根据进度日志检查编码器、反馈有效性与输出。
