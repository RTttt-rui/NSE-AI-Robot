# Yaw 编码器 2600 归中与 IMU 零位

## 最终行为

Yaw 电机单圈编码器的 **2600** 定义为云台 **0°**。每次上电，在控制使能且反馈有效后先自动归中，完成后放行自由控制、陀螺仪模式和视觉模式。

- 未归中：忽略正常 yaw 目标和速度前馈，由归中流程接管 yaw；pitch、底盘和发射暂停。
- 已归中：角度误差与速度反馈继续使用 IMU，不持续用编码器修正 IMU 零位。
- 自由与视觉互相切换：沿用同一零位，不执行新的机械归中；新模式仍可以下发新的目标。
- 再次上电：重新执行归中。
- `GIMBAL_ZERO_FORCE` / 原有急停优先：不强制运动。归中未完成时急停，恢复正常使能后重新等待反馈并归中。

“上电归中”遵循现有控制使能：如果遥控器当前让云台处于零力矩，不会绕过零力矩状态自行运动。自由、陀螺仪或视觉控制启用后，归中流程自动运行。遥控器离线检测仍取决于项目原有逻辑，本次未新增遥控器看门狗。

## 参数

统一在 `application/robot_def.h` 设置：

| 宏 | 当前值 | 含义 |
| --- | --- | --- |
| `GIMBAL_YAW_CENTER_ECD` | `2600u` | 上电归中位置，也是 yaw 的 0° |
| `YAW_CHASSIS_ALIGN_ECD` | 同上 | 底盘跟随偏角也使用同一机械零位 |
| `GIMBAL_YAW_ENCODER_TO_IMU_DIR` | `1.0f` | 编码器递增与 IMU yaw 递增同向；反向安装时用 `-1.0f` |
| `GIMBAL_YAW_HOME_TOLERANCE_ECD` | `8.0f` | 完成判据的编码器容差，约 ±0.352° |
| `GIMBAL_YAW_HOME_SETTLE_SPEED` | `0.05f` | 完成判据的 IMU 角速度上限，rad/s |
| `GIMBAL_YAW_HOME_START_DELAY_MS` | `500.0f` | 有效反馈、正常使能连续保持的等待时间 |
| `GIMBAL_YAW_HOME_SETTLE_MS` | `200.0f` | 编码器误差和角速度同时达标的连续时间 |
| `GIMBAL_YAW_HOME_TIMEOUT_MS` | `15000.0f` | 从开始运动起计算的归中超时 |
| `GIMBAL_YAW_HOME_MAX_SPEED_REF` | `100.0f` | 仅归中期间的位置环输出上限，沿用现有 rad/s 增益尺度 |

归中走编码器的最短单圈角差，正确处理 8191/0 的边界。编码器只描述单圈位置，不能识别线束缠绕或判断最短路径上的机械阻挡。

正常控制的 PID 增益和限幅保留修改前的配置。当前项目正常 yaw 位置环为 `5/0/0.05`、`MaxOut=30`；速度环为 `50/0/0`，输出上限宏为 `5000`。归中暂时将位置环输出上限设为 100，完成、暂停或故障后恢复正常位置环上限；最终驱动上限仍由速度环约束。这些命令数值不能直接当作安培或牛米。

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

若完成时编码器在 2600±8 的容差内，仍保留残余编码器角差的补偿，不把当时的任意编码器格重新定义为精确零位。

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
| 3 | 超时故障 | 电机停止，故障保持到重启 |

收到过电机 CAN 反馈、守护在线、编码器合法且 IMU 姿态/角速度有效后才允许归中，避免把初始化内存中的编码器 0 当成真实位置。归中期间反馈丢失会停止，恢复后重新等待并归中；完成后反馈丢失也停止，恢复时保留已标定零位。

状态切换会在短临界区清除 yaw PID 历史并保留增益。pitch 在归中期间停止，完成放行前也会清除等待期间可能累积的 PID 积分。

RTT 日志：

```text
[YAW_HOME] start, ecd=... target=2600
[YAW_HOME] ready, ecd=..., IMU zero captured
[YAW_HOME] timeout, ecd=...; stopped until reboot
```

## 验证

已执行固件构建 `mingw32-make -j8`，生成 `build/basic_framework.elf/.hex/.bin`。构建工具链有 newlib-nano 的 `_close/_lseek/_read/_write` 系统调用占位链接警告，构建成功；本次没有烧录或驱动硬件。

主机回归覆盖：未收到反馈不归中、使能等待、编码器/速度连续达标、越出容差重计时、急停恢复、反馈丢失恢复、超时故障锁定、跨编码器零点、方向反转、残余编码器误差补偿、完成后不被模式/编码器改写零位，以及非零 pitch/roll 时视觉四元数和角速度的一致性。另运行现有姿态转换与软件限位测试。

```powershell
gcc -std=c11 -O2 -Wall -Wextra -Werror AI/tests/test_yaw_home.c -lm -o build/test_yaw_home.exe
./build/test_yaw_home.exe
gcc -std=c11 -O2 -Wall -Wextra -Werror AI/tests/test_gimbal_frame.c -lm -o build/test_gimbal_frame.exe
./build/test_gimbal_frame.exe
python AI/tests/test_gimbal_limits.py
```

上机待验证：从中心附近上电，在正常使能后确认误差向 2600 缩小并出现 `ready` 日志；再分别从自由/视觉模式上电验证先归中，归中后切换模式验证不再额外归中。实际编码器与 IMU 的相对方向、机械可达性以及当前驱动上限是否足以归中，需要实机确认。若超时，先看编码器值和反馈，再判断阻力/方向/输出能力。
