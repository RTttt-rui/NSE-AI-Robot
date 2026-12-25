# Pitch PID 与前馈测试

本入口用于上板 `NSEonLu`。当前源码默认关闭 Pitch 开环测试、闭环辨识和 PID 测试，遥控器左下机械档按 `gimbal_cmd_recv.pitch` 正常控制 Pitch。速度参考前馈和输出侧 Kv 前馈保持启用，当前 `Kv=5300 code/(rad/s)`；Ka 前馈关闭。原 PID、方向、60 deg/s 与 180 deg/s² 轨迹约束、±30°目标边界以及 ±20000 最终命令上限适用于闭环定位。实际角度还受惯性和机械止挡影响。

## 开关与入口

以下为测试开关及参数。当前源码默认不启动任何 Pitch 测试；需要测试时，按对应章节手动启用测试宏并重新编译。

| 宏 | 默认 | 作用 |
|---|---:|---|
| `GIMBAL_PITCH_PID_TEST_ENABLE` | 0 | 左下机械模式使用闭环测试目标，覆盖 pitch 摇杆目标 |
| `GIMBAL_PITCH_PID_TEST_WAVE` | 1（辨识时为2） | 1 往复阶跃，2 正弦；都经过原轨迹限制 |
| `GIMBAL_PITCH_IDENTIFY_ENABLE` | 0 | 选择闭环正弦辨识采集布局 |
| `GIMBAL_PITCH_IDENTIFY_SWEEP_ENABLE` | 0 | 单次运行自动扫0.25/0.5/1/2/4Hz |
| `GIMBAL_PITCH_IDENTIFY_POSITION_SWEEP_ENABLE` | 0 | 一次完成下20、15、10、5、0、上5、上10度的分姿态辨识 |
| `GIMBAL_PITCH_SPEED_FF_ENABLE` | 1 | 轨迹速度加入速度环参考，系数1 |
| `GIMBAL_PITCH_VOLTAGE_FF_ENABLE` | 1 | 输出叠加 Kv × 轨迹速度 |
| `GIMBAL_PITCH_ACC_FF_ENABLE` | 0 | 输出叠加 Ka × 轨迹加速度 |

单频测试参数：中心 `CENTER_DEG=0`，幅值 `AMPLITUDE_DEG=2`，完整周期 `PERIOD_MS=4000`，准备段 `SETTLE_MS=2000`。准备段先沿原轨迹去中心；到时按时间开始测试，**不是检测已稳定后自动开始**。中心 ± 幅值应留在 ±28°以内，原始测试目标还会钳到 −30°～+30°。准备时间可按实际稳定时间加长。

只有正常使能、上电归中完成、反馈有效且左开关在下档时启用测试，yaw 保持原机械控制。左中档保留原视觉/轮扫；左上档保留原重置功能，不能把切档当成急停。使用原有失能/急停退出。切档、失能或反馈无效会复位测试时序；任务间隔超过50ms时重新进入准备段。

实际 pitch 达到 ±28°时，`gimbal_pitch_test_aborted=1` 锁存，停止周期激励并沿原轨迹回中心；回到范围内也不自动重启，离开测试模式后再次进入才复位。它不是断电停机，也不能消除已有动量。先用小幅值验证制动余量；底盘固定，发射保持关闭，遥控器其余操作仍沿原逻辑生效。

## 先测 PID

设置 `PID_TEST_ENABLE=1`、`PID_TEST_WAVE=1`，三个前馈宏均为0，`IDENTIFY_ENABLE=0`。测试会自动选择 pitch 的 JScope 回调。先记录基线，再改 PID；本次代码保留位置 P/I/D = 20/0/0，速度 P/I/D = 70/200/0，位于 `gimbal.c` 的 **生效** pitch_config 中，勿修改后面的历史 `#if 0` 区。

用 JScope RTT Up1、默认11路采集，前四路为实际角度参考/反馈（deg）和速度环参考/反馈（rad/s）。这是带轨迹限制的串级闭环阶跃，不是理想角度阶跃，也不是独立速度开环辨识。先看2/3速度误差、振荡及饱和，再看0/1位置误差、回摆和静差；每次只改一组参数。速度环已稳定后再调整位置环，保持同一负载、底盘固定及相同轨迹作对照。

## 再作命令域辨识

设置 `GIMBAL_PITCH_IDENTIFY_ENABLE=1`，保留 `PID_TEST_ENABLE`、`PID_TEST_WAVE` 的条件默认值，三个前馈宏先全部为0。`GIMBAL_PITCH_IDENTIFY_SWEEP_ENABLE=1` 时一次运行自动扫完7档；每档20周期，分析时剔除前2周期和末1周期，保留17周期。当前辨识中心为−5°，频率顺序/幅值为0.25Hz/15°、0.5Hz/15°、1Hz/4°、2Hz/1°、4Hz/0.25°、约6Hz/0.10°、8Hz/0.05°；前两档覆盖−20°..+10°，后三档在−5°附近辨识。加上2秒准备段，全程约163秒；完成后目标回到−5°并保持，`gimbal_pitch_test_debug.sweep_done=1`。激励仍受原轨迹速度/加速度限制及±28°实际角保护。三个前馈宏保持关闭。辨识输入是实际电机总命令，方法类似 yaw 的 `G=ω/u`，不是把角度参考到反馈的闭环幅相比当成电机对象。受闭环噪声相关、摩擦、重力和连杆变化影响，所得是当前姿态/负载附近的候选模型，需检查每个频点后再使用。

辨识模式仍为同样48字节11路帧，但列含义不同（不修改通用 RTT 协议）：

| Data | 含义 | 单位 |
|---:|---|---|
| 0 | 实际最终 CAN 命令撤销最终方向反转后，与抬枪正配对 | code |
| 1 | 电机编码器速度 × `IDENTIFY_MOTOR_DIR` | rad/s |
| 2 | PID 实际使用的 IMU pitch 速度 | rad/s |
| 3 | 激励频率；准备、停机、边界退出时为0 | Hz |
| 4/5 | 电机本周期角度参考/反馈，检查是否接近边界 | deg |
| 6/7 | 输出前馈总量 / 速度 PID 输出 | code |
| 8/9 | 方向映射后限幅前命令 / 最终 CAN 命令 | code |
| 10 | 视觉帧龄；本地测试为−1 | ms |

Data1 是回调时读取的编码器速度，用于辅助核对；Data0/2/4/5/6/7/8/9来自电机周期锁存。`IDENTIFY_MOTOR_DIR` 默认+1，仅用于编码器诊断，请先与抬枪正的 IMU 速度核对，方向相反则改−1。PID/IMU和最终电机极性不随该诊断宏改变。命令0已撤销本机 pitch 最终反转，拟合的正 Kv/Ka 可直接用于下方前馈变量。

采集一条完整扫频 CSV 即可；Data3 在每档标出对应频率，启动准备、扫频完成及保护中止时为0。自动扫频关闭时才需要逐档单独设置周期并重编译。每频20周期，去掉开始2周期和结束1周期后保留17周期。初始建议（不是已验证带宽）：

| 频率 Hz | 完整周期 ms | 初始角幅值 deg |
|---:|---:|---:|
| 0.25 | 4000 | 15 |
| 0.5 | 2000 | 15 |
| 1 | 1000 | 4 |
| 2 | 500 | 1 |
| 4 | 250 | 0.25 |
| 6（周期167） | 167 | 0.10 |
| 8 | 125 | 0.05 |

理论正弦需求为 `v_pk=A_deg*2πf`、`a_pk=A_deg*(2πf)^2`，应低于现有60、180限制并留余量；实际参考还受原离散规划器影响。先检查 Data4/5 的真实运动及幅相、谐波、输出饱和，不能只看参数中填写的频率。高频幅度过小导致量化/噪声占主导时该点不可用于拟合，不为扫高频擅改既定轨迹限制。

导出每频 CSV 到同一目录，第一列 Timestamp（us），后面 Data0～10。可直接复用现有脚本：

```powershell
python skills/gimbal-feedforward-tuning/scripts/identify_feedforward.py <辨识CSV目录> --out <新的结果目录> --columns 0,1,2,3,4 --time-unit us --motor-unit rad/s --imu-unit rad/s --plot
```

该命令从仓库根目录运行。至少3个不同且质量合格的频点才拟合 Kv/Ka，检查模型JSON、逐频质量和波形，不能只凭一个频点定参数。Pitch 的重力随姿态变化；若变中心或换负载，需重新核对。普通 PID 11路布局不能直接送进上述四路辨识脚本。

## 加入前馈并复测

退出辨识布局：`IDENTIFY_ENABLE=0`，显式设置 `PID_TEST_ENABLE=1`、`PID_TEST_WAVE=2`。先仅开启 `SPEED_FF_ENABLE=1`；位置速度关系为：

```text
ω_loop_ref = PID_angle(θ_ref − θ_fb) + ω_trajectory
u = PID_speed(ω_loop_ref − ω_fb) + u_gravity + Kv*ω_trajectory + Ka*α_trajectory
```

三个前馈可分别关闭。Kv 通过 `GIMBAL_PITCH_KV_CODE_PER_RAD_S` 初始化到调试变量 `gimbal_pitch_kv_code_per_rad_s`，单位 code/(rad/s)；Ka 通过 `GIMBAL_PITCH_KA_CODE_PER_RAD_S2` 初始化到 `gimbal_pitch_ka_code_per_rad_s2`，单位 code/(rad/s²)。两个系数默认0，填入本轮 pitch 辨识结果后再开启对应宏。可用调试器写变量，但正式对比数据应每轮固定参数并记录数值；重新上电会恢复宏中的初值。

轨迹速度和加速度来自同一个限速后位置轨迹，deg只在这里转rad；不对不连续的角度阶跃直接二阶差分，也不混用未经过该轨迹限制的 SP 加速度。新前馈作用于正常pitch的人工/视觉轨迹；重置、归中不注入新项。输出前馈开启时复用现有合成限幅和抗积分饱和，最终仍限±20000。所有新宏为0时恢复原 pitch 配置。

正常11路中：4为实际注入速度环的轨迹速度（该宏关闭则为0），5为本地轨迹加速度（任一新前馈宏开启时有效），6为重力+Kv项+Ka项，7为反馈输出，8/9为方向映射后限幅前/最终命令。速度反馈输出7可能为抵消前馈超过20000，最终命令9仍必须不超过20000；本地测试10保持−1。

比较“原PID → 仅速度参考前馈 → 加Kv → 加Ka”，每阶段保持相同频点和幅值，先覆盖低频再向上扩展。出现持续饱和、明显回摆、异常振动或接近角度边界时退出该轮；先查方向、单位与轨迹可实现性，不同时放大 PID 和前馈。测试后将测试/辨识宏关闭；是否保留正式前馈宏由复测结果决定。

## 一次完成七个连杆姿态

将 `GIMBAL_PITCH_IDENTIFY_POSITION_SWEEP_ENABLE` 改为 `1` 后，无需中途操作即可依次测试下20°、下15°、下10°、下5°、0°、上5°、上10°。每个姿态先稳定2秒，再按 `0.25/0.5/1/2Hz` 测试 `±2°/±2°/±1°/±0.5°`，每档20周期后自动进入下一频率和姿态。全程约17分44秒，实际角仍受±28°保护。调试变量 `gimbal_pitch_test_debug.position_index` 为0..6，`position_center_deg` 为当前姿态中心；该专用模式下 Data10 记录姿态序号，普通辨识模式仍保持原帧龄定义。分析时按 Data10 和 Data3 分组，不能把七个姿态合成一个频响。

## 七姿态开环扫频

源码中的 `GIMBAL_PITCH_OPEN_LOOP_TEST_ENABLE` 默认为 `0`。需要进行开环测试时，再按下面的命令显式启用并构建上板。也可在仓库根目录使用独立构建目录。

```powershell
cmake -S NSEonLu -B NSEonLu/build/pitch-open-loop -G Ninja '-DCMAKE_C_FLAGS=-DGIMBAL_PITCH_OPEN_LOOP_TEST_ENABLE=1'
cmake --build NSEonLu/build/pitch-open-loop --parallel 8
```

固定台架并留出 Pitch 行程。在正常使能和归中完成后，进入左下机械档。测试固件通过原失能路径关闭发射。`GIMBAL_PITCH_OPEN_LOOP_AMPLITUDE_CODE` 默认 `1500.0f`，单位是电机命令码，台架实际响应待测。

七个姿态依次执行 −20°、−15°、−10°、−5°、0°、+5°、+10°。每个姿态依次测 1、2、4、8 Hz，每频 7 周期。每档开始前先用原闭环定位，角差 ≤1.0°、角速度 ≤3°/s 连续保持 2 秒后，取最后 250 ms 的实际命令均值。1 kHz 电机任务在该固定基线上叠加正弦。每档结束后从实测角接回闭环。28 档完成后闭环保持 +10°，直至离开机械档。

切档或失能会撤销开环。定位超过 10 秒、命令余量不足、反馈异常、控制更新中断超过 50 ms、实际角达到 ±28° 或速度达到 60°/s 均中止本轮。目标偏离软保护当前关闭，绝对角保护仍生效。故障时 Pitch 命令置零。反馈恢复后，主动切到其他有效档位，再进机械档开始新一轮。调试器变量 `pitch_open_loop_test` 提供 `phase`、`fault`、`position_index` 和 `frequency_index`。

RTT 使用原 48 字节帧，第一列为微秒时间戳。速度均用 rad/s，角度用 deg，命令用 code。

| Data | 开环测试固件的字段 |
|---:|---|
| 0 | 最终 CAN 槽位命令按 Pitch 正方向归一后的值 |
| 1 / 2 | 电机编码器速度 / IMU Pitch 速度 |
| 3 | 激励频率（Hz），准备、恢复、完成、中止时为 0 |
| 4 / 5 | 当前姿态目标 / 实测 Pitch 角 |
| 6 / 7 | 固定基线 / 当前正弦增量，均按 Pitch 正方向 |
| 8 / 9 | 方向映射后限幅前命令 / CAN 槽位整数命令 |
| 10 | 姿态索引 0～6，普通控制或电机停机时为 −1 |

按 Data10 将 CSV 拆成七份，保留每份内部的时间戳与频率零值行，并分别运行现有辨识脚本。默认去掉每档前 2 周期和最后 1 周期，连续完整记录约剩 4 个周期。以分析脚本的逐频质量判定为准。每个姿态单独拟合。

```powershell
python skills/gimbal-feedforward-tuning/scripts/identify_feedforward.py pose_0.csv --out pitch_pose_0_result --columns 0,1,2,3,4 --time-unit us --motor-unit rad/s --imu-unit rad/s --plot
```

## 验证记录

2026-11-28：当前默认关闭 Pitch 开环、闭环辨识和 PID 测试宏，遥控器左下机械档恢复使用遥控器 Pitch 目标；速度参考和 Kv 前馈保持启用，Kv=5300。上板目标编译通过，16 项 Python 回归、2 项 C 测试和 28 组 Pitch 宏组合回归通过。未烧录，尚未实机验证。

2026-11-26：已实现；默认关闭、测试加全部前馈开启、辨识开启三种上板配置均编译通过。26组宏组合回归、完整上板15项Python回归及2项生产头文件C测试通过。链接器仍提示newlib的未实现系统调用警告。未执行烧录、驱动电机或实机采集，尚未实机验证，Kv/Ka仍为0。

```powershell
powershell -ExecutionPolicy Bypass -File scripts/build.ps1 -Project gimbal
python scripts/test_gimbal.py
```
