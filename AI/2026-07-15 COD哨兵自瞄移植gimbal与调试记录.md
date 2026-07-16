# 2026-07-15 COD 哨兵自瞄移植 gimbal 与调试记录

> 将 `COD自瞄核心文件/` 里的哨兵自瞄逻辑（裸 FreeRTOS 任务 + 手写 PID）移植进本框架的 gimbal 自瞄，并在 3D 打印小云台上调试到 pitch 扫描平滑。本文记录全部改动、踩坑与修复过程。

## 一、背景与目标

`COD自瞄核心文件/Control_Task.c` 是一套哨兵自瞄：双拨杆切 7 种模式，`Gimbal_Target_Update()` 做目标更新（视觉抓取→用视觉 pitch；无目标→Auto 模式 pitch 在 -23~18° 往复扫描），`Gimbal_Info_Update()` 用三套手写 PID + 重力补偿选输出，`MiniPC_Task.c` 把 IMU 姿态发给小电脑。

本框架是 BSP/Module/APP 三层 + message_center 发布订阅，GM6020 已内置角度+速度串级 PID。按 `gimbal.md` 约定「视觉在 robot_cmd 解算，gimbal 只看 ref」移植：

- 范围：视觉跟踪 + 哨兵 pitch 扫描（不含 Spin_Vision/Chassis_Auto）。
- PID 用框架内置串级环，不复刻 COD 手写 PID。
- 重力补偿作为电流前馈接口预留。
- 针对 3D 打印小云台做力矩限幅。

## 二、改动文件清单

| 文件 | 改动概述 |
|---|---|
| `application/robot_def.h` | 新增视觉模式枚举与一批可调宏 |
| `application/cmd/robot_cmd.c` | 新增 `VisionAutoAimSet()`，顶层分发视觉模式，接视觉收发 |
| `application/gimbal/gimbal.c` | 视觉模式分支、重力补偿前馈、力矩限幅、pitch 反馈轴与方向修正 |
| `application/gimbal/gimbal.md` | 补视觉模式/重力补偿/力矩限幅文档 |
| `modules/master_machine/master_process.h/.c` | 新增 `VisionIsOnline()` 在线查询 |

> Makefile 不用改：`gimbal.c`、`robot_cmd.c` 已在 `C_SOURCES`（行 155、158），头文件目录也已在 `C_INCLUDES`。

## 三、各文件详细改动

### 1. `application/robot_def.h`

- `gimbal_mode_e` 末尾增加 `GIMBAL_VISION_MODE`。
- 新增可调宏：
  ```c
  // pitch 软件限位 + 哨兵扫描
  #define GIMBAL_PITCH_ABS_MIN_ANGLE -23.0f
  #define GIMBAL_PITCH_ABS_MAX_ANGLE 18.0f
  #define VISION_SCAN_PITCH_MIN  GIMBAL_PITCH_ABS_MIN_ANGLE
  #define VISION_SCAN_PITCH_MAX  GIMBAL_PITCH_ABS_MAX_ANGLE
  #define VISION_SCAN_PITCH_STEP 0.05f
  
  // 重力补偿物理参数(标定前为 0,等效关闭)
  #define GIMBAL_WEIGHT       0.0f
  #define GIMBAL_MOMENT_ARM   0.0f
  #define GIMBAL_OFFSET_ANGLE 0.0f
  
  // 力矩限幅(内环 speed_PID.MaxOut)
  #define GIMBAL_PITCH_TORQUE_LIMIT 3000.0f
  #define GIMBAL_YAW_TORQUE_LIMIT   5000.0f
  
  // 视觉 yaw 误差方向/限幅/死区
  #define VISION_YAW_DIR      1.0f
  #define VISION_YAW_ERR_MAX  30.0f
  #define VISION_YAW_DEADBAND 0.5f
  ```
- `GYRO2GIMBAL_DIR_PITCH` 由 `1` 改为 **`-1`**（见调试记录·坑4/5）。

### 2. `application/cmd/robot_cmd.c`

- 删除与 robot_def.h 重复的 `GIMBAL_PITCH_ABS_MIN/MAX_ANGLE` 旧定义。
- 新增 `static void VisionAutoAimSet()`：
  - 有目标且视觉在线：`yaw = YawTotalAngle + vis_yaw*VISION_YAW_DIR`（限幅+死区），`pitch = vision.pitch`。
  - 否则：pitch 在 `VISION_SCAN_PITCH_MIN~MAX` 间往复扫描，yaw 保持 `YawTotalAngle`。
  - 末尾 pitch 软件限位。
- **顶层模式分发补上左开关[中]**（原代码漏了，见坑1）：
  ```c
  if (switch_is_down(switch_left))        RemoteControlSet();
  else if (switch_is_up(switch_left))     MouseKeySet();
  else if (switch_is_mid(switch_left))    VisionAutoAimSet();   // 新增
  ```
- 删除 `RemoteControlSet()` 内部那段永远进不去的视觉死代码。
- `RobotCMDTask()` 接视觉发送：`VisionSetAltitude(Yaw, Pitch, Roll)` + `VisionSetFlag(...)` + `VisionSend()`。**注意发的是单圈有界 `Yaw`，不是 `YawTotalAngle`**（见坑2）。

### 3. `application/gimbal/gimbal.c`

- `#include "arm_math.h"`（`arm_cos_f32`）。
- 新增静态量：`pitch_gravity_comp`、`pitch_angle_feed`、`pitch_speed_feed`。
- 新增 `GimbalPitchGravityComp()`：`t = m·g·r·cos(θ+φ)`，写入 `pitch_gravity_comp`。
- pitch 电机配置：
  - `current_feedforward_ptr = &pitch_gravity_comp` + `feedforward_flag = CURRENT_FEEDFORWARD`（重力补偿电流前馈通道）。
  - `speed_PID.MaxOut = GIMBAL_PITCH_TORQUE_LIMIT`（力矩限幅）。
  - `other_angle_feedback_ptr = &pitch_angle_feed`（镜像，见坑5）。
  - `other_speed_feedback_ptr = &pitch_speed_feed`（镜像，见坑4/5）。
- yaw 电机：`speed_PID.MaxOut = GIMBAL_YAW_TORQUE_LIMIT`。
- switch 增加 `case GIMBAL_VISION_MODE:`（使能电机→IMU 反馈→`DJIMotorSetRef`）。
- `GimbalTask` 每周期：
  ```c
  GimbalPitchGravityComp();
  pitch_angle_feed = gimba_IMU_data->Pitch   * GYRO2GIMBAL_DIR_PITCH;
  pitch_speed_feed = gimba_IMU_data->Gyro[1] * GYRO2GIMBAL_DIR_PITCH;
  ```

### 4. `modules/master_machine/master_process.h/.c`

- 新增 `uint8_t VisionIsOnline()`，内部 `return DaemonIsOnline(vision_daemon_instance);`，供 robot_cmd 判断视觉是否离线、决定是否回退扫描。

### 5. `application/gimbal/gimbal.md`

按框架风格补视觉模式工作流程、重力补偿前馈接口、力矩限幅说明与标定表。

## 四、调试踩坑与修复（重点）

### 坑1：左开关[中]进的是 GIMBAL_ZERO_FORCE（电机掉电）

**现象**：左开关拨中本应进视觉模式，结果电机掉电；拨下却能正常进 FREE。
**原因**：`RobotCMDTask()` 模式分发只有 `[下]→RemoteControlSet()`、`[上]→MouseKeySet()`，**没有 `[中]` 分支**。拨中时谁都不调，`gimbal_mode` 保持默认 `GIMBAL_ZERO_FORCE(=0)`。我一开始把 `VisionAutoAimSet()` 放在 `RemoteControlSet()` 内部的「左开关[中]」分支里，但那函数只在[下]时运行，是死代码——框架原作者留 TODO 时就放错位置了。
**修复**：顶层补 `else if (switch_is_mid) VisionAutoAimSet()`，删掉 RemoteControlSet 里的死代码。

### 坑2：视觉模式 yaw 持续自转（runaway）

**现象**：进视觉模式后云台一边自转一边 pitch 被钉住，不是上下扫描。
**原因（多处）**：
1. 发给小电脑的 yaw 用了 `YawTotalAngle`（多圈无界），小电脑算出的 yaw 误差不收敛 → `ref = YawTotalAngle + 坏误差` → 电机追远处参考 → 自转。
2. 视觉 yaw 符号可能反 → `ref = 当前 + 误差` 变正反馈 → 越转越快。
3. 视觉离线时仍在用陈旧目标。
**修复**：
- `VisionSetAltitude` 改发单圈有界 `Yaw`（对应 COD 的 `INS_Info.Yaw_Angle`）。
- 新增 `VISION_YAW_DIR`(±1) 符号宏 + `VISION_YAW_ERR_MAX` 限幅 + `VISION_YAW_DEADBAND` 死区。
- 跟踪分支加 `VisionIsOnline()` 在线守卫，离线回退扫描。
- 旁证：FREE 模式 yaw 能稳住，说明电机本身没问题，唯一变量就是视觉分支的 `+ vision.yaw`。

### 坑3：pitch 在 16° 左右疯狂震动

**现象**：扫描时 pitch 不扫，在 16° 附近高频震。
**原因**：pitch 角速度反馈用了 `Gyro[0]`（X 轴 = **roll** 角速度），不是 pitch 轴！C 板 bodyframe 约定 X=roll、Y=pitch、Z=yaw（yaw 用 `Gyro[2]` 已验证）。于是外环（角度反馈 `Pitch`，对的）说"我在动"，内环（`Gyro[0]`≈0）说"我没动"，串级打架 → 内环失阻尼 → 震荡。代码注释自己都留了 TODO「还需要增加角速度额外反馈指针，注意方向」。
**修复**：pitch 角速度反馈 `Gyro[0]` → **`Gyro[1]`**（Y 轴 = pitch）。

### 坑4：改成 Gyro[1] 后 pitch 单向跑飞

**现象**：换对轴后 pitch 往一个方向一直转/顶限位。
**原因**：Y 轴方向反了，内环成正反馈。实测**抬枪口时 IMU Pitch 值减小** → `Pitch`/`Gyro[1]` 都是"向上为负"，和机械俯仰方向相反。
**修复**：把 `GYRO2GIMBAL_DIR_PITCH` 设为 `-1`，用镜像变量 `pitch_speed_feed = Gyro[1] * (-1)` 喂给内环，内环恢复负反馈（不再跑飞）。

### 坑5：内环修好后 pitch 仍高频抖（最终一击）

**现象**：坑4修完不跑飞了，但 pitch 高频抖动。
**原因**：只翻了角速度反馈（内环），**角度反馈没翻（外环仍是正反馈）**。`Pitch`/`Gyro[1]` 同属一根轴、符号一致，必须**同时**乘方向系数，否则内外环符号不一致 → 抖。
**修复**：角度反馈也走镜像 `pitch_angle_feed = Pitch * GYRO2GIMBAL_DIR_PITCH`，指针指 `&pitch_angle_feed`。两个反馈统一回到"向上为正"机械系，内外环同为负反馈，参考值 `scan_pitch`(-23~18, 向上为正) frame 对齐 → **扫描平滑**。

## 五、最终 pitch 符号链（关键备忘）

| 量 | 原始方向 | 乘 `GYRO2GIMBAL_DIR_PITCH(-1)` 后 |
|---|---|---|
| `Pitch` | 向上为负 | 向上为正 ✓ |
| `Gyro[1]` | 向上为负 | 向上为正 ✓ |
| `scan_pitch`/ref | 向上为正 | 不变 ✓ |
| 电机扭矩 S↑ | 向上 | 不变 ✓ |

四者统一"向上为正"，串级负反馈闭环。`GYRO2GIMBAL_DIR_PITCH` 现在是 pitch 方向的总开关，换装板/换电机只动这一个值。

## 六、扭矩限幅机制

GM6020 用角度→速度串级（无电流环），最终 CAN 设定值 = 速度环输出。所以 **`speed_PID.MaxOut` = 扭矩（电压/电流给定）硬上限**，由 `f_Output_Limit()` 在 `PIDCalculate` 里钳位（`controller.c:84`）。

- yaw/pitch 的 `MaxOut` = `GIMBAL_YAW/PITCH_TORQUE_LIMIT`（robot_def.h），3D 打印小云台先取小值。
- `angle_PID.MaxOut=500` 限外环输出，不直接卡扭矩，不动。
- **注意坑**：重力补偿电流前馈在 `speed_PID` 钳位**之后**叠加（`dji_motor.c:282`），不受 `MaxOut` 管。当前 `GIMBAL_WEIGHT=0` 无影响；标定填值后总输出 = 限幅后 PID + 重力补偿，需保证不超 GM6020 ±30000 量程。
- `set=(int16_t)pid_ref` 无最终钳位，仅 int16 截断，别让 `MaxOut+前馈` 顶穿。

## 七、Makefile 加 .c 文件方法

本次未新增 .c，故 Makefile 不用改。今后新增：

1. `C_SOURCES` 列表末尾加一行 `路径/xxx.c \`（续行用反斜杠）。
2. 若在**新文件夹**，还要在 `C_INCLUDES` 加 `-I新文件夹路径 \`，否则 `#include "xxx.h"` 找不到。
3. CMakeLists 构建同理（`file(GLOB ...)` 或显式列入）。
4. `mingw32-make clean && mingw32-make`。

## 八、硬件接口

| 部件 | 接口 | 说明 |
|---|---|---|
| Yaw 电机 | CAN1, tx_id=1, GM6020 | IMU 反馈，力矩限幅 |
| Pitch 电机 | CAN1, tx_id=2, GM6020 | IMU 反馈 + 重力补偿前馈 + 力矩限幅 |
| 云台 IMU | BMI088 经 `INS_Init()` | `Yaw/Pitch/Roll/Gyro[1]` |
| 视觉接收 | `huart1`(`VisionInit`) | 收 `Vision_Recv_s`(pitch/yaw/target_state) |
| 视觉发送 | USB CDC VCP(`VISION_USE_VCP`) | `VisionSend` 发 IMU 给小电脑 |
| 遥控器 | `huart3` | 左开关[中]→视觉自瞄 |

## 九、开关映射

| 左开关 | 行为 |
|---|---|
| [下] | 遥控器控制（右开关[中]→FREE，[下]→GYRO） |
| [中] | 视觉自瞄（有目标跟随，无目标 pitch 扫描） |
| [上] | 键鼠控制 |

## 十、待上机标定参数

| 参数 | 位置 | 说明 |
|---|---|---|
| `GYRO2GIMBAL_DIR_PITCH` | robot_def.h | 已定 -1；换装板重测 |
| `VISION_YAW_DIR` | robot_def.h | yaw 自转则改 -1 |
| `GIMBAL_PITCH/YAW_TORQUE_LIMIT` | robot_def.h | 3D 打印云台取小值，确认不暴力再放开 |
| `GIMBAL_WEIGHT/MOMENT_ARM/OFFSET_ANGLE` | robot_def.h | 重力补偿，称重/量力臂后填，当前 0 |
| `VISION_SCAN_PITCH_STEP` | robot_def.h | 扫描速度，与任务频率相关 |
| pitch `speed_PID.Kp/Ki/Kd` | gimbal.c | 小云台惯量小，原步兵参数可能偏大，按需降 |
| `vision.pitch` 语义 | robot_cmd.c | 若是误差而非绝对角，改 `IMU_Pitch + vis_pitch` |

## 十一、调试方法论小结

1. **先断开小电脑验证扫描**：把视觉变量隔离，确认机械+控制环本身没问题，再接视觉。
2. **符号问题用"抬枪口看 Pitch 增减"一招判定**：确定了"向上为负"，所有 pitch 反馈统一乘 -1。
3. **串级两个反馈必须同符号**：角度和角速度反馈同属一根轴，翻方向要一起翻，否则内外环打架。
4. **力矩限幅先小后大**：3D 打印件先取保守值，确认不暴力再放开。
5. **FREE 模式能稳 = 电机/方向/PID 没问题**：把变量逐个隔离，问题一定在"新增的那一项"上。
