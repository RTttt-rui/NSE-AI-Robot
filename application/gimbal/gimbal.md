# gimbal



## 工作流程

初始化pitch和yaw电机以及一个imu。订阅gimbal_cmd消息（来自robot_cmd）并发布gimbal_feed话题。

1. 从消息中心获取gimbal_cmd话题的消息
2. 根据消息中的控制模式进行模式切换，如果急停则关闭所有电机
3. 由设定的模式，进行电机反馈数据来源的切换，修改反馈数据指针，设置前馈控制数据指针等。
4. 设置反馈数据，包括yaw电机的绝对角度和imu数据
5. 推送反馈数据到gimbal_feed话题下

## 视觉自瞄模式（GIMBAL_VISION_MODE）

由 COD 哨兵自瞄移植。遵循框架约定：**视觉目标解算放在 `robot_cmd`，gimbal 只看 `yaw_ref` 和 `pitch_ref`**。

- `robot_cmd` 的 `VisionAutoAimSet()` 根据视觉数据解算参考值：
  - 有目标（`target_state != NO_TARGET`）：`yaw = YawTotalAngle + vision.yaw`，`pitch = vision.pitch`。
  - 无目标：pitch 在 `VISION_SCAN_PITCH_MIN~MAX` 间往复扫描（哨兵搜索），yaw 保持当前指向。
- gimbal 收到 `GIMBAL_VISION_MODE` 后，使能电机、切换为 IMU 反馈（`OTHER_FEED`），调用 `DJIMotorSetRef` 跟随参考值。PID 由电机内置角度+速度串级环完成，**不复刻 COD 的手写 PID**。

## 重力补偿前馈

pitch 电机配置了电流前馈通道（`feedforward_flag = CURRENT_FEEDFORWARD`，`current_feedforward_ptr = &pitch_gravity_comp`）。`GimbalPitchGravityComp()` 每周期按 `t = m·g·r·cos(θ+φ)` 计算重力矩并写入 `pitch_gravity_comp`，对应 COD 的 `Compensation`。

- 物理参数 `GIMBAL_WEIGHT` / `GIMBAL_MOMENT_ARM` / `GIMBAL_OFFSET_ANGLE` 定义在 `robot_def.h`，**标定前置 0 即等效关闭**，标定后填入实测值。

## 力矩限幅

内环 `speed_PID.MaxOut` 即最终电流（力矩）上限。yaw/pitch 的 `MaxOut` 由 `GIMBAL_YAW_TORQUE_LIMIT` / `GIMBAL_PITCH_TORQUE_LIMIT`（定义在 `robot_def.h`）设定。

- **3D 打印小云台务必先取小值实测**，确认动作柔和、不暴力后再逐步放开。可用 JLink RTT / Ozone 监视电机 `given_current` 确认限幅生效。

## 需要上机标定的参数

| 参数 | 位置 | 说明 |
|---|---|---|
| `vision.yaw` / `vision.pitch` 符号与比例 | `robot_cmd.c:VisionAutoAimSet` | 视觉误差到参考值的映射方向 |
| `GIMBAL_WEIGHT` / `MOMENT_ARM` / `OFFSET_ANGLE` | `robot_def.h` | 重力补偿，标定前为 0 |
| `GIMBAL_PITCH/YAW_TORQUE_LIMIT` | `robot_def.h` | 力矩限幅，3D 打印云台取小值 |
| `VISION_SCAN_PITCH_STEP` | `robot_def.h` | 扫描速度，与任务频率相关 |
