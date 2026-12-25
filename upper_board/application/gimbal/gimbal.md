# gimbal

> 2026-11-17当前配置：中档无视觉时，Yaw保持2700中心及1520～3894端点，周期2.5秒；Pitch新增−30°～+10°、4秒周期的正弦目标，继续经过原轨迹约束。有视觉时恢复原跟随。验证及历史见[轮扫与IMU接管记录](../../../ai_md/2026-11-16_中档编码器轮扫与IMU接管.md)。

> 2026-11-16当前配置：小Yaw机械归中改为2700，容差2677～2723；中档无视觉轮扫端点1520～3894，周期5秒。下方2600说明保留为历史，当前行为及验证见[轮扫与IMU接管记录](../../../ai_md/2026-11-16_中档编码器轮扫与IMU接管.md)。

## Yaw 上电零位（2600）

Yaw 单圈编码器 **2600** 定义为 **0°**。上电且控制使能后先自动归中，完成后自由、陀螺仪和视觉模式统一使用这一零位；之后角度误差和速度继续使用 IMU，切换模式不重复归中。零力矩/急停优先。

归中状态及坐标工具现已合并到 `gimbal.h`。已取消归中超时停止；达标立即放行，急停和电机离线仍停止。归中以编码器2577～2623内持续100 ms为完成判据，无角速度门槛。CMD保留摇杆目标，由gimbal在归中期间接管电机；归中位置环上限100，完成恢复现场配置的1000。控制状态通过2Hz的 `[MOTOR_REF]` 日志查看。

参数、坐标转换、状态、日志及验证说明见 [yaw_2600_zero.md](yaw_2600_zero.md)。



## 工作流程

初始化pitch和yaw电机以及一个imu。订阅gimbal_cmd消息（来自robot_cmd）并发布gimbal_feed话题。

1. 从消息中心获取gimbal_cmd话题的消息
2. 执行一次 yaw 2600 归中；等待/归中期间屏蔽正常目标，急停则关闭电机
3. 由设定的模式，进行电机反馈数据来源的切换，修改反馈数据指针，设置前馈控制数据指针等。
4. 设置反馈数据，包括yaw电机的绝对角度和imu数据
5. 推送反馈数据到gimbal_feed话题下

## 视觉自瞄模式（GIMBAL_VISION_MODE）

由 COD 哨兵自瞄移植。遵循框架约定：**视觉目标解算放在 `robot_cmd`，gimbal 只看 `yaw_ref` 和 `pitch_ref`**。

- `robot_cmd` 的 `VisionAutoAimSet()` 根据视觉数据解算参考值：
  - 有效新控制帧：以归中后的姿态计算视觉世界系绝对目标与当前单圈 yaw 的最短角差，再映射到当前多圈目标；pitch 按视觉方向系数映射。
  - 无目标：pitch 在 `VISION_SCAN_PITCH_MIN~MAX` 间往复扫描（哨兵搜索），yaw 保持当前指向。
- gimbal 收到 `GIMBAL_VISION_MODE` 后，使能电机、切换为 IMU 反馈（`OTHER_FEED`），调用 `DJIMotorSetRef` 跟随参考值。PID 由电机内置角度+速度串级环完成，**不复刻 COD 的手写 PID**。

## 重力补偿前馈

pitch 电机配置了电流前馈通道（`feedforward_flag = CURRENT_FEEDFORWARD`，`current_feedforward_ptr = &pitch_gravity_comp`）。`GimbalPitchGravityComp()` 每周期按 `t = m·g·r·cos(θ+φ)` 计算重力矩并写入 `pitch_gravity_comp`，对应 COD 的 `Compensation`。

- 物理参数 `GIMBAL_WEIGHT` / `GIMBAL_MOMENT_ARM` / `GIMBAL_OFFSET_ANGLE` 定义在 `robot_def.h`，**标定前置 0 即等效关闭**，标定后填入实测值。

## 力矩限幅

内环 `speed_PID.MaxOut` 限制最终驱动命令。yaw/pitch 的内环 `MaxOut` 由 `GIMBAL_YAW_TORQUE_LIMIT` / `GIMBAL_PITCH_TORQUE_LIMIT`（定义在 `robot_def.h`）设定；原始命令值不能直接解释为安培或牛米。位置环 `MaxOut` 限制速度目标，归中期间使用独立的临时上限。

- **3D 打印小云台务必先取小值实测**，确认动作柔和、不暴力后再逐步放开。可用 JLink RTT / Ozone 监视电机 `given_current` 确认限幅生效。

## 需要上机标定的参数

| 参数 | 位置 | 说明 |
|---|---|---|
| `vision.yaw` / `vision.pitch` 符号与比例 | `robot_cmd.c:VisionAutoAimSet` | 视觉误差到参考值的映射方向 |
| `GIMBAL_WEIGHT` / `MOMENT_ARM` / `OFFSET_ANGLE` | `robot_def.h` | 重力补偿，标定前为 0 |
| `GIMBAL_PITCH/YAW_TORQUE_LIMIT` | `robot_def.h` | 力矩限幅，3D 打印云台取小值 |
| `VISION_SCAN_PITCH_STEP` | `robot_def.h` | 扫描速度，与任务频率相关 |
