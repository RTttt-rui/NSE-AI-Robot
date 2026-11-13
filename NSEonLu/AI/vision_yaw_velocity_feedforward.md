# 视觉Yaw速度前馈与接收时间戳

2026-11-13，适配移植外部仓库 `D:/desktop/NSE team/NSEonLu` 的提交 `eabc8764031879fb6e3bc460eff32f0049b78e6b`。目标为当前双板上板工程；七槽拨弹盘独立提交为 `0cd590d`。

## 当前实现

视觉29字节接收协议不变。协议 `yaw_vel` 单位为rad/s，接收层转换为运行时deg/s；CMD处理方向、增益和限幅，再转换为现有IMU速度环使用的rad/s：

```text
ff_rad_s = clamp(yaw_vel_deg_s * VISION_YAW_FF_DIR * 0.8, -180, 180) * pi/180
速度环参考 = 现有位置环输出 + ff_rad_s
```

- 直接使用视觉目标速度。合法0速度输出0，不以位置差分替代；非有限值不注入。
- `VisionCommitFrame` 在接收合法帧时记录 `HAL_GetTick()`，帧数据、序号、接收时刻在同一顺序锁内发布；`VisionGetTimedSnapshot` 一致复制它们。
- 原 `VisionGetSnapshot` 保留为兼容包装接口。接收时刻是本机收到数据的时刻，不是曝光时刻，不能消除视觉计算与传输延迟。
- 控制超时按实际接收年龄50ms判断；CMD首次观察到已经过期的新序号不会给它续期。HAL tick回绕采用无符号差值。
- 进入视觉仍等待新帧；退出、目标失效、快照失败或离线时前馈清零。归中、手动与停止沿用现有清零及停机流程；边界外向前馈仍受软件限位抑制。

## 合入参数及范围

| 参数 | 移植前 | 当前 |
| --- | --- | --- |
| `VISION_YAW_FF_K` | 0 | 0.8 |
| `VISION_YAW_FF_MAX` | 1000deg/s，前馈关闭 | 180deg/s，增益后限幅 |
| Yaw速度环 `Kp` | 50 | 60，按用户要求一并合入 |
| Yaw速度环 `Ki` / `Kd` | 0 / 0 | 保持0 / 0 |

外部提交原说明中的增益表曾写0.5，但实际提交源码为0.8，本次以源码为准。该提交也包含日志频率调整等附带内容；本轮日志仍保持当前版本频率，双板授权与停止恢复流程保持当前实现。拨弹盘七槽、方向、电流检测和电流环参数不受本次视觉移植影响。

来源 `0cd590d` 的关闭前馈参数、旧超时语句与旧快照实现在注释或默认关闭代码中保留，供后续对照。

## 验证状态

- 已实现：直接yaw_vel前馈、同帧真实接收时刻、Yaw速度环Kp=60。
- 已编译：`cmake --build NSEonLu/build/unified --parallel 8` 退出0，保留 `-Wall -Werror`，ELF/HEX/BIN均生成，BIN为99,940字节；既有newlib占位链接警告未阻断构建。
- 离线回归：`python scripts/test_board_link.py` 通过；上板 `test_vision_auto_aim.py`、`test_vision_timestamp.py`、`test_gimbal_limits.py`、`test_gimbal_handoff.py`、`test_yaw_mount.py`、`test_remote_channels.py` 全通过。原Yaw回归要求Kp=50时与旧版字节完全相同，本轮改为独立验证Kp=60，再以匹配增益基线验证归中极性、阻尼、速度前馈及停止。
- 已实机验证：尚未烧录或复测。外部提交本身不能作为当前双板版本跟踪效果已改善的证据。
