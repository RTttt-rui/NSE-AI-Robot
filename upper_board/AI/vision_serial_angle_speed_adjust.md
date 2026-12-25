# 视觉串口测试角度和速度调整说明

## 当前设置

- 最大 yaw 角度：`-60 deg ~ +60 deg`
- 默认 yaw 正弦周期：`4.0 s`
- 默认峰值角速度：约 `94.2 deg/s`
- Python 发送给 STM32 的 `yaw` 单位：`deg`
- Python 发送给 STM32 的 `v_yaw` 单位：`deg/s`
- STM32 回传给 Python 的 `yaw/pitch/roll` 单位：`deg`

相关代码位置：

- `AI/vision_serial_test_demo.py`
  - `MAX_YAW_DEG = 60.0`
  - `DEFAULT_PERIOD_S = 4.0`
- `AI/vision_serial_gui_demo.py`
  - GUI 默认读取 `DEFAULT_PERIOD_S` 和 `MAX_YAW_DEG`
- `application/cmd/robot_cmd.c`
  - `vision_recv_data->yaw` 按锁定基准附近的角度目标偏移处理
  - `atan2f()` 算出来的 pitch 会乘 `RAD_TO_DEG` 转成角度
- `modules/master_machine/master_process.h`
  - 视觉协议字段注释已标明 `deg` / `deg/s`

## 单位说明

当前视觉协议统一使用角度制：

| 字段 | 方向 | 单位 |
| --- | --- | --- |
| `Vision_Recv_s.yaw` | Python -> STM32 | `deg` |
| `Vision_Recv_s.v_yaw` | Python -> STM32 | `deg/s` |
| `Vision_Send_s.yaw` | STM32 -> Python | `deg` |
| `Vision_Send_s.pitch` | STM32 -> Python | `deg` |
| `Vision_Send_s.roll` | STM32 -> Python | `deg` |

注意：C 语言里的 `atan2f()` 返回值是弧度，必须乘 `57.295779513f` 才是角度。

## 最短路径处理

STM32 端现在会把 Python 发来的 yaw 当作“锁定目标时基准角附近的目标偏移”，不是每一帧都用 `当前 yaw + yaw`。

处理流程：

```text
1. 第一次识别到目标时，记录当前云台 yaw 为 vision_yaw_base
2. Python 发送 yaw，例如 +60 deg
3. 目标角 = vision_yaw_base + yaw
4. 用最短路径把目标角映射到当前 yaw 附近的多圈角
```

这样可以避免：

```text
错误做法：目标角 = 当前 yaw + yaw
```

如果 Python 一直发送 `+60 deg`，错误做法会导致云台每一帧都认为目标还在当前角度前方 60 度，于是持续越转越大。

## 运行时调整

图形版示例：

```powershell
python .\AI\vision_serial_gui_demo.py --port COM22 --baud 921600 --amp-yaw 60 --period 4
```

GUI 运行时：

- 终端会打印每个有效 STM32 回传帧：`yaw_abs/yaw_rel/pitch/roll/sent_yaw`
- GUI 历史曲线下方会显示当前发送 yaw 和当前回传 yaw
- 底部状态栏 `TX N frames` 持续增加，说明 Python 还在发送
- 如果 `TX` 增加但 STM32 退出视觉模式，通常是 STM32 没有连续收到有效 CRC 帧，或 `VisionIsOnline()` 判定短暂离线

命令行版示例：

```powershell
python .\AI\vision_serial_test_demo.py --port COM22 --baud 921600 --amp-yaw 60 --period 4
```

## 参数含义

- `--amp-yaw`：yaw 角度摆动幅值，单位是 `deg`
- `--period`：yaw 正弦周期，单位是 `s`

例如：

- `--amp-yaw 60`：角度范围是 `-60 deg ~ +60 deg`
- `--amp-yaw 30`：角度范围是 `-30 deg ~ +30 deg`
- `--period 6`：比默认 `4` 更慢
- `--period 2`：比默认 `4` 更快

## 速度计算

发送的 yaw 是正弦运动：

```text
yaw = amp_yaw * sin(2 * pi * t / period)
```

峰值角速度约等于：

```text
v_yaw_max = amp_yaw * 2 * pi / period
```

常用配置参考：

| amp-yaw | period | 角度范围 | 峰值角速度 |
| --- | --- | --- | --- |
| 60 | 4 | -60 deg ~ +60 deg | 94.2 deg/s |
| 60 | 6 | -60 deg ~ +60 deg | 62.8 deg/s |
| 60 | 8 | -60 deg ~ +60 deg | 47.1 deg/s |
| 30 | 4 | -30 deg ~ +30 deg | 47.1 deg/s |

## 直接改默认值

如果不想每次运行都加参数，可以直接改：

```python
MAX_YAW_DEG = 60.0
DEFAULT_PERIOD_S = 4.0
```

位置在：

```text
AI/vision_serial_test_demo.py
```

调整建议：

- 想限制最大角度：改 `MAX_YAW_DEG`
- 想默认更慢：把 `DEFAULT_PERIOD_S` 改大，例如 `6.0` 或 `8.0`
- 想默认更快：把 `DEFAULT_PERIOD_S` 改小，例如 `2.0`
