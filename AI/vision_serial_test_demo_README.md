# 固定帧视觉串口测试 demo

脚本：`AI/vision_serial_test_demo.py`

图形版脚本：`AI/vision_serial_gui_demo.py`

用途：用电脑模拟上位机，通过 USB 转 TTL 向 STM32 发送 `Vision_Recv_s` 固定帧。

## 连接

- USB-TTL TX -> STM32 视觉串口 RX
- USB-TTL RX -> STM32 视觉串口 TX，可不接，只发数据时不需要
- GND -> GND
- 电平确认用 3.3V TTL，不要接 RS232 电平

## 运行

先安装 pyserial：

```powershell
pip install pyserial
```

查看端口号后运行：

```powershell
python .\AI\vision_serial_test_demo.py --port COM7 --baud 115200
```

图形显示版：

```powershell
python .\AI\vision_serial_gui_demo.py --port COM22 --baud 921600
```

图形版左侧显示电脑发给 STM32 的模拟目标，右侧会尝试解析 STM32 回传的 `0x5A` 姿态包。如果你只接 USB-TTL 的 TX 到 STM32 RX，右侧会显示没有回传；如果再接 USB-TTL RX 到 STM32 TX，就能看到板子回传的 yaw/pitch/roll。

如果 STM32 串口配置是 921600：

```powershell
python .\AI\vision_serial_test_demo.py --port COM7 --baud 921600 --hz 50
```

## 默认发送内容

- 48 字节固定帧
- 帧头：`0xA5`
- `tracking = 1`
- `id = 3`
- `armors_num = 1`
- `x = 5.0m`
- `y` 按正弦缓慢变化
- `z = 0.2m`
- `yaw` 按正弦规律变化，单位为角度
- `v_yaw` 为 yaw 的角速度，单位为 deg/s
- 末尾 CRC16 低字节在前

## 常用参数

```powershell
python .\AI\vision_serial_test_demo.py --port COM7 --baud 115200 --hz 100 --amp-yaw 15 --period 6
```

- `--hz`：发送频率
- `--amp-yaw`：yaw 角度摆动幅值，单位 deg，最大会限制到 `60`，也就是发送角度范围 `-60 deg ~ +60 deg`
- `--period`：yaw 正弦周期，单位 s，数值越大速度越慢；默认 `4.0`
- `--x`：目标前向距离，单位 m
- `--y-amp`：目标左右正弦幅值，单位 m
- `--z`：目标高度，单位 m
- `--no-target-every 5`：每 5 秒发送 0.5 秒无目标帧，用于测试回退扫描

速度调节：

- 角度范围：改 `--amp-yaw`，例如 `--amp-yaw 60` 表示最大正负 60 度
- 速度快慢：改 `--period`，例如 `--period 6` 比默认更慢，`--period 2` 更快
- 峰值角速度约等于 `amp_yaw * 2 * pi / period`，默认 `60 * 2 * pi / 4 = 94.2 deg/s`

示例：

```powershell
python .\AI\vision_serial_test_demo.py --port COM7 --baud 115200 --no-target-every 5
```
