# USB CDC 视觉指令波形测试

`vision_cdc_wave_test.py` 通过 USB CDC 向电控发送当前工程使用的 29 字节 `SP` 帧，适合在不上视觉程序的情况下测试电控接收、CRC 和云台指令跟踪。

## 帧格式

| 偏移 | 长度 | 内容 |
| ---: | ---: | --- |
| 0 | 2 | 固定帧头 `53 50`（ASCII `SP`） |
| 2 | 1 | `mode`：0 空闲，1 自瞄不发射，2 自瞄并允许发射 |
| 3 | 4 | `yaw`，小端 `float`，弧度 |
| 7 | 4 | `yaw_vel`，弧度/秒 |
| 11 | 4 | `yaw_acc`，弧度/秒² |
| 15 | 4 | `pitch`，弧度 |
| 19 | 4 | `pitch_vel`，弧度/秒 |
| 23 | 4 | `pitch_acc`，弧度/秒² |
| 27 | 2 | CRC16，小端，覆盖偏移 0 到 26 |

帧尾没有额外的固定字节，最后两个字节就是 CRC16。脚本在发送前会检查帧长和 CRC；CRC 初值为 `0xFFFF`，使用反射多项式 `0x8408` 的标准逐位算法，与 `modules/algorithm/vision_crc.c` 固件一致。

## 安装与运行

```powershell
python -m pip install pyserial

# 先只生成一帧，不打开串口
python .\AI\py\vision_cdc_wave_test.py --port COM7 --dry-run

# 70 Hz、偏航正弦波，幅值 5°，周期 4 s
python .\AI\py\vision_cdc_wave_test.py --port COM7 --rate 70 --wave sine

# 50 Hz、偏航方波，幅值 ±10°，不发送速度前馈
python .\AI\py\vision_cdc_wave_test.py --port COM7 --rate 50 --wave square `
    --axis yaw --amplitude-deg 10 --period 4
```

`--axis` 可选 `yaw`、`pitch` 或 `both`；`--amplitude-deg`、`--offset-deg` 等便于调试时仍以度输入，脚本会转换成协议要求的弧度。`--duration 10` 可让测试运行 10 秒，省略或设为 0 则持续运行，按 `Ctrl+C` 停止。

默认 `--mode 1`，只允许位置控制而不允许开火。只有确认机构安全、且确实需要验证开火链路时才使用 `--mode 2`。

USB CDC 的波特率不参与实际 USB 传输，`--baud` 只是满足 pyserial 接口，默认值为 115200。
