# 视觉通信 `Command` 字段结论

## 当前代码关系

视觉端的 `Command` 不是直接发送到串口的协议帧，而是视觉程序内部的业务结构体。实际通信链路是：

```text
Command
  -> CBoard1::send(const Command&)
  -> SendPacket（48 字节串口帧）
  -> USART
  -> STM32 Vision_Recv_s（48 字节）
```

STM32 的 `Vision_Recv_s` 与视觉端的 `SendPacket` 字段顺序一致：

```text
0xA5
flags
x
y
z
yaw
vx
vy
vz
v_yaw
r1
r2
dz
CRC16（低字节在前）
```

## 实际字段映射

视觉端在 `cboard1.cpp` 中将 `Command` 映射到发送帧：

| `Command` 字段 | 串口帧字段 | STM32 接收字段 |
|---|---|---|
| `tracking` | `packet.tracking` | `Vision_Recv_s.tracking` |
| `id` | `packet.id` | `Vision_Recv_s.id` |
| `armors_num` | `packet.armors_num` | `Vision_Recv_s.armors_num` |
| `target_x` | `packet.x` | `Vision_Recv_s.x` |
| `target_y` | `packet.y` | `Vision_Recv_s.y` |
| `target_z` | `packet.z` | `Vision_Recv_s.z` |
| `target_yaw` | `packet.yaw` | `Vision_Recv_s.yaw` |
| `target_vx` | `packet.vx` | `Vision_Recv_s.vx` |
| `target_vy` | `packet.vy` | `Vision_Recv_s.vy` |
| `target_vz` | `packet.vz` | `Vision_Recv_s.vz` |
| `target_v_yaw` | `packet.v_yaw` | `Vision_Recv_s.v_yaw` |
| `r1` | `packet.r1` | `Vision_Recv_s.r1` |
| `r2` | `packet.r2` | `Vision_Recv_s.r2` |
| `dz` | `packet.dz` | `Vision_Recv_s.dz` |

## 关键问题

`CBoard1::send(bool control, bool fire, float yaw, ..., float pitch, ...)` 这个重载中：

```cpp
Command command;
command.control = control;
command.shoot = fire;
command.yaw = yaw;
command.pitch = pitch;
command.tracking = control;
send(command);
```

它没有给下面这些真正参与串口帧组装的字段赋值：

```cpp
command.target_x
command.target_y
command.target_z
command.target_vx
command.target_vy
command.target_vz
command.target_yaw
command.target_v_yaw
```

因此，如果实际运行路径调用的是这个重载，这些字段会保持结构体默认值：

```text
target_x     = 0
target_y     = 0
target_z     = 0
target_vx    = 0
target_vy    = 0
target_vz    = 0
target_yaw   = 0
target_v_yaw = 0
```

注意：这些字段不是“没有发送”，而是“被发送了，但发送值为默认的 0”。

此外，以下字段不会被 `send(const Command&)` 写入 `SendPacket`：

```cpp
command.control
command.shoot
command.yaw
command.pitch
command.horizon_distance
```

其中 `command.yaw` 和 `command.pitch` 当前只用于兼容接口或日志，不能直接作为 STM32 收到的 `target_yaw` 和目标位置数据。

其他默认值为：

```text
r1          = 0.12
r2          = 0.12
dz          = 0
id          = 0
armors_num  = 4
tracking    = control
```

## 与 DMA 问题的区分

这份字段映射问题与 DMA 是两件事：

- `vision_debug_parse_ok_cnt` 增加，但 `x/y/z/yaw` 等值为 0 或不正确：优先判断为视觉端 `Command` 字段没有正确填充。
- `vision_debug_rx_callback_cnt` 增加，`vision_debug_crc_fail_cnt` 也增加：优先检查 STM32 `ReceiveToIdle_DMA` 是否因 IDLE 提前回调、导致 48 字节固定帧被拆开。
- `vision_debug_rx_callback_cnt == 0`：才重点检查 USART、波特率、线路、DMA 或中断配置。

因此，之前 USART + DMA 项目能够正常运行，并不能证明当前数据字段一定正确；当前最明确的逻辑风险是 `Command` 到 `SendPacket` 的字段填充，而不是 DMA 本身。

## 当前结论

如果实际使用的是上述兼容重载，那么视觉端发送给 STM32 的目标位置、目标 yaw 和速度字段很可能全部是默认值 0。STM32 仍然可能收到完整帧并通过 CRC，但业务层读取到的数据会是错误或全零。

这份结论只记录分析结果，没有修改 C/C++ 源码，也没有提交代码。
