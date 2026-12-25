# NavSerialSender

导航串口测试发送端,用于模拟ROS上位机按协议向下位机发送速度控制帧。

## 运行

导出的程序在:

```text
tools/nav_serial_sender/dist/NavSerialSender.exe
```

这是 .NET framework-dependent 程序,运行时请保持同目录下的 `NavSerialSender.dll`、`*.json` 文件与 exe 放在一起。

## 使用

1. 输入实际串口号,例如 `COM6`。
2. 点击 `打开串口`。
3. 使用 `vx`、`vy` 滑条设置速度,范围 `-2.50 ~ +2.50 m/s`。
4. 点击 `单次发送`,或设置发送周期后点击 `开始周期发送`。
5. `归零` 会将 `vx/vy` 置 0,串口打开时会立即发送零速帧。

## 协议

帧长固定 15 字节:

```text
0      : 0xA5
1..4   : vx float32 little-endian, m/s
5..8   : vy float32 little-endian, m/s
9..12  : vz float32 little-endian, 当前固定 0
13..14 : uint16 little-endian checksum, 前 13 字节累加
```

## 重新构建

```powershell
dotnet build tools\nav_serial_sender\NavSerialSender.csproj -c Release
dotnet publish tools\nav_serial_sender\NavSerialSender.csproj -c Release --no-restore -o tools\nav_serial_sender\dist
```
