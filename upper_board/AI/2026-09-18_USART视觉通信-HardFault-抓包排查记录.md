# USART 视觉通信、HardFault 与抓包排查记录

日期：2026-09-18  
项目分支：nsetr自瞄初步版本  
参考稳定提交：5c66239c3fd4f1a16aa618f1d2e5d2ecc0a182b

## 1. 排查范围与约束

本次排查保持原有通信方式：

- 使用 USART1；
- 波特率 115200，8N1；
- 使用现有 USART BSP 的 DMA 收发；
- 不改 USB CDC；
- 不改 BSP 层和 CubeMX/IOC 配置；
- 只处理 module/application 层的协议适配、数据填充和调试问题；
- 未提交 Git。

工程当前初始化位置为 application/cmd/robot_cmd.c：

~~~c
vision_recv_data = VisionInit(&huart1);
~~~

发送链路为：

~~~text
RobotCMDTask()
  -> VisionSetAltitude()
  -> VisionSetFlag()
  -> VisionSend()
  -> USARTSend(..., USART_TRANSFER_DMA)
~~~

## 2. 当前 SP 协议结构

当前 MCU -> 视觉发送结构体使用 #pragma pack(1)，固定 43 字节：

| 偏移 | 长度 | 字段 |
|---:|---:|---|
| 0 | 2 | header[2]，固定 53 50（ASCII SP） |
| 2 | 1 | mode |
| 3 | 16 | q[4]，小端 IEEE-754 float |
| 19 | 4 | yaw，弧度 |
| 23 | 4 | yaw_vel，弧度/秒 |
| 27 | 4 | pitch，弧度 |
| 31 | 4 | pitch_vel，弧度/秒 |
| 35 | 4 | bullet_speed |
| 39 | 2 | bullet_count |
| 41 | 2 | CRC16，小端 |

视觉 -> MCU 接收帧固定 29 字节，字段为 mode、yaw/yaw_vel/yaw_acc、pitch/pitch_vel/pitch_acc 和 CRC16。

新版协议没有单独的帧尾或长度字段，可靠接收依赖双字节帧头、固定方向长度和 CRC16。CRC 覆盖从 53 开始到 CRC 前一个字节，末尾两个字节低字节在前。

## 3. HardFault 根因

HardFault 反复出现在：

~~~c
EularAngleToQuaternion(yaw, pitch, roll, vision_send_data.q);
~~~

这不是 yaw/pitch 多除了一次 57，也不是 q[0] 野指针。由于结构体是 1 字节紧凑排列：

~~~text
vision_send_data.q 地址 = vision_send_data 基址 + 3
~~~

该地址不是 4 字节对齐地址。四元数函数会用浮点指令写入 float 数组，把 packed 成员地址直接作为 float * 输出可能触发 Cortex-M4/VFP 未对齐访问 HardFault。

当前处理方式：

~~~c
float quaternion[4];
EularAngleToQuaternion(yaw, pitch, roll, quaternion);

for (uint8_t i = 0u; i < 4u; ++i)
    VisionWritePackedFloat(&vision_send_data.q[i], quaternion[i]);
~~~

yaw、pitch、yaw_vel、pitch_vel、bullet_speed 也统一通过 VisionWritePackedFloat() 按字节写入 packed 结构体。这样保持线上 43 字节布局，同时避免未对齐浮点写。

结论：

- q[0] 不是野指针；
- 角度换算不会导致数组越界；
- 真正危险点是 #pragma pack(1) 后的未对齐浮点地址；
- 先写入普通对齐数组、再按字节拷贝，是当前布局下的正确做法。

## 4. 为什么 vision_send_data 会显示 <optimized out>

Makefile 当前是：

~~~make
DEBUG = 1
OPT = -Og
~~~

因此不是整个工程被高优化导致变量消失。此前工程中有两个同名变量：

~~~c
// modules/master_machine/master_process.c
static Vision_Send_s vision_send_data;   // 真实发送对象

// application/cmd/robot_cmd.c
static Vision_Send_s vision_send_data;   // 未使用的重复对象
~~~

CMD 层重复对象没有任何读写，可被链接器垃圾回收。若在 robot_cmd.c 上下文监视该名字，调试器命中的就是未使用副本，可能显示 <optimized out>；它不是 DMA 正在发送的对象。

已删除 application/cmd/robot_cmd.c 中的重复声明。重新编译后的 ELF 符号为：

~~~text
200094a0 0000002b b vision_send_data
~~~

这表示真实对象地址为 0x200094A0，大小 0x2B（43 字节），仍然存在。调试时应：

1. 在 master_process.c 的 VisionSetAltitude() 或 VisionSend() 内下断点；
2. 修改代码后让 Ozone/调试器重新加载最新 build/basic_framework.elf；
3. 不要在 robot_cmd.c 中把同名作用域变量当作模块层的文件私有 static 对象。

vision_recv_data 也要注意：robot_cmd.c 保存的是指针，master_process.c 保存的是真实结构体对象，同名但类型不同。

## 5. 抓包数据是否正常

粘贴数据的开头位于上一帧中间，不能从第一个 00 开始切帧。找到第一个完整 53 50 后，每 43 字节切一帧。

首个完整帧：

~~~text
53 50 01
DE E6 7E 3F  8E 0E 84 3B  07 8D BB 3D  C0 60 E6 3B
B3 A2 75 3C  00 00 00 00  82 35 1B 3C  00 00 00 00
00 00 00 00  00 00  7B DC
~~~

解析结果约为：

~~~text
长度          43 字节
mode          1
q             (0.9957103, 0.0040301, 0.0915776, 0.0070306)
q 模长平方    0.999891，接近单位四元数
yaw           0.0149924 rad，约 0.8590 deg
yaw_vel       0
pitch         0.0094732 rad，约 0.5428 deg
pitch_vel     0
bullet_speed  0
bullet_count  0
CRC           线值 0xDC7B，计算值 0xDC7B，通过
~~~

后续连续帧也符合相同结构：

| 帧 | CRC 线值 | CRC 计算值 | 结果 |
|---:|---:|---:|---|
| 1 | 0xDC7B | 0xDC7B | 通过 |
| 2 | 0x2316 | 0x2316 | 通过 |
| 3 | 0x9E84 | 0x9E84 | 通过 |

由此可以确认：

- 帧头 53 50 正常；
- 43 字节帧长正确；
- 四元数数值和模长正常；
- yaw/pitch 连续且合理；
- CRC16 连续通过；
- USART 发出的二进制帧结构正常。

抓包中的 yaw_vel、pitch_vel 为 0：云台静止时正常；若云台正在转动而仍为 0，应观察：

~~~text
gimbal_feedback_data.yaw_vel
gimbal_feedback_data.pitch_vel
gimbal_fetch_data.yaw_vel
gimbal_fetch_data.pitch_vel
~~~

gimbal 层当前从 yaw_motor->measure.speed_aps 和 pitch_motor->measure.speed_aps 填入 Gimbal_Upload_Data_s，再通过 PubPushMessage() 发布，CMD 层传给 VisionSetAltitude()。若上游监视值不为 0、抓包仍为 0，再继续查发送对象或 DMA 缓存。

bullet_speed 和 bullet_count 均为 0，说明发送时弹速上游为 BULLET_SPEED_NONE 或尚未更新；当前工程没有累计发弹计数，bullet_count 按代码固定发送 0。这不影响帧格式和 CRC。

## 5.1 与旧版 Command 结构体的关系

此前的 Command 结构体中有 target_x、target_y、target_z、target_yaw 等扩展字段。它属于旧版视觉控制数据模型，不等于当前 USART SP 发送结构体的字段。

当前 Vision_Send_s 的线上帧没有 target_x、target_y、target_z 这些成员；它发送的是四元数、yaw/pitch 及其速度、弹速和发弹计数。因此不能通过查看旧 Command 对象判断当前 43 字节帧是否已经填好。当前发送帧中需要重点监视的是 q[]、yaw、yaw_vel、pitch、pitch_vel 和 bullet_speed。

同理，当前接收函数也不再按旧版 x/y/z/vx/vy/vz 结构解释数据，而是按 29 字节 SP 接收帧解析 mode、yaw/pitch 角度、速度和加速度。若视觉端仍发送旧版帧，帧头、长度或 CRC 会不匹配，不能混用两套结构体。

## 6. 当前改动与验证

实际项目改动：

~~~text
application/cmd/robot_cmd.c
  删除未使用的重复 static Vision_Send_s vision_send_data

modules/master_machine/master_process.c
  增加 packed float 按字节写入
  避免把未对齐的 q 指针传给四元数函数
  yaw/pitch/速度/弹速统一按字节写入 packed 帧
~~~

未改动：

- Src/usart.c 的 USART1 配置；
- bsp/usart 串口服务实现；
- CubeMX/IOC；
- USB CDC；
- Git 提交历史。

已执行：

~~~text
make -j24
~~~

编译、链接、ELF/HEX/BIN 生成均成功。链接器只有既有的 newlib _close/_lseek/_read/_write 未实现警告，不是本次修改引入的错误。

验证结果：

~~~text
vision_send_data: 地址 0x200094A0，大小 43 字节
git diff --check: 通过（仅有换行符转换提示）
~~~

本记录完成时没有执行 Git commit。

## 7. 结论

1. 发送协议帧已经能生成正确的 43 字节 SP 帧，抓包 CRC 连续通过；
2. q 写入 HardFault 的根因是 packed 结构体中的未对齐浮点地址，不是野指针或角度除法次数；
3. <optimized out> 主要是 CMD 层同名未使用副本和调试作用域混淆，模块层真实发送对象仍在 ELF 中；
4. 速度字段为 0 要结合云台是否实际转动判断，当前消息总线填充链路已经存在；
5. USART1、115200、DMA 和原有 BSP 收发方式可以继续使用，不需要改成 USB CDC。
