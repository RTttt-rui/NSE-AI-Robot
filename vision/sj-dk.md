 视觉 → 电控 串口通信对接说明

  本文档描述视觉端（sp_vision_25）通过串口发送给电控端的数据格式。

  1. 通信参数

  | 参数 | 值 |
  | :--- | :--- |
  | 串口设备 | /dev/ttyACM0 |
  | 波特率 | 115200 |
  | 数据位 | 8 |
  | 停止位 | 1 |
  | 校验位 | 无 |
  | 硬件流控 | 无 |
  | 发送频率 | 约 30-40 Hz |

  2. 数据帧格式

  视觉发送给电控的 SendPacket 是固定 48 字节的结构体，小端序，末尾 2 字节是 CRC16 校验。

  header(1) + flags(1) + x(4) + y(4) + z(4) + yaw(4)
  + vx(4) + vy(4) + vz(4) + v_yaw(4) + r1(4) + r2(4) + dz(4) + CRC16(2)
  偏移    字段    大小    说明
  0    header    1    固定 0xA5
  1    flags    1    位域，见下方定义
  2    x    4    目标在世界坐标系下的 x 坐标
  6    y    4    目标在世界坐标系下的 y 坐标
  10    z    4    目标在世界坐标系下的 z 坐标
  14    yaw    4    目标朝向，弧度
  18    vx    4    目标 x 方向速度
  22    vy    4    目标 y 方向速度
  26    vz    4    目标 z 方向速度
  30    v_yaw    4    目标旋转角速度，弧度/秒
  34    r1    4    装甲板模型参数
  38    r2    4    装甲板模型参数
  42    dz    4    高度差参数
  46    checksum    2    CRC16，小端序
  总长度：48 字节。

  3. flags 位域定义
  flags 是 1 字节，位域含义如下：

  位    名称    含义
  bit 0    tracking    0=未锁定目标，1=锁定目标
  bit 1-3    id    目标类型：0=前哨站，3=步兵，4=英雄，6=基地
  bit 4-6    armors_num    装甲板数量：2=平衡，3=前哨站，4=普通
  bit 7    reserved    保留，固定为 0
  示例：flags = 0x01 表示 tracking=1, id=0, armors_num=0。

  4. CRC16 校验
  算法：查表法，多项式 0x1021，初始值 0xFFFF。

  计算范围：从 header 到 checksum 之前的所有字节，即 frame[0] 到 frame[45]，共 46 字节。

  发送顺序：低字节先发送。

  C 实现（与视觉端完全一致）：

  c
  static const uint16_t CRC16_TABLE[256] = {
      0x0000, 0x1189, 0x2312, 0x329b, 0x4624, 0x57ad, 0x6536, 0x74bf,
      // ... 完整的 256 项表 ...
  };

  uint16_t calculateCRC16(const uint8_t* data, size_t len) {
      uint16_t crc = 0xFFFF;
      for (size_t i = 0; i < len; ++i) {
          crc = (uint16_t)(crc >> 8) ^ CRC16_TABLE[(crc ^ data[i]) & 0x00FF];
      }
      return crc;
  }
  完整的 256 项表见视觉端 io/protocol.cpp。

  5. 视觉端行为
  情况    tracking    x、y、z    yaw
  识别到目标    1    目标位置    目标朝向
  未识别到目标    0    0    0
  视觉端每帧都会发送 SendPacket，即使没有目标也会发送（tracking=0）。

  6. 示例数据帧
  假设识别到目标，tracking=1，目标位置 x=1.0, y=0.5, z=0.3，yaw=0.2：

  text
  A5 01 00 00 80 3F 00 00 00 3F 9A 99 99 3E CD CC 4C 3E ...
  （完整 48 字节，具体值取决于目标状态）

  7. 电控端需要做什么
  接收 48 字节数据，检查第一个字节是否为 0xA5。

  验证 CRC16，确保数据完整。

  解析 flags，提取 tracking、id、armors_num。

  解析 x、y、z、yaw 等字段，转换为云台控制指令。

  控制云台，让云台对准目标。

  8. 注意事项
  字节序：所有多字节数据都是小端序。

  CRC16 算法：必须和视觉端完全一致，否则校验失败。

  串口占用：串口同一时间只能被一个程序打开，调试时注意不要同时运行视觉和 VOFA+。

  9. 相关文件
  io/protocol.hpp：SendPacket 和 ReceivePacket 定义

  io/protocol.cpp：CRC16 实现

  io/cboard1.hpp、io/cboard1.cpp：串口收发实现

  io/command.hpp：Command 结构体定义放进去