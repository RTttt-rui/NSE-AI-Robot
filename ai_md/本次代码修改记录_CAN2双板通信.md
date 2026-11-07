# 本次代码修改记录：CAN2 双板通信与下板裁判接入

记录日期：2026-11-07。对应代码提交：`e338ae055e62f6e6fb9023ca37ed83f9e7e71a3f`。

提交说明：**实现 CAN2 双板通信并接入下板裁判系统**。

本文按实际已提交代码说明“改了哪些文件、为什么改、现在怎样运行”。协议和运行细节另见 [CAN2双板通信实现说明](CAN2双板通信实现说明_2026-11-07.md)；原始设计背景见 [双板通信建议](NSE项目双板通信建议_遥控器在底盘板.md)。

后续按要求在对应源码中保留了改造前的旧实现，采用默认关闭的条件编译区或注释。完整清单与验证结果见 [旧代码保留说明](旧代码保留说明_2026-11-07.md)。

## 1. 最终采用的需求

| 用户确认事项 | 当前代码处理 |
| --- | --- |
| 遥控器放下板 | 下板USART3真实接收，上板从CAN2读取遥控快照，不再初始化上板遥控UART |
| 下板控制LK大Yaw和四轮 | 保留本地CMD、LK Gimbal和Chassis，不改电机所属板卡 |
| 上板控制小Yaw、Pitch、摩擦轮、拨弹 | 保留上板Gimbal/Shoot和USB CDC视觉，本地执行闭环 |
| 使用CAN2通信 | 下→上 `0x311`，上→下 `0x312`，双向100Hz，普通CAN每物理帧最多8字节 |
| 裁判在下板 | USART6统一接收，向上板转发真实数据和逐类有效性 |
| 不要键鼠模式 | CMD移除键盘/鼠标模式；协议对应位置固定0，原模式值2拒收 |
| 继续用兜底转速 | 摩擦轮参考值保留8000；弹速可信性与标定阻断代码注释预留，本轮不执行 |
| 供电许可先只放字段 | 底盘/云台/发射供电位只解析、保存和转发，不用于启停或禁火 |
| 热量和底盘功率继续接入 | 上板逐发预留热量，下板使用有效裁判功率上限；无效时分别禁火/采用原80W降级值 |
| 详细注释、中文Git提交 | 共用协议、状态机、发送预算、数据时效和发射执行增加中文说明；代码已用中文提交并推送 |

两板CAN1仍分别控制各自的电机，不能因为板间使用CAN2就把两个CAN1电机网合并。下板CAN2超级电容仍用 `0x301/0x302`。

## 2. 修改前后对照

| 原状态 | 修改后 |
| --- | --- |
| 两套工程各有不同的同名控制结构 | 共用显式小端协议，两边引用同一份编解码源 |
| 上板仍等待本地USART3遥控 | 遥控由下板校验后跨CAN2转发 |
| 旧CANComm返回内部缓存指针 | ISR发布完整包，任务短临界区复制快照，再检查版本/序号/会话 |
| 通信在线和遥控输入有效混在一起 | CAN包序号与真实遥控采样序号分开，分别检查链路年龄与源数据年龄 |
| 底盘导航路径主要使用初始化默认功率 | 当前有效裁判功率上限进入功率管理；失效才使用80W降级配置 |
| 裁判状态缺少面向双板的分组时效快照 | 状态、热量、实测弹速分别更新时间，其他帧不能给旧热量续期 |
| 原连续拨弹直接下速度目标 | 逐发热量预留和执行token，拨盘位置动作完成后才接下一次请求 |
| 原上板也计算/发送底盘命令 | 上板旧底盘变量只作兼容，不再发布或发送给下板 |
| CMake原有告警和底盘C++源码缺失阻断构建 | 补齐共用源/C++语言与链接，处理阻断告警，保持 `-Wall -Werror` |

## 3. 新增的共用源码

所有路径相对于统一仓库根目录。

| 文件 | 具体职责与新增接口 |
| --- | --- |
| `common/board_link/board_protocol.h` | 定义下发/上行应用快照、协议常量、模式与有效位；运行时结构自然对齐，不直接作为线上内存布局 |
| `common/board_link/board_protocol.c` | `BPEncodeLower/Upper`、`BPDecodeLower/Upper` 显式打包/解包；`BPCRC8`校验；`BPSequenceNew`处理16位回绕；`BPRemoteUsable`检查源数据年龄 |
| 同上 | `BPLowerArmStep/BPUpperArmStep` 实现SAFE、请求、确认和恢复约束；`BPThermalUpdate/Reserve`实现单端热预算和预留 |
| `common/board_link/board_link.h` | 提供 `BoardLinkInit/Poll/Service`、上下行快照读取/发送接口和调试统计 |
| `common/board_link/board_link.c` | CAN2注册、CRC分片组包、20ms半包间隔检查、重复序号拒绝、100Hz发送、1ms整包邮箱等待预算、Bus-Off重试和旧缓存清理 |
| `common/board_link/nse_board_config.h` | 集中配置人工Yaw焦点、8000摩擦轮参考、热预算每发代价和最大请求频率；弹速上限字段预留 |

### 实际线包

- 下发payload **60字节**，外层加4字节，共64字节，拆成8个8字节物理帧。
- 上行payload **40字节**，外层加4字节，共44字节，拆成5个8字节和1个4字节物理帧。
- 外层为 `0x73 + payload长度 + payload + CRC8 + 0x65`。
- 下发56～59新增裁判输出许可、枪管标识和热量采样序号。键鼠预留字节24～30当前必须全0。
- 未知版本、错误长度、非法模式/范围、旧序号等不进入有效业务快照。实际完整偏移见编解码函数和实现说明。

## 4. 下板修改了什么

以下路径在 `NSE-AI-Roboat/` 下。

| 文件 | 修改内容 |
| --- | --- |
| `application/cmd/robot_cmd.c` | 重整下板CMD：初始化USART3遥控、USART1导航、USART6裁判和CAN2；读取上板状态，生成本地底盘/LK请求及对上板的模式/许可 |
| 同上 | 映射左开关下手动、中视觉、上停止；移除键鼠入口；保留右开关导航优先，最终统一用授权状态覆盖运动请求 |
| `application/robot_def.h` | 增加 `NSE_LOWER_BOARD`，说明旧 `ONE_BOARD` 只兼容本地应用调度；已有宏参数值保持原值 |
| `application/robot_task.h` | Daemon任务加入 `BoardLinkService()`，把恢复等待放在任务上下文而非接收中断 |
| `application/chassis/chassis.c` | 读取真实裁判状态设置功率上限，失效时回退原配置；按底盘类型条件编译运动学，避免未使用函数告警 |
| `application/gimbal/gimbal.c` | 清理注释中的旧零位数字，改为引用 `YAW_CHASSIS_ALIGN_ECD`；未修改LK控制增益、零位或电机方向 |
| `application/shoot/shoot.c` | 按下板角色排除遗留Shoot实现；下板仍不初始化/执行发射任务 |
| `modules/remote/remote_control.c/.h` | 在真实18字节接收帧通过通道/开关校验后才喂狗、更新源序号和时间；新增 `RemoteControlSnapshot()`一致读取接口 |
| `modules/referee/rm_referee.c/.h` | 单实例保护，新增 `RefereeBoardStatus` 与 `RefereeGetBoardStatus()`，分组时间戳/有效位、热量序号和裁判字段快照 |
| `modules/powercontrol/power_manager_api.cpp` | 接受有效0W限制；不再因原 `>0` 条件沿用旧功率值；拒绝非有限/负输入 |
| `bsp/can/bsp_can.c` | HAL接收返回值、标准数据帧和DLC检查；处理一条匹配帧后继续清空FIFO，避免遗留后续分片 |
| `modules/daemon/daemon.c/.h` | 修正初始计数覆盖，增加容量/空指针检查，失联只回调一次，重新喂狗后可再次通知 |
| `modules/BMI088/bmi088.c` | 清理未使用占位量造成的严格编译错误，保留原读取行为 |
| `Makefile`、`CMakeLists.txt` | 引用共用模块；CMake补C++编译和功率管理源码/链接 |

下板并未切成旧框架“只跑Chassis”的角色，因为本项目下板还必须接收遥控/导航，并本地运行LK控制。

## 5. 上板修改了什么

以下路径在 `NSEonLu/` 下。

| 文件 | 修改内容 |
| --- | --- |
| `application/cmd/robot_cmd.c` | 取消本地DBUS初始化和旧CANComm实例；使用 `AdaptRemote()`消费下板新遥控快照 |
| 同上 | 按下板指定模式生成本地小云台/发射请求；手动默认小Yaw保持0中心，Pitch可控；视觉沿用原目标转换 |
| 同上 | 最后统一检查授权、源输入新鲜度、归中、裁判状态与热量；发射前预留热量并发一次性token；反馈健康、归中、视觉年龄和动作结果 |
| 同上 | 供电许可字段不参与门控；弹速上限/标定可信性检查按要求放在注释块，当前不执行 |
| `application/robot_def.h` | 增加 `NSE_UPPER_BOARD`；内部发射命令新增授权、执行数量/token与来源会话字段，不改成线上原始结构 |
| `application/robot_task.h` | 加入CAN2维护入口 |
| `application/gimbal/gimbal.c/.h` | 新增 `GimbalFeedbackOnline()`，把真实电机反馈在线与是否归中分开；原归中/目标/PID保留 |
| `application/shoot/shoot.c/.h` | 新增反馈就绪、动作完成/故障接口；停止优先、token去重、左右反向速度换算、拨盘位置执行与超时处理 |
| `application/chassis/chassis.c` | 按上板角色排除遗留底盘应用实现，当前上板不接管四轮 |
| `bsp/can/bsp_can.c`、`modules/daemon/daemon.c/.h` | 与下板相应的接收防御/离线通知修正 |
| `modules/BMI088/bmi088.c`、`modules/motor/DJImotor/dji_motor.c`、`modules/motor/power_control.c` | 处理未使用调试占位变量引起的严格构建错误，不更改控制增益与电机方向 |
| `modules/referee/referee_task.c` | 补齐视觉云台模式的枚举分支，解决严格构建错误；上板不启用裁判UART/UI |
| `Makefile`、`CMakeLists.txt` | 加入共用协议/传输源码和头文件路径 |

原本上板函数中保留的底盘计算变量不再发布，不会覆盖下板导航或遥控目标。

## 6. 裁判系统当前如何参与

| 数据 | 来源/时效 | 当前用途 |
| --- | --- | --- |
| 机器人ID、热限、冷却量、功率上限、输出位 | 合法0x0201，当前有效期1000ms | 下板功率、上板热预算、视觉识别背景；输出位只保存/转发 |
| 当前热量 | 合法0x0202，当前有效期300ms | 上板逐发预算；只选17mm第一枪管 |
| 实测弹速 | 合法0x0207，同枪管/17mm、有限正值，当前有效期2000ms | 传给上板视觉估计；不当作规则允许的弹速上限 |
| 允许弹速上限 | 当前没有可靠解析来源，独立预留 | 不伪造有效位，当前不用于阻断发射 |

这些期限是代码当前配置起点，需按实际裁判发送周期验证。USART仍收到其他帧，不能让旧热量继续有效；过期热量不能用0代替真实可用额度。

## 7. 发射控制中实际改变的部分

1. 摩擦轮参考仍为 **8000**，按照已有左右电机反向标志核对反馈是否到速，未重新调PID。
2. 下板许可、上板归中、链路/遥控有效、裁判状态/热量有效时，才允许发射执行。供电位不在这个判断里。
3. 连发请求最大8Hz，但不是承诺实机达到8发/s。每发还受摩擦轮到速、热量和上一机械动作完成限制。
4. 原连续速度拨弹改为逐发位置动作：`拨盘输出轴分度 × 减速比` 换算到电机轴；结合反向标志换算驱动目标。
5. 每个token只消费一次；同一动作完成后重收到旧token也不再加目标。松拨轮/视觉撤销/失联会取消相关动作。
6. 每发预留当前配置10单位热量，留5单位裕量；同一裁判样本重发不能清除本地预留，不在两块板重复扣减。
7. 一次动作超10s置故障并停止；动作完成计数是编码器确认的拨弹动作，不是实际出膛弹数。

本轮不增加人工单发/三连发按键入口。注释中的弹速标定检查包含待实现的标定条件，不能直接去掉注释就当作完整功能。

## 8. 当前遥控模式速查

| 左开关 ＼ 右开关 | 上 | 中 | 下 |
| --- | --- | --- | --- |
| 上：停止 | 全车停止 | 全车停止 | 全车停止 |
| 中：视觉 | 视觉自瞄，底盘零速 | 导航+视觉自瞄 | 视觉自瞄，底盘零速 |
| 下：手动 | 手动底盘跟随大Yaw | 导航+上板手动 | 手动底盘小陀螺 |

右中导航具有下板输入优先级；右上/下的随动/小陀螺只在左下手动时进入。左中视觉且右非中时，下板生成零平移/旋转速度，大Yaw保持；上板自瞄仍可工作。

- 手动：左横大Yaw（右中导航时不生效），左纵Pitch，右摇杆底盘平移（导航时由USART1接管），小Yaw保持中心。
- 手动拨轮 `<-100` 开摩擦轮，`<-500` 请求连发，回中停止。
- 视觉模式发射请求来自视觉帧开火位，负向拨轮不直接控制发射；正向 `>300` 仍急停。
- 左开关上或拨轮 `>300` 为停止操作。运行后失联/故障恢复，要先停止，再回工作档且摇杆/拨轮中位至少200ms，重新握手。
- 未归中、板间/遥控失效或没有有效裁判状态/热量时，当前摩擦轮也不会启动；热量额度不足则不发放拨弹动作。

## 9. 新增和更新的测试

| 文件/入口 | 验证对象 |
| --- | --- |
| `scripts/test_board_link.py` | 新增测试的统一入口 |
| `tests/board_link/test_protocol.c` | 真实编解码黄金字节、拒收规则、序号回绕、源输入年龄、使能/重启/晚反馈、热预算 |
| `tests/board_link/test_transport.c` | 生产CAN2适配器的注册、分片/CRC、重复、半包/链路超时、恢复重试、boot失败禁用和限频发送 |
| `tests/board_link/test_referee.py` | 生产裁判缓冲解析器/CRC、单次注册、逐命令过期、热量序号和实测/允许弹速区分 |
| `tests/board_link/test_shoot.py` | 生产ShootTask的token去重、反向目标、8000参考、位置动作完成、松手/急停/超时 |
| `tests/board_link/mocks/` | 主机测试用CAN/UART/RTOS/RNG接口，不参与固件构建 |
| `NSEonLu/AI/tests/test_gimbal_handoff.py` | 更新适配真实CMD/Gimbal入口，增加CAN源年龄与当前裁判/兜底策略回归 |
| `NSEonLu/AI/tests/test_vision_auto_aim.py` | 改为按函数边界提取，继续测试原视觉模式、目标转换、限位与超时 |

原5个云台Python测试均通过。新测试编译的是生产模块或实际函数体，硬件接口为替身，不是实机测试。

## 10. 构建验证与产物

| 工程 | 构建方式 | 结果 | BIN大小 |
| --- | --- | --- | --- |
| 下板 | Makefile，空目录全量 | 通过 | 99,268字节 |
| 上板 | Makefile，空目录全量 | 通过 | 92,940字节 |
| 下板 | CMake，`--clean-first`严格全量 | 通过 | 102,332字节 |
| 上板 | CMake，`--clean-first`严格全量 | 通过 | 92,936字节 |

Makefile最终输出在各工程 `build/can2-final/`，CMake输出在 `build/can2-cmake/`；每套都有 `basic_framework.elf/.hex/.bin`。两种构建保留不同选项，因此不宣称BIN逐字节一致。固件产物和本机日志没有提交Git。

```powershell
# 仓库根目录，已有GNU Make、Arm GCC、Python和主机GCC时
python scripts/test_board_link.py
mingw32-make -C NSE-AI-Roboat all -j8 BUILD_DIR=build/can2-final
mingw32-make -C NSEonLu all -j8 BUILD_DIR=build/can2-final
```

详细本机日志/JSON在 `.git/local-migration/`。本次没有接线、烧录、实机CAN抓包或实际发射；拨盘机械分度、实际射频、RNG上电和通信抖动仍需台架确认。

## 11. 如何查本次代码差异

```powershell
# 完整文件清单与差异
git show --stat e338ae0
git diff 6d6860f e338ae0 -- common/board_link
git diff 6d6860f e338ae0 -- NSE-AI-Roboat/application/cmd/robot_cmd.c
git diff 6d6860f e338ae0 -- NSEonLu/application/cmd/robot_cmd.c
git diff 6d6860f e338ae0 -- NSEonLu/application/shoot/shoot.c
```

本次代码提交还更新了根README、目录指南、项目概览、原问题记录与设计建议的状态说明，用于区分“迁移时问题”“原方案草案”和“当前实际实现”。
