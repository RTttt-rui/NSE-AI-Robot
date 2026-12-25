# 目录与文件说明

本说明按 2026-11-07 仓库实际文件整理，目录名已同步为 2026-12-25 重命名后的 `lower_board/` 与 `upper_board/`。路径区分大小写；下面的“工程根目录”指 `lower_board/` 或 `upper_board/`，不是统一仓库的外层根目录。

目录存在不代表对应功能正在运行：先核对 `application/robot_def.h` 的宏、初始化调用和 Makefile 源文件列表。第三方代码按组件解释，不逐个列出 HAL / CMSIS 头文件。

当前CAN2实现请同时阅读 [实现说明](../ai_md/CAN2双板通信实现说明_2026-11-07.md)。旧框架目录保留，但当前板间传输已由共用模块承担。

## 1. 统一仓库外层

| 路径 | 用途 |
| --- | --- |
| `lower_board/` | 底盘 / 导航固件工程（原 `NSE-AI-Roboat`） |
| `upper_board/` | 云台 / 视觉固件工程（原 `NSEonLu`） |
| `ai_md/` | 跨项目分析、参考协议、验证结论与待办；问题记录统一放这里 |
| `docs/PROJECT_OVERVIEW.md` | 两工程职责、代码分层与配置差异 |
| `docs/GIT_WORKFLOW.md` | 单仓库管理与按项目提交的约定 |
| `docs/VSCODE_GIT.md` | VS Code 中暂存、提交、推送的步骤 |
| `docs/MIGRATION.md` | 原分支、HEAD、历史导入与本地恢复材料 |
| `scripts/build.ps1` | 分别调用两个工程的CMake，不执行烧录；CAN2接入后严格构建已通过 |
| `scripts/test_board_link.py` | 共用协议、真实CAN2适配器、裁判解析和拨弹执行的主机测试入口 |
| `common/board_link/` | 两板共用的线协议、序号/授权/热预算、CAN2分片和恢复及配置 |
| `tests/board_link/` | 主机测试、假CAN/UART/电机接口与故障注入 |
| `NSE-AI-Robot.code-workspace` | VS Code 同时显示根目录、下板、上板三个文件夹视图（`repository` / `lower_board (下板)` / `upper_board (上板)`）；三个视图共用一个 Git 仓库 |
| `.gitignore` | 全仓库后续文件跟踪规则，子工程的 `.gitignore` 也继续生效 |
| `LICENSE`、`THIRD_PARTY_NOTICES.md` | 原许可文本、来源与组件许可说明 |
| `.git/` | 本地 Git 对象、索引、分支和远程配置；不会成为远程源码文件 |
| `.git/local-migration/` | 仅本机保存的原仓库 bundle、补丁、哈希清单、构建与测试日志 |
| `.git/legacy-repositories/` | 迁移前两边的原 Git 元数据备份，当前不再管理子工程工作区 |

本地可能还看到 `.venv/`、`build/`、`.idea/`、`__pycache__/` 等目录，它们是环境、输出或缓存，不属于新仓库当前跟踪的源码结构。空的 `.agents/` 目录也不会被 Git 单独保存。

## 2. `application/`：机器人业务与控制任务

两边都有此层，但控制参数和算法分别维护。

| 路径 | 作用与重点文件 |
| --- | --- |
| `robot_def.h` | 板型选择、视觉 / 导航宏、机械与控制参数、模式枚举及模块间消息结构 |
| `robot.c`、`robot.h` | `RobotInit()` 初始化入口与 `RobotTask()` 周期应用调用 |
| `robot_task.h` | `OSTaskInit()` 与 FreeRTOS 各任务入口实现；原项目把部分实现直接放在此头文件中 |
| `cmd/robot_cmd.c` | 接收遥控、视觉等输入，选择控制模式，向底盘 / 云台 / 发射发布命令；底盘工程还处理导航和裁判信息入口 |
| `chassis/chassis.c` | 运动学、跟随 / 自旋、轮速目标和底盘控制 |
| 底盘 `chassis/chassis_power_adapter.*` | 底盘应用与功率管理模块之间的接口 |
| `chassis/mecanum.h`、`steering.h` | 当前为空的底盘类型占位头文件；实际计算看 `chassis.c` |
| 云台 `chassis/balance.h` | 空的平衡底盘占位头文件 |
| `gimbal/gimbal.c`、`gimbal.h` | Yaw / Pitch 控制及相关状态；云台工程 `gimbal.h` 中含归中状态机辅助实现 |
| 云台 `gimbal/yaw_2600_zero.md` | 2600 编码器零位、归中过程与调试记录 |
| `shoot/shoot.c`、`shoot.h` | 摩擦轮、拨弹电机和发射模式；底盘源码含强制拨弹测试段，但当前 `robot.c` 的发射初始化 / 周期调用已注释，见 `ai_md` 问题记录 |
| `application.md`、`APP层应用编写指引.md` 与各模块 `.md` | 框架层设计说明与阅读资料 |

查参数先看 `robot_def.h`；查模式判断先看 `cmd/`；查实际电机目标计算再看 `chassis/`、`gimbal/` 或 `shoot/`。

## 3. `bsp/`：板级支持包

BSP 封装 STM32 外设接口，供模块注册实例和收发数据。修改接线或外设时，需结合 `Src/` 中 CubeMX 初始化一起检查。

| 子目录 / 文件 | 作用 |
| --- | --- |
| `can/` | CAN 实例注册、发送、接收分发；云台工程另含 CAN 配置分析 |
| `usart/` | UART / USART 实例、DMA 与回调等封装 |
| `usb/` | USB 相关 BSP 接口，结合 `Src/usbd_cdc_if.c` 和视觉模块检查实际链路 |
| `spi/` | SPI 设备通信接口 |
| `iic/` | I²C 通信接口，保留原目录名 `iic` |
| `gpio/` | GPIO 与外部中断封装 |
| `adc/` | ADC 采样接口 |
| `pwm/` | PWM 输出接口 |
| `dwt/` | Cortex-M DWT 计时、延时和周期测量 |
| `flash/` | Flash 读写相关支持 |
| `log/` | 日志接口与输出支持 |
| `jscope/` | JScope 调试数据支持 |
| `bsp_init.h` / 云台 `bsp_init.c` | BSP 总初始化。底盘工程的实现放在 `bsp_init.h` 中，云台工程使用单独 `.c` 文件 |
| `bsp_tools.*`、`bsp.md` | 公用辅助逻辑与层级说明 |

## 4. `modules/`：可组合的设备与算法模块

### 电机与算法

| 路径 | 作用 |
| --- | --- |
| `motor/motor_def.h` | 电机类型、控制模式和通用配置定义 |
| `motor/motor_task.*` | 周期电机控制与调用入口 |
| `motor/DJImotor/` | DJI 电机反馈、控制与 CAN 报文 |
| `motor/DMmotor/` | 达妙电机协议支持 |
| `motor/HTmotor/` | 海泰 HT04 电机驱动与资料 |
| `motor/LKmotor/` | LK 电机驱动、CAN 协议和示例说明；底盘工程还含 LK Yaw 迁移记录 |
| `motor/servo_motor/` | 舵机接口与说明 |
| `motor/step_motor/` | 步进电机预留目录，当前 `step_motor.c/.h` 为空 |
| `algorithm/controller.*` | PID 等控制计算 |
| `algorithm/kalman_filter.*`、`QuaternionEKF.*` | 滤波与四元数 EKF 算法 |
| `algorithm/crc8.*`、`crc16.*` | CRC 校验工具 |
| `algorithm/user_lib.*` | 数学与数据处理辅助函数 |
| 底盘 `algorithm/jam_detector.*` | 卡弹检测模块；是否启用看发射任务的条件编译 |
| 底盘 `algorithm/smoother.*` | 平滑处理参考实现；`.cpp` 不在当前底盘 Makefile 的 `CXX_SOURCES` 中，不能仅因存在就认为已编入固件 |
| 云台 `algorithm/vision_crc.*` | 视觉协议校验实现 |

### 通信、感知与辅助模块

| 路径 | 作用 |
| --- | --- |
| `message_center/` | 板内发布订阅，使命令和执行模块通过消息交换数据 |
| `can_comm/` | 历史CAN封包代码保留；当前两板应用不再注册其旧实例，使用共用BoardLink |
| `master_machine/` | 上位机 / 视觉通信处理，含 `master_process.*` 与 `seasky_protocol.*` 等实现 |
| `remote/` | 遥控器 DBUS 数据解析与状态 |
| `referee/` | 裁判串口接收解析、协议结构、CRC 与 UI |
| `imu/` | `ins_task.*` 姿态解算任务及历史 BMI088 驱动；云台另有 `gimbal_frame.h` 坐标变换 |
| `BMI088/` | BMI088 传感器驱动、寄存器和器件资料；与历史 `imu/` 驱动并存 |
| `ist8310/` | IST8310 磁传感器支持 |
| `super_cap/` | 超级电容通信接口 |
| `daemon/` | 设备在线检测和异常回调 |
| `alarm/` | 蜂鸣器提示 |
| `oled/` | OLED 显示驱动和字库 |
| `bluetooth/` | HC-05 蓝牙通信支持 |
| `TFminiPlus/` | TFmini Plus 测距支持 |
| `encoder/` | 当前主要是待扩展编码器模块的说明 |
| `standard_cmd/` | 标准命令模块预留；当前 `std_cmd.c/.h` 为空 |
| `unicomm/` | 通用通信模块预留；当前 `unicomm.c/.h` 为空，`.md` 保留设计说明 |
| `general_def.h`、`module.md` | 公共常量 / 定义和模块层设计说明 |

### 仅底盘工程具有的扩展

| 路径 | 作用 |
| --- | --- |
| `navigation/navigation_usart.*` | USART 导航速度输入及裁判状态回传，当前导航注册到 USART1 |
| `navigation/裁判系统信息回传协议.md` | 回传协议说明 |
| `powercontrol/power_manager.cpp/.h` | C++ 电机功率模型与底盘功率分配 |
| `powercontrol/power_manager_api.cpp/.h` | 将 C++ 功率管理功能提供给 C 框架的桥接接口 |
| `powercontrol/Fitting.py`、`parse_rtt.py` | 功率模型数据拟合、RTT 数据解析工具 |
| `powercontrol/Scripts/` | 原工程保留的 Python 环境启动辅助文件，不是 STM32 固件任务 |
| `powercontrol/rtt_log.txt` | 原有 RTT 数据记录，按采集背景解释，不是源代码 |
| `memory/power_manager_integration.md` | 功率管理接入位置与实现记录 |

## 5. `Src/`、`Inc/`、驱动与中间件

| 路径 | 作用 |
| --- | --- |
| `Src/main.c`、`Inc/main.h` | MCU 程序入口、全局引脚等定义和主初始化流程 |
| `Src/freertos.c`、`Inc/FreeRTOSConfig.h` | RTOS 接入与内核配置；应用任务创建还需看 `application/robot_task.h` |
| `Src/can.c`、`usart.c`、`spi.c`、`i2c.c`、`tim.c` 等 | 外设实例与底层初始化；对应声明通常在 `Inc/` |
| `Src/stm32f4xx_it.c`、`Inc/stm32f4xx_it.h` | 中断服务入口 |
| `Src/stm32f4xx_hal_msp.c` | HAL 外设底层时钟、GPIO 与相关初始化 |
| `Src/system_stm32f4xx.c`、`stm32f4xx_hal_timebase_tim.c` | 系统时钟支持与 HAL 时间基准 |
| `Src/usb_device.c`、`usbd_conf.c`、`usbd_desc.c`、`usbd_cdc_if.c` | USB Device 初始化、配置、描述符及 CDC 接口 |
| `Inc/stm32f4xx_hal_conf.h` | HAL 模块启用和基础配置 |
| `Drivers/CMSIS/Include/` | Cortex-M 内核、指令及核心接口头文件 |
| `Drivers/CMSIS/Device/ST/STM32F4xx/` | STM32F4 设备定义与启动 / 系统支持 |
| `Drivers/STM32F4xx_HAL_Driver/Inc/`、`Src/` | ST HAL 驱动头文件和实现 |
| `Middlewares/ST/ARM/DSP/Include/`、`Lib/` | DSP 接口和预编译 `.a` 库；库是构建输入，不能按产物删除 |
| `Middlewares/ST/STM32_USB_Device_Library/` | USB Device Core / CDC 等类支持 |
| `Middlewares/Third_Party/FreeRTOS/Source/` | FreeRTOS 内核、CMSIS 适配、移植与内存管理 |
| `Middlewares/Third_Party/SEGGER/` | RTT、SystemView 等调试组件 |

CubeMX 重新生成代码前需核对用户代码区和现有改动；当前资料描述目录用途，不表示任意生成覆盖都兼容现有工程。

## 6. 工具、笔记与教程

| 路径 | 作用 |
| --- | --- |
| 两边 `.Doc/` | 架构、PID、IDE、调试、Bug 定位等原框架教程，部分内容是历史设计或建议 |
| 两边 `.assets/` | 原 README / 教程引用的图片、动图和数据流图，属于文档资源 |
| 底盘 `tools/nav_serial_sender/Program.cs` | Windows 导航串口测试程序 |
| 同目录 `NavSerialSender.csproj`、`NuGet.Config`、`NuGet/` | .NET 工程目标与依赖源配置 |
| 同目录 `README.md` | 工具操作和速度帧格式 |
| 云台 `AI/Tu_ai_learn/01-bsp/` | 外设封装学习资料 |
| 云台 `AI/Tu_ai_learn/02-module/` | 消息、电机、IMU、PID、滤波、遥控等模块资料 |
| 云台 `AI/Tu_ai_learn/03-application/` | 机器人配置、命令、云台、底盘、发射资料 |
| 云台 `AI/Tu_ai_learn/04-advanced/` | 双板、C 风格对象与数据流等进阶说明 |
| 云台 `AI/tests/` | 已有 Python / C 主机测试；本次运行的是 5 个 `test_*.py` 入口 |
| 云台 `AI/py/vision_cdc_wave_test.py` | USB CDC 视觉波形测试工具，参数依其 README |
| 云台 `AI/vision_serial_*` | 视觉串口测试脚本、图形界面及说明 |
| 云台 `AI/application/`、`AI/bsp/`、`AI/moudle/` | 按层保存的学习与分析笔记；`moudle` 是原目录拼写 |
| 云台 `AI/老代码/` | 历史算法、IMU、视觉、云台实现，用于参考比较 |
| 云台根目录 `YUELU.md`、`README.md` | 保留的原框架说明 |
| 云台根目录 `JLink_RTT_VSCode_Notes.md`、`JScope_RTT_使用说明.md` | 调试工具配置与采集说明 |
| 云台根目录 `2026-07-09 《YueLu》纯底盘遥控调试修改.md` | 当时的底盘调试修改记录，不代表当前板型配置 |
| 云台 `task.ps1` | 原有调试命令草稿，包含 Makefile 风格片段，不能当作已验证的 PowerShell 自动化入口 |

## 7. 构建、启动、调试文件与产物

| 文件 | 用途 / 是否需要跟踪 |
| --- | --- |
| `Makefile` | 当前已验证构建入口，需跟踪；新增源文件时检查列表 |
| `Makefile.upgrade` | 历史构建文件，保留作比较；并非当前验证入口 |
| `CMakeLists.txt` | CMake构建配置，需跟踪；已加入共用CAN2模块与底盘C++功率管理源码 |
| `basic_framework.ioc`、`.mxproject` | CubeMX 配置及元数据，需跟踪 |
| `startup_stm32f407xx.s` | 中断向量和 MCU 启动汇编，需跟踪 |
| `STM32F407IGHx_FLASH.ld` | Flash / RAM 地址和段布局，需跟踪 |
| `STM32F407.svd` | 外设寄存器描述，供调试器使用，需跟踪 |
| `openocd_dap.cfg`、`openocd_jlink.cfg` | CMSIS-DAP / J-Link 的 OpenOCD 接口与芯片配置 |
| 云台 `openocd_stlink.cfg` | ST-Link 调试适配配置 |
| `stm32.jflash`、底盘 `.flash.jlink` | J-Flash 配置或 J-Link 命令文件 |
| `.clangd` | clangd 参数与 compilation database 位置；本机需实际生成对应数据库 |
| `.vscode/tasks.json` | 编译 / 下载 / 日志任务，原任务可能含机器专属工具路径 |
| `.vscode/launch.json` | F5 调试配置，常引用 `build/basic_framework.elf`，不自动跟随验证目录 |
| `.vscode/c_cpp_properties.json` | C/C++ 扩展的包含路径、工具或编译数据库设置 |
| `.vscode/settings.json` | 当前工程编辑器和扩展设置 |
| `build/*.elf` | 链接后的可执行镜像与调试信息；构建生成，不跟踪 |
| `build/*.hex`、`*.bin` | Intel HEX / 原始二进制固件；构建生成，不跟踪 |
| `build/*.map`、`*.o`、`*.d`、`*.lst` | 内存映射、对象、依赖与汇编列表；构建生成，不跟踪 |
| `build/make-validation/`、`build/unified/` | 本次 Makefile / CMake 的独立输出位置，不跟踪 |
| `.venv/`、`__pycache__/`、`.idea/` | 本机 Python 环境、Python 缓存、IDE 临时状态，不跟踪 |

新克隆不会带有本机的日志、备份或固件产物；按 README 构建后再获取对应输出。现有 `.Doc/` 和历史调试笔记需结合当前源码核对。
