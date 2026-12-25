# 项目梳理

梳理日期：2026-11-07。以下配置依据迁移时的工作区源码，不以旧 README 的通用框架介绍替代当前实现。

当前共用CAN2链路、遥控模式及裁判接入说明见 [CAN2实现说明](../ai_md/CAN2双板通信实现说明_2026-11-07.md)。下述原工程背景与配置差异按迁移时记录保留。

## 两个工程的职责

| 项目 | `lower_board`（原 `NSE-AI-Roboat`） | `upper_board`（原 `NSEonLu`） |
| --- | --- | --- |
| 原远程 | `https://github.com/RTttt-rui/NSE-AI-Roboat.git` | `https://gitee.com/blue-has-qing/NSEonLu.git` |
| 原分支 | `哨兵底盘初步` | `nsetr自瞄初步版本` |
| 硬件 / RTOS | STM32F407 / FreeRTOS | STM32F407 / FreeRTOS |
| 当前板级宏 | `ONE_BOARD` | `GIMBAL_BOARD` |
| 当前视觉宏 | `VISION_USE_VCP` | `VISION_USE_VCP` |
| 重点业务 | 底盘、LK Yaw、底盘随动、导航与裁判信息 | 云台 Yaw / Pitch、自瞄、上电归中、发射 |
| 导航 / 裁判 | USART1 导航，USART6 裁判 | 不能直接沿用左侧分工，需要单独核实 |
| 现有主机工具 | `tools/nav_serial_sender` 的 .NET 串口工具 | `AI/` 下的 Python 视觉工具和控制测试 |

底盘工程的 `NAVIGATION_USE_USART6` 是历史宏名，当前源码实际将导航注册到 USART1。云台工程配置为 USB CDC 视觉，保留的 `VisionInit(&huart1)` 参数不能直接作为当前使用 UART 的证据。

任务入口还需按源码核对：底盘当前调用 CMD、LK Gimbal、Chassis，`ShootInit/ShootTask` 已注释；云台调用 CMD、Gimbal、Shoot。用户已明确遥控器接底盘板，面向此接线的后续建议见 [本项目双板通信建议](../ai_md/NSE项目双板通信建议_遥控器在底盘板.md)，尚未实施。

## 代码层次

两个工程均以 `application/robot.c` 的 `RobotInit` / `RobotTask` 为应用入口，通过板级宏选择启动哪些模块。

```mermaid
flowchart TB
    Input[遥控 / 视觉 / 导航输入] --> CMD[application/cmd：命令决策]
    CMD --> BUS[message_center 发布订阅 / 可选 CANComm]
    BUS --> APP[application：底盘 / 云台 / 发射]
    APP --> MOD[modules：电机 / PID / IMU / 裁判等]
    MOD --> BSP[bsp：CAN / UART / USB / SPI 等]
    BSP --> HAL[STM32 HAL / CMSIS / FreeRTOS]
```

该图表达共同框架分层；当前已加入共用BoardLink代码，但双板硬件互通与整车运行尚未实测。

| 目录 / 文件 | 阅读用途 |
| --- | --- |
| `application/robot_def.h` | 板级宏、机器人参数、消息结构；先读这里 |
| `application/robot.c`、`robot_task.*` | 初始化与任务调度 |
| `application/cmd/robot_cmd.c` | 遥控、自瞄及导航模式与命令分发 |
| `application/chassis/`、`gimbal/`、`shoot/` | 各执行机构控制 |
| `modules/motor/`、`algorithm/` | 电机协议、PID 与算法 |
| `modules/can_comm/`、`message_center/` | 板间封包及板内消息 |
| `bsp/`、`Src/`、`Inc/` | 外设抽象和 CubeMX 生成的初始化 |
| `Drivers/`、`Middlewares/` | 芯片驱动、RTOS、DSP 与第三方组件 |
| `.Doc/`、`AI/`、`memory/` | 原框架教程、调试记录或项目笔记（各工程按实际目录查看） |
| `basic_framework.ioc`、`STM32F407IGHx_FLASH.ld` | CubeMX 配置与链接脚本 |

## 为什么先保留两个工程

迁移时两边共有 501 个同路径文件，278 个内容相同，223 个内容不同（按工作区字节比较）。两边同名驱动和应用已经存在实际差异，直接覆盖会丢失实现。

保留工程原路径，使各自 Makefile、CubeMX、调试配置和文档引用继续定位原文件。根目录脚本分别运行构建，不用 `add_subdirectory` 强行组合：原 CMake 使用 `CMAKE_SOURCE_DIR`，且两边的目标都叫 `basic_framework.elf`。

完成双板职责和协议统一之后，再评估抽取公共 `bsp` / `modules` / 第三方依赖。提取前应逐文件比较，并在两套固件上验证。

## 手动构建和工具

两边原 Makefile 已从空输出目录全量编译和链接成功。在对应工程目录使用 `mingw32-make all -j8`，默认输出到该工程的 `build/`。本次实际验证使用独立输出目录，根目录复现命令见 README。

CAN2接入后两边CMake已加入共用模块，底盘C++功率管理源码已补齐，并处理原有告警阻断；两套严格构建已通过。下面是手动入口。在对应工程目录运行：

```powershell
cmake -S . -B build/unified -G Ninja
cmake --build build/unified --parallel 8
```

两个工程输出相同文件名，需按所在目录区分。Makefile 与 CMake 的输出目录不同，原调试配置通常指向 `build/basic_framework.elf`，使用独立验证目录时需核对路径。本次没有连接或烧录硬件。

导航模拟器在底盘工程中构建，另需 .NET SDK（项目目标为 Windows）：

```powershell
dotnet build lower_board/tools/nav_serial_sender/NavSerialSender.csproj -c Release
```

云台已有测试使用主机 GCC，固件使用 Arm GCC。在根目录可运行例如：

```powershell
python upper_board/AI/tests/test_gimbal_handoff.py
python upper_board/AI/tests/test_remote_channels.py
python upper_board/AI/tests/test_yaw_mount.py
```

测试的具体覆盖范围以各脚本说明为准；构建或主机测试通过不代表完成硬件联调。此次实际问题和验证结果统一记录在 `ai_md/2026-11-07_仓库整合问题与待办.md`。
