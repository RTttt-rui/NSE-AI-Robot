# NSE-AI-Robot

NSE 机器人统一代码仓库，集中管理 **底盘 / 导航固件、云台 / 视觉固件、主机调试工具和技术资料**。两套固件均基于 STM32F407、FreeRTOS 和湖南大学跃鹿战队 basic_framework。

当前采用 **Monorepo（多项目单仓库）**：根目录只有一套 Git 管理，两个固件工程保留独立目录、构建入口和硬件配置。可以只提交其中一个工程的修改；分支、提交历史和 GitHub 远程由整个仓库共享。详细操作见 [Git 工作约定](docs/GIT_WORKFLOW.md) 和 [VS Code 提交教程](docs/VSCODE_GIT.md)。

仓库地址：[RTttt-rui/NSE-AI-Robot](https://github.com/RTttt-rui/NSE-AI-Robot)（私有）。

## 从哪里开始

| 你要做什么 | 先看哪里 |
| --- | --- |
| 了解机器人项目和两块工程的分工 | [项目梳理](docs/PROJECT_OVERVIEW.md) |
| 查某个目录、模块、配置文件的用途 | 下方目录树和[目录与文件说明](docs/DIRECTORY_GUIDE.md) |
| 在 VS Code 中只提交底盘或云台 | [VS Code 提交教程](docs/VSCODE_GIT.md) |
| 查询当前编译结果、协议差异与后续待办 | [ai_md 问题记录](ai_md/2026-11-07_仓库整合问题与待办.md) |
| 评审遥控器接底盘板后的双板分工与通信 | [本项目双板通信建议](ai_md/NSE项目双板通信建议_遥控器在底盘板.md) |
| 了解当前CAN2接线、遥控模式、裁判与发射逻辑 | [CAN2实现说明](ai_md/CAN2双板通信实现说明_2026-11-07.md) |
| 查本次代码逐模块改动、提交和验证 | [本次代码修改记录](ai_md/本次代码修改记录_CAN2双板通信.md) |
| 查旧代码的注释/宏保留位置与维护规则 | [旧代码保留说明](ai_md/旧代码保留说明_2026-11-07.md)、[开发约定](AGENTS.md) |
| 查上下板调试变量、当前遥控组合、停止恢复和Pitch排查 | [上下板调试观察指南](ai_md/上下板调试观察指南与遥控模式_2026-11-07.md) |
| 查回中提速参数、Pitch连杆标定与非线性控制建议 | [回中与Pitch连杆调试建议](ai_md/云台回中提速与Pitch连杆非线性调试建议_2026-11-07.md) |
| 查稳定性分支实际实现、测试及新调试变量 | [稳定性优化与验证记录](ai_md/现有框架稳定性优化路线与验证记录.md) |
| 查大Yaw退出小陀螺后回中提速 | [回中修改与调试观察量](ai_md/大Yaw退出小陀螺后回中提速_2026-11-08.md) |
| 查原小陀螺估算和PI恢复状态 | [原自旋控制恢复记录](ai_md/小陀螺恢复原相对角估算与PI_2026-11-08.md) |
| 查导航档雷达假裁判宏、掉血回血时序和验证结果 | [雷达假裁判数据模拟说明](ai_md/2026-11-13_雷达假裁判数据模拟说明.md) |
| 查云台前馈辨识、11路RTT与SP视觉协议联调 | [前馈与SP联调](ai_md/云台前馈与SP视觉联调_2026-11-14.md)、[motor_666辨识](ai_md/云台前馈辨识_motor666_2026-11-14.md)、[调参skill](skills/gimbal-feedforward-tuning/SKILL.md) |
| 查第一次真实自瞄波形、第二轮PID与摩擦前馈、0.5m误差 | [第一次实测调参](ai_md/自瞄第一次实测调参_2026-11-14.md)、[后续温控指引](ai_md/GM6020温控后续实施指引_2026-11-14.md) |
| 对比第二次自瞄效果、自动判断频率与相位、检查越界制动 | [第二次实测对比](ai_md/自瞄第二次实测对比_2026-11-14.md)、[波形配对与频域说明](skills/gimbal-feedforward-tuning/references/waveform-comparison.md) |
| 查看基于第二次实测落实的第三轮Yaw参数、合成抗饱和和边界前馈保护 | [第三轮参数调整](ai_md/自瞄第三轮参数调整_2026-11-14.md) |
| 查询旧仓库来源、提交历史与本地备份 | [迁移记录](docs/MIGRATION.md) |

## 两个固件工程

| 项目 | 主要用途 | 当前配置 / 重点入口 |
| --- | --- | --- |
| [lower_board](lower_board/)（原工程名 `NSE-AI-Roboat`） | 底盘运动、LK Yaw 随动、导航串口、裁判信息与功率管理 | 当前为 `ONE_BOARD`；看 `application/chassis/`、`application/cmd/`、`modules/navigation/`、`modules/powercontrol/` |
| [upper_board](upper_board/)（原工程名 `NSEonLu`） | 云台 Yaw / Pitch、视觉自瞄、归中、发射与 DJI 电机 | 当前为 `GIMBAL_BOARD`；看 `application/gimbal/`、`application/cmd/`、`modules/master_machine/`、`AI/tests/` |

`lower_board` 沿用旧工程名 `NSE-AI-Roboat` 的源流，新 GitHub 仓库名为 `NSE-AI-Robot`。两边同名文件已有实际差异，不能直接互相覆盖。当前已接入共用CAN2协议和双板任务分工，尚待实机接线、抓包与整车验证。

## 仓库目录

```text
NSE-AI-Robot/                      # 克隆后的仓库根目录，本机现有外层目录名可能仍是 NSE-AI-Roboat
├── README.md                      # 新仓库总入口：结构、构建、提交与资料导航
├── NSE-AI-Robot.code-workspace     # VS Code 工作区：repository / lower_board / upper_board 三个视图
├── .gitignore                     # 全仓库忽略规则：构建输出、虚拟环境、缓存等
├── LICENSE                        # 沿用原工程 MIT 许可文本
├── THIRD_PARTY_NOTICES.md          # 两个工程及第三方组件的来源 / 许可说明
├── docs/                          # 面向维护者的正式说明
│   ├── PROJECT_OVERVIEW.md         # 代码分层、板级配置、两工程差异与阅读入口
│   ├── DIRECTORY_GUIDE.md          # 子目录及关键文件的详细用途
│   ├── GIT_WORKFLOW.md             # Monorepo、按项目提交、分支与历史查询
│   ├── VSCODE_GIT.md               # VS Code 暂存、提交、推送的操作步骤
│   └── MIGRATION.md                # 旧仓库导入点、历史标签和本机备份位置
├── ai_md/                         # 跨项目参考、问题分析、验证结果和后续待办
├── common/board_link/              # 共用CAN2协议、会话授权、热预算和STM32传输实现
├── tests/board_link/               # 生产模块的主机离线与故障注入测试
├── scripts/
│   ├── build.ps1                  # 分别调用两套 CMake 构建
│   └── test_board_link.py          # 协议、传输、裁判和拨弹的主机测试
├── lower_board/                    # 底盘 / 导航工程，独立编译（原 NSE-AI-Roboat）
│   ├── application/               # 命令、底盘、云台、发射及机器人任务
│   ├── bsp/                       # 板级外设封装
│   ├── modules/                   # 电机、算法、通信、导航、功率管理等
│   ├── Src/、Inc/                 # MCU 初始化、外设、中断、USB 与 RTOS 配置
│   ├── Drivers/、Middlewares/     # HAL / CMSIS / FreeRTOS / USB / DSP / SEGGER
│   ├── tools/nav_serial_sender/   # .NET 导航串口模拟器源码
│   ├── memory/                    # 功率管理集成记录
│   ├── .Doc/、.assets/            # 原框架教程与图片
│   └── .vscode/                   # 原工程构建任务、调试及代码分析配置
└── upper_board/                    # 云台 / 视觉工程，独立编译（原 NSEonLu）
    ├── application/、bsp/、modules/ # 与底盘工程同层次，但源码 / 参数分别维护
    ├── Src/、Inc/、Drivers/、Middlewares/
    ├── AI/                        # 云台技术笔记、视觉串口工具和已有测试
    │   ├── Tu_ai_learn/            # BSP / 模块 / 应用 / 进阶学习资料
    │   ├── tests/                  # 主机 GCC 离线控制与协议测试
    │   ├── py/                     # USB CDC 波形测试脚本
    │   ├── application/、bsp/      # 应用层与 BSP 学习记录
    │   ├── moudle/                 # 模块分析笔记，保留原拼写
    │   └── 老代码/                 # 历史实现参考，不是当前固件入口
    ├── .Doc/、.assets/            # 原框架教程、调试文档与图片
    └── .vscode/                   # 原云台工程的构建与调试配置
```

### 工程里面的小目录是做什么的

下列路径以两个固件工程各自的根目录为起点；“两边都有”表示目录存在，不表示实现或启用状态相同。

| 大目录 | 小目录 / 文件 | 用途 |
| --- | --- | --- |
| `application/` | `cmd/` | 遥控、视觉、导航等输入的模式决策和控制命令分发 |
| `application/` | `chassis/` | 底盘运动学、轮速目标、随动及功率接口 |
| `application/` | `gimbal/` | 云台 Yaw / Pitch 控制；云台工程含归中与限位逻辑 |
| `application/` | `shoot/` | 摩擦轮、拨弹和发射状态处理 |
| `bsp/` | `can/`、`usart/`、`usb/` | CAN、硬件串口、USB 通信接口 |
| `bsp/` | `spi/`、`iic/`、`gpio/`、`adc/`、`pwm/` | 常用外设封装；目录 `iic` 对应 I²C |
| `bsp/` | `dwt/`、`flash/`、`log/`、`jscope/` | 计时、Flash 操作、日志与 JScope 调试支持 |
| `modules/` | `motor/` | DJI、DM、HT、LK 电机、舵机接口、步进电机占位文件和统一任务 |
| `modules/` | `algorithm/` | PID、滤波、CRC、四元数 EKF 等算法 |
| `modules/` | `imu/`、`BMI088/`、`ist8310/` | 姿态解算与惯性 / 磁传感器支持，含历史驱动 |
| `modules/` | `message_center/`、`can_comm/` | 板内发布订阅与历史CAN封包；当前双板改用根目录 `common/board_link/` |
| `modules/` | `master_machine/`、`remote/` | 上位机 / 视觉数据处理与 DBUS 遥控解析 |
| `modules/` | `referee/`、`super_cap/` | 裁判系统协议 / UI、超级电容接口 |
| `modules/` | `daemon/`、`alarm/`、`oled/` | 在线守护、蜂鸣器与 OLED 显示 |
| `modules/` | `bluetooth/`、`TFminiPlus/` | HC-05 蓝牙、TFmini Plus 测距传感器支持 |
| `modules/` | `encoder/`、`standard_cmd/`、`unicomm/` | 预留说明 / 占位；不能仅凭目录名认定已实现 |
| 底盘 `modules/` | `navigation/`、`powercontrol/` | 导航 USART 协议、C++ 底盘功率管理，仅底盘工程有 |
| `Drivers/` | `CMSIS/`、`STM32F4xx_HAL_Driver/` | Cortex-M 内核 / STM32 设备定义与 ST HAL 驱动 |
| `Middlewares/` | `ST/ARM/`、`ST/STM32_USB_Device_Library/` | DSP 头文件 / 静态库与 USB Device 协议栈 |
| `Middlewares/` | `Third_Party/FreeRTOS/`、`Third_Party/SEGGER/` | RTOS 与 RTT / SystemView 等调试支持 |

更多子目录（包括电机型号目录、学习资料分章）及使用边界见[目录与文件说明](docs/DIRECTORY_GUIDE.md)。

### 工程根目录的其他文件

| 文件 | 意义 |
| --- | --- |
| `application/robot_def.h` | 机器人参数、板级宏、模式枚举和消息结构；修改配置先读这里 |
| `application/robot.c`、`robot.h` | 机器人应用初始化和周期任务入口 |
| `application/robot_task.h` | 创建 FreeRTOS 任务并定义任务函数；本工程中不只是声明 |
| `Makefile` | 已验证可用的 GNU Make 构建入口，列出源文件、编译 / 链接参数和输出规则 |
| `Makefile.upgrade` | 保留的旧版生成构建文件；当前验证使用 `Makefile` |
| `CMakeLists.txt` | CMake 构建定义；目前与 Makefile 的告警选项 / 部分源码列表尚未对齐 |
| `basic_framework.ioc`、`.mxproject` | STM32CubeMX 工程配置与生成相关元数据 |
| `startup_stm32f407xx.s` | MCU 启动汇编、向量表与启动流程 |
| `STM32F407IGHx_FLASH.ld` | 链接脚本，指定 Flash / RAM 布局及代码数据段位置 |
| `STM32F407.svd` | 调试器显示外设寄存器时使用的芯片描述 |
| `openocd_*.cfg` | 不同调试器的 OpenOCD 配置；`stlink` 配置仅在云台工程中 |
| `stm32.jflash` | SEGGER J-Flash 工程配置 |
| `.flash.jlink` | 底盘工程保留的 J-Link 烧录命令文件 |
| `.clangd` | clangd 代码分析配置；不是固件编译入口 |
| `.vscode/*.json` | 构建任务、调试启动、补全和编辑器设置；可能含原机器路径 |
| 各工程 `README.md`、`LICENSE` | 保留原框架说明与许可，新的项目总入口是本文件 |

`build/` 是本地生成目录，`.venv/` 是本地 Python 环境，均不提交；`.a` DSP 静态库是构建输入，需要保留。`.elf/.hex/.bin` 含义及详细文件表见[目录与文件说明](docs/DIRECTORY_GUIDE.md)。

## 构建与验证

2026-11-07 验证结果：

| 检查项 | 底盘工程 | 云台工程 |
| --- | --- | --- |
| 原 Makefile 全量编译、链接、生成 ELF / HEX / BIN | 通过 | 通过 |
| CMake 配置 | 通过 | 通过 |
| CMake 严格编译 | CAN2接入后已通过 | CAN2接入后已通过 |
| 云台现有 5 个 Python 离线测试 | — | 全部通过 |

### 优先使用已验证的 Makefile

准备 Git、GNU Make（本机命令为 `mingw32-make`）和 Arm GNU 工具链，将 `arm-none-eabi-gcc`、`arm-none-eabi-g++`、`arm-none-eabi-objcopy`、`arm-none-eabi-size` 加入 PATH。本次使用 Arm GNU GCC 13.3.1。

在仓库根目录的 PowerShell 执行：

```powershell
# 独立输出目录；首次验证时为空，不复用原构建结果
New-Item -ItemType Directory -Force lower_board/build/make-validation, upper_board/build/make-validation | Out-Null

mingw32-make -C lower_board all -j8 BUILD_DIR=build/make-validation
mingw32-make -C upper_board all -j8 BUILD_DIR=build/make-validation
```

两套输出分别位于各自 `build/make-validation/basic_framework.elf/.hex/.bin`。在工程自己的目录执行 `mingw32-make all -j8` 时，默认输出到该工程的 `build/`；已有调试配置多指向这个默认位置，不会自动改为验证目录。

### CMake 与主机工具

根目录 `scripts/build.ps1` 分别调用两套 CMake，要求 CMake 3.16+、Ninja 和 Arm 工具链：

```powershell
powershell -ExecutionPolicy Bypass -File .\scripts\build.ps1 -Project lower
powershell -ExecutionPolicy Bypass -File .\scripts\build.ps1 -Project upper
```

旧别名 `chassis`→`lower`、`gimbal`→`upper` 仍保持向后兼容。

这是严格构建入口。CAN2接入已补齐共用源文件、底盘C++构建，并处理阻断构建的原有未使用符号/枚举覆盖问题；没有关闭 `-Wall -Werror`。当前结果见 [CAN2实现说明](ai_md/CAN2双板通信实现说明_2026-11-07.md)，迁移时的原始错误仍保存在问题记录中。

导航串口工具源码在 [tools/nav_serial_sender](lower_board/tools/nav_serial_sender/README.md)，另需对应 .NET SDK；视觉串口工具在 `upper_board/AI/`，依赖见各工具说明。离线控制测试需要 Python 和主机 GCC，例如：

```powershell
python upper_board/AI/tests/test_gimbal_handoff.py
python upper_board/AI/tests/test_remote_channels.py
python upper_board/AI/tests/test_yaw_mount.py
```

## 怎么分开提交两个工程

在 VS Code 打开 `NSE-AI-Robot.code-workspace`，或直接打开仓库外层目录。按 `Ctrl+Shift+G` 打开源代码管理，只将这次要提交的文件点 `+` 暂存，然后填写说明并提交。之后通过“推送”上传本地提交。

例如只暂存 `upper_board/application/gimbal/gimbal.c`，这次提交就只包含该文件已暂存的修改，底盘的未暂存修改继续留在工作区。两个工程可分成两次提交；推送会上传当前分支上全部尚未上传的提交，不按文件夹分别推送。完整步骤与示例见 [VS Code 提交教程](docs/VSCODE_GIT.md)。

## 来源和当前边界

两个工程的原当前分支历史与本地现场改动已保存；`legacy/chassis`、`legacy/gimbal` 标记迁移前 HEAD。源码目录保留原路径，没有改成 Git submodule。旧远程仓库未被修改。

当前用 `NSE_LOWER_BOARD` / `NSE_UPPER_BOARD` 明确职责，兼容保留原本地任务宏；线上契约统一在 `common/board_link/`，双板实机验证尚未完成。底盘发射源码保留启用的强制拨弹测试段，但当前 `RobotInit/RobotTask` 中 `ShootInit/ShootTask` 调用已注释，该测试段当前没有被应用任务执行；后续恢复发射前需处理。具体问题和通信建议见 `ai_md`。本仓库的构建通过结论不代表已完成整车验证。

原项目来源及迁移细节见 [MIGRATION.md](docs/MIGRATION.md)。保留原 MIT 许可与署名，第三方组件各自条款见 [LICENSE](LICENSE)、[THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md) 及组件随附声明。
