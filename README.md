# NSE-AI-Robot

NSE 机器人统一代码仓库：集中管理底盘 / 导航工程、云台 / 视觉工程和联调资料。

仓库采用一个 Git 历史入口、两个独立固件工程的结构。两个工程使用 STM32F407、FreeRTOS 和跃鹿 basic_framework，但硬件配置、控制逻辑及通信结构已经分化，分别编译、分别烧录。

## 目录与入口

| 路径 | 用途 | 主要入口 |
| --- | --- | --- |
| `NSE-AI-Roboat/` | 底盘、LK Yaw 随动、导航与裁判串口；保留原目录拼写 | `application/robot_def.h`、`application/chassis/`、`application/cmd/` |
| `NSEonLu/` | 云台、视觉自瞄、发射与 DJI 电机控制 | `application/robot_def.h`、`application/gimbal/`、`application/cmd/` |
| `ai_md/` | 已有的跨项目技术参考与学习资料 | COD CAN FD 参考、LK Yaw 控制说明 |
| `docs/` | 项目梳理、迁移记录和开发约定 | [项目梳理](docs/PROJECT_OVERVIEW.md)、[问题与待办](ai_md/2026-11-07_仓库整合问题与待办.md) |
| `scripts/` | 从根目录构建两套固件的脚本 | `build.ps1` |

原工程内的 `README.md` 和 `.Doc/` 保留上游框架教程；本文件是新仓库入口。

## 开发与构建

可用 VS Code 打开 `NSE-AI-Robot.code-workspace`，同时浏览仓库资料和两个工程。

准备 Git、CMake 3.16+、Ninja、Arm GNU 工具链，并将 `arm-none-eabi-gcc` 等程序加入 PATH。在仓库根目录执行：

```powershell
# 分别构建两套固件，不烧录硬件
powershell -ExecutionPolicy Bypass -File .\scripts\build.ps1

# 仅构建云台工程，或将 gimbal 改成 chassis
powershell -ExecutionPolicy Bypass -File .\scripts\build.ps1 -Project gimbal
```

成功构建后的输出分别位于两个工程的 `build/unified/`，文件名沿用 `basic_framework.elf/.hex/.bin`。脚本在各工程根目录运行 CMake，以兼容原构建文件中的路径。手动构建方式和现有工具见[项目梳理](docs/PROJECT_OVERVIEW.md)。

本次验证：两套工程的 CMake 配置成功，但严格编译被原有未使用符号告警阻断；云台现有 5 个 Python 离线测试全部通过。具体错误、源码位置与后续待办统一记录在 [ai_md 问题记录](ai_md/2026-11-07_仓库整合问题与待办.md)。

## 当前整合边界

- 两个旧仓库的当前分支历史均已导入，并保留 `legacy/chassis`、`legacy/gimbal` 标签；本地未提交的源码和测试单独提交保存。
- 编译产物、Python 缓存、虚拟环境和 IDE 临时文件不进入当前版本。
- 底盘工程当前启用 `ONE_BOARD`，云台工程启用 `GIMBAL_BOARD`。板间控制结构存在字段差异，尚未完成统一协议与整车双板联调。
- `ai_md` 中的 COD CAN FD 资料是其他工程的参考，不能当作当前 STM32F407 工程已经实现的协议。

开发前阅读[Git 工作约定](docs/GIT_WORKFLOW.md)；来源与历史查询见[迁移记录](docs/MIGRATION.md)。授权说明见 [LICENSE](LICENSE) 和 [THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md)。
