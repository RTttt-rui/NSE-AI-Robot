# Git 工作约定

## 一个仓库管理全部项目

从新 GitHub 仓库普通克隆即可拿到两套工程，不需要 submodule 初始化。根目录是唯一 Git 工作区；子目录不再保留独立 `.git`。

```powershell
git clone https://github.com/RTttt-rui/NSE-AI-Robot.git
cd NSE-AI-Robot
git switch -c feature/your-change
git status
```

`main` 保存可继续开发的统一版本。修改前先检查所在分支及 `git status`；按功能创建分支，提交时只选本次修改的文件。

```powershell
git add NSEonLu/application/gimbal/gimbal.c
git commit -m "fix(gimbal): describe the control change"
git push -u origin HEAD
```

提交说明建议使用 `chassis`、`gimbal`、`protocol`、`tools`、`docs` 等范围。跨板协议必须在同一变更中审查两端。不要提交 `build`、虚拟环境、Python 缓存、.NET 输出和个人凭据；需要共享的工具源码、DSP 静态库、CubeMX 配置和调试配置继续保留。

## 查询迁移前的历史

```powershell
git log --graph --oneline --all
git log legacy/chassis -- application/chassis/chassis.c
git log legacy/gimbal -- application/gimbal/gimbal.c
git show legacy/chassis:application/robot_def.h
git show legacy/gimbal:application/robot_def.h
```

旧提交保留原路径和原提交 ID；迁移后的路径多了一层工程目录。因此检查旧记录时使用标签与旧路径，不能期待 `git log -- NSEonLu/...` 自动展示所有旧提交。

## 构建与发布

修改固件后构建对应工程。修改公共接口时构建两边，并运行相关主机测试。发布前在实机确认后创建新的版本标签；`legacy/*` 标签只表示导入点，不代表整车发布版本。
