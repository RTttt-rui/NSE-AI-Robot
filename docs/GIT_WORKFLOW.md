# Git 工作约定

## 这是什么组织方式

当前结构是 **Monorepo（多项目单仓库）**：两个固件项目放在一个仓库里，各自编译，统一管理版本。

```text
NSE-AI-Robot/              一个 Git 仓库 → 一个 GitHub 远程
├── .git/                  统一索引、分支和历史
├── lower_board/            底盘 / 导航项目（原 NSE-AI-Roboat）
└── upper_board/            云台 / 视觉项目（原 NSEonLu）
```

两个文件夹可以有不同的构建文件和机器人配置，也可以在不同的提交中修改。**文件夹分开，不等于 Git 仓库分开。**

| 组织方式 | Git 管理范围 | 提交 / 推送方式 | 当前是否采用 |
| --- | --- | --- | --- |
| Monorepo | 根目录一套 Git，包含两个项目源码 | 按文件选择提交内容，按分支统一推送 | 是 |
| 两个独立仓库 | 两套各自独立的 Git 和远程 | 每个仓库分别提交、推送 | 迁移前的状态 |
| Git submodule | 父仓库记录子仓库的提交指针 | 子仓库提交 / 推送后，还需更新父仓库指针 | 否 |

本次导入保留原分支祖先，并通过迁移合并提交关联历史；日常维护直接使用普通 Git 提交，不需要运行 subtree 或 submodule 命令。

## 可以只提交一个项目吗

可以。先把目标项目的文件暂存，再提交。例如只暂存 `upper_board/application/gimbal/gimbal.c`，底盘的未暂存改动就不会进入这次提交。提交前还应检查暂存区里是否已有其他文件。

可以先做一次云台提交，再做一次底盘提交；跨板协议的两端修改则适合放在同一变更中。分支与推送属于整个仓库：`git push` 会上传当前分支上全部尚未上传的提交，不能通过选择文件夹来跳过其中某次提交。

VS Code 点 `+` 暂存、填写说明、提交和推送的完整过程见 [VSCODE_GIT.md](VSCODE_GIT.md)。

## 克隆与功能分支

从新 GitHub 仓库普通克隆即可拿到两套工程，不需要 submodule 初始化。根目录是唯一 Git 工作区；子目录不再保留独立 `.git`。

```powershell
git clone https://github.com/RTttt-rui/NSE-AI-Robot.git
cd NSE-AI-Robot
git switch -c feature/your-change
git status
```

`main` 保存可继续开发的统一版本。修改前先检查所在分支及 `git status`；按功能创建分支，提交时只选本次修改的文件。

```powershell
git add upper_board/application/gimbal/gimbal.c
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

旧提交保留原路径和原提交 ID；迁移后的路径多了一层工程目录，2026-12-25 起工程目录名又由 `NSEonLu` / `NSE-AI-Roboat` 改为 `upper_board` / `lower_board`。因此检查旧记录时使用标签与旧路径，不能期待 `git log -- upper_board/...` 自动展示全部旧提交；历史 `git show <old_hash>:NSEonLu/...` 路径保持原样。

## 构建与发布

修改固件后构建对应工程。修改公共接口时构建两边，并运行相关主机测试。发布前在实机确认后创建新的版本标签；`legacy/*` 标签只表示导入点，不代表整车发布版本。
