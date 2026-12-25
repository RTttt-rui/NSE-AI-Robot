# 在 VS Code 中分开提交底盘和云台修改

本仓库使用 Monorepo：**一套 Git 管理两个工程，可以按文件选择每次提交的内容**。VS Code 工作区中的 `repository`、`lower_board (下板)`、`upper_board (上板)` 是三个文件夹视图，它们指向同一个外层 Git 仓库。

## 1. 打开正确的位置

用“文件 → 从文件打开工作区”打开根目录 `NSE-AI-Robot.code-workspace`；也可以用“文件 → 打开文件夹”打开同时包含两个工程的外层目录。

本机外层目录目前仍叫 `NSE-AI-Roboat`，这与 GitHub 仓库名 `NSE-AI-Robot` 不冲突。仓库的 `origin` 应为：

```text
https://github.com/RTttt-rui/NSE-AI-Robot.git
```

按 `Ctrl+Shift+G` 进入源代码管理。如果显示了其他工作区的仓库，先选择这个统一仓库。两个子工程已经有父级 Git 管理，不需要再点击“初始化存储库”。

## 2. 只提交云台，底盘改动稍后提交

假设同时修改了：

```text
upper_board/application/gimbal/gimbal.c
lower_board/application/chassis/chassis.c
```

1. 保存文件，在源代码管理的“更改 / Changes”中逐个打开差异，确认修改。
2. 只对云台 `upper_board/...` 文件点旁边的 `+`，将它移入“暂存的更改 / Staged Changes”。底盘文件先留在“更改”中。
3. 核对暂存列表只包含这次需要的文件，填写说明，例如 `fix(gimbal): 修正云台目标角处理`。
4. 点击普通“提交 / Commit”。这次提交只记录已暂存的内容；底盘未暂存的修改继续保留。
5. 需要提交底盘时，再对底盘文件点 `+`，填写 `fix(chassis): 修正底盘速度解算`，创建第二次提交。

上述暂存和提交操作与 VS Code 的[官方说明](https://code.visualstudio.com/docs/sourcecontrol/staging-commits)一致。界面语言和按钮文字可能因版本、语言包不同而略有差异。

如果误暂存了某个文件，点暂存列表中该文件的 `−` 撤出暂存，工作区修改会保留。为了分开提交，请先显式暂存目标文件，再使用普通“提交”；“全部提交 / Commit All”会扩大这次提交范围。

同一文件也可按修改片段暂存：在差异编辑器选择目标行，使用“暂存所选范围 / Stage Selected Ranges”。暂存后又编辑该文件时，新编辑需再次暂存才会进入这次提交。

## 3. 提交后上传到 GitHub

“提交”先写入本地历史。在源代码管理的 `…` 菜单选择“推送 / Push”，将当前分支的本地提交上传。

“同步更改 / Sync Changes”会先拉取再推送；多人协作时应留意拉取的更新。“推送”和“同步”的区别见[VS Code 官方远程工作流说明](https://code.visualstudio.com/docs/sourcecontrol/overview)。

推送按分支上传所有尚未上传的提交，不按文件夹过滤。例如先提交云台、再提交底盘，一次推送会上传这两次提交。它不会自动把仍未提交的工作区修改上传。

```text
保存到磁盘 → 选择文件并暂存 → 本地提交 → 推送到 GitHub
                       ↑ 每次只选本次需要的修改
```

## 4. 建议的实际用法

| 修改内容 | 一次提交建议包含 | 示例说明 |
| --- | --- | --- |
| 仅云台控制 | 对应的 `upper_board/...` 源码和相关测试 / 笔记 | `fix(gimbal): 修正归中完成后的目标切换` |
| 仅底盘控制 | 对应的 `lower_board/...` 文件 | `fix(chassis): 调整底盘随动死区` |
| 同时改板间协议 | 两端对应字段、发送 / 接收实现与协议说明 | `feat(protocol): 统一板间控制消息格式` |
| 仅仓库文档 | 本次改动的 `README.md`、`docs/...` 或 `ai_md/...` | `docs: 更新编译与调试说明` |

两个工程可以分开提交，也可以将彼此依赖的修改放进同一个提交。粒度依据功能关系决定。

## 5. VS Code 终端中的等效命令

以下命令在仓库根目录运行。开始前先查看暂存区，确认没有混入上次遗留的其他文件：

```powershell
git status
git diff --cached --stat

# 只暂存云台的指定文件；不存在修改时不会创建有效新提交
git add -- upper_board/application/gimbal/gimbal.c
git diff --cached
git commit -m "fix(gimbal): 修正云台目标角处理"

# 再单独记录底盘修改
git add -- lower_board/application/chassis/chassis.c
git diff --cached
git commit -m "fix(chassis): 修正底盘速度解算"

# 上传当前分支所有尚未上传的提交
git push
```

也可以 `git add -- upper_board/` 暂存云台目录内全部修改、增加和删除；这会包含该目录所有未被忽略的改动，使用前先核对文件列表。要精确选择时使用文件路径。

只撤出暂存、保留工作区内容的命令为：

```powershell
git restore --staged -- lower_board/application/chassis/chassis.c
```

## 6. 分支与历史的范围

在 VS Code 左下角检查当前分支。功能开发建议先新建分支，例如 `feature/gimbal-homing`；分支作用于整个仓库，切换分支也以整个仓库为单位。

在功能分支中只改云台文件，就能得到只影响云台的变更；首次推送新分支时可使用 VS Code 的发布分支操作，或 `git push -u origin HEAD`。合并后，两个工程仍在同一条仓库历史中。

旧工程的历史查询、提交范围约定及与独立仓库 / submodule 的区别见 [GIT_WORKFLOW.md](GIT_WORKFLOW.md)。
