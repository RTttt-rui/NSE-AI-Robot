# 仓库迁移记录

迁移日期：2026-11-07。新远程目标：`RTttt-rui/NSE-AI-Robot`（私有）。

## 导入点

### chassis

- 原目录：`NSE-AI-Roboat/`。2026-12-25 已重命名为 `lower_board/`，历史导入名保留作溯源记录。
- 原远程：`https://github.com/RTttt-rui/NSE-AI-Roboat.git`。
- 原分支：`哨兵底盘初步`。
- 导入 HEAD：`2046987ceada3fd50c4e065a655b6d32701fca07`，可达提交数：18。
- 历史标签：`legacy/chassis`。
- 迁移前本地变更（状态来自原仓库）：

```text
 M application/cmd/robot_cmd.c
```

### gimbal

- 原目录：`NSEonLu/`。2026-12-25 已重命名为 `upper_board/`，历史导入名保留作溯源记录。
- 原远程：`https://gitee.com/blue-has-qing/NSEonLu.git`。
- 原分支：`nsetr自瞄初步版本`。
- 导入 HEAD：`bb44372699516c3ac7059c3b8ddaebd217ee6ae5`，可达提交数：48。
- 历史标签：`legacy/gimbal`。
- 迁移前本地变更（状态来自原仓库）：

```text
M  AI/tests/test_gimbal_handoff.py
A  AI/tests/test_remote_channels.py
A  AI/tests/test_yaw_mount.py
M  application/cmd/robot_cmd.c
M  application/gimbal/gimbal.c
M  application/gimbal/gimbal.h
M  application/gimbal/yaw_2600_zero.md
M  application/robot_def.h
M  modules/motor/DJImotor/dji_motor.c
```

## 迁移方式

1. 在外层创建 `main`，提交统一入口、文档与构建脚本。
2. 从两套本地仓库分别导入当前 HEAD 的历史，以合并提交关联其祖先，使用目录前缀将源码纳入新仓库。原提交 ID、作者和提交信息保持不变。
3. 将迁移前已暂存 / 未暂存的工作区内容单独保存为新提交。旧仓库的暂存区划分记录在本机备份中。
4. 从新仓库当前索引移除误收录的 .NET 生成文件、Python 缓存和 IDE 临时文件；本地文件仍保留，旧历史不重写。
5. 完成文件内容核对和构建验证后，推送新私有远程。旧远程仓库不修改。

## 本机恢复材料

本机新仓库 `.git/local-migration/` 保存两边的 `--all` Git bundle、原始暂存 / 未暂存补丁、来源信息和工作区文件 SHA-256 清单。原 `.git` 元数据移动到 `.git/legacy-repositories/`，包含原分支、索引和配置。这些备份不上传 GitHub。

新仓库上传的历史覆盖两边当前分支的全部祖先；原仓库其他不相干分支只保存在本机 bundle 和原元数据内，不自动作为新的开发分支发布。历史标签指向迁移前 HEAD，现场改动见其后的单独提交。

旧历史中的生成文件仍可通过旧提交查看；`.gitignore` 只影响后续跟踪，历史未做清洗重写。

迁移保留两个工程目录，没有把它们变成 submodule，也没有改动控制逻辑和机器人参数。
