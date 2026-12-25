# 来源与第三方组件

本仓库整合了以下本地工程及其当前分支历史：

- 底盘工程：`https://github.com/RTttt-rui/NSE-AI-Roboat.git`，目录 `lower_board/`（原 `NSE-AI-Roboat/`）。
- 云台工程：`https://gitee.com/blue-has-qing/NSEonLu.git`，目录 `upper_board/`（原 `NSEonLu/`）。

两个工程均基于湖南大学 RoboMaster 跃鹿战队的 basic_framework，原项目地址记录在各工程 README 中。原根许可证均为 MIT，版权行为 `Copyright (c) 2022 NeoZng`；原许可文本、源码署名和上游文档保留，新根目录 LICENSE 沿用相同文本。

第三方组件仍按各自随附许可分发，包括但不限于：

- `Drivers/CMSIS/LICENSE.txt` 及设备支持包内的许可文件。
- `Drivers/STM32F4xx_HAL_Driver/LICENSE.txt`。
- `Middlewares/ST/STM32_USB_Device_Library/LICENSE.txt`。
- `Middlewares/Third_Party/FreeRTOS/Source/LICENSE`。
- DSP、SEGGER 等组件的随附许可、文件头或使用条款。

上述路径在两个工程内分别存在。根目录 MIT 文本不覆盖第三方组件的自身条款；已有参考资料和外部协议文档的权利归其原作者或发布方。后续如对外分发，需保留相关声明。
