# ST-Link OpenOCD 调试配置

本文记录在 VS Code Cortex-Debug 中使用 ST-Link 调试 STM32F407 工程的配置和排错过程。

## 文件位置

本工程把 OpenOCD 配置文件放在项目根目录，与 `openocd_dap.cfg`、`openocd_jlink.cfg` 同级。

ST-Link 配置文件路径：

```text
openocd_stlink.cfg
```

VS Code 调试配置文件路径：

```text
.vscode/launch.json
```

## OpenOCD 配置

`openocd_stlink.cfg` 内容如下：

```cfg
# 选择调试器为 ST-Link
source [find interface/stlink.cfg]

# 选择接口为 SWD
transport select swd

# 选择目标芯片
source [find target/stm32f4x.cfg]
```

说明：

- `interface/stlink.cfg` 是 OpenOCD 自带的 ST-Link 接口脚本。
- `target/stm32f4x.cfg` 是 OpenOCD 自带的 STM32F4 目标芯片脚本。
- 本机使用的 xPack OpenOCD 版本中，`stlink.cfg` 使用新版 `st-link` 驱动，因此应使用 `transport select swd`。
- 不要使用 `transport select hla_swd`，否则会报错。

典型错误：

```text
Error: Debug adapter doesn't support 'hla_swd' transport
```

处理方式：

```cfg
transport select swd
```

## launch.json 配置

在 `.vscode/launch.json` 的 `configurations` 数组中加入：

```jsonc
{
    "name": "ST-Link",
    "cwd": "${workspaceRoot}",
    "executable": "${workspaceRoot}\\build\\basic_framework.elf",
    "request": "launch",
    "type": "cortex-debug",
    "device": "STM32F407IG",
    "svdFile": "STM32F407.svd",
    "servertype": "openocd",
    "configFiles": [
        "openocd_stlink.cfg"
    ],
    "runToEntryPoint": "main",
    "rtos": "FreeRTOS",
    "preLaunchTask": "build task",
    "liveWatch": {
        "enabled": true,
        "samplesPerSecond": 4
    }
}
```

## 依赖条件

需要满足以下条件：

- 已安装 VS Code 插件 `Cortex-Debug`。
- 已安装 ARM GCC 工具链，工程中使用的是 `arm-none-eabi-gdb.exe`、`arm-none-eabi-objdump.exe`、`arm-none-eabi-nm.exe`。
- 已安装 OpenOCD，本机路径示例：

```text
C:\xpack-openocd-0.12.0-7-win32-x64\xpack-openocd-0.12.0-7\bin\openocd.exe
```

- 已安装 ST-Link 驱动。Windows 下可通过 STM32CubeProgrammer 或 STSW-LINK009 安装。
- ST-Link 与目标板 SWD 接线正确。

常用 SWD 接线：

```text
ST-Link SWDIO -> STM32 PA13 / SWDIO
ST-Link SWCLK -> STM32 PA14 / SWCLK
ST-Link GND   -> 目标板 GND
ST-Link 3.3V  -> 目标板 3.3V 参考电压
```

注意：ST-Link 的 3.3V 引脚通常主要用于检测目标板电压，不建议依赖它给整块开发板供电。

## 排错记录

### OpenOCD 启动后立刻退出

VS Code 外层日志中可能只显示：

```text
OpenOCD: GDB Server Quit Unexpectedly. See gdb-server output in TERMINAL tab for more details.
```

这条日志不是根因。真正错误需要查看 VS Code 底部 `TERMINAL` 中的 `gdb-server` 输出。

### hla_swd 不支持

错误：

```text
openocd_stlink.cfg:5: Error: Debug adapter doesn't support 'hla_swd' transport
```

原因：

当前 xPack OpenOCD 的 `interface/stlink.cfg` 使用新版 `adapter driver st-link`，不是旧的 HLA 驱动。

解决：

```cfg
transport select swd
```

### libusb_open 权限错误

错误：

```text
Error: libusb_open() failed with LIBUSB_ERROR_ACCESS
Error: open failed
```

含义：

OpenOCD 找到了 ST-Link USB 设备，但没有权限或无法打开该设备。

常见原因：

- ST-Link 被 STM32CubeProgrammer、STM32CubeIDE、Keil、ST-Link Utility 等软件占用。
- ST-Link 驱动没有正确安装。
- 之前用 Zadig 改过 ST-Link 驱动，导致当前 OpenOCD 无法按预期访问。

处理顺序：

1. 关闭所有可能占用 ST-Link 的软件。
2. 重新插拔 ST-Link。
3. 安装或修复 ST-Link 官方驱动。
4. 在设备管理器中确认 ST-Link 设备无黄色感叹号。

## 跑通标志

调试成功时，日志中会出现类似内容：

```text
[stm32f4x.cpu] halted due to debug-request
Thread 2 "Current Execution" hit Temporary breakpoint 1, main () at Src/main.c:79
Started live-monitor-gdb session
```

这说明：

- OpenOCD 已成功启动。
- ST-Link 已成功连接目标芯片。
- 程序已进入调试流程。
- 已命中 `main()` 入口断点。

以下提示不是错误：

```text
Unable to match requested speed 2000 kHz, using 1800 kHz
```

它只表示 OpenOCD 无法精确使用 2000 kHz SWD 速度，自动改用了 1800 kHz。
