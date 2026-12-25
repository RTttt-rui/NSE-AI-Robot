# VS Code + J-Link RTT 配置说明

## 1. `tasks.json` 里的 `$gcc` 警告

VS Code 报：

```text
值不被接受。有效值: "$msCompile", "$lessCompile", ...
```

原因是 `.vscode/tasks.json` 里原来写了：

```json
"problemMatcher": [
    "$gcc"
]
```

但当前 VS Code 的任务配置 schema 不认识 `$gcc` 这个内置 problem matcher，所以提示它不是合法值。

解决方式是改成自定义 gcc problem matcher：

```json
"problemMatcher": {
    "owner": "cpp",
    "fileLocation": [
        "absolute"
    ],
    "pattern": {
        "regexp": "^(.*):(\\d+):(\\d+):\\s+(warning|error):\\s+(.*)$",
        "file": 1,
        "line": 2,
        "column": 3,
        "severity": 4,
        "message": 5
    }
}
```

这样 VS Code 可以识别 gcc 输出里的错误和警告，例如：

```text
main.c:12:5: error: something wrong
main.c:20:3: warning: something suspicious
```

## 2. OpenOCD 启动信息

看到：

```text
xPack Open On-Chip Debugger 0.12.0+dev-02228-ge5888bda3-dirty (2025-10-04-22:44)
Licensed under GNU GPL v2
For bug reports, read
        http://openocd.org/doc/doxygen/bugs.html
```

这不是报错，只是 OpenOCD 正常启动时打印的版本信息。

真正的错误通常会出现在后面，例如：

```text
Error: unable to open CMSIS-DAP device
Error: no device found
Error: init mode failed
```

## 3. `JlinkRTTClient` 找不到

报错：

```text
JlinkRTTClient: The term 'JlinkRTTClient' is not recognized as a name of a cmdlet, function, script file, or executable program.
```

原因是系统 PATH 里找不到这个命令，而且实际文件名通常是：

```text
JLinkRTTClient.exe
```

你电脑上的实际路径是：

```text
C:\Program Files (x86)\SEGGER\JLink\JLinkRTTClient.exe
```

所以 `tasks.json` 里的 `log` 任务应该使用绝对路径。

## 4. PowerShell 把 `(x86)` 当成命令

报错：

```text
x86: The term 'x86' is not recognized as a name of a cmdlet, function, script file, or executable program.
```

原因是 `type: "shell"` 会让 PowerShell 解析命令，而路径：

```text
C:\Program Files (x86)\SEGGER\JLink\JLinkRTTClient.exe
```

包含空格和括号，容易被 PowerShell 错误拆分。

解决方式是把 `log` 任务改成 `process` 类型：

```json
{
    "label": "log",
    "type": "process",
    "command": "C:\\Program Files (x86)\\SEGGER\\JLink\\JLinkRTTClient.exe",
    "args": [],
    "problemMatcher": []
}
```

这样 VS Code 会直接启动 exe，不经过 PowerShell 解析。

## 5. J-Link RTT Client 启动信息

看到：

```text
###RTT Client: ************************************************************
###RTT Client: *               SEGGER Microcontroller GmbH                *
###RTT Client: *   Solutions for real time microcontroller applications   *
###RTT Client: ************************************************************
###RTT Client: Connecting to J-Link RTT Server via localhost:19021 ...
```

这是 `JLinkRTTClient` 正常启动后的信息。

它正在连接本机的 J-Link RTT Server：

```text
localhost:19021
```

注意：`JLinkRTTClient.exe` 只是客户端，它不会直接连接开发板。它需要先有一个 J-Link 调试会话启动 RTT Server。

## 6. 如果 RTT Server 启用了，会看到什么

如果 RTT Server 已经启用，`JLinkRTTClient` 不会一直停在：

```text
Connecting to J-Link RTT Server via localhost:19021 ...
```

而是会连接成功，并显示类似：

```text
###RTT Client: Connected.
###RTT Client: Searching for RTT Control Block...
###RTT Client: RTT Control Block found.
```

后面会显示程序通过 RTT 打印出来的日志，例如：

```text
[INFO] system init
[INFO] motor online
[WARN] can timeout
```

如果程序里用了：

```c
SEGGER_RTT_printf();
SEGGER_RTT_WriteString();
```

或者你的 `bsp_log` 最终走的是 RTT，就会在这里显示。

简单判断：

```text
一直 Connecting...           没有 RTT Server，或者没连上
Connected                    客户端连上 J-Link RTT Server
RTT Control Block found      在芯片 RAM 里找到 RTT 缓冲区
出现日志内容                 RTT 日志链路完全正常
```

## 7. J-Link 调试启动顺序

你的 `.vscode/launch.json` 里有 J-Link 配置：

```json
{
    "name": "Jlink",
    "servertype": "jlink",
    "interface": "swd"
}
```

正确操作顺序：

1. VS Code 左侧打开“运行和调试”。
2. 顶部下拉选择 `Jlink`，不是 `ST-Link`，也不是 `DAPlink`。
3. 按 `F5` 启动调试。
4. 等 J-Link GDB Server 启动并连上板子。
5. 再运行 VS Code 任务 `log`。

如果顺序正确，`JLinkRTTClient` 应该从：

```text
Connecting to J-Link RTT Server via localhost:19021 ...
```

变成类似：

```text
Connected.
Searching for RTT Control Block...
RTT Control Block found.
```

如果还是一直 `Connecting...`，常见原因是：

```text
没有启动 Jlink 调试配置
J-Link 调试还没真正连上芯片
J-Link GDB Server 没有启动 RTT Server
程序里没有初始化或使用 SEGGER RTT
板子程序没有跑起来，停在 main 前或 HardFault
```

