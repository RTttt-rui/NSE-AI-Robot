# bsp_log 模块详细解析

## 1. 模块定位

当前目录下的 `bsp_log` 不是运行时产生的日志文件，而是一个基于 SEGGER RTT 的嵌入式日志输出模块。

它主要由两个源码文件组成：

| 文件 | 作用 |
| --- | --- |
| `bsp_log.h` | 对外接口、日志宏、日志等级、编译开关 |
| `bsp_log.c` | RTT 初始化、普通格式化打印、浮点转字符串 |

该模块的目标是让 STM32 等嵌入式工程在调试阶段可以通过 RTT 输出日志，而不是依赖串口。

相比串口日志，RTT 的典型优势是：

- 不额外占用 UART 外设
- 调试器连接后即可查看输出
- 输出速度通常比串口更高
- 可以配合 J-Link RTT Viewer、Ozone、VSCode 调试任务查看日志
- 支持 SEGGER RTT 控制字符，例如清屏、文字颜色、颜色复位

## 2. 整体调用关系

模块中最核心的调用链如下：

```text
用户代码
  |
  |-- BSPLogInit()
  |     |
  |     `-- SEGGER_RTT_Init()
  |
  |-- LOGINFO()/LOGWARNING()/LOGERROR()
  |     |
  |     `-- LOG_PROTO(...)
  |           |
  |           `-- SEGGER_RTT_printf(...)
  |
  |-- PrintLog(...)
  |     |
  |     `-- SEGGER_RTT_vprintf(...)
  |
  `-- Float2Str(...)
        |
        `-- sprintf(...)
```

可以看到，`bsp_log` 自己并没有实现底层输出通道，真正负责传输的是 SEGGER RTT。

`bsp_log` 做的事情主要是：

- 初始化 RTT
- 固定使用 RTT buffer 0
- 封装带等级和颜色的日志宏
- 提供普通格式化输出函数
- 提供一个简单的浮点数转字符串工具

## 3. 头文件依赖

`bsp_log.h` 中包含了：

```c
#include "SEGGER_RTT.h"
#include "SEGGER_RTT_Conf.h"
#include <stdio.h>
```

这些依赖分别用于：

| 头文件 | 用途 |
| --- | --- |
| `SEGGER_RTT.h` | 提供 `SEGGER_RTT_Init`、`SEGGER_RTT_printf`、`SEGGER_RTT_vprintf`、`SEGGER_RTT_WriteString` 等接口 |
| `SEGGER_RTT_Conf.h` | 提供 RTT buffer、模式、大小等配置 |
| `<stdio.h>` | 提供 `sprintf` 声明 |

不过从严格 C 语言角度看，当前实现还隐含依赖了两个标准头文件：

```c
#include <stdarg.h>
#include <stdlib.h>
```

原因是：

- `PrintLog` 使用了 `va_list`、`va_start`、`va_end`，这些来自 `<stdarg.h>`
- `Float2Str` 使用了 `abs`，这个来自 `<stdlib.h>`

如果某些编译环境中恰好通过其他头文件间接包含了它们，代码可能能编译通过。但更稳妥的写法是在 `bsp_log.c` 或 `bsp_log.h` 中显式包含。

## 4. BUFFER_INDEX 的含义

头文件中定义：

```c
#define BUFFER_INDEX 0
```

RTT 支持多个上行 buffer。这里固定使用 buffer 0：

```c
SEGGER_RTT_printf(BUFFER_INDEX, ...);
SEGGER_RTT_vprintf(BUFFER_INDEX, ...);
```

也就是说，当前模块所有日志都会写入 RTT 的第 0 个通道。

如果工程中只使用一个 RTT 终端，这是最常见、最简单的做法。若以后希望区分不同输出流，例如：

- 普通日志走 buffer 0
- 调试数据走 buffer 1
- 高频数据流走 buffer 2

则可以扩展不同的 `BUFFER_INDEX` 或封装不同的打印接口。

## 5. 初始化函数 BSPLogInit

源码：

```c
void BSPLogInit()
{
    SEGGER_RTT_Init();
}
```

该函数非常简单，只调用了 `SEGGER_RTT_Init()`。

它的作用是初始化 RTT 控制块，使调试器可以找到 RTT buffer 并读取输出内容。

推荐调用时机：

```c
int main(void)
{
    HAL_Init();
    SystemClock_Config();

    BSPLogInit();
    LOGINFO("system start");

    while (1)
    {
    }
}
```

一般应在系统基础初始化完成后尽早调用，方便记录后续模块初始化过程。

如果没有调用 `BSPLogInit()`，在某些情况下 RTT 仍可能因为 SEGGER 库内部机制而工作，但这不应该被依赖。显式初始化更清晰。

## 6. 日志宏的核心：LOG_PROTO

头文件中的核心宏如下：

```c
#define LOG_PROTO(type, color, format, ...)                       \
        SEGGER_RTT_printf(BUFFER_INDEX, "  %s%s" format "\r\n%s", \
                          color,                                  \
                          type,                                   \
                          ##__VA_ARGS__,                          \
                          RTT_CTRL_RESET)
```

这个宏负责所有带等级日志的统一格式。

它接收四类参数：

| 参数 | 含义 |
| --- | --- |
| `type` | 日志等级前缀，例如 `I:`、`W:`、`E:` |
| `color` | RTT 颜色控制符 |
| `format` | 用户传入的格式字符串 |
| `...` | 用户传入的格式化参数 |

最终输出格式可以拆成：

```text
"  " + 颜色控制符 + 日志等级前缀 + 用户日志内容 + "\r\n" + 颜色复位符
```

其中开头有两个空格：

```c
"  %s%s"
```

所以实际显示时日志前面会有缩进。

### 6.1 宏展开示例

用户写：

```c
LOGERROR("can init failed, code = %d", error_code);
```

宏展开后逻辑上接近：

```c
SEGGER_RTT_printf(
    0,
    "  %s%s" "can init failed, code = %d" "\r\n%s",
    RTT_CTRL_TEXT_BRIGHT_RED,
    "E:",
    error_code,
    RTT_CTRL_RESET
);
```

最终输出类似：

```text
  E:can init failed, code = 3
```

如果终端支持 RTT 颜色控制，这一行会显示为亮红色，打印结束后颜色会被重置。

### 6.2 `##__VA_ARGS__` 的作用

宏中使用了：

```c
##__VA_ARGS__
```

这样可以兼容没有额外格式化参数的调用。

例如：

```c
LOGINFO("system start");
```

和：

```c
LOGINFO("speed = %d", speed);
```

都可以正常编译。

注意：`##__VA_ARGS__` 是常见的 GNU 扩展写法，多数嵌入式 GCC 工具链支持。若换成严格标准 C 编译器，需要确认是否兼容。

## 7. 三级日志接口

当前模块提供了三级带颜色日志：

```c
#define LOGINFO(format, ...)    LOG_PROTO("I:", RTT_CTRL_TEXT_BRIGHT_GREEN,  format, ##__VA_ARGS__)
#define LOGWARNING(format, ...) LOG_PROTO("W:", RTT_CTRL_TEXT_BRIGHT_YELLOW, format, ##__VA_ARGS__)
#define LOGERROR(format, ...)   LOG_PROTO("E:", RTT_CTRL_TEXT_BRIGHT_RED,    format, ##__VA_ARGS__)
```

| 日志接口 | 前缀 | 颜色 | 适用场景 |
| --- | --- | --- | --- |
| `LOGINFO` | `I:` | 亮绿色 | 正常状态、初始化成功、普通数据观察 |
| `LOGWARNING` | `W:` | 亮黄色 | 可恢复异常、临界状态、偶发错误 |
| `LOGERROR` | `E:` | 亮红色 | 初始化失败、模块离线、严重异常 |

### 7.1 LOGINFO

用于记录正常运行状态。

示例：

```c
LOGINFO("system start");
LOGINFO("imu init success");
LOGINFO("motor speed = %d", speed);
```

适合记录：

- 系统启动
- 模块初始化完成
- 当前工作模式
- 控制状态切换
- 低频传感器数据

### 7.2 LOGWARNING

用于记录不致命但需要关注的问题。

示例：

```c
LOGWARNING("battery voltage low");
LOGWARNING("can timeout count = %d", timeout_cnt);
LOGWARNING("remote signal unstable");
```

适合记录：

- 电压偏低
- 通信偶发超时
- 遥控信号短暂异常
- 传感器数据抖动
- 温度接近阈值

### 7.3 LOGERROR

用于记录严重异常。

示例：

```c
LOGERROR("can init failed");
LOGERROR("motor offline");
LOGERROR("imu not detected");
```

适合记录：

- 外设初始化失败
- 关键模块离线
- 传感器不存在
- 参数非法
- 系统进入错误状态

## 8. 普通日志接口 LOG

头文件中还有一个无颜色、无等级前缀的日志宏：

```c
#define LOG(format, ...) LOG_PROTO("", "", format, ##__VA_ARGS__)
```

它仍然会走 `LOG_PROTO`，所以会自动添加：

- 开头两个空格
- 末尾 `\r\n`
- 最后的 `RTT_CTRL_RESET`

但它不会添加 `I:`、`W:`、`E:`，也不会改变颜色。

示例：

```c
LOG("hello");
LOG("value = %d", value);
```

适合临时调试或不需要等级区分的输出。

## 9. 清屏宏 LOG_CLEAR

头文件中定义：

```c
#define LOG_CLEAR() SEGGER_RTT_WriteString(0, "  " RTT_CTRL_CLEAR)
```

它向 RTT buffer 0 写入清屏控制符。

功能：

- 清除 RTT Viewer 或兼容终端中的显示内容
- 便于重新观察新一轮日志

注意：

- 是否真的清屏取决于查看日志的终端是否支持 `RTT_CTRL_CLEAR`
- 这里同样写死使用 buffer 0，没有使用 `BUFFER_INDEX`

为了风格一致，可以考虑改成：

```c
#define LOG_CLEAR() SEGGER_RTT_WriteString(BUFFER_INDEX, "  " RTT_CTRL_CLEAR)
```

## 10. 编译开关 DISABLE_LOG_SYSTEM

头文件中通过条件编译控制三级日志是否启用：

```c
#if DISABLE_LOG_SYSTEM
#define LOGINFO(format, ...)
#define LOGWARNING(format, ...)
#define LOGERROR(format, ...)
#else
#define LOGINFO(format, ...) LOG_PROTO("I:", RTT_CTRL_TEXT_BRIGHT_GREEN, format, ##__VA_ARGS__)
#define LOGWARNING(format, ...) LOG_PROTO("W:", RTT_CTRL_TEXT_BRIGHT_YELLOW, format, ##__VA_ARGS__)
#define LOGERROR(format, ...) LOG_PROTO("E:", RTT_CTRL_TEXT_BRIGHT_RED, format, ##__VA_ARGS__)
#endif
```

当 `DISABLE_LOG_SYSTEM` 被定义为非 0 时：

```c
LOGINFO("system start");
LOGWARNING("voltage low");
LOGERROR("motor offline");
```

会被预处理为空宏，最终不产生日志输出。

这适合 release 版本或上车版本关闭日志，减少：

- 调试输出开销
- RTT 依赖风险
- 高频日志对实时性的影响

### 10.1 潜在编译问题

当前写法是：

```c
#if DISABLE_LOG_SYSTEM
```

如果编译器没有定义 `DISABLE_LOG_SYSTEM`，有些工具链会把它当作 0 处理，但可能产生 warning。

更稳妥的写法是：

```c
#if defined(DISABLE_LOG_SYSTEM) && DISABLE_LOG_SYSTEM
```

或者：

```c
#ifndef DISABLE_LOG_SYSTEM
#define DISABLE_LOG_SYSTEM 0
#endif
```

这样可以避免未定义宏带来的警告。

### 10.2 PrintLog 不受该开关控制

需要注意：`DISABLE_LOG_SYSTEM` 只关闭：

- `LOGINFO`
- `LOGWARNING`
- `LOGERROR`

它不会关闭：

- `LOG`
- `LOG_CLEAR`
- `PrintLog`
- `BSPLogInit`

所以如果想在 release 版本彻底关闭所有日志输出，还需要额外处理 `LOG` 和 `PrintLog`。

## 11. PrintLog 函数解析

源码：

```c
int PrintLog(const char *fmt, ...)
{
    va_list args;
    va_start(args, fmt);
    int n = SEGGER_RTT_vprintf(BUFFER_INDEX, fmt, &args);
    va_end(args);
    return n;
}
```

这个函数相当于 RTT 版本的 `printf`。

使用示例：

```c
PrintLog("hello\r\n");
PrintLog("motor id = %d, speed = %d\r\n", id, speed);
```

它的特点：

| 特性 | 说明 |
| --- | --- |
| 支持格式化 | 支持 `%d`、`%s`、`%x` 等常见格式 |
| 不自动换行 | 需要用户自己写 `\r\n` |
| 不自动加等级 | 不会加 `I:`、`W:`、`E:` |
| 不自动加颜色 | 不会改变输出颜色 |
| 返回值 | 返回 RTT 打印的字符数 |

### 11.1 `SEGGER_RTT_vprintf` 的参数

调用：

```c
SEGGER_RTT_vprintf(BUFFER_INDEX, fmt, &args);
```

其中：

- `BUFFER_INDEX` 为 0
- `fmt` 是用户传入的格式字符串
- `&args` 是可变参数列表指针

这符合 SEGGER RTT 常见接口形式。

### 11.2 PrintLog 和 LOGINFO 的区别

| 对比项 | `PrintLog` | `LOGINFO/LOGWARNING/LOGERROR` |
| --- | --- | --- |
| 实现形式 | 函数 | 宏 |
| 日志等级 | 无 | 有 |
| 颜色 | 无 | 有 |
| 自动换行 | 无 | 有 |
| 可被 `DISABLE_LOG_SYSTEM` 关闭 | 否 | 是 |
| 返回值 | 有 | 通常不使用 |
| 调用开销 | 有函数调用和可变参数处理 | 宏展开后直接调用 RTT printf |

如果是规范化运行日志，推荐使用三级日志宏。

如果是临时调试、需要手动控制格式、需要返回打印字符数，可以使用 `PrintLog`。

## 12. 浮点数输出问题

文档中已经提示：

> RTT 不支持直接使用 `%f` 进行浮点格式化。

因此不推荐：

```c
float current = 1.23f;
LOGINFO("current = %f", current);
```

推荐：

```c
float current = 1.23f;
char str[32];

Float2Str(str, current);
LOGINFO("current = %s", str);
```

## 13. Float2Str 函数解析

源码：

```c
void Float2Str(char *str, float va)
{
    int flag = va < 0;
    int head = (int)va;
    int point = (int)((va - head) * 1000);
    head = abs(head);
    point = abs(point);
    if (flag)
        sprintf(str, "-%d.%d", head, point);
    else
        sprintf(str, "%d.%d", head, point);
}
```

该函数把浮点数转换成字符串，保留小数点后三位左右。

处理流程：

1. 判断是否为负数：

```c
int flag = va < 0;
```

2. 取整数部分：

```c
int head = (int)va;
```

3. 计算小数部分乘以 1000：

```c
int point = (int)((va - head) * 1000);
```

4. 对整数部分和小数部分取绝对值：

```c
head = abs(head);
point = abs(point);
```

5. 按正负号拼接字符串：

```c
sprintf(str, "-%d.%d", head, point);
sprintf(str, "%d.%d", head, point);
```

### 13.1 示例分析

输入：

```c
Float2Str(str, 12.345f);
```

中间值大致为：

```text
flag = 0
head = 12
point = 345
```

输出：

```text
12.345
```

输入：

```c
Float2Str(str, -12.345f);
```

中间值大致为：

```text
flag = 1
head = -12 -> abs 后为 12
point = -345 -> abs 后为 345
```

输出：

```text
-12.345
```

## 14. Float2Str 的边界问题

当前 `Float2Str` 可以用于简单调试，但存在几个值得注意的问题。

### 14.1 小数部分不会补零

例如：

```c
Float2Str(str, 1.005f);
```

可能输出：

```text
1.5
```

而不是更符合三位小数习惯的：

```text
1.005
```

原因是格式字符串使用了：

```c
"%d.%d"
```

小数部分没有使用宽度和补零格式。

更合适的是：

```c
"%d.%03d"
```

### 14.2 不进行四舍五入

当前实现只是截断：

```c
int point = (int)((va - head) * 1000);
```

例如：

```c
1.9999
```

可能被输出为：

```text
1.999
```

而不是：

```text
2.000
```

对于调试日志通常可以接受，但如果用于显示精确数值，需要改进。

### 14.3 浮点误差会影响结果

二进制浮点无法精确表示很多十进制小数。

例如 `1.23f` 在内存中不一定正好是 1.230000，因此：

```c
(int)((va - head) * 1000)
```

可能出现小一位的情况。

### 14.4 没有检查输出 buffer 大小

函数签名是：

```c
void Float2Str(char *str, float va);
```

内部直接使用：

```c
sprintf(str, ...);
```

这意味着函数不知道 `str` 的真实长度。

如果传入 buffer 太小，就可能发生越界写入。

例如这是危险的：

```c
char str[4];
Float2Str(str, 123.456f);
```

更安全的接口应该传入 buffer 长度，并使用 `snprintf`。

### 14.5 对极大数值不安全

当前实现会把 float 强制转换成 int：

```c
int head = (int)va;
```

如果浮点数超出 `int` 表示范围，行为可能不可靠。

用于电流、电压、角度、速度等常规调试数据通常问题不大，但不适合通用数值转换。

## 15. 可改进的 Float2Str 写法

如果保持简单，并希望固定三位小数，可以改成类似：

```c
void Float2Str(char *str, float va)
{
    int flag = va < 0;
    int head = (int)va;
    int point = (int)((va - head) * 1000);

    head = abs(head);
    point = abs(point);

    if (flag)
        sprintf(str, "-%d.%03d", head, point);
    else
        sprintf(str, "%d.%03d", head, point);
}
```

这只解决补零问题，没有解决 buffer 越界和四舍五入问题。

更安全的方向是：

```c
void Float2Str(char *str, size_t size, float va)
{
    int flag = va < 0;
    int head = (int)va;
    int point = (int)((va - head) * 1000);

    head = abs(head);
    point = abs(point);

    if (flag)
        snprintf(str, size, "-%d.%03d", head, point);
    else
        snprintf(str, size, "%d.%03d", head, point);
}
```

不过这会改变函数接口，所有调用处也要一起修改。

## 16. 输出格式细节

以：

```c
LOGINFO("speed = %d", 3000);
```

为例，实际格式由 `LOG_PROTO` 拼出：

```c
"  %s%s" format "\r\n%s"
```

组合结果：

```text
两个空格
颜色控制符
I:
speed = 3000
\r\n
颜色复位符
```

实际用户可见内容大致是：

```text
  I:speed = 3000
```

其中颜色控制符和颜色复位符一般不会显示成普通字符，而是被 RTT Viewer 或 Ozone 解释成控制动作。

## 17. 换行使用 `\r\n`

日志宏中使用：

```c
"\r\n"
```

这是嵌入式串口和终端中常见的 CRLF 换行方式。

相比只使用 `\n`，`\r\n` 在一些终端中可以避免只换行不回到行首的问题。

`PrintLog` 不会自动添加换行，所以使用时建议手动写：

```c
PrintLog("value = %d\r\n", value);
```

## 18. 颜色控制符

三级日志使用：

```c
RTT_CTRL_TEXT_BRIGHT_GREEN
RTT_CTRL_TEXT_BRIGHT_YELLOW
RTT_CTRL_TEXT_BRIGHT_RED
RTT_CTRL_RESET
```

这些宏由 SEGGER RTT 提供。

它们本质上是特殊控制字符串，用于告诉 RTT Viewer 或兼容终端切换文字颜色。

| 控制符 | 作用 |
| --- | --- |
| `RTT_CTRL_TEXT_BRIGHT_GREEN` | 切换到亮绿色 |
| `RTT_CTRL_TEXT_BRIGHT_YELLOW` | 切换到亮黄色 |
| `RTT_CTRL_TEXT_BRIGHT_RED` | 切换到亮红色 |
| `RTT_CTRL_RESET` | 恢复默认显示属性 |

如果使用的终端不支持这些控制符，可能会出现：

- 没有颜色
- 控制字符被忽略
- 控制字符显示异常

已有文档中也提到，某些 Ozone 版本可能出现不换行或没有颜色的问题。

## 19. 使用建议

推荐分层使用日志：

### 19.1 初始化阶段

```c
BSPLogInit();
LOGINFO("log init ok");

if (CAN_Init() != 0)
{
    LOGERROR("can init failed");
}
else
{
    LOGINFO("can init ok");
}
```

初始化阶段适合多打一些日志，因为它能快速定位系统启动卡在哪个模块。

### 19.2 周期任务中

周期任务中要控制日志频率。

不推荐在 1 kHz 控制循环中每次都输出：

```c
LOGINFO("speed = %d", speed);
```

更合适的是降频输出：

```c
static uint32_t log_cnt = 0;

if (++log_cnt >= 100)
{
    log_cnt = 0;
    LOGINFO("speed = %d", speed);
}
```

这样可以降低日志对实时控制的影响。

### 19.3 异常处理

异常状态建议用 `LOGWARNING` 或 `LOGERROR`，并带上关键上下文。

例如：

```c
LOGWARNING("can timeout, id = 0x%x, count = %d", can_id, timeout_cnt);
LOGERROR("motor offline, id = %d", motor_id);
```

不要只写：

```c
LOGERROR("error");
```

这类日志后期很难定位问题。

## 20. 常见问题排查

### 20.1 没有任何日志输出

优先检查：

- 是否调用了 `BSPLogInit()`
- 是否通过支持 RTT 的调试方式启动
- J-Link / CMSIS-DAP / DAPLink 调试任务是否正确启动
- RTT Viewer 或 Ozone 是否连接到正确芯片
- RTT buffer index 是否为 0
- SEGGER RTT 源文件是否已加入工程编译

### 20.2 `PrintLog` 有输出，但三级日志没有输出

重点检查：

```c
DISABLE_LOG_SYSTEM
```

如果它被定义为 1，则：

```c
LOGINFO
LOGWARNING
LOGERROR
```

都会被定义为空。

### 20.3 日志没有颜色

可能原因：

- 当前 RTT 查看工具不支持颜色控制
- Ozone 版本兼容性问题
- 控制字符被终端忽略

这通常不影响日志内容本身。

### 20.4 浮点数打印异常

不要直接使用：

```c
LOGINFO("current = %f", current);
```

应使用：

```c
char str[32];
Float2Str(str, current);
LOGINFO("current = %s", str);
```

### 20.5 日志导致系统变慢

可能原因：

- 高频循环中打印过多
- RTT buffer 满
- RTT 配置为阻塞模式
- 调试器读取速度跟不上

解决方向：

- 降低打印频率
- 只在状态变化时打印
- 检查 `SEGGER_RTT_Conf.h` 中 buffer 大小和模式
- release 版本使用 `DISABLE_LOG_SYSTEM`

## 21. 当前代码的优点

当前模块的优点很明确：

- 接口简单，学习成本低
- 日志等级清晰
- 颜色区分直观
- 宏封装后使用方便
- 可以通过 `DISABLE_LOG_SYSTEM` 快速关闭三级日志
- 适合嵌入式调试阶段快速定位问题

典型使用只需要：

```c
BSPLogInit();
LOGINFO("system start");
LOGWARNING("voltage low");
LOGERROR("motor offline");
```

## 22. 当前代码的不足

主要不足有：

| 问题 | 影响 |
| --- | --- |
| 未显式包含 `<stdarg.h>` | `va_list` 等符号依赖不够清晰 |
| 未显式包含 `<stdlib.h>` | `abs` 声明依赖不够清晰 |
| `#if DISABLE_LOG_SYSTEM` 对未定义宏不够稳妥 | 可能产生编译警告 |
| `LOG` 不受 `DISABLE_LOG_SYSTEM` 控制 | release 版本可能仍有输出 |
| `PrintLog` 不受 `DISABLE_LOG_SYSTEM` 控制 | 无法一键关闭所有日志 |
| `Float2Str` 使用 `sprintf` | 存在 buffer 越界风险 |
| `Float2Str` 小数不补零 | 输出格式可能不符合三位小数预期 |
| `Float2Str` 不四舍五入 | 数值显示只是截断 |
| 高频日志没有节流机制 | 可能影响实时性 |

## 23. 建议的轻量级修改

如果只做小范围增强，建议优先改这些点：

### 23.1 补全头文件

在 `bsp_log.c` 中加入：

```c
#include <stdarg.h>
#include <stdlib.h>
```

### 23.2 更稳妥地处理 DISABLE_LOG_SYSTEM

在 `bsp_log.h` 中加入默认值：

```c
#ifndef DISABLE_LOG_SYSTEM
#define DISABLE_LOG_SYSTEM 0
#endif
```

### 23.3 修正 Float2Str 小数补零

把：

```c
sprintf(str, "-%d.%d", head, point);
sprintf(str, "%d.%d", head, point);
```

改为：

```c
sprintf(str, "-%d.%03d", head, point);
sprintf(str, "%d.%03d", head, point);
```

这样 `1.005` 不会显示成 `1.5`。

### 23.4 LOG_CLEAR 使用统一 buffer

把：

```c
#define LOG_CLEAR() SEGGER_RTT_WriteString(0, "  " RTT_CTRL_CLEAR)
```

改为：

```c
#define LOG_CLEAR() SEGGER_RTT_WriteString(BUFFER_INDEX, "  " RTT_CTRL_CLEAR)
```

## 24. 建议的使用规范

为了让日志长期可维护，建议按照下面规则使用：

| 场景 | 推荐接口 |
| --- | --- |
| 系统启动、模块初始化成功 | `LOGINFO` |
| 状态变化、模式切换 | `LOGINFO` |
| 可恢复异常、接近阈值 | `LOGWARNING` |
| 初始化失败、模块离线、关键错误 | `LOGERROR` |
| 临时调试、特殊格式控制 | `PrintLog` |
| 输出浮点数 | `Float2Str` 后用 `%s` 打印 |

日志内容建议包含：

- 模块名
- 关键变量
- 错误码
- 设备 ID
- 触发条件

例如：

```c
LOGERROR("[CAN] motor offline, id = %d, timeout = %d", motor_id, timeout_cnt);
LOGWARNING("[IMU] temp high, temp = %s", temp_str);
LOGINFO("[CHASSIS] mode = %d", chassis_mode);
```

## 25. 总结

`bsp_log` 是一个轻量级 RTT 日志模块，适合嵌入式工程调试阶段使用。

它的核心设计是：

- `BSPLogInit()` 初始化 RTT
- `LOGINFO`、`LOGWARNING`、`LOGERROR` 提供三级彩色日志
- `LOG_PROTO` 统一封装输出格式
- `PrintLog` 提供普通 RTT 格式化输出
- `Float2Str` 解决 RTT 不方便直接打印浮点数的问题
- `DISABLE_LOG_SYSTEM` 用于 release 阶段关闭三级日志

如果只是学习和调试，当前实现已经足够使用。

如果要用于长期维护的机器人工程，建议至少补强：

- 标准头文件包含
- `DISABLE_LOG_SYSTEM` 默认值
- `Float2Str` 的补零和安全性
- 高频日志节流
- release 版本完整关闭日志的策略

