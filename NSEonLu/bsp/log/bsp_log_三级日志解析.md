# bsp_log 三级日志解析

## 1. 三级日志是什么

`bsp_log` 中的三级日志指的是下面三个宏：

```c
LOGINFO(...)
LOGWARNING(...)
LOGERROR(...)
```

它们分别表示三种不同等级的日志输出：

| 日志宏 | 含义 | 典型用途 |
| --- | --- | --- |
| `LOGINFO` | 普通信息 | 打印系统正常运行状态 |
| `LOGWARNING` | 警告信息 | 打印非致命异常或需要注意的状态 |
| `LOGERROR` | 错误信息 | 打印严重错误或模块异常 |

这三个宏本质上还是通过 SEGGER RTT 输出字符串，只是在普通打印的基础上自动增加了日志等级前缀、颜色控制和换行。

## 2. 三个日志等级的作用

### 2.1 LOGINFO

`LOGINFO` 用于输出普通运行信息。

示例：

```c
LOGINFO("system start");
LOGINFO("motor speed = %d", speed);
LOGINFO("imu init success");
```

它适合用来记录程序的正常状态，例如：

- 系统启动成功
- 某个模块初始化成功
- 当前传感器数据
- 当前控制状态

输出效果类似：

```text
I:system start
I:motor speed = 3000
I:imu init success
```

其中 `I:` 表示 information，也就是普通信息。

### 2.2 LOGWARNING

`LOGWARNING` 用于输出警告信息。

示例：

```c
LOGWARNING("battery voltage low");
LOGWARNING("can timeout count = %d", timeout_cnt);
LOGWARNING("imu temperature high");
```

它适合用来记录程序还能继续运行，但状态不太正常的情况，例如：

- 电压偏低
- CAN 通信偶发超时
- 传感器数据不稳定
- 温度偏高

输出效果类似：

```text
W:battery voltage low
W:can timeout count = 3
W:imu temperature high
```

其中 `W:` 表示 warning，也就是警告。

### 2.3 LOGERROR

`LOGERROR` 用于输出错误信息。

示例：

```c
LOGERROR("can init failed");
LOGERROR("motor offline");
LOGERROR("imu not detected");
```

它适合用来记录比较严重的问题，例如：

- 外设初始化失败
- 电机离线
- 传感器未检测到
- 内存申请失败
- 程序进入异常状态

输出效果类似：

```text
E:can init failed
E:motor offline
E:imu not detected
```

其中 `E:` 表示 error，也就是错误。

## 3. 三级日志的实现原理

三级日志定义在 `bsp_log.h` 中：

```c
#define LOGINFO(format, ...) LOG_PROTO("I:", RTT_CTRL_TEXT_BRIGHT_GREEN, format, ##__VA_ARGS__)
#define LOGWARNING(format, ...) LOG_PROTO("W:", RTT_CTRL_TEXT_BRIGHT_YELLOW, format, ##__VA_ARGS__)
#define LOGERROR(format, ...) LOG_PROTO("E:", RTT_CTRL_TEXT_BRIGHT_RED, format, ##__VA_ARGS__)
```

这三个宏最终都会调用 `LOG_PROTO`：

```c
#define LOG_PROTO(type, color, format, ...)                       \
        SEGGER_RTT_printf(BUFFER_INDEX, "  %s%s" format "\r\n%s", \
                          color,                                  \
                          type,                                   \
                          ##__VA_ARGS__,                          \
                          RTT_CTRL_RESET)
```

也就是说，三级日志并不是三个真正的函数，而是三个 C 语言宏。

例如：

```c
LOGERROR("can init failed");
```

展开后大致等价于：

```c
SEGGER_RTT_printf(BUFFER_INDEX,
                  "  %s%s" "can init failed" "\r\n%s",
                  RTT_CTRL_TEXT_BRIGHT_RED,
                  "E:",
                  RTT_CTRL_RESET);
```

最终通过 RTT 输出：

```text
E:can init failed
```

如果当前调试终端支持 RTT 颜色控制，还会显示为红色。

## 4. 颜色和前缀

三级日志使用不同颜色区分不同严重程度：

| 日志等级 | 前缀 | 颜色 |
| --- | --- | --- |
| `LOGINFO` | `I:` | 亮绿色 |
| `LOGWARNING` | `W:` | 亮黄色 |
| `LOGERROR` | `E:` | 亮红色 |

对应代码如下：

```c
RTT_CTRL_TEXT_BRIGHT_GREEN
RTT_CTRL_TEXT_BRIGHT_YELLOW
RTT_CTRL_TEXT_BRIGHT_RED
```

打印完成后，日志宏还会输出：

```c
RTT_CTRL_RESET
```

这个控制符用于恢复终端默认颜色，避免后面的输出继续沿用当前日志颜色。

## 5. 和 PrintLog 的区别

`PrintLog` 是普通格式化输出函数：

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

使用示例：

```c
PrintLog("hello %d\r\n", 123);
```

它只负责把字符串输出到 RTT，不会自动加日志等级、颜色和换行。

三级日志则会自动完成这些事情：

```c
LOGINFO("hello %d", 123);
```

输出效果类似：

```text
I:hello 123
```

对比如下：

| 功能 | `PrintLog` | 三级日志 |
| --- | --- | --- |
| 格式化输出 | 支持 | 支持 |
| 自动添加等级前缀 | 不支持 | 支持 |
| 自动换行 | 不支持 | 支持 |
| 自动颜色区分 | 不支持 | 支持 |
| 可通过宏关闭 | 不支持 | 支持 |

## 6. 为什么三级日志可能无法打印

`bsp_log.h` 中有下面这段代码：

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

如果工程中定义了：

```c
DISABLE_LOG_SYSTEM
```

并且它的值为非 0，那么三个日志宏会被定义为空。

例如：

```c
LOGINFO("system start");
```

预处理后会变成空语句，不会产生任何输出。

所以如果 `PrintLog` 能打印，但 `LOGINFO`、`LOGWARNING`、`LOGERROR` 没有输出，应该优先检查工程编译选项中是否启用了：

```c
DISABLE_LOG_SYSTEM=1
```

## 7. 浮点数打印注意事项

SEGGER RTT 的格式化输出通常不支持直接使用 `%f` 打印浮点数。

不推荐这样写：

```c
float current = 1.23f;
LOGINFO("current = %f", current);
```

应该先使用 `Float2Str` 转换成字符串：

```c
float current = 1.23f;
char str[32];

Float2Str(str, current);
LOGINFO("current = %s", str);
```

`PrintLog` 同样需要注意这个问题。

## 8. 推荐使用方式

正常状态使用 `LOGINFO`：

```c
LOGINFO("system start");
LOGINFO("motor init success");
```

可恢复或暂时异常使用 `LOGWARNING`：

```c
LOGWARNING("remote control signal unstable");
LOGWARNING("can timeout count = %d", timeout_cnt);
```

严重错误使用 `LOGERROR`：

```c
LOGERROR("can init failed");
LOGERROR("motor offline");
```

临时调试或不需要等级区分时，可以使用 `PrintLog`：

```c
PrintLog("debug value = %d\r\n", value);
```

## 9. 总结

`bsp_log` 的三级日志是对 RTT 打印的一层封装。

它的核心作用是：

- 用 `I:`、`W:`、`E:` 区分日志严重程度
- 用绿色、黄色、红色区分不同等级
- 自动添加换行
- 方便在发布版本中通过 `DISABLE_LOG_SYSTEM` 一键关闭日志系统

简单理解：

```c
PrintLog()
```

适合普通调试打印。

```c
LOGINFO()
LOGWARNING()
LOGERROR()
```

适合规范化日志输出，便于快速判断程序运行状态和故障位置。
