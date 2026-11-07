# bsp_usart 串口 BSP 配置过程详解

<p align='right'>neozng1@hnu.edu.cn</p>

本文档按当前 `bsp_usart.c` 和 `bsp_usart.h` 的代码整理，目标是把一个串口从“硬件外设已经由 HAL 初始化”到“模块可以收发数据”的过程讲清楚。

如果你基础不太好，可以先记住一句话：

> 这个 BSP 的作用，是把不同模块使用的串口统一登记起来。每个模块注册一个 `USARTInstance`，BSP 自动开启 DMA 接收；串口收到数据后，HAL 回调会找到对应实例，再调用模块自己的解析函数。

---

## 1. 整体流程

一个模块想使用串口，一般要经历下面几步：

1. 在 CubeMX 或工程初始化代码里配置好 UART 外设和 DMA。
2. HAL 生成或定义一个 `UART_HandleTypeDef`，例如 `huart1`、`huart2`。
3. 模块准备一个 `USART_Init_Config_s` 配置结构体。
4. 配置结构体里填写：
   - 要使用哪个串口句柄，例如 `&huart1`
   - 接收缓冲区大小
   - 收到数据后的解析回调函数
5. 调用 `USARTRegister()` 注册串口。
6. `USARTRegister()` 内部创建并保存一个 `USARTInstance`。
7. BSP 调用 `USARTServiceInit()` 自动启动 `ReceiveToIdle DMA` 接收。
8. 串口收到数据后，HAL 进入 `HAL_UARTEx_RxEventCallback()`。
9. BSP 根据 `huart` 找到对应的 `USARTInstance`。
10. BSP 调用模块注册时传入的 `module_callback()`。
11. 模块在自己的回调函数中读取 `instance->recv_buff` 并解析协议。
12. BSP 清空本次接收区域，并重新开启下一次 DMA 接收。

可以把它理解成：

```text
模块配置 USART_Init_Config_s
        |
        v
USARTRegister()
        |
        v
创建 USARTInstance 并保存到 usart_instance[]
        |
        v
USARTServiceInit()
        |
        v
HAL_UARTEx_ReceiveToIdle_DMA()
        |
        v
收到数据 / IDLE 中断
        |
        v
HAL_UARTEx_RxEventCallback()
        |
        v
找到对应实例，调用 module_callback()
        |
        v
重新开启 DMA 接收
```

---

## 2. 文件分工

当前目录下有三个文件：

```text
bsp_usart.h   对外接口、类型定义、宏定义
bsp_usart.c   串口 BSP 的具体实现
bsp_usart.md  本说明文档
```

`bsp_usart.h` 负责告诉其他模块“可以怎么用串口 BSP”。

`bsp_usart.c` 负责真正完成注册、发送、接收回调、错误恢复等逻辑。

---

## 3. 关键宏定义

源码位置：`bsp_usart.h`

```c
#define DEVICE_USART_CNT 3
#define USART_RXBUFF_LIMIT 256
```

### 3.1 `DEVICE_USART_CNT`

```c
#define DEVICE_USART_CNT 3
```

表示 BSP 最多管理 3 个串口实例。

也就是说，最多可以有 3 个模块分别注册串口，例如：

```text
遥控器模块 -> USART1
视觉模块   -> USART2
裁判系统   -> USART3
```

如果调用 `USARTRegister()` 注册第 4 个串口，代码会进入死循环并打印错误日志：

```c
if (idx >= DEVICE_USART_CNT)
    while (1)
        LOGERROR("[bsp_usart] USART exceed max instance count!");
```

### 3.2 `USART_RXBUFF_LIMIT`

```c
#define USART_RXBUFF_LIMIT 256
```

表示每个串口实例内部接收缓冲区的最大长度是 256 字节。

结构体里实际定义的是：

```c
uint8_t recv_buff[USART_RXBUFF_LIMIT];
```

所以每个 `USARTInstance` 都自带一个 `recv_buff[256]`。

注意：

- `recv_buff_size` 不能大于 `USART_RXBUFF_LIMIT`
- 如果你的协议一帧数据超过 256 字节，需要先修改 `USART_RXBUFF_LIMIT`
- 这个 BSP 当前没有显式检查 `recv_buff_size > USART_RXBUFF_LIMIT`，所以使用时要自己保证不越界

---

## 4. 回调函数类型

源码位置：`bsp_usart.h`

```c
typedef void (*usart_module_callback)();
```

这是一个函数指针类型。

它表示“模块提供给 BSP 的串口接收处理函数”。

比如你写了一个视觉模块，收到视觉数据后要解析协议，可以定义：

```c
static void VisionRxCallback(void)
{
    // 在这里解析串口接收到的数据
}
```

然后注册串口时把它传给 BSP：

```c
.module_callback = VisionRxCallback
```

当串口收到数据后，BSP 会调用：

```c
usart_instance[i]->module_callback();
```

这样 BSP 不需要知道视觉协议、遥控器协议、裁判系统协议具体怎么解析，只负责把“收到数据”这件事通知给对应模块。

---

## 5. 发送模式枚举

源码位置：`bsp_usart.h`

```c
typedef enum
{
    USART_TRANSFER_NONE = 0,
    USART_TRANSFER_BLOCKING,
    USART_TRANSFER_IT,
    USART_TRANSFER_DMA,
} USART_TRANSFER_MODE;
```

这个枚举用于选择串口发送方式。

### 5.1 `USART_TRANSFER_BLOCKING`

阻塞发送。

对应 HAL 函数：

```c
HAL_UART_Transmit(_instance->usart_handle, send_buf, send_size, 100);
```

特点：

- 函数会等待发送完成，或者等待超时
- 当前超时时间是 100 ms
- 使用简单
- 发送期间 CPU 会被占用，实时性较差

适合：

- 调试打印
- 低频短数据发送
- 对实时性要求不高的场景

### 5.2 `USART_TRANSFER_IT`

中断发送。

对应 HAL 函数：

```c
HAL_UART_Transmit_IT(_instance->usart_handle, send_buf, send_size);
```

特点：

- 调用后很快返回
- 后续发送过程由 UART 中断继续完成
- CPU 不需要一直等待
- 如果上一次中断发送还没完成，又发起新发送，可能失败或丢包

适合：

- 数据量不大
- 不想阻塞 CPU
- 发送频率不是特别高的场景

### 5.3 `USART_TRANSFER_DMA`

DMA 发送。

对应 HAL 函数：

```c
HAL_UART_Transmit_DMA(_instance->usart_handle, send_buf, send_size);
```

特点：

- 调用后很快返回
- 数据搬运由 DMA 完成
- CPU 占用低
- 适合较长数据或较高频率发送
- 如果连续发送，需要确认上一次 DMA 发送已经结束

适合：

- 高频通信
- 较长数据帧
- 对 CPU 占用比较敏感的场景

---

## 6. `USARTInstance`：串口实例

源码位置：`bsp_usart.h`

```c
typedef struct
{
    uint8_t recv_buff[USART_RXBUFF_LIMIT];
    uint8_t recv_buff_size;
    UART_HandleTypeDef *usart_handle;
    usart_module_callback module_callback;
} USARTInstance;
```

每注册一个串口，BSP 就会创建一个 `USARTInstance`。

你可以把它理解成“一个串口对象”。

### 6.1 `recv_buff`

```c
uint8_t recv_buff[USART_RXBUFF_LIMIT];
```

接收缓冲区。

DMA 收到的数据会放到这里。

模块回调函数里通常就是读取这个数组，然后解析协议。

例如：

```c
uint8_t first_byte = vision_usart->recv_buff[0];
```

### 6.2 `recv_buff_size`

```c
uint8_t recv_buff_size;
```

告诉 HAL 这次 DMA 接收最多收多少字节。

它会被传给：

```c
HAL_UARTEx_ReceiveToIdle_DMA(
    _instance->usart_handle,
    _instance->recv_buff,
    _instance->recv_buff_size
);
```

注意这里的类型是 `uint8_t`，最大只能表示 255。虽然 `USART_RXBUFF_LIMIT` 是 256，但如果你想严谨支持 256 字节，`recv_buff_size` 更适合改成 `uint16_t`。

### 6.3 `usart_handle`

```c
UART_HandleTypeDef *usart_handle;
```

这是 HAL 的串口句柄指针。

常见写法：

```c
.usart_handle = &huart1
```

`huart1` 一般来自 CubeMX 生成的 `usart.c` 或工程里的外设初始化代码。

它里面保存了串口硬件相关信息，例如：

- 用的是 USART1 还是 USART2
- 波特率
- 数据位
- 停止位
- 校验位
- DMA 句柄
- 当前发送/接收状态

### 6.4 `module_callback`

```c
usart_module_callback module_callback;
```

模块收到数据后的处理函数。

BSP 收到一帧数据后不会自己解析协议，而是调用这个函数，让模块自己解析。

---

## 7. `USART_Init_Config_s`：注册配置

源码位置：`bsp_usart.h`

```c
typedef struct
{
    uint8_t recv_buff_size;
    UART_HandleTypeDef *usart_handle;
    usart_module_callback module_callback;
} USART_Init_Config_s;
```

这个结构体是调用 `USARTRegister()` 时传入的参数。

它和 `USARTInstance` 很像，但它只是“初始化配置”，不是最终运行时保存的实例。

典型使用方式：

```c
static USARTInstance *vision_usart;

static void VisionRxCallback(void)
{
    // 从 vision_usart->recv_buff 中解析数据
}

void VisionInit(void)
{
    USART_Init_Config_s config = {
        .recv_buff_size = 32,
        .usart_handle = &huart1,
        .module_callback = VisionRxCallback,
    };

    vision_usart = USARTRegister(&config);
}
```

注意：

- `config` 可以是局部变量
- `USARTRegister()` 会把配置内容复制到新创建的 `USARTInstance` 里
- 之后模块应保存 `USARTRegister()` 返回的 `USARTInstance *`
- 回调函数中如果要访问接收数据，需要能拿到这个实例指针

---

## 8. BSP 内部管理方式

源码位置：`bsp_usart.c`

```c
static uint8_t idx;
static USARTInstance *usart_instance[DEVICE_USART_CNT] = {NULL};
```

这两个变量是 `static`，只能在 `bsp_usart.c` 内部访问。

### 8.1 `idx`

```c
static uint8_t idx;
```

记录当前已经注册了多少个串口实例。

初始值是 0。

注册第一个串口后：

```text
idx = 1
```

注册第二个串口后：

```text
idx = 2
```

### 8.2 `usart_instance`

```c
static USARTInstance *usart_instance[DEVICE_USART_CNT] = {NULL};
```

这是 BSP 保存所有串口实例指针的数组。

如果注册了 3 个串口，内部可能是：

```text
usart_instance[0] -> 遥控器 USARTInstance
usart_instance[1] -> 视觉 USARTInstance
usart_instance[2] -> 裁判系统 USARTInstance
```

当 HAL 回调传入一个 `huart` 时，BSP 会遍历这个数组，判断到底是哪一个串口触发了回调。

---

## 9. `USARTRegister()`：注册串口

源码位置：`bsp_usart.c`

```c
USARTInstance *USARTRegister(USART_Init_Config_s *init_config)
```

这是模块使用串口 BSP 的入口。

### 9.1 防止注册数量超限

```c
if (idx >= DEVICE_USART_CNT)
    while (1)
        LOGERROR("[bsp_usart] USART exceed max instance count!");
```

如果已经注册了 3 个串口，再注册就会报错并卡死。

这是为了避免 `usart_instance[]` 数组越界。

### 9.2 防止同一个串口重复注册

```c
for (uint8_t i = 0; i < idx; i++)
    if (usart_instance[i]->usart_handle == init_config->usart_handle)
        while (1)
            LOGERROR("[bsp_usart] USART instance already registered!");
```

串口通常是点对点通信，一个 UART 外设不应该同时被两个模块独立注册。

例如不能这样：

```text
视觉模块注册 &huart1
另一个模块也注册 &huart1
```

否则 BSP 不知道收到数据后应该交给哪个模块解析。

### 9.3 动态申请实例内存

```c
USARTInstance *instance = (USARTInstance *)malloc(sizeof(USARTInstance));
memset(instance, 0, sizeof(USARTInstance));
```

这里用 `malloc()` 在堆上申请一个 `USARTInstance`。

然后用 `memset()` 把整个结构体清零。

清零的作用：

- `recv_buff` 初始全是 0
- 指针初始为 NULL
- 避免结构体里有随机值

注意：

- 当前代码没有检查 `malloc()` 是否返回 NULL
- 如果堆空间不足，可能出问题
- 嵌入式项目里使用动态内存要谨慎，不过这里注册通常只在初始化阶段执行一次，风险相对可控

### 9.4 从配置复制参数

```c
instance->usart_handle = init_config->usart_handle;
instance->recv_buff_size = init_config->recv_buff_size;
instance->module_callback = init_config->module_callback;
```

BSP 把模块传进来的配置保存到实例中。

### 9.5 保存实例并启动服务

```c
usart_instance[idx++] = instance;
USARTServiceInit(instance);
return instance;
```

这里做了三件事：

1. 把实例指针保存到 `usart_instance[]`
2. `idx++`，表示已注册数量加 1
3. 调用 `USARTServiceInit()` 开启接收
4. 返回实例指针给模块

所以模块调用：

```c
vision_usart = USARTRegister(&config);
```

之后，`vision_usart` 就是模块后续收发数据要用的串口对象。

---

## 10. `USARTServiceInit()`：启动 DMA 接收

源码位置：`bsp_usart.c`

```c
void USARTServiceInit(USARTInstance *_instance)
{
    HAL_UARTEx_ReceiveToIdle_DMA(
        _instance->usart_handle,
        _instance->recv_buff,
        _instance->recv_buff_size
    );

    __HAL_DMA_DISABLE_IT(_instance->usart_handle->hdmarx, DMA_IT_HT);
}
```

这个函数的作用是开启串口接收。

当前实现使用的是：

```c
HAL_UARTEx_ReceiveToIdle_DMA()
```

它的意思是：

> 使用 DMA 接收串口数据，并且当 UART 检测到总线空闲 IDLE 时触发回调。

### 10.1 为什么用 `ReceiveToIdle DMA`

普通 DMA 接收一般需要固定长度。

比如你设置接收 32 字节，那么 DMA 收满 32 字节才认为完成。

但很多串口协议是变长的，例如：

```text
帧头 + 长度 + 数据 + 校验
```

这时一帧不一定固定长度。

`HAL_UARTEx_ReceiveToIdle_DMA()` 的好处是：

- 收满指定长度会触发回调
- 如果还没收满，但串口一段时间没有新数据，也会因为 IDLE 触发回调
- 比较适合变长协议

### 10.2 参数含义

```c
HAL_UARTEx_ReceiveToIdle_DMA(
    _instance->usart_handle,
    _instance->recv_buff,
    _instance->recv_buff_size
);
```

第一个参数：

```c
_instance->usart_handle
```

使用哪个串口，例如 `&huart1`。

第二个参数：

```c
_instance->recv_buff
```

收到的数据放到哪里。

第三个参数：

```c
_instance->recv_buff_size
```

最多接收多少字节。

### 10.3 为什么关闭 DMA 半传输中断

```c
__HAL_DMA_DISABLE_IT(_instance->usart_handle->hdmarx, DMA_IT_HT);
```

DMA 有一个“半传输中断”，英文是 Half Transfer，简称 HT。

假设你设置 DMA 接收 100 字节：

- 收到 50 字节时，DMA 半传输中断可能触发
- 收到 100 字节时，DMA 完成中断触发
- UART 检测到 IDLE 时，也可能触发回调

HAL 的 `HAL_UARTEx_RxEventCallback()` 可能因为这些事件被调用。

但这个 BSP 通常只想处理：

- DMA 收满
- UART IDLE，认为一帧结束

不希望收到一半就进入解析函数。

所以注册接收后马上关闭半传输中断：

```c
__HAL_DMA_DISABLE_IT(huart->hdmarx, DMA_IT_HT);
```

这样可以避免一帧数据被提前解析，或者同一帧数据触发两次回调。

---

## 11. `HAL_UARTEx_RxEventCallback()`：接收完成回调

源码位置：`bsp_usart.c`

```c
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
```

这是 HAL 提供的弱函数回调。用户在自己的代码里重新定义它，HAL 在合适的时候会自动调用。

触发原因通常包括：

- DMA 接收满了指定长度
- UART 检测到 IDLE，认为一段数据结束

### 11.1 `huart` 参数

```c
UART_HandleTypeDef *huart
```

表示是哪一个串口触发了回调。

比如：

```text
huart == &huart1 说明 USART1 收到了数据
huart == &huart2 说明 USART2 收到了数据
```

### 11.2 `Size` 参数

```c
uint16_t Size
```

表示本次接收到的数据量。

当前 BSP 里没有把 `Size` 传给模块回调函数，只是在回调后用它清空缓冲区：

```c
memset(usart_instance[i]->recv_buff, 0, Size);
```

这意味着模块回调函数如果需要知道实际收到多少字节，目前不能直接通过参数拿到，只能根据协议内容自行判断。

如果后续想让模块更好处理变长协议，可以考虑把回调函数类型改成：

```c
typedef void (*usart_module_callback)(uint16_t size);
```

或者把 `Size` 保存到 `USARTInstance` 里。

### 11.3 找到对应串口实例

```c
for (uint8_t i = 0; i < idx; ++i)
{
    if (huart == usart_instance[i]->usart_handle)
    {
        ...
    }
}
```

BSP 遍历所有已经注册的串口实例。

如果回调传入的 `huart` 和某个实例保存的 `usart_handle` 相同，就说明这次数据属于这个实例。

### 11.4 调用模块解析函数

```c
if (usart_instance[i]->module_callback != NULL)
{
    usart_instance[i]->module_callback();
    memset(usart_instance[i]->recv_buff, 0, Size);
}
```

如果模块注册过回调函数，就调用它。

模块回调函数中要做的事情通常是：

- 检查帧头
- 检查长度
- 拷贝数据
- 校验 CRC 或 checksum
- 更新模块状态

注意执行顺序：

```text
先调用 module_callback()
再 memset 清空 recv_buff
```

所以模块必须在回调函数执行期间完成数据读取。

如果模块需要长期保存这帧数据，应该在回调函数里把 `recv_buff` 的内容复制到自己的数据结构中，而不是只保存 `recv_buff` 指针。

### 11.5 重新开启下一次接收

```c
HAL_UARTEx_ReceiveToIdle_DMA(
    usart_instance[i]->usart_handle,
    usart_instance[i]->recv_buff,
    usart_instance[i]->recv_buff_size
);
__HAL_DMA_DISABLE_IT(usart_instance[i]->usart_handle->hdmarx, DMA_IT_HT);
return;
```

DMA 接收一次结束后，需要重新开启下一次接收。

如果不重新调用 `HAL_UARTEx_ReceiveToIdle_DMA()`，串口后续可能收不到新数据。

所以这个 BSP 每次处理完回调后都会重新启动 DMA 接收。

---

## 12. `HAL_UART_ErrorCallback()`：错误回调

源码位置：`bsp_usart.c`

```c
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
```

当串口出现错误时，HAL 会调用这个函数。

常见错误包括：

- 奇偶校验错误
- 溢出错误
- 帧错误
- 噪声错误

当前 BSP 的处理方式是：

1. 找到对应的串口实例
2. 重新开启 `ReceiveToIdle DMA`
3. 关闭 DMA 半传输中断
4. 打印警告日志

代码：

```c
HAL_UARTEx_ReceiveToIdle_DMA(
    usart_instance[i]->usart_handle,
    usart_instance[i]->recv_buff,
    usart_instance[i]->recv_buff_size
);
__HAL_DMA_DISABLE_IT(usart_instance[i]->usart_handle->hdmarx, DMA_IT_HT);
LOGWARNING("[bsp_usart] USART error callback triggered, instance idx [%d]", i);
```

这是一种恢复机制。

串口错误发生后，如果不重新启动接收，后续通信可能停止。

---

## 13. `USARTSend()`：发送数据

源码位置：`bsp_usart.c`

```c
void USARTSend(
    USARTInstance *_instance,
    uint8_t *send_buf,
    uint16_t send_size,
    USART_TRANSFER_MODE mode
)
```

这个函数用于通过某个串口实例发送一帧数据。

参数含义：

| 参数 | 含义 |
| --- | --- |
| `_instance` | 使用哪个串口实例发送 |
| `send_buf` | 待发送数据的缓冲区 |
| `send_size` | 要发送多少字节 |
| `mode` | 使用阻塞、中断还是 DMA 发送 |

示例：

```c
uint8_t data[4] = {0xA5, 0x01, 0x02, 0x5A};
USARTSend(vision_usart, data, 4, USART_TRANSFER_DMA);
```

内部根据 `mode` 选择不同 HAL 函数：

```c
switch (mode)
{
case USART_TRANSFER_BLOCKING:
    HAL_UART_Transmit(_instance->usart_handle, send_buf, send_size, 100);
    break;

case USART_TRANSFER_IT:
    HAL_UART_Transmit_IT(_instance->usart_handle, send_buf, send_size);
    break;

case USART_TRANSFER_DMA:
    HAL_UART_Transmit_DMA(_instance->usart_handle, send_buf, send_size);
    break;

default:
    while (1)
        ;
    break;
}
```

注意：

- `send_buf` 必须在发送完成前保持有效
- 阻塞发送一般问题不大，因为函数返回时通常已经发完
- 中断发送和 DMA 发送是异步的，函数返回时数据可能还没发完
- 如果 `send_buf` 是局部变量，并且函数很快退出，异步发送可能读到无效数据
- 短时间连续调用 IT/DMA 发送，可能因为上一次发送没结束而失败或丢包

---

## 14. `USARTIsReady()`：判断发送是否空闲

源码位置：`bsp_usart.c`

```c
uint8_t USARTIsReady(USARTInstance *_instance)
{
    if (_instance->usart_handle->gState | HAL_UART_STATE_BUSY_TX)
        return 0;
    else
        return 1;
}
```

设计意图是判断串口当前是否正在发送。

如果串口正在发送，返回：

```text
0 表示 busy
```

如果串口空闲，返回：

```text
1 表示 ready
```

不过当前代码这里有一个需要注意的地方：

```c
_instance->usart_handle->gState | HAL_UART_STATE_BUSY_TX
```

这里使用的是按位或 `|`。

因为 `HAL_UART_STATE_BUSY_TX` 本身不是 0，所以这个表达式通常会一直为真，导致 `USARTIsReady()` 大概率一直返回 0。

从意图上看，这里更可能想写的是按位与 `&`，或者直接判断状态是否等于忙发送状态，例如：

```c
if (_instance->usart_handle->gState & HAL_UART_STATE_BUSY_TX)
    return 0;
else
    return 1;
```

或者：

```c
if (_instance->usart_handle->gState == HAL_UART_STATE_READY)
    return 1;
else
    return 0;
```

这部分文档只是指出当前实现的行为和可能问题，没有直接修改源码。

---

## 15. 一个完整使用例子

下面是一个假设的视觉串口模块示例。

### 15.1 定义实例指针

```c
#include "bsp_usart.h"

static USARTInstance *vision_usart;
```

模块保存这个指针，后续收发数据都要用它。

### 15.2 写接收回调函数

```c
static void VisionRxCallback(void)
{
    uint8_t header = vision_usart->recv_buff[0];

    if (header != 0xA5)
        return;

    // 继续解析 vision_usart->recv_buff 中的数据
}
```

这个函数由 BSP 在串口收到数据时自动调用。

注意：

- 不要在这里做太耗时的事情
- 如果数据后续还要用，建议复制到模块自己的变量中
- 当前回调没有 `Size` 参数，所以需要根据协议自行判断数据长度

### 15.3 初始化并注册串口

```c
void VisionInit(void)
{
    USART_Init_Config_s usart_config = {
        .recv_buff_size = 32,
        .usart_handle = &huart1,
        .module_callback = VisionRxCallback,
    };

    vision_usart = USARTRegister(&usart_config);
}
```

调用 `USARTRegister()` 后，BSP 会自动开始接收。

### 15.4 发送数据

```c
void VisionSendTest(void)
{
    uint8_t tx_data[4] = {0xA5, 0x01, 0x02, 0x5A};

    USARTSend(vision_usart, tx_data, sizeof(tx_data), USART_TRANSFER_BLOCKING);
}
```

如果使用 DMA 或 IT 连续发送，应该先确认上一次发送完成。

---

## 16. CubeMX / HAL 层需要配置什么

`bsp_usart` 不是从零配置 UART 硬件的代码，它依赖 HAL 层已经把 UART 和 DMA 初始化好。

也就是说，在使用 `USARTRegister()` 之前，工程里一般已经完成了：

```c
MX_USART1_UART_Init();
MX_DMA_Init();
```

或者类似的初始化函数。

### 16.1 UART 常见配置项

CubeMX 中一般要确认：

| 配置项 | 常见值 |
| --- | --- |
| Baud Rate | 115200、921600、100000 等 |
| Word Length | 8 Bits |
| Parity | None / Even / Odd |
| Stop Bits | 1 |
| Mode | TX and RX |
| Hardware Flow Control | None |

具体值要根据你的模块协议来定。

例如：

- 普通调试串口常用 115200 8N1
- DBUS 遥控器常见 100000、Even parity、2 stop bits
- 视觉通信可能用 115200、460800、921600 等

### 16.2 DMA 接收必须配置

当前 BSP 接收使用：

```c
HAL_UARTEx_ReceiveToIdle_DMA()
```

所以对应 UART 的 RX DMA 必须配置好。

至少要保证：

- UART RX 绑定了 DMA
- DMA 方向是 Peripheral to Memory
- DMA 中断已使能
- UART 中断已使能，尤其是 IDLE 相关回调需要 UART IRQ 正常工作

### 16.3 NVIC 中断

一般需要打开：

- 对应 UART 的中断，例如 `USART1_IRQn`
- 对应 DMA RX 通道或 Stream 的中断
- 如果用 DMA 发送，还需要配置 UART TX DMA，并打开对应 DMA 中断

如果中断没开，可能出现：

- DMA 能收数据但不进回调
- IDLE 事件不触发
- DMA 发送完成状态不更新

---

## 17. 接收流程细讲

假设模块注册了 `&huart1`，接收缓冲区大小是 32。

### 17.1 注册时

模块调用：

```c
vision_usart = USARTRegister(&config);
```

BSP 内部调用：

```c
HAL_UARTEx_ReceiveToIdle_DMA(&huart1, vision_usart->recv_buff, 32);
```

此时 DMA 开始等待 USART1 的数据。

### 17.2 数据到来时

外设从 RX 引脚收到字节。

UART 硬件接收数据，然后 DMA 自动把数据搬到：

```c
vision_usart->recv_buff
```

CPU 不需要一个字节一个字节读取。

### 17.3 一帧结束时

如果出现以下情况之一：

- 收满 32 字节
- 没收满，但 UART 检测到 IDLE

HAL 调用：

```c
HAL_UARTEx_RxEventCallback(&huart1, Size);
```

### 17.4 BSP 分发给模块

BSP 遍历 `usart_instance[]`。

发现：

```c
huart == vision_usart->usart_handle
```

于是调用：

```c
vision_usart->module_callback();
```

也就是模块自己的：

```c
VisionRxCallback();
```

### 17.5 模块解析

模块在回调中读取：

```c
vision_usart->recv_buff
```

解析协议数据。

### 17.6 BSP 收尾

回调结束后，BSP：

1. 清空本次接收数据
2. 重新开启 DMA 接收
3. 关闭 DMA 半传输中断

这样下一帧才能继续接收。

---

## 18. 发送流程细讲

假设模块调用：

```c
USARTSend(vision_usart, tx_data, 16, USART_TRANSFER_DMA);
```

实际流程是：

```text
模块调用 USARTSend()
        |
        v
BSP 读取 vision_usart->usart_handle
        |
        v
根据 mode 选择 HAL_UART_Transmit_DMA()
        |
        v
HAL 配置 DMA TX
        |
        v
DMA 把 tx_data 中的数据搬到 UART 发送寄存器
        |
        v
UART 从 TX 引脚发出数据
```

如果使用：

```c
USART_TRANSFER_BLOCKING
```

那么 `USARTSend()` 会等发送完成或超时后再返回。

如果使用：

```c
USART_TRANSFER_IT
```

或者：

```c
USART_TRANSFER_DMA
```

那么 `USARTSend()` 很快返回，真正发送还在后台进行。

---

## 19. 常见问题

### 19.1 为什么收不到数据

优先检查：

1. UART 波特率、校验位、停止位是否和对端一致。
2. RX/TX 线是否接反。
3. GND 是否共地。
4. CubeMX 是否打开 UART RX DMA。
5. UART 和 DMA 的 NVIC 中断是否打开。
6. 是否调用了 `USARTRegister()`。
7. `recv_buff_size` 是否设置正确。
8. `module_callback` 是否为 NULL。
9. 对端是否真的发送了数据。

### 19.2 为什么只进一次回调

检查 `HAL_UARTEx_RxEventCallback()` 里是否重新启动了接收。

当前 BSP 已经有：

```c
HAL_UARTEx_ReceiveToIdle_DMA(...);
```

如果你改过代码，确认这部分没有删掉。

### 19.3 为什么一帧数据被拆成两次解析

可能原因：

- DMA 半传输中断没有关闭
- `recv_buff_size` 设置太小
- 对端发送间隔太大，导致中间触发 IDLE
- 协议本身没有可靠帧头/长度/校验

当前 BSP 已经通过下面代码关闭半传输中断：

```c
__HAL_DMA_DISABLE_IT(huart->hdmarx, DMA_IT_HT);
```

### 19.4 为什么 DMA/IT 连续发送会丢包

因为 DMA/IT 发送是异步的。

上一次发送还没完成时，新一次发送可能启动失败。

解决办法：

- 使用阻塞发送
- 发送前判断 UART 是否空闲
- 自己做发送队列
- 在发送完成回调里发送下一帧

当前 `USARTIsReady()` 的实现可能有问题，使用前建议先修正。

### 19.5 为什么回调函数里拿不到实际长度

HAL 的 `HAL_UARTEx_RxEventCallback()` 有 `Size` 参数，但当前模块回调类型是：

```c
typedef void (*usart_module_callback)();
```

所以 `Size` 没有传给模块。

解决思路：

- 根据协议中的长度字段判断
- 修改回调类型，给模块传入 `Size`
- 在 `USARTInstance` 中增加 `recv_len`

---

## 20. 当前代码的注意点和可改进处

### 20.1 `USARTIsReady()` 判断可能写错

当前代码：

```c
if (_instance->usart_handle->gState | HAL_UART_STATE_BUSY_TX)
```

这里的 `|` 很可能应该改为 `&`，否则函数可能一直返回 busy。

### 20.2 `recv_buff_size` 类型偏小

当前是：

```c
uint8_t recv_buff_size;
```

如果想支持更大的缓冲区，建议改成：

```c
uint16_t recv_buff_size;
```

### 20.3 没有检查 `malloc()` 失败

当前代码：

```c
USARTInstance *instance = (USARTInstance *)malloc(sizeof(USARTInstance));
memset(instance, 0, sizeof(USARTInstance));
```

如果 `malloc()` 返回 NULL，后面的 `memset()` 会出错。

更稳妥的写法是先判断：

```c
if (instance == NULL)
{
    while (1)
        LOGERROR("[bsp_usart] malloc failed!");
}
```

### 20.4 没有检查接收长度越界

当前没有检查：

```c
init_config->recv_buff_size > USART_RXBUFF_LIMIT
```

如果配置错误，DMA 可能写越界。

建议注册时增加检查。

### 20.5 模块回调没有传入实例或长度

当前回调没有参数：

```c
typedef void (*usart_module_callback)();
```

这要求模块自己通过全局或静态变量拿到实例。

更灵活的设计可以是：

```c
typedef void (*usart_module_callback)(USARTInstance *instance, uint16_t size);
```

这样模块回调能直接知道：

- 哪个串口实例收到数据
- 本次收到多少字节
- 数据缓冲区在哪里

---

## 21. 最小使用模板

如果你只想照着写，可以参考这个模板。

```c
#include "bsp_usart.h"

extern UART_HandleTypeDef huart1;

static USARTInstance *my_usart;

static void MyUsartRxCallback(void)
{
    // 在这里解析 my_usart->recv_buff
    // 如果要保存数据，建议复制到自己的变量中
}

void MyModuleInit(void)
{
    USART_Init_Config_s config = {
        .recv_buff_size = 32,
        .usart_handle = &huart1,
        .module_callback = MyUsartRxCallback,
    };

    my_usart = USARTRegister(&config);
}

void MyModuleSend(void)
{
    uint8_t data[] = {0xA5, 0x01, 0x02, 0x5A};

    USARTSend(my_usart, data, sizeof(data), USART_TRANSFER_BLOCKING);
}
```

---

## 22. 重点总结

- `bsp_usart` 是串口 BSP 层，用来统一管理多个 UART 实例。
- 每个模块通过 `USARTRegister()` 注册一个串口。
- 注册时要提供 `UART_HandleTypeDef *`、接收长度、模块回调函数。
- 注册后 BSP 自动调用 `HAL_UARTEx_ReceiveToIdle_DMA()` 开始接收。
- 收到数据后，HAL 调用 `HAL_UARTEx_RxEventCallback()`。
- BSP 在回调中找到对应的 `USARTInstance`，再调用模块的 `module_callback()`。
- 模块在回调中读取 `instance->recv_buff` 并解析协议。
- 每次接收处理完，BSP 都会重新开启 DMA 接收。
- `USARTSend()` 支持阻塞、中断、DMA 三种发送模式。
- 连续使用 IT/DMA 发送时，要注意上一次发送是否已经完成。
- 当前 `USARTIsReady()` 实现可能有问题，使用前建议检查或修正。
