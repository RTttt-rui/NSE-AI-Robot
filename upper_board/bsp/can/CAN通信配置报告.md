# CAN通信配置报告

本文针对 `bsp_can.c` 和 `bsp_can.h` 两个文件，说明该 BSP 层 CAN 通信封装的配置思路、关键结构体、初始化流程、滤波器配置、发送流程、接收中断流程以及实际使用时的注意事项。

## 1. 文件职责划分

### 1.1 `bsp_can.h`

`bsp_can.h` 是 CAN BSP 模块的对外接口文件，主要负责：

1. 定义 CAN 模块容量相关宏。
2. 定义 CAN 实例结构体 `CANInstance`。
3. 定义 CAN 注册配置结构体 `CAN_Init_Config_s`。
4. 声明对外可调用函数：
   - `CANRegister()`
   - `CANSetDLC()`
   - `CANTransmit()`

也就是说，其他模块如果需要使用 CAN，不应直接操作底层 HAL 的发送头、接收 FIFO 和滤波器，而是通过 `bsp_can.h` 提供的接口注册一个 `CANInstance`，再通过这个实例收发数据。

### 1.2 `bsp_can.c`

`bsp_can.c` 是 CAN BSP 模块的具体实现文件，主要负责：

1. 保存所有已经注册的 CAN 实例。
2. 首次注册时启动 CAN1、CAN2 服务。
3. 为每个注册实例添加接收滤波器。
4. 根据实例配置完成标准帧发送头初始化。
5. 提供 CAN 发送函数。
6. 重写 HAL 库的接收回调函数。
7. 在 CAN 接收中断中查找对应实例，并调用模块自己的数据解析回调函数。

整个文件的核心思想是：把底层 CAN 外设抽象成多个可注册的 CAN 实例，每个实例绑定一组发送 ID、接收 ID、CAN 句柄和回调函数。模块层只关心自己的实例，不需要直接处理 CAN FIFO、中断和滤波器。

## 2. 整体配置架构

该 CAN BSP 层采用“注册式”管理方式。每一个需要 CAN 通信的模块都通过 `CANRegister()` 注册一个实例，注册时提供：

1. 使用哪个 CAN 外设：`hcan1` 或 `hcan2`。
2. 发送报文 ID：`tx_id`。
3. 接收报文 ID：`rx_id`。
4. 收到数据后的解析回调函数：`can_module_callback`。
5. 模块自身指针：`id`，用于在回调中找到拥有该 CAN 实例的上层模块。

注册完成后，BSP 层会：

1. 启动 CAN 服务。
2. 分配并初始化一个 `CANInstance`。
3. 配置发送报文头。
4. 根据 `rx_id` 添加硬件滤波器。
5. 将实例保存到全局实例表中。

之后的发送和接收流程都以 `CANInstance` 为中心展开。

整体逻辑如下：

```text
模块初始化
  |
  |-- 填写 CAN_Init_Config_s
  |-- 调用 CANRegister()
        |
        |-- 首次注册时启动 CAN1/CAN2
        |-- 检查注册数量和 ID 冲突
        |-- malloc 创建 CANInstance
        |-- 配置发送头 txconf
        |-- 配置接收滤波器
        |-- 保存实例到 can_instance[]

发送数据
  |
  |-- 写入 instance->tx_buff
  |-- 必要时调用 CANSetDLC()
  |-- 调用 CANTransmit()
        |
        |-- 等待发送邮箱空闲
        |-- HAL_CAN_AddTxMessage()

接收数据
  |
  |-- 硬件收到 CAN 报文
  |-- 滤波器判断 ID 是否允许进入 FIFO
  |-- FIFO0/FIFO1 产生消息挂起中断
  |-- HAL 回调函数被触发
  |-- CANFIFOxCallback() 读取报文
  |-- 按 hcan + rx_id 查找实例
  |-- 拷贝数据到 instance->rx_buff
  |-- 调用模块回调函数解析数据
```

## 3. 宏定义配置

`bsp_can.h` 中定义了 3 个主要宏。

### 3.1 `CAN_MX_REGISTER_CNT`

```c
#define CAN_MX_REGISTER_CNT 16
```

该宏表示最多允许注册 16 个 CAN 实例。每个实例通常对应一个需要通过 CAN 通信的模块或设备。

例如：

1. 底盘 4 个电机可以注册 4 个实例。
2. 云台电机可以注册额外实例。
3. 超级电容、IMU、其他 CAN 设备也可以各自注册实例。

需要注意的是，最大注册数量不只受数组大小影响，还受 CAN 总线带宽、发送频率和设备数量影响。即使软件允许注册 16 个实例，如果每个设备都高频发送，也可能造成总线拥塞、发送邮箱堆积或丢包。

### 3.2 `MX_CAN_FILTER_CNT`

```c
#define MX_CAN_FILTER_CNT (2 * 14)
```

STM32F407 的 bxCAN 一共有 28 个过滤器组。该代码把过滤器划分为：

1. CAN1 使用过滤器组 0 到 13。
2. CAN2 使用过滤器组 14 到 27。

代码中实际通过 `CANAddFilter()` 内部的静态变量分配过滤器：

```c
static uint8_t can1_filter_idx = 0, can2_filter_idx = 14;
```

每注册一个实例，就消耗一个过滤器组。

### 3.3 `DEVICE_CAN_CNT`

```c
#define DEVICE_CAN_CNT 2
```

该宏表示当前板卡上有 2 个 CAN 外设，即 CAN1 和 CAN2。代码中的 `CANServiceInit()` 会同时启动 `hcan1` 和 `hcan2`。如果移植到只有一个 CAN 外设的芯片，需要同步调整 `bsp_can.c` 中对 `hcan2` 的使用。

## 4. 核心数据结构

### 4.1 `CANInstance`

`CANInstance` 是该 BSP 层最核心的数据结构。每个注册的 CAN 设备或模块都对应一个 `CANInstance`。

主要成员如下：

```c
typedef struct _
{
    CAN_HandleTypeDef *can_handle;
    CAN_TxHeaderTypeDef txconf;
    uint32_t tx_id;
    uint32_t tx_mailbox;
    uint8_t tx_buff[8];
    uint8_t rx_buff[8];
    uint32_t rx_id;
    uint8_t rx_len;
    void (*can_module_callback)(struct _ *);
    void *id;
} CANInstance;
```

各字段作用如下：

| 字段 | 作用 |
| --- | --- |
| `can_handle` | 指向 HAL CAN 句柄，例如 `&hcan1` 或 `&hcan2` |
| `txconf` | CAN 发送报文头配置，包括标准帧/扩展帧、数据帧/遥控帧、DLC 等 |
| `tx_id` | 当前实例发送报文使用的标准 ID |
| `tx_mailbox` | HAL 发送时返回的邮箱编号 |
| `tx_buff[8]` | 发送数据缓存，CAN 经典帧最大 8 字节 |
| `rx_buff[8]` | 接收数据缓存 |
| `rx_id` | 当前实例关心的接收 ID |
| `rx_len` | 最近一次接收数据长度 |
| `can_module_callback` | 收到匹配报文后调用的模块解析函数 |
| `id` | 上层模块对象指针，方便回调时找到父对象 |

该结构体使用 `#pragma pack(1)` 做 1 字节对齐。这样可以减少结构体填充字节，但在 Cortex-M 上访问非对齐成员时需要注意效率和潜在平台差异。当前结构体主要由 BSP 内部访问，通常不会产生明显问题。

### 4.2 `CAN_Init_Config_s`

`CAN_Init_Config_s` 是注册 CAN 实例时传入的配置结构体。

```c
typedef struct
{
    CAN_HandleTypeDef *can_handle;
    uint32_t tx_id;
    uint32_t rx_id;
    void (*can_module_callback)(CANInstance *);
    void *id;
} CAN_Init_Config_s;
```

模块层通常在自己的初始化函数中创建该配置，然后调用 `CANRegister()`。

示例：

```c
CAN_Init_Config_s can_config = {
    .can_handle = &hcan1,
    .tx_id = 0x200,
    .rx_id = 0x201,
    .can_module_callback = MotorCANCallback,
    .id = motor,
};

motor->can = CANRegister(&can_config);
```

## 5. CAN 服务启动流程

CAN 服务由 `CANServiceInit()` 启动：

```c
static void CANServiceInit()
{
    HAL_CAN_Start(&hcan1);
    HAL_CAN_ActivateNotification(&hcan1, CAN_IT_RX_FIFO0_MSG_PENDING);
    HAL_CAN_ActivateNotification(&hcan1, CAN_IT_RX_FIFO1_MSG_PENDING);
    HAL_CAN_Start(&hcan2);
    HAL_CAN_ActivateNotification(&hcan2, CAN_IT_RX_FIFO0_MSG_PENDING);
    HAL_CAN_ActivateNotification(&hcan2, CAN_IT_RX_FIFO1_MSG_PENDING);
}
```

该函数不会由用户直接调用，而是在第一次调用 `CANRegister()` 时自动调用：

```c
if (!idx)
{
    CANServiceInit();
    LOGINFO("[bsp_can] CAN Service Init");
}
```

这里的 `idx` 是全局 CAN 实例索引，初始值为 0。第一次注册实例时，说明 CAN 服务尚未启动，因此先启动 CAN1 和 CAN2，并开启 FIFO0、FIFO1 的接收消息挂起通知。

需要注意：

1. 该函数启动的是 CAN 外设服务，不负责配置 CAN 波特率、GPIO 复用、NVIC 优先级等基础硬件参数。
2. CAN 波特率、工作模式、GPIO 引脚、时钟和中断入口通常由 CubeMX 生成的 `can.c`、`gpio.c`、`stm32xx_it.c` 等文件完成。
3. 这个 BSP 文件默认 `hcan1` 和 `hcan2` 已经由 HAL 初始化完成。

因此，完整 CAN 配置分为两层：

1. CubeMX/HAL 层：配置外设时钟、GPIO、波特率、工作模式、NVIC。
2. BSP 封装层：启动 CAN、配置过滤器、管理实例、收发数据、分发回调。

## 6. CAN 实例注册流程

`CANRegister()` 是本模块最重要的对外接口。它完成一个 CAN 实例从配置到可用的全过程。

### 6.1 首次注册时启动 CAN 服务

```c
if (!idx)
{
    CANServiceInit();
    LOGINFO("[bsp_can] CAN Service Init");
}
```

只要当前没有任何实例被注册，就先启动 CAN1 和 CAN2，并开启接收中断通知。

### 6.2 检查注册数量

```c
if (idx >= CAN_MX_REGISTER_CNT)
{
    while (1)
        LOGERROR("[bsp_can] CAN instance exceeded MAX num, consider balance the load of CAN bus");
}
```

如果注册数量超过 `CAN_MX_REGISTER_CNT`，程序进入死循环并打印错误日志。这是一种开发期错误处理方式，用来及时暴露实例数量过多的问题。

### 6.3 检查同一 CAN 外设下的接收 ID 冲突

```c
for (size_t i = 0; i < idx; i++)
{
    if (can_instance[i]->rx_id == config->rx_id &&
        can_instance[i]->can_handle == config->can_handle)
    {
        while (1)
            LOGERROR("[}bsp_can] CAN id crash ,tx [%d] or rx [%d] already registered",
                     &config->tx_id, &config->rx_id);
    }
}
```

该检查避免同一个 CAN 外设上两个实例注册相同的 `rx_id`。否则当收到该 ID 的报文时，BSP 层无法明确应该调用哪个模块的回调函数。

这里判断条件是：

1. `rx_id` 相同。
2. `can_handle` 相同。

因此，CAN1 和 CAN2 可以分别使用相同的 `rx_id`，因为它们来自不同硬件外设。

### 6.4 分配并清空实例内存

```c
CANInstance *instance = (CANInstance *)malloc(sizeof(CANInstance));
memset(instance, 0, sizeof(CANInstance));
```

每次注册时动态分配一个 `CANInstance`。清零是必要的，因为 `malloc()` 返回的内存不保证初始值为 0。

实际工程中可以考虑增加 `malloc()` 失败检查，或者改为静态内存池，避免嵌入式系统中动态内存碎片问题。

### 6.5 配置发送报文头

```c
instance->txconf.StdId = config->tx_id;
instance->txconf.IDE = CAN_ID_STD;
instance->txconf.RTR = CAN_RTR_DATA;
instance->txconf.DLC = 0x08;
```

该代码固定使用：

1. 标准帧 ID：`CAN_ID_STD`，即 11 位标准 ID。
2. 数据帧：`CAN_RTR_DATA`。
3. 默认数据长度：8 字节。

如果需要发送非 8 字节数据，可以注册后调用：

```c
CANSetDLC(instance, length);
```

但当前 `CANSetDLC()` 不允许长度为 0，允许范围为 1 到 8。

### 6.6 保存实例配置

```c
instance->can_handle = config->can_handle;
instance->tx_id = config->tx_id;
instance->rx_id = config->rx_id;
instance->can_module_callback = config->can_module_callback;
instance->id = config->id;
```

这些字段用于后续发送、接收匹配和回调分发。

### 6.7 添加滤波器

```c
CANAddFilter(instance);
```

注册实例时会自动为它的 `rx_id` 添加一个硬件滤波规则。只有符合滤波规则的 CAN 报文才会进入 FIFO 并触发接收回调。

### 6.8 保存到全局实例表

```c
can_instance[idx++] = instance;
```

`can_instance[]` 是 BSP 层内部维护的实例指针数组。接收中断发生后，BSP 会遍历这个数组，通过 `hcan` 和 `rx_id` 查找对应实例。

## 7. CAN 滤波器配置流程

滤波器由 `CANAddFilter()` 配置。

```c
static void CANAddFilter(CANInstance *_instance)
{
    CAN_FilterTypeDef can_filter_conf;
    static uint8_t can1_filter_idx = 0, can2_filter_idx = 14;

    can_filter_conf.FilterMode = CAN_FILTERMODE_IDLIST;
    can_filter_conf.FilterScale = CAN_FILTERSCALE_16BIT;
    can_filter_conf.FilterFIFOAssignment =
        (_instance->tx_id & 1) ? CAN_RX_FIFO0 : CAN_RX_FIFO1;
    can_filter_conf.SlaveStartFilterBank = 14;
    can_filter_conf.FilterIdLow = _instance->rx_id << 5;
    can_filter_conf.FilterBank =
        _instance->can_handle == &hcan1 ? (can1_filter_idx++) : (can2_filter_idx++);
    can_filter_conf.FilterActivation = CAN_FILTER_ENABLE;

    HAL_CAN_ConfigFilter(_instance->can_handle, &can_filter_conf);
}
```

### 7.1 滤波模式：ID List

```c
can_filter_conf.FilterMode = CAN_FILTERMODE_IDLIST;
```

该模式表示过滤器采用 ID 列表模式。只有被写入过滤器的 ID 才会被接收，其他 ID 会被硬件过滤掉。

与 Mask 模式相比，ID List 模式更适合当前代码的设计，因为每个实例只关心一个确定的 `rx_id`。

### 7.2 滤波器位宽：16 位

```c
can_filter_conf.FilterScale = CAN_FILTERSCALE_16BIT;
```

代码使用 16 位滤波器模式。标准 CAN ID 是 11 位，在 STM32 bxCAN 的过滤器寄存器中需要左移 5 位对齐：

```c
can_filter_conf.FilterIdLow = _instance->rx_id << 5;
```

原因是标准帧 ID 位于过滤器寄存器的高 11 位，低 5 位用于 IDE、RTR 等控制位。

### 7.3 FIFO 分配

```c
can_filter_conf.FilterFIFOAssignment =
    (_instance->tx_id & 1) ? CAN_RX_FIFO0 : CAN_RX_FIFO1;
```

该代码根据 `tx_id` 的奇偶性把实例分配到 FIFO0 或 FIFO1：

1. `tx_id` 为奇数时，进入 FIFO0。
2. `tx_id` 为偶数时，进入 FIFO1。

这样做的目的通常是把接收负载分散到两个 FIFO，避免所有报文都挤在同一个 FIFO 中。

不过从“按接收报文 ID 分配 FIFO”的语义看，使用 `rx_id` 作为判断依据会更直观。当前代码注释中提到“奇数 id 的模块会被分配到 FIFO0，偶数 id 的模块会被分配到 FIFO1”，实际实现使用的是 `tx_id`。如果项目约定模块 ID 等价于发送 ID，那么当前实现可以成立；如果希望按接收 ID 均衡 FIFO，可以把判断字段改为 `rx_id`。

### 7.4 过滤器组分配

```c
can_filter_conf.SlaveStartFilterBank = 14;
can_filter_conf.FilterBank =
    _instance->can_handle == &hcan1 ? (can1_filter_idx++) : (can2_filter_idx++);
```

STM32F407 的 CAN1 和 CAN2 共享 28 个过滤器组。`SlaveStartFilterBank = 14` 表示：

1. 过滤器组 0 到 13 分给 CAN1。
2. 过滤器组 14 到 27 分给 CAN2。

代码中 `can1_filter_idx` 从 0 开始递增，`can2_filter_idx` 从 14 开始递增。每注册一个 CAN 实例，就使用一个新的过滤器组。

### 7.5 启用过滤器

```c
can_filter_conf.FilterActivation = CAN_FILTER_ENABLE;
```

设置完成后调用：

```c
HAL_CAN_ConfigFilter(_instance->can_handle, &can_filter_conf);
```

HAL 会把配置写入对应 CAN 外设的过滤器寄存器。

## 8. CAN 发送流程

发送由 `CANTransmit()` 完成。

### 8.1 发送前准备

模块发送前需要先写入实例的发送缓存：

```c
instance->tx_buff[0] = data0;
instance->tx_buff[1] = data1;
...
```

如果发送长度不是默认 8 字节，需要调用：

```c
CANSetDLC(instance, length);
```

`CANSetDLC()` 会检查长度是否合法：

```c
if (length > 8 || length == 0)
    while (1)
        LOGERROR("[bsp_can] CAN DLC error! check your code or wild pointer");
```

当前允许 DLC 范围为 1 到 8。

### 8.2 等待发送邮箱空闲

```c
while (HAL_CAN_GetTxMailboxesFreeLevel(_instance->can_handle) == 0)
{
    if (DWT_GetTimeline_ms() - dwt_start > timeout)
    {
        LOGWARNING("[bsp_can] CAN MAILbox full! failed to add msg to mailbox. Cnt [%d]", busy_count);
        busy_count++;
        return 0;
    }
}
```

CAN 外设通常有多个发送邮箱。如果所有邮箱都满了，函数会一直等待，直到：

1. 有邮箱空闲。
2. 等待时间超过 `timeout`。

超过超时时间后函数返回 0，表示发送失败。

这里使用 `DWT_GetTimeline_ms()` 计时，因此依赖 `bsp_dwt` 模块已经正确初始化。

### 8.3 添加发送报文到邮箱

```c
if (HAL_CAN_AddTxMessage(_instance->can_handle,
                         &_instance->txconf,
                         _instance->tx_buff,
                         &_instance->tx_mailbox))
{
    LOGWARNING("[bsp_can] CAN bus BUS! cnt:%d", busy_count);
    busy_count++;
    return 0;
}
return 1;
```

如果 HAL 成功把报文放入发送邮箱，函数返回 1；否则返回 0。

这里的 `tx_mailbox` 会保存实际使用的邮箱编号，但当前代码没有进一步使用这个值。

## 9. CAN 接收流程

接收流程是该 BSP 层封装最关键的部分。整体链路如下：

```text
CAN 总线收到报文
  |
  |-- bxCAN 硬件滤波器判断 StdId 是否匹配
  |
  |-- 匹配成功，报文进入 FIFO0 或 FIFO1
  |
  |-- HAL_CAN_ActivateNotification() 开启的消息挂起通知触发
  |
  |-- HAL_CAN_RxFifo0MsgPendingCallback()
      或 HAL_CAN_RxFifo1MsgPendingCallback()
  |
  |-- CANFIFOxCallback()
  |
  |-- HAL_CAN_GetRxMessage() 取出报文
  |
  |-- 遍历 can_instance[]
  |
  |-- 找到 hcan 和 rx_id 都匹配的实例
  |
  |-- 拷贝数据到实例 rx_buff
  |
  |-- 调用模块 can_module_callback()
```

### 9.1 HAL 接收回调重写

HAL 库中以下两个函数通常是弱定义：

```c
void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan);
void HAL_CAN_RxFifo1MsgPendingCallback(CAN_HandleTypeDef *hcan);
```

本文件重新实现了它们：

```c
void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
    CANFIFOxCallback(hcan, CAN_RX_FIFO0);
}

void HAL_CAN_RxFifo1MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
    CANFIFOxCallback(hcan, CAN_RX_FIFO1);
}
```

因此，当 FIFO0 或 FIFO1 有新消息时，最终都会进入统一处理函数 `CANFIFOxCallback()`。

### 9.2 读取 FIFO 中所有待处理报文

```c
while (HAL_CAN_GetRxFifoFillLevel(_hcan, fifox))
{
    HAL_CAN_GetRxMessage(_hcan, fifox, &rxconf, can_rx_buff);
    ...
}
```

这里使用 `while` 循环，而不是只读一帧。原因是当中断处理不够及时，或者短时间内连续收到多帧报文时，FIFO 中可能已经积累了多帧数据。循环读取可以尽量清空 FIFO，降低后续溢出的风险。

### 9.3 查找对应 CAN 实例

```c
for (size_t i = 0; i < idx; ++i)
{
    if (_hcan == can_instance[i]->can_handle &&
        rxconf.StdId == can_instance[i]->rx_id)
    {
        ...
        return;
    }
}
```

匹配条件有两个：

1. 中断来源 CAN 外设相同，例如都是 `hcan1`。
2. 接收报文标准 ID 等于实例注册的 `rx_id`。

这样可以区分 CAN1 和 CAN2 上相同 ID 的报文。

### 9.4 拷贝数据并调用模块回调

```c
can_instance[i]->rx_len = rxconf.DLC;
memcpy(can_instance[i]->rx_buff, can_rx_buff, rxconf.DLC);
can_instance[i]->can_module_callback(can_instance[i]);
```

收到数据后，BSP 层只做通用处理：

1. 保存接收长度。
2. 把数据拷贝到实例的 `rx_buff`。
3. 调用模块注册时传入的回调函数。

真正的协议解析应放在模块自己的回调函数中完成。例如电机模块可以在回调中解析转速、角度、电流和温度。

需要注意，回调函数运行在 CAN 接收中断上下文中，因此应尽量短小，不应执行长时间阻塞操作，也不应调用可能阻塞的发送、延时、动态内存分配等函数。

## 10. 模块接入 CAN 的推荐流程

一个新模块接入该 CAN BSP 层时，可以按以下步骤操作。

### 10.1 在模块结构体中保存 CAN 实例指针

```c
typedef struct
{
    CANInstance *can;
    int16_t speed;
    int16_t current;
} Motor_s;
```

### 10.2 编写接收解析回调函数

```c
static void MotorCANCallback(CANInstance *can)
{
    Motor_s *motor = (Motor_s *)can->id;

    motor->speed = (int16_t)((can->rx_buff[0] << 8) | can->rx_buff[1]);
    motor->current = (int16_t)((can->rx_buff[2] << 8) | can->rx_buff[3]);
}
```

这里通过 `can->id` 找回拥有该 CAN 实例的上层模块对象。

### 10.3 在模块初始化函数中注册 CAN

```c
void MotorInit(Motor_s *motor)
{
    CAN_Init_Config_s config = {
        .can_handle = &hcan1,
        .tx_id = 0x200,
        .rx_id = 0x201,
        .can_module_callback = MotorCANCallback,
        .id = motor,
    };

    motor->can = CANRegister(&config);
}
```

### 10.4 发送数据

```c
void MotorSend(Motor_s *motor, int16_t current)
{
    motor->can->tx_buff[0] = current >> 8;
    motor->can->tx_buff[1] = current;

    CANSetDLC(motor->can, 2);
    CANTransmit(motor->can, 1.0f);
}
```

如果协议固定要求 8 字节，例如常见电机控制帧，可以不调用 `CANSetDLC()`，因为默认 DLC 已经是 8。

## 11. 关键注意事项

### 11.1 底层 CAN 波特率不在本文件中配置

这两个文件没有配置 CAN 波特率、Prescaler、BS1、BS2、SJW、工作模式和 GPIO 复用。这些通常在 CubeMX 生成的 `can.c` 中完成。

因此，如果 CAN 不能正常通信，需要同时检查：

1. CAN 波特率是否与其他设备一致。
2. CAN_TX、CAN_RX 引脚是否正确复用。
3. CAN 外设时钟是否开启。
4. NVIC 中断是否开启。
5. `HAL_CAN_IRQHandler()` 是否在中断服务函数中被调用。
6. 总线上是否只有两个终端电阻。

### 11.2 本模块只支持标准帧

发送配置固定为：

```c
instance->txconf.IDE = CAN_ID_STD;
```

接收匹配也使用：

```c
rxconf.StdId
```

因此当前封装适用于 11 位标准 ID。如果需要扩展帧，需要同时修改发送头配置、滤波器配置和接收匹配逻辑。

### 11.3 接收滤波器和实例数量需要同步关注

虽然 `CAN_MX_REGISTER_CNT` 是 16，但过滤器组分配也有限制：

1. CAN1 当前最多使用 14 个过滤器组。
2. CAN2 当前最多使用 14 个过滤器组。

如果某一个 CAN 外设注册超过 14 个实例，`can1_filter_idx` 或 `can2_filter_idx` 会越界使用过滤器组。当前代码没有对单个 CAN 外设的过滤器数量做边界检查。

### 11.4 `CANAddFilter()` 建议清零配置结构体

`CANAddFilter()` 中的 `CAN_FilterTypeDef can_filter_conf;` 是局部变量，但代码没有先 `memset()` 清零。当前只显式设置了部分字段，例如 `FilterIdLow`，没有设置 `FilterIdHigh`、`FilterMaskIdHigh`、`FilterMaskIdLow` 等字段。

在 HAL 结构体中未初始化字段可能带来不可预期配置。更稳妥的做法是：

```c
CAN_FilterTypeDef can_filter_conf = {0};
```

或者：

```c
memset(&can_filter_conf, 0, sizeof(can_filter_conf));
```

### 11.5 接收回调中不要执行耗时任务

`can_module_callback()` 是在 CAN 接收中断链路中被调用的。回调函数建议只做：

1. 拷贝数据。
2. 简单解包。
3. 更新状态变量。
4. 设置标志位。

不建议在回调中执行：

1. 长循环。
2. 阻塞等待。
3. 延时函数。
4. 日志大量打印。
5. 动态内存分配。
6. 复杂控制算法。

### 11.6 发送超时时间不应超过任务周期

`CANTransmit()` 在邮箱满时会等待，直到邮箱空闲或超时。如果 timeout 设置过大，会导致调用它的任务被阻塞，影响实时性。

例如一个 1 ms 周期任务中调用 CAN 发送，timeout 就不应设置成 5 ms，否则一旦总线异常，任务周期会被明显拉长。

### 11.7 总线物理连接也会影响发送邮箱

CAN 发送需要总线上有其他节点正常应答。如果总线没有连接其他设备、CANH/CANL 断线、终端电阻错误、波特率不一致，都可能导致发送失败，进而出现发送邮箱长时间不释放。

因此调试 CAN 发送失败时，应同时检查软件配置和物理总线。

## 12. 总结

这两个文件实现了一个面向模块的 CAN BSP 封装。它的配置流程可以概括为：

1. CubeMX 或底层 HAL 先完成 CAN 外设基础初始化，包括时钟、GPIO、波特率和 NVIC。
2. 模块层填写 `CAN_Init_Config_s`，指定 CAN 句柄、发送 ID、接收 ID 和接收回调。
3. 调用 `CANRegister()` 注册 CAN 实例。
4. BSP 首次注册时启动 CAN1/CAN2，并开启 FIFO0/FIFO1 接收通知。
5. BSP 为实例配置标准数据帧发送头，默认 DLC 为 8。
6. BSP 根据实例 `rx_id` 配置硬件滤波器，使目标报文进入 FIFO。
7. 发送时，模块写入 `tx_buff` 并调用 `CANTransmit()`。
8. 接收时，HAL 回调进入 `CANFIFOxCallback()`，BSP 按 CAN 句柄和标准 ID 找到实例，再调用模块自己的解析回调。

该设计把 CAN 的底层硬件细节封装在 BSP 层，模块层只需要关注自己的通信 ID、数据格式和解析逻辑。对于 RoboMaster 这类多电机、多模块的工程，这种注册式封装可以减少重复代码，并让 CAN 接收中断处理更加集中。
