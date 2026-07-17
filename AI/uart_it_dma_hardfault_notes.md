# UART IT/DMA 发送与 HardFault 排查说明

## 现象

运行视觉串口 GUI 一段时间后，STM32 大约 20-30 秒进入 `HardFault_Handler()`。

相关 HAL 发送路径：

```c
static HAL_StatusTypeDef UART_Transmit_IT(UART_HandleTypeDef *huart)
{
  if (huart->gState == HAL_UART_STATE_BUSY_TX)
  {
    huart->Instance->DR = (uint8_t)(*huart->pTxBuffPtr++ & (uint8_t)0x00FF);

    if (--huart->TxXferCount == 0U)
    {
      __HAL_UART_DISABLE_IT(huart, UART_IT_TXE);
      __HAL_UART_ENABLE_IT(huart, UART_IT_TC);
    }
    return HAL_OK;
  }
  else
  {
    return HAL_BUSY;
  }
}
```

## FreeRTOS 中能不能用串口中断发送

可以用。

`HAL_UART_Transmit_IT()` 本身可以在 FreeRTOS 任务中启动，但必须满足：

- 同一个 UART 不能重复启动发送
- 发送缓冲区在发送完成前不能被修改
- `huart->pTxBuffPtr` 必须一直指向有效内存
- UART 中断优先级不能违反 FreeRTOS 的中断优先级要求

所以问题不在于“FreeRTOS 不能用 IT 发送”，而在于发送缓冲区和发送状态是否安全。

## 当前视觉发送的风险点

当前视觉发送流程大致是：

```c
VisionSetAltitude(...);
VisionSetFlag(...);
VisionSend();
```

`VisionSend()` 中发送的是全局结构体：

```c
USARTSend(vision_usart_instance,
          (uint8_t *)&vision_send_data,
          sizeof(Vision_Send_s),
          USART_TRANSFER_IT);
```

风险在于：

```text
HAL UART IT 正在逐字节读取 vision_send_data
RobotCMDTask 下一周期又修改 vision_send_data
```

即使 `VisionSend()` 内部检查了：

```c
if (!USARTIsReady(vision_usart_instance))
    return;
```

也只能避免重复启动发送，不能避免发送中的全局结构体被下一周期提前修改。

轻微后果：

- 回传帧内容不一致
- CRC 错
- 上位机看到数据跳变

严重后果：

- HAL UART 状态异常
- 指针/长度状态被破坏后进入 HardFault

## DMA 会不会更好

DMA 可以降低中断频率，通常更稳。

但 DMA 不能解决“发送期间修改同一块 buffer”的问题。DMA 发送期间也要求发送缓冲区保持不变。

所以改 DMA 的前提仍然是：

```text
发送 buffer 在 DMA 完成前不能被修改
```

## 推荐改法

### 方案 1：ready 后再拷贝到专用 tx buffer

```c
void VisionSend(void)
{
    static Vision_Send_s tx_frame;

    if (vision_usart_instance == NULL)
        return;

    if (!USARTIsReady(vision_usart_instance))
        return;

    tx_frame = vision_send_data;
    Vision_Append_CRC16_Check_Sum((uint8_t *)&tx_frame, sizeof(Vision_Send_s));

    USARTSend(vision_usart_instance,
              (uint8_t *)&tx_frame,
              sizeof(Vision_Send_s),
              USART_TRANSFER_IT);
}
```

关键点：

- 只有 UART ready 时才覆盖 `tx_frame`
- IT 发送期间不会修改 `tx_frame`
- `vision_send_data` 可以继续被任务更新，但不影响正在发送的帧

### 方案 2：改成 DMA，但仍使用专用 tx buffer

```c
USARTSend(vision_usart_instance,
          (uint8_t *)&tx_frame,
          sizeof(Vision_Send_s),
          USART_TRANSFER_DMA);
```

注意：

- DMA 期间同样不能修改 `tx_frame`
- 必须先判断 UART ready
- 不能直接 DMA 发送持续变化的全局结构体

### 方案 3：双缓冲

如果发送频率较高，可以使用两个发送 buffer：

```text
buffer A 正在发送
buffer B 准备下一帧
发送完成后交换
```

这个方案最稳，但代码复杂度更高。

## HardFault 处理函数不要 bx lr

当前如果 HardFault 中有：

```c
asm("bx lr");
```

不建议保留。

HardFault 表示 CPU 已经进入异常。强行 `bx lr` 会尝试从异常返回，如果原始错误没有消失，会马上再次 HardFault。

建议改成：

```c
void HardFault_Handler(void)
{
    volatile uint32_t cfsr = SCB->CFSR;
    volatile uint32_t hfsr = SCB->HFSR;
    volatile uint32_t bfar = SCB->BFAR;
    volatile uint32_t mmfar = SCB->MMFAR;

    (void)cfsr;
    (void)hfsr;
    (void)bfar;
    (void)mmfar;

    while (1)
    {
    }
}
```

然后用调试器看：

- `SCB->CFSR`
- `SCB->HFSR`
- `SCB->BFAR`
- `SCB->MMFAR`
- 调用栈

## 优先排查顺序

1. 去掉 HardFault 里的 `asm("bx lr")`
2. 在 HardFault 里读取 fault 寄存器
3. 检查 `VisionSend()` 是否使用发送期间不会被修改的专用 buffer
4. 如果仍异常，再把 IT 改为 DMA
5. 开启 FreeRTOS 栈溢出检测
6. 检查视觉离线回调是否高频重启串口和打印日志

## 判断结论

不是因为 FreeRTOS 里绝对不能用串口中断发送。

更准确的判断是：

```text
周期任务 + UART IT 发送 + 共享全局发送结构体
```

这套组合有风险。

改 DMA 可以降低中断压力，但真正关键是发送 buffer 必须在发送完成前保持不变。
