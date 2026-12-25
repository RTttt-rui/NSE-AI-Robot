/**
 * @file bsp_usb.c
 * @author your name (you@domain.com)
 * @brief usb是单例bsp,因此不保存实例
 * @version 0.1
 * @date 2023-02-09
 *
 * @copyright Copyright (c) 2023
 *
 */

#include "bsp_usb.h"
#include "bsp_log.h"
#include "bsp_dwt.h"

static uint8_t *bsp_usb_rx_buffer; // 接收到的数据会被放在这里,buffer size为2048
// 注意usb单个数据包(Full speed模式下)最大为64byte,超出可能会出现丢包情况
extern USBD_HandleTypeDef hUsbDeviceFS;

uint8_t *USBInit(USB_Init_Config_s usb_conf)
{
    // usb的软件复位(模拟拔插)在usbd_conf.c中的HAL_PCD_MspInit()中
    /* 来源63ec93d：CDCInitRxbufferNcallback(usb_conf.tx_cbk, usb_conf.rx_cbk)。
     * 旧接口没有会话复位通知，无法释放被USB复位中止的发送；当前实现见下行。 */
    bsp_usb_rx_buffer = CDCInitRxbufferNcallback(usb_conf.tx_cbk, usb_conf.rx_cbk, usb_conf.reset_cbk);
    // usb的接收回调函数会在这里被设置,并将数据保存在bsp_usb_rx_buffer中
    LOGINFO("USB init success");
    return bsp_usb_rx_buffer;
}

uint8_t USBTransmit(uint8_t *buffer, uint16_t len)
{
    // USB 在线程启动后才完成初始化,枚举完成前不能访问 CDC class data.
    if (buffer == NULL || len == 0 || hUsbDeviceFS.dev_state != USBD_STATE_CONFIGURED || hUsbDeviceFS.pClassData == NULL)
        return USBD_FAIL;

    return CDC_Transmit_FS(buffer, len);
}
