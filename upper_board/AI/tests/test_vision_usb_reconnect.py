"""Exercise production CDC/BSP/vision callbacks with aborted USB transfers; no hardware."""
from pathlib import Path
import re
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
master = (ROOT / "modules/master_machine/master_process.c").read_text(encoding="utf-8")
bsp = (ROOT / "bsp/usb/bsp_usb.c").read_text(encoding="utf-8")
bsp_header = (ROOT / "bsp/usb/bsp_usb.h").read_text(encoding="utf-8")


def function(source, name):
    return re.search(r"^(?:static )?(?:void|uint8_t\s*\*?)\s*" + name +
                     r"\([^)]*\)\s*\{.*?^\}", source, re.M | re.S).group(0)


# Use the real configuration and initializer, including reset callback wiring.
config_type = re.search(r"typedef struct\s*\{.*?\} USB_Init_Config_s;", bsp_header, re.S).group(0)
config_init = re.search(r"USB_Init_Config_s conf = \{.*?\};", master, re.S).group(0)
functions = "\n".join(function(master, name) for name in (
    "VisionUSBResetCallback", "VisionUSBTransmitCallback", "VisionUSBDecodeCallback", "VisionSend"))
mock_cdc = r'''
#ifndef MOCK_USBD_CDC_H
#define MOCK_USBD_CDC_H
#include <stdint.h>
#include <stddef.h>
#define UNUSED(x) ((void)(x))
#define USBD_OK 0u
#define USBD_BUSY 1u
#define USBD_FAIL 2u
#define USBD_STATE_CONFIGURED 3u
#define CDC_SEND_ENCAPSULATED_COMMAND 0u
#define CDC_GET_ENCAPSULATED_RESPONSE 1u
#define CDC_SET_COMM_FEATURE 2u
#define CDC_GET_COMM_FEATURE 3u
#define CDC_CLEAR_COMM_FEATURE 4u
#define CDC_SET_LINE_CODING 0x20u
#define CDC_GET_LINE_CODING 0x21u
#define CDC_SET_CONTROL_LINE_STATE 0x22u
#define CDC_SEND_BREAK 0x23u
typedef struct { uint32_t TxState, TxLength; uint8_t *TxBuffer, *RxBuffer; } USBD_CDC_HandleTypeDef;
typedef struct { uint8_t dev_state; void *pClassData; } USBD_HandleTypeDef;
typedef struct {
    int8_t (*Init)(void), (*DeInit)(void);
    int8_t (*Control)(uint8_t,uint8_t*,uint16_t);
    int8_t (*Receive)(uint8_t*,uint32_t*);
    int8_t (*TransmitCplt)(uint8_t*,uint32_t*,uint8_t);
} USBD_CDC_ItfTypeDef;
uint8_t USBD_CDC_SetTxBuffer(USBD_HandleTypeDef*,uint8_t*,uint32_t);
uint8_t USBD_CDC_SetRxBuffer(USBD_HandleTypeDef*,uint8_t*);
uint8_t USBD_CDC_TransmitPacket(USBD_HandleTypeDef*);
uint8_t USBD_CDC_ReceivePacket(USBD_HandleTypeDef*);
#endif
'''
stubs = r'''
#include "usbd_cdc_if.h"
#include "vision_crc.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>
#define LOGINFO(...) ((void)0)
#define VISION_SEND_SIZE 43u
#define VISION_RECV_SIZE 29u
#define VISION_SP_HEAD_0 'S'
#define VISION_SP_HEAD_1 'P'
static USBD_CDC_HandleTypeDef cdc;
USBD_HandleTypeDef hUsbDeviceFS;
static uint8_t *bsp_usb_rx_buffer, *vision_usb_rx_buffer;
static uint8_t vision_send_data[43], vision_usb_tx_buffer[44], vision_usb_rx_frame[29];
static uint16_t vision_usb_rx_frame_len;
static volatile uint8_t vision_usb_tx_busy;
static uint32_t vision_debug_tx_attempt_cnt, vision_debug_tx_busy_skip_cnt;
static uint32_t vision_debug_tx_send_cnt, vision_debug_tx_null_skip_cnt;
static unsigned irq_mask, submitted, decoded;
static uint32_t __get_PRIMASK(void) { return irq_mask; }
static void __disable_irq(void) { irq_mask = 1; }
static void __set_PRIMASK(uint32_t mask) { irq_mask = mask; }
static void VisionDecodeFrame(uint8_t *frame) {
    assert(frame[0]=='S' && frame[1]=='P');
    assert(Vision_Verify_CRC16_Check_Sum(frame,29)); decoded++;
}
uint8_t USBD_CDC_SetTxBuffer(USBD_HandleTypeDef *dev,uint8_t *buf,uint32_t len) {
    USBD_CDC_HandleTypeDef *p=dev->pClassData; p->TxBuffer=buf; p->TxLength=len; return USBD_OK;
}
uint8_t USBD_CDC_SetRxBuffer(USBD_HandleTypeDef *dev,uint8_t *buf) {
    ((USBD_CDC_HandleTypeDef*)dev->pClassData)->RxBuffer=buf; return USBD_OK;
}
uint8_t USBD_CDC_ReceivePacket(USBD_HandleTypeDef *dev) { (void)dev; return USBD_OK; }
uint8_t USBD_CDC_TransmitPacket(USBD_HandleTypeDef *dev) {
    assert(irq_mask==1); /* Reset ISR cannot interleave busy ownership and submission. */
    USBD_CDC_HandleTypeDef *p=dev->pClassData;
    assert(!p->TxState && p->TxLength==43);
    assert(Vision_Verify_CRC16_Check_Sum(p->TxBuffer,43));
    p->TxState=1; submitted++; return USBD_OK;
}
static void enumerate(void) {
    memset(&cdc,0,sizeof(cdc)); hUsbDeviceFS.pClassData=&cdc;
    assert(USBD_Interface_fops_FS.Init()==USBD_OK);
    hUsbDeviceFS.dev_state=USBD_STATE_CONFIGURED;
}
static void disconnect(void) {
    /* ST closes endpoints before invoking the application's DeInit callback. */
    hUsbDeviceFS.dev_state=0;
    assert(USBD_Interface_fops_FS.DeInit()==USBD_OK);
    hUsbDeviceFS.pClassData=NULL;
}
static void complete(void) {
    cdc.TxState=0;
    assert(USBD_Interface_fops_FS.TransmitCplt(cdc.TxBuffer,&cdc.TxLength,1)==USBD_OK);
}
static void receive(const uint8_t *buf,uint32_t len) {
    memcpy(cdc.RxBuffer,buf,len);
    assert(USBD_Interface_fops_FS.Receive(cdc.RxBuffer,&len)==USBD_OK);
}
'''
cases = r'''
int main(void) {
    /* Optional callbacks may be absent during initial enumeration. */
    CDCInitRxbufferNcallback(NULL,NULL,NULL); enumerate(); disconnect();
    CONFIG_INIT
    vision_usb_rx_buffer=USBInit(conf);
    VisionSend(); assert(!vision_usb_tx_busy && submitted==0 && irq_mask==0);
    vision_usb_tx_busy=1; vision_usb_rx_frame_len=7;
    enumerate(); assert(!vision_usb_tx_busy && !vision_usb_rx_frame_len);
    uint8_t rx[29]={'S','P',1}; Vision_Append_CRC16_Check_Sum(rx,29);
    for(unsigned i=0;i<20;i++) {
        VisionSend(); assert(vision_usb_tx_busy && cdc.TxState && irq_mask==0);
        unsigned count=submitted; uint8_t saved[43]; memcpy(saved,cdc.TxBuffer,43);
        vision_send_data[3]++;
        VisionSend(); assert(submitted==count && !memcmp(saved,cdc.TxBuffer,43));
        receive(rx,11); assert(vision_usb_rx_frame_len==11);
        /* Abort the transfer without a completion callback, then re-enumerate. */
        disconnect(); assert(!vision_usb_tx_busy && !vision_usb_rx_frame_len);
        VisionSend(); assert(submitted==count && !vision_usb_tx_busy && irq_mask==0);
        enumerate(); VisionSend(); assert(submitted==count+1);
        complete(); assert(!vision_usb_tx_busy);
        receive(rx,29); assert(decoded==i+1 && !vision_usb_rx_frame_len);
    }
    /* Low-level BUSY must release software ownership and preserve the IRQ mask. */
    irq_mask=1; cdc.TxState=1; VisionSend(); assert(!vision_usb_tx_busy && irq_mask==1);
    cdc.TxState=0; VisionSend(); assert(vision_usb_tx_busy && irq_mask==1);
    VisionSend(); assert(vision_usb_tx_busy && irq_mask==1); complete(); irq_mask=0;
    assert(vision_debug_tx_send_cnt==submitted);
    puts("PASS: production USB startup, 20 aborted-TX reconnects, half-frame reset, CRC, busy buffer ownership and IRQ restoration");
}
'''.replace("CONFIG_INIT", config_init)

with tempfile.TemporaryDirectory(prefix="nse_vision_usb_") as directory:
    tmp = Path(directory)
    (tmp / "usbd_cdc.h").write_text(mock_cdc, encoding="utf-8")
    code = stubs + config_type + function(bsp, "USBInit") + function(bsp, "USBTransmit") + functions + cases
    (tmp / "test.c").write_text(code, encoding="utf-8")
    exe = tmp / "test.exe"
    subprocess.run(["gcc", "-std=c11", "-O2", "-Wall", "-Wextra", "-Werror", "-Wno-unused-parameter",
                    "-I"+str(tmp), "-I"+str(ROOT / "Inc"), "-I"+str(ROOT / "modules/algorithm"),
                    str(tmp / "test.c"), str(ROOT / "Src/usbd_cdc_if.c"),
                    str(ROOT / "modules/algorithm/vision_crc.c"), "-o", str(exe)], check=True)
    subprocess.run([str(exe)], check=True, timeout=20)
