#include "bsp_init.h"

#include "bsp_dwt.h"
#include "bsp_log.h"
#include "bsp_jscope.h"
#include "bsp_usb.h"

void BSPInit(void)
{
    DWT_Init(168);
    BSPLogInit();
    BSPJScopeInit();
}
