#include "bsp_log.h"

#include "SEGGER_RTT.h"
#include "SEGGER_RTT_Conf.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>


void BSPLogInit(void)
{
    SEGGER_RTT_Init();
}

int PrintLog(const char *fmt, ...)
{
    va_list args;
    va_start(args, fmt);
    int n = SEGGER_RTT_vprintf(BUFFER_INDEX, fmt, &args); // 一次可以开启多个buffer(多个终端),我们只用一个
    va_end(args);
    return n;
}

void Float2Str(char *str, float va)
{
    /* 来源a61df64：原实现未判isfinite且用无界sprintf，极大值/Inf可溢出调用方16字节缓冲；当前改用饱和与snprintf。 */
#if 0
    int flag = va < 0;
    int head = (int)va;
    int point = (int)((va - head) * 1000);
    head = abs(head);
    point = abs(point);
    if (flag)
        sprintf(str, "-%d.%03d", head, point);
    else
        sprintf(str, "%d.%03d", head, point);
#else
    if (str == NULL)
        return;
    if (!isfinite(va))
    {
        snprintf(str, 16, "NaN");
        return;
    }
    int flag = va < 0.0f;
    float av = fabsf(va);
    if (av > 2000000000.0f)
        av = 2000000000.0f;
    int head = (int)av;
    int point = (int)((av - (float)head) * 1000.0f);
    if (point < 0)
        point = 0;
    if (point > 999)
        point = 999;
    if (flag)
        snprintf(str, 16, "-%d.%03d", head, point);
    else
        snprintf(str, 16, "%d.%03d", head, point);
#endif
}
