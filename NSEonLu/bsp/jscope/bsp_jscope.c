#include "bsp_jscope.h"

#include "SEGGER_RTT.h"
#include "bsp_dwt.h"

#include <stdint.h>

typedef struct
{
    uint32_t timestamp_us;
    float signal[JSCOPE_SIGNAL_COUNT];
} JScopeFrame4_t;

_Static_assert(sizeof(JScopeFrame4_t) == 20u,
               "J-Scope RTT frame layout must match t4f4f4f4f4");

static uint8_t jscope_rtt_buffer[JSCOPE_RTT_BUFFER_SIZE];
static uint8_t jscope_is_initialized;

int BSPJScopeInit(void)
{
    int result = SEGGER_RTT_ConfigUpBuffer(JSCOPE_RTT_UP_BUFFER_INDEX,
                                           JSCOPE_RTT_CHANNEL_NAME,
                                           jscope_rtt_buffer,
                                           sizeof(jscope_rtt_buffer),
                                           SEGGER_RTT_MODE_NO_BLOCK_SKIP);

    jscope_is_initialized = (result == 0) ? 1u : 0u;
    return result;
}

unsigned JScopeSend4(float signal0, float signal1, float signal2, float signal3)
{
    JScopeFrame4_t frame;

    if (jscope_is_initialized == 0u)
    {
        if (BSPJScopeInit() != 0)
        {
            return 0u;
        }
    }

    frame.timestamp_us = (uint32_t)DWT_GetTimeline_us();
    frame.signal[0] = signal0;
    frame.signal[1] = signal1;
    frame.signal[2] = signal2;
    frame.signal[3] = signal3;

    return SEGGER_RTT_Write(JSCOPE_RTT_UP_BUFFER_INDEX, &frame, sizeof(frame));
}
