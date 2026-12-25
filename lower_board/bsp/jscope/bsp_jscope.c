#include "bsp_jscope.h"

#include "SEGGER_RTT.h"
#include "bsp_dwt.h"

#include <stdint.h>

typedef struct
{
    uint32_t timestamp_us;
    float signal[JSCOPE_SIGNAL_COUNT];
} JScopeFrame_t;

/* 来源7938118旧断言为sizeof(JScopeFrame4_t)==20；当前按宏选择4/11路。 */
_Static_assert(sizeof(JScopeFrame_t) == 4u * (1u + JSCOPE_SIGNAL_COUNT),
               "J-Scope RTT frame layout must match channel name");

static uint8_t jscope_rtt_buffer[JSCOPE_RTT_BUFFER_SIZE];
static uint8_t jscope_is_initialized;
volatile JScopeStats jscope_stats;

int BSPJScopeInit(void)
{
    int result = SEGGER_RTT_ConfigUpBuffer(JSCOPE_RTT_UP_BUFFER_INDEX,
                                           JSCOPE_RTT_CHANNEL_NAME,
                                           jscope_rtt_buffer,
                                           sizeof(jscope_rtt_buffer),
                                           SEGGER_RTT_MODE_NO_BLOCK_SKIP);

    jscope_is_initialized = (result == 0) ? 1u : 0u;
    if (result != 0) ++jscope_stats.init_errors;
    return result;
}

unsigned JScopeSendSample(uint32_t timestamp_us, const float signals[11])
{
    JScopeFrame_t frame;
    ++jscope_stats.attempted;
    if (!signals || (!jscope_is_initialized && BSPJScopeInit() != 0))
    {
        ++jscope_stats.dropped;
        return 0;
    }
    frame.timestamp_us = timestamp_us;
    for (unsigned i = 0; i < JSCOPE_SIGNAL_COUNT; ++i) frame.signal[i] = signals[i];
    unsigned written = SEGGER_RTT_Write(JSCOPE_RTT_UP_BUFFER_INDEX, &frame, sizeof(frame));
    if (written == sizeof(frame)) ++jscope_stats.written;
    else ++jscope_stats.dropped;
    return written;
}

unsigned JScopeSend4(float signal0, float signal1, float signal2, float signal3)
{
    const float signals[11] = {signal0, signal1, signal2, signal3};
    return JScopeSendSample((uint32_t)DWT_GetTimeline_us(), signals);
}

/* 来源7938118旧固定20字节发送；当前统一由上方接口发完整帧，避免4/11路混发。 */
#if 0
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
#endif
