#ifndef BSP_JSCOPE_H
#define BSP_JSCOPE_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 * J-Scope RTT channel 0 is already used by the text terminal/log system.
 * Channel 1 is dedicated to binary J-Scope samples.
 *
 * Format: t4 + JSCOPE_SIGNAL_COUNT f4 values (default: 11).
 *   t4:  uint32_t timestamp in microseconds
 *   f4:  IEEE-754 float, 4 bytes
 */
#define JSCOPE_RTT_UP_BUFFER_INDEX  (1u)
/* 来源ef61d93：旧四路/4096字节配置保留为可选模式；默认扩展供双环与前馈诊断。 */
#ifndef JSCOPE_SIGNAL_COUNT
#define JSCOPE_SIGNAL_COUNT         (11u)
#endif
#if JSCOPE_SIGNAL_COUNT == 11
#define JSCOPE_RTT_CHANNEL_NAME     "JScope_t4f4f4f4f4f4f4f4f4f4f4f4"
#elif JSCOPE_SIGNAL_COUNT == 4
#define JSCOPE_RTT_CHANNEL_NAME     "JScope_t4f4f4f4f4"
#else
#error JSCOPE_SIGNAL_COUNT_must_be_4_or_11
#endif
/* 旧配置：#define JSCOPE_RTT_BUFFER_SIZE (4096u) */
#define JSCOPE_RTT_BUFFER_SIZE      (8192u)

typedef struct
{
    uint32_t attempted, written, dropped, init_errors;
} JScopeStats;
extern volatile JScopeStats jscope_stats;

/* 输入始终为11路；四路兼容模式仅发送前四路。时间戳来自控制周期采样时刻。 */
unsigned JScopeSendSample(uint32_t timestamp_us, const float signals[11]);

/**
 * @brief Configure the RTT up-channel used by SEGGER J-Scope.
 *
 * BSPInit() calls this function after SEGGER RTT and DWT are initialized.
 * It is safe to call the function again; the channel will be reconfigured.
 *
 * @return 0 on success, -1 when the RTT channel cannot be configured.
 */
int BSPJScopeInit(void);

/**
 * @brief Send one timestamped sample containing four float signals.
 *
 * Call this at a fixed rate from one control task, for example at 200 Hz.
 * The channel uses SEGGER_RTT_MODE_NO_BLOCK_SKIP, so sampling never blocks
 * the control loop. A return value of 0 means the frame was dropped because
 * the host was not reading fast enough.
 *
 * Legacy caller: extended mode pads the remaining signals with zero.
 * Never mixes 20-byte frames into the extended stream.
 * @return Full frame size (20 or 48), or 0 when skipped.
 */
unsigned JScopeSend4(float signal0, float signal1, float signal2, float signal3);

#ifdef __cplusplus
}
#endif

#endif /* BSP_JSCOPE_H */
