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
 * Format: t4 + four f4 values
 *   t4:  uint32_t timestamp in microseconds
 *   f4:  IEEE-754 float, 4 bytes
 */
#define JSCOPE_RTT_UP_BUFFER_INDEX  (1u)
#define JSCOPE_RTT_CHANNEL_NAME     "JScope_t4f4f4f4f4"
#define JSCOPE_RTT_BUFFER_SIZE      (4096u)
#define JSCOPE_SIGNAL_COUNT         (4u)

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
 * @return Number of bytes written (20 on success), or 0 when skipped.
 */
unsigned JScopeSend4(float signal0, float signal1, float signal2, float signal3);

#ifdef __cplusplus
}
#endif

#endif /* BSP_JSCOPE_H */
