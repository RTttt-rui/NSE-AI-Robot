#ifndef NSE_BOARD_LINK_H
#define NSE_BOARD_LINK_H
#include "board_protocol.h"
/* 该接口只在CMD任务读取/发送；维护入口由Daemon任务调用。ISR仅组包并发布快照。 */
typedef enum
{
    BOARD_LOWER = 0,
    BOARD_UPPER = 1
} BoardRole;
typedef struct
{
    volatile uint32_t rx_frames, rx_packets, crc_errors, frame_errors, duplicate_packets;
    volatile uint32_t tx_packets, tx_failures, half_timeouts, bus_offs, recoveries;
    volatile uint32_t boot_failures;
} BoardLinkStatistics;
extern BoardLinkStatistics board_link_statistics;
void BoardLinkInit(BoardRole role);
void BoardLinkPoll(void);
void BoardLinkService(void);
uint32_t BoardLinkBoot(void);
int BoardLinkLower(BPLower *out, uint32_t *age_ms);
int BoardLinkUpper(BPUpper *out, uint32_t *age_ms);
void BoardLinkSendLower(BPLower *s);
void BoardLinkSendUpper(BPUpper *s);
#endif
