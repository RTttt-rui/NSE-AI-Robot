#pragma once
float DWT_GetTimeline_ms(void);

#include <stdint.h>
uint64_t DWT_GetTimeline_us(void);

/* 稳定性改造前完整实现，来源e563b96。停用原因：用上方经过边界检查的实现替换；仅供对照。 */
#if 0 /* NSE_STABILITY_LEGACY_E563B96 */
#pragma once
float DWT_GetTimeline_ms(void);
#endif
