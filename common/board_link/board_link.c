#include "board_link.h"
#include "bsp_can.h"
#include "bsp_dwt.h"
#include "rng.h"
#include "FreeRTOS.h"
#include "task.h"
#include <string.h>

/* 1Mbps下两方向同时发包时，上板0x312须等待优先级更高的8片0x311。
 * 2ms是整包共享的有界邮箱入队预算，不是每个分片各等待2ms。 */
#define BP_TX_BUDGET_US 2000u

BoardLinkStatistics board_link_statistics;
static CANInstance *link_can;
static BoardRole board_role;
static uint32_t local_boot, accepted_boot, accepted_at, sent_at, fragment_at;
static uint16_t send_seq, accepted_seq;
static uint8_t expected, partial[64], partial_count, published[60];
static uint32_t published_at;
static volatile uint8_t published_pending, bus_ready, accepted;
static uint32_t bus_generation;
static BPLower lower;
static BPUpper upper;

/* 启动时RobotInit关中断，因此不能调用依赖HAL tick超时的阻塞RNG函数。
 * 只做有次数上限的硬件轮询。RNG失败时boot=0，保持禁用而非回退到可重复常量。 */
static uint32_t BootNonce(void)
{
    if (hrng.Instance != RNG)
        return 0;
    for (unsigned i = 0; i < 100000u; i++)
    {
        uint32_t sr = RNG->SR;
        if (sr & (RNG_SR_CECS | RNG_SR_SECS))
            return 0;
        if (sr & RNG_SR_DRDY)
        {
            uint32_t n = RNG->DR;
            if (n)
                return n;
        }
    }
    return 0;
}
static void ResetPartial(void)
{
    partial_count = 0;
}
static void ReceiveFragment(CANInstance *ins)
{
    uint32_t now = HAL_GetTick();
    uint8_t n = ins->rx_len;
    if (!bus_ready || !n || n > 8)
    {
        board_link_statistics.frame_errors++;
        return;
    }
    board_link_statistics.rx_frames++;
    if (partial_count && now - fragment_at >= BP_FRAGMENT_TIMEOUT_MS)
    {
        ResetPartial();
        board_link_statistics.half_timeouts++;
    }
    if (!partial_count && (n < 2 || ins->rx_buff[0] != 0x73 || ins->rx_buff[1] != expected))
        return;
    if ((unsigned)partial_count + n > (unsigned)expected + 4u)
    {
        /* 来源a61df64：原实现在残包溢出时直接return丢弃当前帧，导致下一包合法首片被连带吞掉；
         * 当前清空残包后若当前帧符合新帧头则原地重同步，见#else。 */
#if 0
        ResetPartial();
        board_link_statistics.frame_errors++;
        return;
#else
        ResetPartial();
        board_link_statistics.frame_errors++;
        if (n < 2 || ins->rx_buff[0] != 0x73 || ins->rx_buff[1] != expected)
            return;
#endif
    }
    memcpy(partial + partial_count, ins->rx_buff, n);
    partial_count += n;
    fragment_at = now;
    if (partial_count == expected + 4u)
    {
        if (partial[expected + 3] != 0x65 || BPCRC8(partial + 2, expected) != partial[expected + 2])
            board_link_statistics.crc_errors++;
        else
        {
            memcpy(published, partial + 2, expected);
            published_at = now;
            published_pending = 1;
            board_link_statistics.rx_packets++;
        }
        ResetPartial();
    }
}
void BoardLinkInit(BoardRole role)
{
    board_role = role;
    expected = role == BOARD_LOWER ? BP_UPPER_SIZE : BP_LOWER_SIZE;
    local_boot = BootNonce();
    if (!local_boot)
    {
        board_link_statistics.boot_failures++;
        return;
    }
    CAN_Init_Config_s cfg = {.can_handle = &hcan2,
                             .tx_id = role == BOARD_LOWER ? 0x311u : 0x312u,
                             .rx_id = role == BOARD_LOWER ? 0x312u : 0x311u,
                             .can_module_callback = ReceiveFragment};
    link_can = CANRegister(&cfg);
    bus_ready = link_can != 0;
    sent_at = HAL_GetTick() - 100u;
}
uint32_t BoardLinkBoot(void)
{
    return local_boot;
}
void BoardLinkPoll(void)
{
    uint8_t bytes[60], pending, ready;
    uint32_t arrival, gen;
    taskENTER_CRITICAL();
    pending = published_pending;
    arrival = published_at;
    ready = bus_ready;
    gen = bus_generation;
    if (pending)
    {
        memcpy(bytes, published, expected);
        published_pending = 0;
    }
    taskEXIT_CRITICAL();
    if (!pending || !ready)
        return;
    uint32_t boot;
    uint16_t seq;
    BPLower l;
    BPUpper u;
    if (board_role == BOARD_UPPER)
    {
        if (!BPDecodeLower(&l, bytes, expected))
        {
            board_link_statistics.frame_errors++;
            return;
        }
        boot = l.boot;
        seq = l.seq;
    }
    else
    {
        if (!BPDecodeUpper(&u, bytes, expected) || u.echo_lower_boot != local_boot)
        {
            board_link_statistics.frame_errors++;
            return;
        }
        boot = u.boot;
        seq = u.seq;
    }
    /* 来源a61df64：原实现在临界区外直接置accepted=1，若期间Daemon触发Bus-Off清零accepted会被覆写回1；
     * 当前提交前在短临界区内复核bus_ready与bus_generation。 */
    taskENTER_CRITICAL();
    if (!bus_ready || bus_generation != gen)
    {
        taskEXIT_CRITICAL();
        return;
    }
    /* 重复序号绝不刷新最后接收时间。会话变化交给业务授权状态机强制重新握手。 */
    if (accepted && boot == accepted_boot && !BPSequenceNew(seq, accepted_seq))
    {
        taskEXIT_CRITICAL();
        board_link_statistics.duplicate_packets++;
        return;
    }
    if (board_role == BOARD_UPPER)
        lower = l;
    else
        upper = u;
    accepted_boot = boot;
    accepted_seq = seq;
    accepted_at = arrival;
    accepted = 1;
    taskEXIT_CRITICAL();
}
static int Fresh(uint32_t *age)
{
    uint32_t dt = HAL_GetTick() - accepted_at;
    if (age)
        *age = dt;
    return accepted && bus_ready && dt < BP_LINK_TIMEOUT_MS && !(hcan2.Instance->ESR & CAN_ESR_BOFF);
}
int BoardLinkLower(BPLower *out, uint32_t *age)
{
    if (!Fresh(age))
        return 0;
    *out = lower;
    return 1;
}
int BoardLinkUpper(BPUpper *out, uint32_t *age)
{
    if (!Fresh(age))
        return 0;
    *out = upper;
    return 1;
}
static void Send(const uint8_t *payload, uint8_t length)
{
    uint8_t frame[64];
    uint64_t start;
    if (!link_can || !bus_ready || !local_boot)
        return;
    frame[0] = 0x73;
    frame[1] = length;
    memcpy(frame + 2, payload, length);
    frame[length + 2] = BPCRC8(payload, length);
    frame[length + 3] = 0x65;
    start = DWT_GetTimeline_us();
    /* 总等待预算2ms，而非每片等待2ms。失败后丢弃本次快照，不建立积压队列。
     * CANTransmit只保证邮箱入队；应用执行结果要看对端echo和状态。 */
    for (unsigned offset = 0; offset < (unsigned)length + 4u; offset += 8)
    {
        uint8_t count = (uint8_t)((unsigned)length + 4u - offset);
        if (count > 8)
            count = 8;
        uint64_t elapsed=DWT_GetTimeline_us()-start;
        /* 来源8ce5853：旧1ms总预算在两板同相发送时，上板可能只能入队4/6片。
         * 停用原因：正常CAN仲裁已可耗尽预算；当前生效计算见#else。 */
#if 0 /* NSE_BOARD_TX_BUDGET_1MS_8CE5853 */
        float budget=elapsed>=1000u?0.0f:(float)(1000u-elapsed)*0.001f;
#else
        float budget=elapsed>=BP_TX_BUDGET_US?0.0f:(float)(BP_TX_BUDGET_US-elapsed)*0.001f;
#endif
        if (budget <= 0 || !bus_ready)
        {
            board_link_statistics.tx_failures++;
            return;
        }
        CANSetDLC(link_can, count);
        memcpy(link_can->tx_buff, frame + offset, count);
        if (!CANTransmit(link_can, budget))
        {
            board_link_statistics.tx_failures++;
            return;
        }
    }
    board_link_statistics.tx_packets++;
}
void BoardLinkSendLower(BPLower *s)
{
    uint8_t payload[BP_LOWER_SIZE];
    uint32_t now = HAL_GetTick();
    if (now - sent_at < (Fresh(NULL)?BP_PERIOD_MS:100u))
        return;
    sent_at = now;
    s->seq = ++send_seq;
    s->boot = local_boot;
    BPEncodeLower(payload, s);
    Send(payload, sizeof(payload));
}
void BoardLinkSendUpper(BPUpper *s)
{
    uint8_t payload[BP_UPPER_SIZE];
    uint32_t now = HAL_GetTick();
    if (now - sent_at < (Fresh(NULL)?BP_PERIOD_MS:100u))
        return;
    sent_at = now;
    s->seq = ++send_seq;
    s->boot = local_boot;
    BPEncodeUpper(payload, s);
    Send(payload, sizeof(payload));
}
void BoardLinkService(void)
{
    /* 两条总线统一维护：即使板间初始化失败，CAN1电机总线也必须有恢复入口。 */
    CANServiceTask();
    if(!link_can)return;
    uint32_t generation=can_bus_diagnostics[1].generation;
    int ready=CANBusReady(&hcan2);
    if(!ready || generation!=bus_generation) {
        /* 来源a61df64：原实现在临界区外置bus_ready=0与bus_generation，间隙中ISR仍可发布旧帧；
         * 当前统一在临界区内原子切换，见#else。 */
#if 0
        taskENTER_CRITICAL();
        accepted=0;published_pending=0;ResetPartial();
        taskEXIT_CRITICAL();
        if(bus_ready)board_link_statistics.bus_offs++;
        bus_ready=0;bus_generation=generation;
#else
        uint8_t was_ready;
        taskENTER_CRITICAL();
        was_ready=bus_ready;
        bus_ready=0;bus_generation=generation;
        accepted=0;published_pending=0;ResetPartial();
        taskEXIT_CRITICAL();
        if(was_ready)board_link_statistics.bus_offs++;
#endif
    }
    if(ready&&!bus_ready){bus_ready=1;board_link_statistics.recoveries++;}
}

/* 稳定性改造前完整实现，来源e563b96。停用原因：用上方经过边界检查的实现替换；仅供对照。 */
#if 0 /* NSE_STABILITY_LEGACY_E563B96 */
#include "board_link.h"
#include "bsp_can.h"
#include "bsp_dwt.h"
#include "rng.h"
#include "FreeRTOS.h"
#include "task.h"
#include <string.h>

BoardLinkStatistics board_link_statistics;
static CANInstance *link_can;
static BoardRole board_role;
static uint32_t local_boot, accepted_boot, accepted_at, sent_at, fragment_at, retry_at;
static uint16_t send_seq, accepted_seq;
static uint8_t expected, partial[64], partial_count, published[60];
static uint32_t published_at;
static volatile uint8_t published_pending, bus_ready, accepted;
static BPLower lower;
static BPUpper upper;

/* 启动时RobotInit关中断，因此不能调用依赖HAL tick超时的阻塞RNG函数。
 * 只做有次数上限的硬件轮询。RNG失败时boot=0，保持禁用而非回退到可重复常量。 */
static uint32_t BootNonce(void)
{
    if (hrng.Instance != RNG)
        return 0;
    for (unsigned i = 0; i < 100000u; i++)
    {
        uint32_t sr = RNG->SR;
        if (sr & (RNG_SR_CECS | RNG_SR_SECS))
            return 0;
        if (sr & RNG_SR_DRDY)
        {
            uint32_t n = RNG->DR;
            if (n)
                return n;
        }
    }
    return 0;
}
static void ResetPartial(void)
{
    partial_count = 0;
}
static void ReceiveFragment(CANInstance *ins)
{
    uint32_t now = HAL_GetTick();
    uint8_t n = ins->rx_len;
    if (!bus_ready || !n || n > 8)
    {
        board_link_statistics.frame_errors++;
        return;
    }
    board_link_statistics.rx_frames++;
    if (partial_count && now - fragment_at >= BP_FRAGMENT_TIMEOUT_MS)
    {
        ResetPartial();
        board_link_statistics.half_timeouts++;
    }
    if (!partial_count && (n < 2 || ins->rx_buff[0] != 0x73 || ins->rx_buff[1] != expected))
        return;
    if ((unsigned)partial_count + n > (unsigned)expected + 4u)
    {
        ResetPartial();
        board_link_statistics.frame_errors++;
        return;
    }
    memcpy(partial + partial_count, ins->rx_buff, n);
    partial_count += n;
    fragment_at = now;
    if (partial_count == expected + 4u)
    {
        if (partial[expected + 3] != 0x65 || BPCRC8(partial + 2, expected) != partial[expected + 2])
            board_link_statistics.crc_errors++;
        else
        {
            memcpy(published, partial + 2, expected);
            published_at = now;
            published_pending = 1;
            board_link_statistics.rx_packets++;
        }
        ResetPartial();
    }
}
void BoardLinkInit(BoardRole role)
{
    board_role = role;
    expected = role == BOARD_LOWER ? BP_UPPER_SIZE : BP_LOWER_SIZE;
    local_boot = BootNonce();
    if (!local_boot)
    {
        board_link_statistics.boot_failures++;
        return;
    }
    CAN_Init_Config_s cfg = {.can_handle = &hcan2,
                             .tx_id = role == BOARD_LOWER ? 0x311u : 0x312u,
                             .rx_id = role == BOARD_LOWER ? 0x312u : 0x311u,
                             .can_module_callback = ReceiveFragment};
    link_can = CANRegister(&cfg);
    bus_ready = link_can != 0;
    sent_at = HAL_GetTick() - BP_PERIOD_MS;
}
uint32_t BoardLinkBoot(void)
{
    return local_boot;
}
void BoardLinkPoll(void)
{
    uint8_t bytes[60], pending;
    uint32_t arrival;
    taskENTER_CRITICAL();
    pending = published_pending;
    arrival = published_at;
    if (pending)
    {
        memcpy(bytes, published, expected);
        published_pending = 0;
    }
    taskEXIT_CRITICAL();
    if (!pending || !bus_ready)
        return;
    uint32_t boot;
    uint16_t seq;
    BPLower l;
    BPUpper u;
    if (board_role == BOARD_UPPER)
    {
        if (!BPDecodeLower(&l, bytes, expected))
        {
            board_link_statistics.frame_errors++;
            return;
        }
        boot = l.boot;
        seq = l.seq;
    }
    else
    {
        if (!BPDecodeUpper(&u, bytes, expected) || u.echo_lower_boot != local_boot)
        {
            board_link_statistics.frame_errors++;
            return;
        }
        boot = u.boot;
        seq = u.seq;
    }
    /* 重复序号绝不刷新最后接收时间。会话变化交给业务授权状态机强制重新握手。 */
    if (accepted && boot == accepted_boot && !BPSequenceNew(seq, accepted_seq))
    {
        board_link_statistics.duplicate_packets++;
        return;
    }
    if (board_role == BOARD_UPPER)
        lower = l;
    else
        upper = u;
    accepted_boot = boot;
    accepted_seq = seq;
    accepted_at = arrival;
    accepted = 1;
}
static int Fresh(uint32_t *age)
{
    uint32_t dt = HAL_GetTick() - accepted_at;
    if (age)
        *age = dt;
    return accepted && bus_ready && dt < BP_LINK_TIMEOUT_MS && !(hcan2.Instance->ESR & CAN_ESR_BOFF);
}
int BoardLinkLower(BPLower *out, uint32_t *age)
{
    if (!Fresh(age))
        return 0;
    *out = lower;
    return 1;
}
int BoardLinkUpper(BPUpper *out, uint32_t *age)
{
    if (!Fresh(age))
        return 0;
    *out = upper;
    return 1;
}
static void Send(const uint8_t *payload, uint8_t length)
{
    uint8_t frame[64];
    float start;
    if (!link_can || !bus_ready || !local_boot)
        return;
    frame[0] = 0x73;
    frame[1] = length;
    memcpy(frame + 2, payload, length);
    frame[length + 2] = BPCRC8(payload, length);
    frame[length + 3] = 0x65;
    start = DWT_GetTimeline_ms();
    /* 总等待预算1ms，而非每片等待1ms。失败后丢弃本次快照，不建立积压队列。
     * CANTransmit只保证邮箱入队；应用执行结果要看对端echo和状态。 */
    for (unsigned offset = 0; offset < (unsigned)length + 4u; offset += 8)
    {
        uint8_t count = (uint8_t)((unsigned)length + 4u - offset);
        if (count > 8)
            count = 8;
        float budget = 1.0f - (DWT_GetTimeline_ms() - start);
        if (budget <= 0 || !bus_ready)
        {
            board_link_statistics.tx_failures++;
            return;
        }
        CANSetDLC(link_can, count);
        memcpy(link_can->tx_buff, frame + offset, count);
        if (!CANTransmit(link_can, budget))
        {
            board_link_statistics.tx_failures++;
            return;
        }
    }
    board_link_statistics.tx_packets++;
}
void BoardLinkSendLower(BPLower *s)
{
    uint8_t payload[BP_LOWER_SIZE];
    uint32_t now = HAL_GetTick();
    if (now - sent_at < BP_PERIOD_MS)
        return;
    sent_at = now;
    s->seq = ++send_seq;
    s->boot = local_boot;
    BPEncodeLower(payload, s);
    Send(payload, sizeof(payload));
}
void BoardLinkSendUpper(BPUpper *s)
{
    uint8_t payload[BP_UPPER_SIZE];
    uint32_t now = HAL_GetTick();
    if (now - sent_at < BP_PERIOD_MS)
        return;
    sent_at = now;
    s->seq = ++send_seq;
    s->boot = local_boot;
    BPEncodeUpper(payload, s);
    Send(payload, sizeof(payload));
}
void BoardLinkService(void)
{
    if (!link_can)
        return;
    uint32_t now = HAL_GetTick();
    if (bus_ready && (hcan2.Instance->ESR & CAN_ESR_BOFF))
    {
        /* ISR/任务共享发布状态只在短临界区清理，Stop/Start留在临界区外。
         * 整条CAN2失效时也会影响超级电容，因此统一丢弃该总线待发邮箱。 */
        taskENTER_CRITICAL();
        bus_ready = 0;
        accepted = 0;
        published_pending = 0;
        ResetPartial();
        taskEXIT_CRITICAL();
        board_link_statistics.bus_offs++;
        retry_at = now;
        HAL_CAN_AbortTxRequest(&hcan2, CAN_TX_MAILBOX0 | CAN_TX_MAILBOX1 | CAN_TX_MAILBOX2);
    }
    if (!bus_ready && now - retry_at >= 100u)
    {
        retry_at = now;
        /* 上一次Start失败可能已把HAL状态留在READY/ERROR；不能把Stop成功作为
         * 每次重试Start的前提，否则第二次恢复会永久短路。Init不DeInit外设，不清过滤器。 */
        (void)HAL_CAN_Stop(&hcan2);
        if (HAL_CAN_Start(&hcan2) != HAL_OK)
        {
            (void)HAL_CAN_Init(&hcan2);
            return;
        }
        if (!(hcan2.Instance->ESR & CAN_ESR_BOFF))
        {
            HAL_CAN_ActivateNotification(&hcan2, CAN_IT_RX_FIFO0_MSG_PENDING | CAN_IT_RX_FIFO1_MSG_PENDING);
            bus_ready = 1;
            board_link_statistics.recoveries++;
        }
    }
}
#endif
