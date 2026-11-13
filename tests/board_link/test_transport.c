#include "board_link.h"
#include "bsp_can.h"
#include "rng.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>
static CAN_Type regs;
CAN_HandleTypeDef hcan2 = {&regs};
RNG_Type test_rng = {RNG_SR_DRDY, 42};
struct RNG_Handle hrng = {&test_rng};
static CANInstance ins;
static uint32_t tick;
static uint8_t dlc, wire[128];
static unsigned tx_count, wire_count, fail_at;
static int recovery_fail;
CANBusDiagnostics can_bus_diagnostics[2];
static int test_bus_ready=1;
int CANBusReady(CAN_HandleTypeDef *p){(void)p;return test_bus_ready;}
void CANServiceTask(void){
    static uint32_t retry;
    if(test_bus_ready && (regs.ESR&CAN_ESR_BOFF)){
        test_bus_ready=0;retry=tick;can_bus_diagnostics[1].generation++;
    }
    if(!test_bus_ready && tick-retry>=100u){retry=tick;if(!recovery_fail){test_bus_ready=1;regs.ESR=0;}}
}
uint64_t DWT_GetTimeline_us(void){return (uint64_t)tick*1000u;}
static CAN_Init_Config_s registered;
CANInstance *CANRegister(CAN_Init_Config_s *cfg)
{
    registered = *cfg;
    ins.can_module_callback = cfg->can_module_callback;
    return &ins;
}
void CANSetDLC(CANInstance *p, uint8_t n)
{
    (void)p;
    dlc = n;
}
uint8_t CANTransmit(CANInstance *p, float budget)
{
    /* 来源8ce5853旧上界：budget <= 1；现整包预算改为2ms，时序回归另见test_transport_timing.py。 */
    assert(budget > 0 && budget <= 2);
    tx_count++;
    if (tx_count == fail_at)
        return 0;
    memcpy(wire + wire_count, p->tx_buff, dlc);
    wire_count += dlc;
    return 1;
}
uint32_t HAL_GetTick(void)
{
    return tick;
}
float DWT_GetTimeline_ms(void)
{
    return (float)tick;
}
int HAL_CAN_AbortTxRequest(CAN_HandleTypeDef *p, uint32_t mask)
{
    (void)p;
    assert(mask == 7);
    return HAL_OK;
}
int HAL_CAN_Stop(CAN_HandleTypeDef *p)
{
    (void)p;
    return HAL_OK;
}
int HAL_CAN_Start(CAN_HandleTypeDef *p)
{
    if (recovery_fail)
        return 1;
    p->Instance->ESR = 0;
    return HAL_OK;
}
int HAL_CAN_Init(CAN_HandleTypeDef *p)
{
    (void)p;
    return HAL_OK;
}
int HAL_CAN_ActivateNotification(CAN_HandleTypeDef *p, uint32_t m)
{
    (void)p;
    (void)m;
    return HAL_OK;
}
static void fragment(const uint8_t *data, unsigned length)
{
    assert(length <= 8);
    memcpy(ins.rx_buff, data, length);
    ins.rx_len = (uint8_t)length;
    ins.can_module_callback(&ins);
}
static void packet(uint8_t *frame, unsigned n)
{
    for (unsigned i = 0; i < n; i += 8)
        fragment(frame + i, n - i > 8 ? 8 : n - i);
}
static void envelope(uint8_t *frame, const uint8_t *payload, unsigned n)
{
    frame[0] = 0x73;
    frame[1] = (uint8_t)n;
    memcpy(frame + 2, payload, n);
    frame[n + 2] = BPCRC8(payload, n);
    frame[n + 3] = 0x65;
}
int main(int argc, char **argv)
{
    if (argc > 2)
    {
        test_rng.SR = 0;
        BoardLinkInit(BOARD_UPPER);
        assert(BoardLinkBoot() == 0 && board_link_statistics.boot_failures == 1);
        puts("PASS: boot RNG unavailable keeps link unregistered and disabled");
        return 0;
    }
    (void)argv;
    uint8_t payload[60], frame[64];
    uint32_t age;
    if (argc > 1)
    {
        BPUpper u = {0}, read = {0};
        BoardLinkInit(BOARD_LOWER);
        assert(registered.tx_id == 0x311 && registered.rx_id == 0x312);
        u.boot = 7;
        u.seq = 1;
        u.echo_lower_boot = 41;
        BPEncodeUpper(payload, &u);
        envelope(frame, payload, 40);
        packet(frame, 44);
        BoardLinkPoll();
        assert(!BoardLinkUpper(&read, &age));
        u.echo_lower_boot = 42;
        u.seq = 2;
        BPEncodeUpper(payload, &u);
        envelope(frame, payload, 40);
        packet(frame, 44);
        BoardLinkPoll();
        assert(BoardLinkUpper(&read, &age));
        puts("PASS: lower CAN2 registration and session echo validation");
        return 0;
    }
    BPLower l = {0}, read = {0};
    BoardLinkInit(BOARD_UPPER);
    assert(registered.tx_id == 0x312 && registered.rx_id == 0x311);
    assert(BoardLinkBoot() == 42 && !BoardLinkLower(&read, &age));
    l.boot = 11;
    l.barrel = 1;
    l.seq = 1;
    l.switch_left = 2;
    l.switch_right = 1;
    l.mode = 1;
    BPEncodeLower(payload, &l);
    envelope(frame, payload, 60);
    tick = 100;
    packet(frame, 64);
    BoardLinkPoll();
    assert(BoardLinkLower(&read, &age) && read.seq == 1 && age == 0);
    tick = 110;
    packet(frame, 64);
    BoardLinkPoll();
    assert(BoardLinkLower(&read, &age) && age == 10 && board_link_statistics.duplicate_packets == 1);
    frame[62] ^= 1;
    packet(frame, 64);
    BoardLinkPoll();
    assert(board_link_statistics.crc_errors == 1);
    frame[62] ^= 1;
    l.seq = 2;
    BPEncodeLower(payload, &l);
    envelope(frame, payload, 60);
    fragment(frame, 8);
    tick += 21;
    fragment(frame + 8, 8);
    assert(board_link_statistics.half_timeouts == 1);
    tick = 151;
    BoardLinkPoll();
    assert(!BoardLinkLower(&read, &age));
    /* 在无半包状态重发完整新包恢复；旧快照不能延长在线时间。 */
    tick = 160;
    packet(frame, 64);
    BoardLinkPoll();
    assert(BoardLinkLower(&read, &age) && read.seq == 2);
    regs.ESR = CAN_ESR_BOFF;
    tick = 200;
    BoardLinkService();
    assert(!BoardLinkLower(&read, &age) && board_link_statistics.bus_offs == 1);
    recovery_fail = 1;
    tick = 300;
    BoardLinkService();
    assert(!board_link_statistics.recoveries);
    recovery_fail = 0;
    tick = 400;
    BoardLinkService();
    assert(board_link_statistics.recoveries == 1 && !BoardLinkLower(&read, &age));
    tick = 401;
    l.seq = 3;
    BPEncodeLower(payload, &l);
    envelope(frame, payload, 60);
    packet(frame, 64);
    BoardLinkPoll();
    assert(BoardLinkLower(&read, &age));
    BPUpper u = {0};
    u.echo_lower_boot = 11;
    tick = 500;
    l.seq=4;BPEncodeLower(payload,&l);envelope(frame,payload,60);packet(frame,64);BoardLinkPoll();
    BoardLinkSendUpper(&u);
    assert(tx_count == 6 && wire_count == 44 && wire[1] == 40);
    BPUpper result;
    assert(BPDecodeUpper(&result, wire + 2, 40) && result.boot == 42 && result.seq == 1);
    assert(wire[42] == BPCRC8(wire + 2, 40) && wire[43] == 0x65);
    tick = 501;
    BoardLinkSendUpper(&u);
    assert(tx_count == 6); /* 100Hz限频。 */
    tick = 510;
    fail_at = tx_count + 2;
    BoardLinkSendUpper(&u);
    assert(board_link_statistics.tx_failures == 1 && tx_count == 8);
    puts("PASS: production CAN2 fragmentation, CRC, duplicates, timeout, bus-off retry, latest snapshot and "
         "bounded TX");
}

/* 稳定性改造前完整实现，来源e563b96。停用原因：用上方经过边界检查的实现替换；仅供对照。 */
#if 0 /* NSE_STABILITY_LEGACY_E563B96 */
#include "board_link.h"
#include "bsp_can.h"
#include "rng.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>
static CAN_Type regs;
CAN_HandleTypeDef hcan2 = {&regs};
RNG_Type test_rng = {RNG_SR_DRDY, 42};
struct RNG_Handle hrng = {&test_rng};
static CANInstance ins;
static uint32_t tick;
static uint8_t dlc, wire[128];
static unsigned tx_count, wire_count, fail_at;
static int recovery_fail;
static CAN_Init_Config_s registered;
CANInstance *CANRegister(CAN_Init_Config_s *cfg)
{
    registered = *cfg;
    ins.can_module_callback = cfg->can_module_callback;
    return &ins;
}
void CANSetDLC(CANInstance *p, uint8_t n)
{
    (void)p;
    dlc = n;
}
uint8_t CANTransmit(CANInstance *p, float budget)
{
    assert(budget > 0 && budget <= 1);
    tx_count++;
    if (tx_count == fail_at)
        return 0;
    memcpy(wire + wire_count, p->tx_buff, dlc);
    wire_count += dlc;
    return 1;
}
uint32_t HAL_GetTick(void)
{
    return tick;
}
float DWT_GetTimeline_ms(void)
{
    return (float)tick;
}
int HAL_CAN_AbortTxRequest(CAN_HandleTypeDef *p, uint32_t mask)
{
    (void)p;
    assert(mask == 7);
    return HAL_OK;
}
int HAL_CAN_Stop(CAN_HandleTypeDef *p)
{
    (void)p;
    return HAL_OK;
}
int HAL_CAN_Start(CAN_HandleTypeDef *p)
{
    if (recovery_fail)
        return 1;
    p->Instance->ESR = 0;
    return HAL_OK;
}
int HAL_CAN_Init(CAN_HandleTypeDef *p)
{
    (void)p;
    return HAL_OK;
}
int HAL_CAN_ActivateNotification(CAN_HandleTypeDef *p, uint32_t m)
{
    (void)p;
    (void)m;
    return HAL_OK;
}
static void fragment(const uint8_t *data, unsigned length)
{
    assert(length <= 8);
    memcpy(ins.rx_buff, data, length);
    ins.rx_len = (uint8_t)length;
    ins.can_module_callback(&ins);
}
static void packet(uint8_t *frame, unsigned n)
{
    for (unsigned i = 0; i < n; i += 8)
        fragment(frame + i, n - i > 8 ? 8 : n - i);
}
static void envelope(uint8_t *frame, const uint8_t *payload, unsigned n)
{
    frame[0] = 0x73;
    frame[1] = (uint8_t)n;
    memcpy(frame + 2, payload, n);
    frame[n + 2] = BPCRC8(payload, n);
    frame[n + 3] = 0x65;
}
int main(int argc, char **argv)
{
    if (argc > 2)
    {
        test_rng.SR = 0;
        BoardLinkInit(BOARD_UPPER);
        assert(BoardLinkBoot() == 0 && board_link_statistics.boot_failures == 1);
        puts("PASS: boot RNG unavailable keeps link unregistered and disabled");
        return 0;
    }
    (void)argv;
    uint8_t payload[60], frame[64];
    uint32_t age;
    if (argc > 1)
    {
        BPUpper u = {0}, read = {0};
        BoardLinkInit(BOARD_LOWER);
        assert(registered.tx_id == 0x311 && registered.rx_id == 0x312);
        u.boot = 7;
        u.seq = 1;
        u.echo_lower_boot = 41;
        BPEncodeUpper(payload, &u);
        envelope(frame, payload, 40);
        packet(frame, 44);
        BoardLinkPoll();
        assert(!BoardLinkUpper(&read, &age));
        u.echo_lower_boot = 42;
        u.seq = 2;
        BPEncodeUpper(payload, &u);
        envelope(frame, payload, 40);
        packet(frame, 44);
        BoardLinkPoll();
        assert(BoardLinkUpper(&read, &age));
        puts("PASS: lower CAN2 registration and session echo validation");
        return 0;
    }
    BPLower l = {0}, read = {0};
    BoardLinkInit(BOARD_UPPER);
    assert(registered.tx_id == 0x312 && registered.rx_id == 0x311);
    assert(BoardLinkBoot() == 42 && !BoardLinkLower(&read, &age));
    l.boot = 11;
    l.barrel = 1;
    l.seq = 1;
    l.switch_left = 2;
    l.switch_right = 1;
    l.mode = 1;
    BPEncodeLower(payload, &l);
    envelope(frame, payload, 60);
    tick = 100;
    packet(frame, 64);
    BoardLinkPoll();
    assert(BoardLinkLower(&read, &age) && read.seq == 1 && age == 0);
    tick = 110;
    packet(frame, 64);
    BoardLinkPoll();
    assert(BoardLinkLower(&read, &age) && age == 10 && board_link_statistics.duplicate_packets == 1);
    frame[62] ^= 1;
    packet(frame, 64);
    BoardLinkPoll();
    assert(board_link_statistics.crc_errors == 1);
    frame[62] ^= 1;
    l.seq = 2;
    BPEncodeLower(payload, &l);
    envelope(frame, payload, 60);
    fragment(frame, 8);
    tick += 21;
    fragment(frame + 8, 8);
    assert(board_link_statistics.half_timeouts == 1);
    tick = 151;
    BoardLinkPoll();
    assert(!BoardLinkLower(&read, &age));
    /* 在无半包状态重发完整新包恢复；旧快照不能延长在线时间。 */
    tick = 160;
    packet(frame, 64);
    BoardLinkPoll();
    assert(BoardLinkLower(&read, &age) && read.seq == 2);
    regs.ESR = CAN_ESR_BOFF;
    tick = 200;
    BoardLinkService();
    assert(!BoardLinkLower(&read, &age) && board_link_statistics.bus_offs == 1);
    recovery_fail = 1;
    tick = 300;
    BoardLinkService();
    assert(!board_link_statistics.recoveries);
    recovery_fail = 0;
    tick = 400;
    BoardLinkService();
    assert(board_link_statistics.recoveries == 1 && !BoardLinkLower(&read, &age));
    tick = 401;
    l.seq = 3;
    BPEncodeLower(payload, &l);
    envelope(frame, payload, 60);
    packet(frame, 64);
    BoardLinkPoll();
    assert(BoardLinkLower(&read, &age));
    BPUpper u = {0};
    u.echo_lower_boot = 11;
    tick = 500;
    BoardLinkSendUpper(&u);
    assert(tx_count == 6 && wire_count == 44 && wire[1] == 40);
    BPUpper result;
    assert(BPDecodeUpper(&result, wire + 2, 40) && result.boot == 42 && result.seq == 1);
    assert(wire[42] == BPCRC8(wire + 2, 40) && wire[43] == 0x65);
    tick = 501;
    BoardLinkSendUpper(&u);
    assert(tx_count == 6); /* 100Hz限频。 */
    tick = 510;
    fail_at = tx_count + 2;
    BoardLinkSendUpper(&u);
    assert(board_link_statistics.tx_failures == 1 && tx_count == 8);
    puts("PASS: production CAN2 fragmentation, CRC, duplicates, timeout, bus-off retry, latest snapshot and "
         "bounded TX");
}
#endif
