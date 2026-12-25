#include "board_protocol.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>
static void TestLocalArm(void)
{
    BPLocalArm a = {0};
    /* 未接上板也能授权；启动时拨杆未回中不得使能。 */
    BPLocalArmStep(&a, 1, 0, 0, 0);
    BPLocalArmStep(&a, 1, 0, 0, 500);
    assert(!a.enabled);
    BPLocalArmStep(&a, 1, 0, 1, 501);
    BPLocalArmStep(&a, 1, 0, 1, 700);
    assert(!a.enabled);
    BPLocalArmStep(&a, 1, 0, 1, 701);
    assert(a.enabled);
    BPLocalArmStep(&a, 1, 0, 0, 702);
    assert(a.enabled); /* 运行打杆不能重新要求回中。 */
    BPLocalArmStep(&a, 0, 0, 0, 703);
    assert(!a.enabled && a.require_stop && !a.stop_seen);
    BPLocalArmStep(&a, 1, 0, 1, 1000);
    BPLocalArmStep(&a, 1, 0, 1, 2000);
    assert(!a.enabled); /* 本地故障恢复后不能自动续跑。 */
    BPLocalArmStep(&a, 1, 1, 1, 2001);
    assert(a.stop_seen && !a.enabled);
    BPLocalArmStep(&a, 1, 0, 1, 2002);
    BPLocalArmStep(&a, 1, 0, 0, 2201);
    BPLocalArmStep(&a, 1, 0, 1, 2202);
    BPLocalArmStep(&a, 1, 0, 1, 2401);
    assert(!a.enabled); /* 中途打杆必须重新累计连续200ms。 */
    BPLocalArmStep(&a, 1, 0, 1, 2402);
    assert(a.enabled && !a.require_stop && !a.stop_seen);
    BPLocalArmStep(&a, 1, 1, 0, 2403);
    assert(!a.enabled);
    /* 回中计时跨HAL tick回绕仍须完整200ms。 */
    BPLocalArmStep(&a, 1, 0, 1, UINT32_MAX - 99u);
    BPLocalArmStep(&a, 1, 0, 1, 99u);
    assert(!a.enabled);
    BPLocalArmStep(&a, 1, 0, 1, 100u);
    assert(a.enabled);
}
int main(void)
{
    TestLocalArm();
    uint8_t bytes[60];
    BPLower l = {0}, decoded = {0};
    BPUpper u = {0}, ud = {0};
    l.boot = 0x12345678;
    l.barrel = 1;
    l.mode = BP_MODE_MANUAL;
    l.flags = BP_RC_VALID;
    l.seq = 0xffff;
    l.remote_seq = 123;
    l.channel[0] = -660;
    l.channel[1] = 660;
    l.channel[4] = -500;
    l.switch_left = 2;
    l.switch_right = 1;
    l.heat = 251;
    l.heat_limit = 400;
    l.heat_seq = 65535;
    l.large_yaw_cdeg = -17999;
    l.base_wz_mdeg_s = -400000;
    l.arm_epoch = 4;
    l.output_flags = 7;
    l.reset_id = 0x78563412u;
    l.reset_phase = RZ_SAMPLE;
    BPEncodeLower(bytes, &l);
    assert(bytes[0] == BP_VERSION && bytes[2] == 255 && bytes[3] == 255 && bytes[4] == 0x78 && bytes[7] == 0x12);
    assert(bytes[12] == 0x6c && bytes[13] == 0xfd); /* -660 的固定黄金小端字节，防止双方同错仍能往返通过。 */
    assert(bytes[24] == 0x12 && bytes[27] == 0x78 && bytes[28] == RZ_SAMPLE);
    assert(BPDecodeLower(&decoded, bytes, 60));
    assert(decoded.channel[0] == -660 && decoded.channel[1] == 660);
    assert(decoded.reset_id == l.reset_id && decoded.reset_phase == RZ_SAMPLE);
    assert(decoded.base_wz_mdeg_s == -400000 && decoded.heat == 251 && decoded.heat_seq == 65535);
    assert(!BPDecodeLower(&decoded, bytes, 59));
    bytes[31] = 2;
    assert(!BPDecodeLower(&decoded, bytes, 60));
    bytes[31] = 1;
    bytes[28] = RZ_DONE + 1;
    assert(!BPDecodeLower(&decoded, bytes, 60));
    bytes[28] = RZ_SAMPLE;
    bytes[0] = 1;
    assert(!BPDecodeLower(&decoded, bytes, 60));
    u.boot = 2;
    u.echo_lower_boot = l.boot;
    u.seq = 65535;
    u.pitch_cdeg = -3000;
    u.loader_cycles = 70000;
    u.reset_id = 0x12345678u;
    u.reset_phase = RZ_STILL;
    BPEncodeUpper(bytes, &u);
    assert(BPDecodeUpper(&ud, bytes, 40));
    assert(ud.pitch_cdeg == -3000 && ud.loader_cycles == 70000);
    assert(ud.reset_id == u.reset_id && ud.reset_phase == RZ_STILL);
    u.status = BP_U_STATUS_MASK;
    BPEncodeUpper(bytes, &u);
    assert(BPDecodeUpper(&ud, bytes, 40));
    assert(ud.status == BP_U_STATUS_MASK && (ud.status & BP_U_VISION_TARGET) == BP_U_VISION_TARGET);
    bytes[1] = 0x80u;
    assert(!BPDecodeUpper(&ud, bytes, 40));
    bytes[1] = u.status;
    bytes[36] = 1;
    assert(!BPDecodeUpper(&ud, bytes, 40));
    assert(BPCRC8((const uint8_t *)"123456789", 9) == 0xa2);
    assert(BPSequenceNew(0, 65535) && !BPSequenceNew(4, 4) && !BPSequenceNew(3, 4));
    l.remote_age = 99;
    assert(BPRemoteUsable(&l, 0) && !BPRemoteUsable(&l, 1));
    l.remote_age = 0;
    assert(!BPRemoteUsable(&l, 50));

    /* 使用生产握手状态机注入首次启动、重启、晚反馈和故障恢复，不在测试里重写状态机。 */
    BPLowerArm a = {0};
    BPUpperArm b = {0};
    u.boot = 22;
    u.status = BP_U_SAFE_SEEN;
    l.boot = 11;
    l.arm_epoch = 0;
    memset(l.channel, 0, sizeof(l.channel));
    l.flags = BP_RC_VALID;
    assert(!BPUpperArmStep(&b, &l, 1, 0, 1) && b.safe_seen);
    BPLowerArmStep(&a, &u, 1, 1, 0, 1, 0);
    BPLowerArmStep(&a, &u, 1, 1, 0, 1, 201);
    assert(a.phase == 1);
    l.flags |= BP_ENABLE;
    l.arm_epoch = a.epoch;
    assert(BPUpperArmStep(&b, &l, 1, 0, 1));
    u.status |= BP_U_ENABLED;
    u.ack_arm_epoch = b.epoch;
    BPLowerArmStep(&a, &u, 1, 1, 0, 1, 202);
    assert(a.phase == 2);
    BPLowerArmStep(&a, &u, 0, 1, 0, 1, 300);
    assert(!a.phase && a.require_stop);
    assert(!BPUpperArmStep(&b, &l, 0, 0, 1));
    assert(!BPUpperArmStep(&b, &l, 1, 0, 1)); /* 旧ENABLE包不能直接使能。 */
    l.flags = BP_RC_VALID;
    BPUpperArmStep(&b, &l, 1, 0, 1);
    u.status = BP_U_SAFE_SEEN;
    BPLowerArmStep(&a, &u, 1, 1, 0, 1, 1000);
    BPLowerArmStep(&a, &u, 1, 1, 0, 1, 1500);
    assert(a.phase == 0);
    BPLowerArmStep(&a, &u, 1, 1, 1, 1, 1501);
    BPLowerArmStep(&a, &u, 1, 1, 0, 1, 1502);
    BPLowerArmStep(&a, &u, 1, 1, 0, 1, 1703);
    assert(a.phase == 1 && a.epoch == 2);
    u.status = 0;
    BPLowerArmStep(&a, &u, 1, 1, 0, 1, 1704);
    assert(a.phase == 0); /* 电机晚反馈可回SAFE重试。 */
    l.flags = BP_RC_VALID | BP_ENABLE;
    l.arm_epoch = 2;
    l.boot = 99;
    assert(!BPUpperArmStep(&b, &l, 1, 0, 1) && !b.safe_seen); /* 下板新boot先要求禁用快照。 */
    l.flags = BP_RC_VALID;
    BPUpperArmStep(&b, &l, 1, 0, 1);
    l.flags |= BP_ENABLE;
    assert(BPUpperArmStep(&b, &l, 1, 0, 1));
    assert(!BPUpperArmStep(&b, &l, 1, 100, 1));

    BPThermal t = {0};
    l.boot = 99;
    l.ref_valid = BP_REF_STATE | BP_REF_HEAT;
    l.heat = 10;
    l.heat_limit = 35;
    l.cooling = 0;
    l.heat_seq = 1;
    BPThermalUpdate(&t, &l, 0);
    assert(BPThermalReserve(&t, &l, 10, 1));
    BPThermalUpdate(&t, &l, 10);
    assert(t.estimated == 20); /* 相同裁判样本重发不得抹掉预留。 */
    assert(BPThermalReserve(&t, &l, 10, 1));
    assert(!BPThermalReserve(&t, &l, 10, 1));
    l.heat_seq = 2;
    l.heat = 11;
    BPThermalUpdate(&t, &l, 20);
    assert(t.estimated == 30);
    l.ref_valid = BP_REF_STATE;
    assert(!BPThermalReserve(&t, &l, 10, 1));
    puts("PASS: wire golden bytes, validation, sequence wrap, source age, handshake/restart, late feedback, "
         "thermal reservation");
}
