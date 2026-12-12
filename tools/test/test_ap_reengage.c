// Host tests for stock Autosteer re-engage: the state machine, and one pass
// through the CAN tick (freshness + 0x229 checksum).

#include "ap_reengage.h"
#include "automation.h"
#include "dbc.h"
#include "vehicle_control.h"

#include <stdio.h>
#include <string.h>

int64_t g_fake_time_us;

static can_frame_t s_last;
static int s_sent;

esp_err_t can_manager_send(uint8_t bus, const can_frame_t *frame)
{
    (void)bus;
    s_last = *frame;
    s_sent++;
    return ESP_OK;
}

extern automation_t ap_reengage_automation;

static int g_fail;
#define CHECK(cond, ...) do { \
    if (!(cond)) { printf("FAIL: " __VA_ARGS__); printf("\n"); g_fail++; } \
} while (0)

static ap_reengage_in_t car(int ap, int stalk)
{
    ap_reengage_in_t in;
    memset(&in, 0, sizeof in);
    in.ap = ap;
    in.acc = 4;
    in.gear = 4;
    in.stalk = stalk;
    in.lss = 2;
    in.speed_kph = 50;
    in.stalk_tx_ok = true;
    in.brake = 1;        // ESP_driverBrakeApply NOT_APPLIED. 0 and 2 are unsafe.
    in.eac = 2;          // EAC_ACTIVE. 0 is INHIBITED.
    in.esp_stab = 1;     // ON, not engaged
    in.buckle = 2;       // buckled
    in.door = 2;         // CLOSED
    in.steer_valid = 1;  // rate 0 is already settled
    return in;
}

static int go(ap_reengage_sm_t *sm, int64_t t, ap_reengage_in_t in)
{
    return ap_reengage_sm_step(sm, t, &in);
}

static int64_t arm_at(ap_reengage_sm_t *sm, int mode, int stalk)
{
    ap_reengage_in_t in;
    int64_t t = 1000000;
    ap_reengage_sm_init(sm);
    sm->mode = mode;
    in = car(3, stalk);
    go(sm, t, in);
    in.ap = 2;
    t += 20000;
    CHECK(go(sm, t, in) == 0 && sm->st == AP_ST_ARMED, "arm on full detent %d", stalk);
    return t;
}

static bool listed(const dbc_hw_filter_set_t *fs, uint16_t id)
{
    for (uint8_t i = 0; i < fs->count; i++) if (fs->ids[i] == id) return true;
    return false;
}

static void test_buses(void)
{
    bool saw_39b = false;
    dbc_msg_t control = dbc_msg("DAS_control");
    dbc_msg_t right = dbc_msg("SCCM_rightStalk");
    CHECK(dbc_msg("DAS_status") >= 0 && g_dbc_messages[dbc_msg("DAS_status")].default_bus == 0,
          "chassis 0x399 is the decoded DAS_status");
    CHECK(listed(&g_dbc_hw_filters[0], 0x399),
          "chassis 0x399 is listed");
    CHECK(!listed(&g_dbc_hw_filters[1], 0x399),
          "bus 1 0x399 is not listed as DAS_status");
    CHECK(dbc_msg("EPAS3S_sysStatus") >= 0 &&
          g_dbc_messages[dbc_msg("EPAS3S_sysStatus")].default_bus == 0 &&
          g_dbc_messages[dbc_msg("EPAS3S_sysStatus")].id == 0x370,
          "EPAS is 0x370 on bus 0");
    CHECK(listed(&g_dbc_hw_filters[0], 0x370) &&
          !listed(&g_dbc_hw_filters[1], 0x370) && !listed(&g_dbc_hw_filters[0], 0x372) &&
          !listed(&g_dbc_hw_filters[1], 0x372),
          "bus 1 0x372 and bus 1 0x370 are not EPAS");
    CHECK(listed(&g_dbc_hw_filters[0], 0x129) &&
          g_dbc_messages[dbc_msg("SCCM_steeringAngleSensor")].default_bus == 0,
          "steering angle stays on bus 0 and is decoded");
    CHECK(listed(&g_dbc_hw_filters[0], 0x145),
          "ESP_status is decoded on bus 0");
    CHECK(listed(&g_dbc_hw_filters[1], 0x3F1) &&
          g_dbc_messages[dbc_msg("VCFRONT_lighting")].default_bus == 1,
          "hazard lighting is decoded on bus 1");
    CHECK(listed(&g_dbc_hw_filters[1], 0x102) &&
          g_dbc_messages[dbc_msg("VCLEFT_doorStatus")].default_bus == 1,
          "driver door stays on bus 1 and is decoded");
    CHECK(control >= 0 && g_dbc_messages[control].default_bus == 0 && g_dbc_messages[control].id == 0x2B9,
          "0x2B9 DAS_control is bus 0");
    CHECK(g_dbc_messages[control].period_ms == 40, "0x2B9 keeps the DBC 40 ms period");
    CHECK(listed(&g_dbc_hw_filters[0], 0x2B9),
          "0x2B9 is decoded on bus 0");
    CHECK(right >= 0 && g_dbc_messages[right].default_bus == 1 && g_dbc_messages[right].period_ms == 100,
          "0x229 is injected on bus 1 at 100 ms");
    CHECK(listed(&g_dbc_hw_filters[1], 0x229),
          "0x229 is decoded on bus 1");
    for (int i = 0; i < DBC_MESSAGE_COUNT; i++) {
        if (g_dbc_messages[i].id == 0x39B) saw_39b = g_dbc_messages[i].default_bus == 1;
    }
    CHECK(saw_39b && dbc_msg("DAS_status_39B") >= 0, "0x39B is the bus 1 DAS status");
    CHECK(listed(&g_dbc_hw_filters[1], 0x39B),
          "0x39B is decoded on bus 1");
}

static void test_drop_and_half(void)
{
    ap_reengage_sm_t sm;
    ap_reengage_in_t in;
    int64_t t = arm_at(&sm, 2, 4);
    CHECK(sm.turn == 4, "right turn latched");

    ap_reengage_sm_init(&sm);
    sm.mode = 2;
    t = 0;
    in = car(5, 8);
    go(&sm, t, in);
    in.ap = 1;
    go(&sm, t + 10000, in);
    in.ap = 2;
    go(&sm, t + 30000, in);
    CHECK(sm.st == AP_ST_ARMED && sm.turn == 8, "30 ms UNAVAILABLE glitch still arms, left");

    ap_reengage_sm_init(&sm);
    sm.mode = 2;
    in = car(4, 4);
    go(&sm, 0, in);
    in.ap = 2;
    go(&sm, 20000, in);
    CHECK(sm.st == AP_ST_ARMED, "ACTIVE_RESTRICTED drop arms");

    ap_reengage_sm_init(&sm);
    sm.mode = 2;
    in = car(6, 8);
    go(&sm, 0, in);
    in.ap = 2;
    go(&sm, 20000, in);
    CHECK(sm.st == AP_ST_ARMED && sm.turn == 8, "ACTIVE_FSD drop arms");

    ap_reengage_sm_init(&sm);
    sm.mode = 2;
    in = car(3, 2);
    go(&sm, 0, in);
    in.ap = 2;
    go(&sm, 20000, in);
    CHECK(sm.st == AP_ST_WATCH, "half detent up does not arm");
    in = car(3, 6);
    go(&sm, 40000, in);
    in.ap = 2;
    go(&sm, 60000, in);
    CHECK(sm.st == AP_ST_WATCH, "half detent down does not arm");
    in = car(3, 7);
    go(&sm, 80000, in);
    go(&sm, 100000, in);
    CHECK(sm.st == AP_ST_WATCH, "half tap that leaves ap ACTIVE does not arm");
    in.ap = 2;
    in.stalk = 4;
    go(&sm, 120000, in);
    CHECK(sm.st == AP_ST_ARMED, "a later full-detent drop still arms");

    ap_reengage_sm_init(&sm);
    sm.mode = 1;
    in = car(3, 0);
    go(&sm, 0, in);
    in.ap = 1;
    go(&sm, 10000, in);
    go(&sm, 1200000, in);
    in.ap = 2;
    in.stalk = 4;
    go(&sm, 1210000, in);
    CHECK(sm.st == AP_ST_WATCH, "long UNAVAILABLE with no full detent does not arm");
}

static void test_gates(void)
{
    ap_reengage_sm_t sm;
    ap_reengage_in_t in;
    int64_t t = arm_at(&sm, 2, 4);
    in = car(2, 4);
    in.blind_l = 2;
    go(&sm, t + 10000, in);
    CHECK(sm.st == AP_ST_ARMED, "left blind spot does not block a right change");
    in.blind_r = 1;
    go(&sm, t + 20000, in);
    CHECK(sm.st == AP_ST_COOLDOWN && sm.why == AP_WHY_BLIND, "right blind spot stops it");

    t = arm_at(&sm, 2, 8);
    in = car(2, 8);
    in.blind_r = 2;
    go(&sm, t + 10000, in);
    CHECK(sm.st == AP_ST_ARMED, "right blind spot does not block a left change");
    in.blind_l = 3;
    go(&sm, t + 20000, in);
    CHECK(sm.st == AP_ST_COOLDOWN && sm.why == AP_WHY_BLIND, "SNA blind spot stops it");

    t = arm_at(&sm, 2, 4);
    in = car(2, 4);
    in.acc = 13;
    go(&sm, t + 10000, in);
    CHECK(sm.st == AP_ST_COOLDOWN && sm.why == AP_WHY_ACC, "acc cancel stops it");

    t = arm_at(&sm, 2, 4);
    in = car(2, 4);
    in.gear = 1;
    go(&sm, t + 10000, in);
    CHECK(sm.st == AP_ST_COOLDOWN && sm.why == AP_WHY_GEAR, "Park stops it");
    t = arm_at(&sm, 2, 4);
    in = car(2, 4);
    in.gear = 2;
    go(&sm, t + 10000, in);
    CHECK(sm.why == AP_WHY_GEAR, "Reverse stops it");
    t = arm_at(&sm, 2, 4);
    in = car(2, 4);
    in.gear = 3;
    go(&sm, t + 10000, in);
    CHECK(sm.why == AP_WHY_GEAR, "Neutral stops it");

    t = arm_at(&sm, 2, 4);
    in = car(2, 4);
    in.speed_kph = 10;
    go(&sm, t + 10000, in);
    CHECK(sm.st == AP_ST_ARMED, "10 kph is still fast enough");
    in.speed_kph = 9.9;
    go(&sm, t + 20000, in);
    CHECK(sm.st == AP_ST_COOLDOWN && sm.why == AP_WHY_SPEED, "under 10 kph stops it");

    t = arm_at(&sm, 2, 4);
    in = car(2, 4);
    in.brake = 1;
    go(&sm, t + 10000, in);
    CHECK(sm.st == AP_ST_ARMED, "brake not applied is fine");
    in.brake = 2;
    go(&sm, t + 20000, in);
    CHECK(sm.why == AP_WHY_BRAKE, "driver applying brakes stops it");
    t = arm_at(&sm, 2, 4);
    in = car(2, 4);
    in.brake = 0;
    go(&sm, t + 10000, in);
    CHECK(sm.why == AP_WHY_BRAKE, "brake not initialized stops it");
    t = arm_at(&sm, 2, 4);
    in = car(2, 4);
    in.brake = 3;
    go(&sm, t + 10000, in);
    CHECK(sm.why == AP_WHY_BRAKE, "brake fault stops it");

    t = arm_at(&sm, 2, 4);
    in = car(2, 4);
    in.hands = 1;
    go(&sm, t + 10000, in);
    CHECK(sm.st == AP_ST_ARMED, "hands detected is fine");
    in.hands = 2;
    go(&sm, t + 20000, in);
    CHECK(sm.why == AP_WHY_HANDS, "hands required and missing stops it");

    t = arm_at(&sm, 2, 4);
    in = car(2, 4);
    in.lss = 7;
    go(&sm, t + 10000, in);
    CHECK(sm.st == AP_ST_ARMED, "lss OFF is not a fault");
    in.lss = 0;
    go(&sm, t + 20000, in);
    CHECK(sm.why == AP_WHY_LSS, "lss FAULT stops it");

    t = arm_at(&sm, 2, 4);
    in = car(2, 4);
    in.acc = -1;
    go(&sm, t + 10000, in);
    CHECK(sm.why == AP_WHY_STALE, "stale acc stops it");

    t = arm_at(&sm, 2, 4);
    in = car(2, 4);
    go(&sm, t + 19999000, in);
    CHECK(sm.st == AP_ST_ARMED, "still armed just before the timeout");
    go(&sm, t + 20000000, in);
    CHECK(sm.st == AP_ST_COOLDOWN && sm.why == AP_WHY_TIMEOUT, "arm timeout");

    ap_reengage_sm_init(&sm);
    sm.mode = 2;
    in = car(3, 4);
    in.speed_kph = 5;
    go(&sm, 0, in);
    in.ap = 2;
    go(&sm, 20000, in);
    CHECK(sm.st == AP_ST_WATCH, "no arm below 10 kph");
    ap_reengage_sm_init(&sm);
    sm.mode = 2;
    in = car(3, 4);
    in.gear = 1;
    go(&sm, 0, in);
    in.ap = 2;
    go(&sm, 20000, in);
    CHECK(sm.st == AP_ST_WATCH, "no arm in Park");
}

static int64_t fire_at(ap_reengage_sm_t *sm, int mode, int stalk)
{
    ap_reengage_in_t in;
    int64_t t = arm_at(sm, mode, stalk);
    in = car(2, 0);
    t += 10000;
    CHECK(go(sm, t, in) == 0 && sm->st == AP_ST_SETTLE, "blinker off starts the settle");
    in.lamp_l = 1;
    // Re-arm path: a lamp still lit is not off. Come back through armed.
    sm->st = AP_ST_ARMED;
    CHECK(go(sm, t + 10000, in) == 0 && sm->st == AP_ST_ARMED, "lamp still on holds the arm");
    in.lamp_l = 0;
    t += 20000;
    CHECK(go(sm, t, in) == 0 && sm->st == AP_ST_SETTLE, "lamps off starts the settle");
    CHECK(go(sm, t + 399000, in) == 0 && sm->st == AP_ST_SETTLE, "399 ms is not settled");
    CHECK(go(sm, t + 400000, in) == 3 && sm->st == AP_ST_FIRE, "400 ms starts DOWN_1");
    return t + 400000;
}

static void test_pulls(void)
{
    ap_reengage_sm_t single, dbl;
    ap_reengage_in_t in = car(2, 0);
    int64_t ts = fire_at(&single, 1, 4);
    int64_t td = fire_at(&dbl, 2, 8);
    CHECK(go(&single, ts + 70000, in) == 3 && single.st == AP_ST_FIRE, "single still DOWN_1 at 70 ms");
    CHECK(go(&single, ts + 80000, in) == 4, "single DOWN_2 at 80 ms");
    CHECK(go(&single, ts + 199000, in) == 4 && single.st == AP_ST_FIRE, "single still DOWN_2 at 199 ms");
    CHECK(go(&single, ts + 200000, in) == 0 && single.st == AP_ST_RETRY,
          "single pull waits before another attempt");

    CHECK(go(&dbl, td + 80000, in) == 4, "double first DOWN_2");
    CHECK(go(&dbl, td + 200000, in) == 0 && dbl.st == AP_ST_FIRE, "double idle gap");
    CHECK(go(&dbl, td + 310000, in) == 0 && dbl.st == AP_ST_FIRE, "gap still open at 310 ms");
    CHECK(go(&dbl, td + 320000, in) == 3 && dbl.st == AP_ST_FIRE, "second pull DOWN_1");
    CHECK(go(&dbl, td + 400000, in) == 4, "second pull DOWN_2");
    CHECK(go(&dbl, td + 510000, in) == 4 && dbl.st == AP_ST_FIRE, "second pull still going at 510 ms");
    CHECK(go(&dbl, td + 520000, in) == 0 && dbl.st == AP_ST_RETRY, "double pull waits before another attempt");

    in.ap = 3;
    go(&single, ts + 300000, in);
    CHECK(single.st == AP_ST_COOLDOWN && single.why == AP_WHY_ACTIVE, "active during the retry wait stops");
    go(&single, ts + 310000, in);
    CHECK(single.st == AP_ST_WATCH && single.was_active, "active again leaves cooldown");
    in.ap = 2;
    in.stalk = 4;
    go(&single, ts + 1320000, in);
    CHECK(single.st == AP_ST_ARMED, "a new active-to-drop cycle can arm");
}

static void test_aborts(void)
{
    ap_reengage_sm_t sm;
    ap_reengage_in_t in;
    int64_t t = fire_at(&sm, 2, 4);
    in = car(2, 0);
    CHECK(go(&sm, t + 320000, in) == 3, "into the second pull");
    in.acc = 13;
    CHECK(go(&sm, t + 330000, in) == 0 && sm.st == AP_ST_COOLDOWN && sm.why == AP_WHY_ACC,
          "acc 13 aborts the second pull");
    in.acc = 4;
    CHECK(go(&sm, t + 400000, in) == 0 && sm.st == AP_ST_COOLDOWN, "no retry after abort");

    t = fire_at(&sm, 2, 4);
    in = car(3, 0);
    CHECK(go(&sm, t + 20000, in) == 0 && sm.st == AP_ST_COOLDOWN && sm.why == AP_WHY_ACTIVE,
          "ap going ACTIVE aborts the pull");
    in = car(2, 0);
    CHECK(go(&sm, t + 500000, in) == 0, "aborted pull does not finish");

    t = arm_at(&sm, 2, 4);
    in = car(3, 4);
    go(&sm, t + 10000, in);
    CHECK(sm.st == AP_ST_COOLDOWN && sm.why == AP_WHY_ACTIVE, "manual re-engage disarms");
    in = car(2, 0);
    go(&sm, t + 20000, in);
    go(&sm, t + 500000, in);
    CHECK(sm.st == AP_ST_COOLDOWN && go(&sm, t + 500000, in) == 0, "re-engage does not then auto-pull");

    ap_reengage_sm_init(&sm);
    sm.mode = 2;
    in = car(3, 8);
    go(&sm, 0, in);
    in.ap = 1;
    CHECK(go(&sm, 10000, in) == 0 && sm.st == AP_ST_ARMED, "full detent plus UNAVAILABLE arms");
    CHECK(go(&sm, 1680000, in) == 0 && sm.st == AP_ST_ARMED, "1.67 s crossing stays armed");
    in = car(2, 0);
    CHECK(go(&sm, 1690000, in) == 0 && sm.st == AP_ST_SETTLE, "AVAILABLE after the blinker is off starts settle");
    in.ap = 1;
    CHECK(go(&sm, 1700000, in) == 0 && sm.st == AP_ST_ARMED, "UNAVAILABLE during settle waits again");
    in.ap = 2;
    CHECK(go(&sm, 1710000, in) == 0 && sm.st == AP_ST_SETTLE, "AVAILABLE restarts the settle");
    CHECK(go(&sm, 2110000, in) == 3 && sm.st == AP_ST_FIRE, "then it fires");

    t = arm_at(&sm, 2, 4);
    in = car(1, 4);
    CHECK(go(&sm, t + 2000000, in) == 0 && sm.st == AP_ST_ARMED,
          "2 s UNAVAILABLE while the blinker is on stays armed");
    in = car(2, 0);
    CHECK(go(&sm, t + 2100000, in) == 0 && sm.st == AP_ST_SETTLE, "blinker off and AVAILABLE starts settle");
    CHECK(go(&sm, t + 2500000, in) == 3 && sm.st == AP_ST_FIRE, "then the pull");

    t = arm_at(&sm, 1, 8);
    in = car(1, 8);
    CHECK(go(&sm, t + 19999000, in) == 0 && sm.st == AP_ST_ARMED, "still waiting just inside the arm window");
    CHECK(go(&sm, t + 20000000, in) == 0 && sm.st == AP_ST_COOLDOWN && sm.why == AP_WHY_TIMEOUT,
          "UNAVAILABLE through the arm window does not fire");

    t = fire_at(&sm, 2, 4);
    in = car(1, 0);
    CHECK(go(&sm, t + 20000, in) == 0 && sm.st == AP_ST_COOLDOWN && sm.why == AP_WHY_AP,
          "UNAVAILABLE during the pull aborts");
    in = car(2, 0);
    CHECK(go(&sm, t + 320000, in) == 0 && sm.st == AP_ST_COOLDOWN, "aborted pull sends nothing further");

    t = arm_at(&sm, 2, 4);
    in = car(1, 0);
    go(&sm, t + 10000, in);
    CHECK(sm.st == AP_ST_ARMED, "dip as the blinker goes off does not settle yet");
    in.ap = 2;
    t += 110000;
    CHECK(go(&sm, t, in) == 0 && sm.st == AP_ST_SETTLE, "settle starts once ap is AVAILABLE again");
    CHECK(go(&sm, t + 400000, in) == 3 && sm.st == AP_ST_FIRE, "then the 400 ms settle");

    t = fire_at(&sm, 1, 4);
    in = car(2, 0);
    in.stalk_tx_ok = false;
    CHECK(go(&sm, t + 10000, in) == 0 && sm.why == AP_WHY_TX, "stale 0x229 aborts the pull");

    sm.mode = 0;
    in.stalk_tx_ok = true;
    CHECK(go(&sm, t + 20000, in) == 0 && sm.st == AP_ST_WATCH, "off clears the machine");
}

static void observe(const char *msg, const uint8_t *data)
{
    dbc_msg_t mi = dbc_msg(msg);
    can_tagged_frame_t f;
    memset(&f, 0, sizeof f);
    f.bus_id = g_dbc_messages[mi].default_bus;
    f.frame.id = g_dbc_messages[mi].id;
    f.frame.dlc = g_dbc_messages[mi].dlc;
    memcpy(f.frame.data, data, f.frame.dlc);
    dbc_observe_frame(&f);
}

static void pack(uint8_t *d, const char *msg, const char *sig, int64_t v)
{
    dbc_pack(d, dbc_sig(dbc_msg(msg), sig), v);
}

enum {
    FLIP_NONE = 0,
    FLIP_HAZARD_SW,
    FLIP_HAZARD_DAS,
    FLIP_HAZARD_FRONT,
    FLIP_EAC,
    FLIP_FCW,
    FLIP_SIDE_WARN,
    FLIP_SIDE_INHIBIT,
    FLIP_STEER_RATE,
    FLIP_STEER_BAD,
    FLIP_ESP,
    FLIP_ABS,
    FLIP_ACT,
    FLIP_BUCKLE,
    FLIP_DOOR,
    FLIP_MUX,
};

static int s_flip;
static int s_poison;
static int s_latch;

static void feed_safe(uint8_t *d)
{
    memset(d, 0, 8);
    pack(d, "EPAS3S_sysStatus", "EPAS3S_eacStatus", s_flip == FLIP_EAC ? 3 : 1);
    observe("EPAS3S_sysStatus", d);

    memset(d, 0, 8);
    if (s_flip == FLIP_FCW) pack(d, "DAS_status", "DAS_forwardCollisionWarning", 1);
    pack(d, "DAS_status", "DAS_sideCollisionAvoid", 2);      // stuck at 2 on the car; not a gate
    if (s_flip == FLIP_SIDE_WARN) pack(d, "DAS_status", "DAS_sideCollisionWarning", 1);
    if (s_flip == FLIP_SIDE_INHIBIT) pack(d, "DAS_status", "DAS_sideCollisionInhibit", 1);
    pack(d, "DAS_status", "DAS_laneDepartureWarning", 5);    // SNA, also stuck; not a gate
    observe("DAS_status", d);

    memset(d, 0, 8);
    pack(d, "SCCM_steeringAngleSensor", "SCCM_steeringAngleValidity", s_flip == FLIP_STEER_BAD ? 0 : 1);
    pack(d, "SCCM_steeringAngleSensor", "SCCM_steeringAngleSpeed", s_flip == FLIP_STEER_RATE ? 8272 : 8192);
    observe("SCCM_steeringAngleSensor", d);

    memset(d, 0, 8);
    pack(d, "ESP_status", "ESP_stabilityControlSts2", s_flip == FLIP_ESP ? 2 : 1);
    pack(d, "ESP_status", "ESP_absBrakeEvent2", s_flip == FLIP_ABS ? 1 : 0);
    pack(d, "ESP_status", "ESP_driverBrakeApply", 1);
    observe("ESP_status", d);

    memset(d, 0, 8);
    pack(d, "DAS_status2", "DAS_activationFailureStatus", s_flip == FLIP_ACT ? 1 : 0);
    observe("DAS_status2", d);

    memset(d, 0, 8);
    pack(d, "DAS_bodyControls", "DAS_hazardLightRequest", s_flip == FLIP_HAZARD_DAS ? 1 : 0);
    observe("DAS_bodyControls", d);

    memset(d, 0, 8);
    pack(d, "VCFRONT_lighting", "VCFRONT_hazardLightRequest", s_flip == FLIP_HAZARD_FRONT ? 5 : 0);
    observe("VCFRONT_lighting", d);

    memset(d, 0, 8);
    pack(d, "VCLEFT_doorStatus", "VCLEFT_frontLatchStatus", s_flip == FLIP_DOOR ? 1 : 2);
    observe("VCLEFT_doorStatus", d);

    memset(d, 0, 8);
    if (s_flip == FLIP_MUX) {
        pack(d, "VCLEFT_switchStatus", "VCLEFT_switchStatusIndex", 1);
    } else {
        pack(d, "VCLEFT_switchStatus", "VCLEFT_switchStatusIndex", 0);
        pack(d, "VCLEFT_switchStatus", "VCLEFT_hazardButtonPressed", s_flip == FLIP_HAZARD_SW ? 1 : 0);
        pack(d, "VCLEFT_switchStatus", "VCLEFT_frontBuckleSwitch", s_flip == FLIP_BUCKLE ? 1 : 2);
    }
    observe("VCLEFT_switchStatus", d);
}

static void feed(int ap, int stalk, bool das, bool right)
{
    uint8_t d[8];
    if (das) {
        memset(d, 0, sizeof d);
        pack(d, "DAS_status_39B", "DAS_autopilotState", ap);
        pack(d, "DAS_status_39B", "DAS_autopilotHandsOnState", 0);
        pack(d, "DAS_status_39B", "DAS_lssState", 2);
        observe("DAS_status_39B", d);
    }
    memset(d, 0, sizeof d);
    pack(d, "DAS_control", "DAS_accState", 4);
    observe("DAS_control", d);
    memset(d, 0, sizeof d);
    pack(d, "DI_systemStatus", "DI_gear", 4);
    observe("DI_systemStatus", d);
    memset(d, 0, sizeof d);
    pack(d, "DI_speed", "DI_vehicleSpeed", 1125);
    observe("DI_speed", d);
    memset(d, 0, sizeof d);
    pack(d, "SCCM_leftStalk", "SCCM_turnIndicatorStalkStatus", stalk);
    observe("SCCM_leftStalk", d);
    memset(d, 0, sizeof d);
    observe("VCLEFT_lightStatus", d);
    observe("VCRIGHT_lightStatus", d);
    if (right) {
        memset(d, 0, sizeof d);
        observe("SCCM_rightStalk", d);
    }
    feed_safe(d);
}

void ap_reengage_pre_tx_hook(void)
{
    uint8_t d[8];
    if (!s_poison) return;
    memset(d, 0, sizeof d);
    pack(d, "EPAS3S_sysStatus", "EPAS3S_eacStatus", 3);
    observe("EPAS3S_sysStatus", d);
}

static void latch_buckled(void)
{
    uint8_t d[8];
    can_tagged_frame_t f;
    memset(d, 0, sizeof d);
    memset(&f, 0, sizeof f);
    pack(d, "VCLEFT_switchStatus", "VCLEFT_switchStatusIndex", 0);
    pack(d, "VCLEFT_switchStatus", "VCLEFT_frontBuckleSwitch", 2);
    f.bus_id = 1;
    f.frame.id = 0x3C2;
    f.frame.dlc = 8;
    memcpy(f.frame.data, d, 8);
    ap_reengage_automation.on_frame(&ap_reengage_automation, &f);
}

static void tick(int64_t t, int ap, int stalk, bool das, bool right)
{
    g_fake_time_us = t;
    if (s_latch) latch_buckled();
    feed(ap, stalk, das, right);
    ap_reengage_automation.on_tick(&ap_reengage_automation);
}

static void test_tick(void)
{
    int before;
    ap_reengage_automation.init(&ap_reengage_automation);
    ap_reengage_automation.on_config(&ap_reengage_automation, VC_CMD_AP_REENGAGE, 1);
    s_sent = 0;
    tick(5000000, 3, 4, true, true);
    tick(6800000, 2, 4, false, true);
    tick(6810000, 2, 4, true, true);
    tick(6820000, 2, 0, true, true);
    tick(7600000, 2, 0, true, true);
    CHECK(s_sent == 0, "stale autopilot state does not pull (%d frames)", s_sent);

    ap_reengage_automation.init(&ap_reengage_automation);
    ap_reengage_automation.on_config(&ap_reengage_automation, VC_CMD_AP_REENGAGE, 1);
    s_sent = 0;
    tick(1000000, 3, 4, true, true);
    tick(1020000, 2, 4, true, true);
    tick(1100000, 2, 4, true, true);
    CHECK(s_sent == 0, "armed, blinker still on: no pull");
    tick(1200000, 2, 0, true, true);
    tick(1400000, 2, 0, true, true);
    tick(1590000, 2, 0, true, true);
    CHECK(s_sent == 0, "settle has not finished");
    tick(1600000, 2, 0, true, true);
    CHECK(s_sent == 1 && s_last.id == 0x229 && s_last.dlc == 3 &&
          s_last.data[0] == 0x4B && s_last.data[1] == 0x31 && s_last.data[2] == 0x00,
          "first pull with side-avoid 2 and lane-departure SNA %02X %02X %02X (want 4B 31 00)",
          s_last.data[0], s_last.data[1], s_last.data[2]);
    before = s_sent;
    g_fake_time_us = 1610000;
    feed(2, 0, true, false);
    ap_reengage_automation.on_tick(&ap_reengage_automation);
    CHECK(s_sent == before + 1 && s_last.data[0] == 0x5D && s_last.data[1] == 0x32 && s_last.data[2] == 0x00,
          "fill frame %02X %02X %02X (want 5D 32 00)",
          s_last.data[0], s_last.data[1], s_last.data[2]);

    // Mode off: the tick does nothing, even with a pull in progress.
    ap_reengage_automation.on_config(&ap_reengage_automation, VC_CMD_AP_REENGAGE, 0);
    before = s_sent;
    g_fake_time_us = 1620000;
    feed(2, 0, true, true);
    ap_reengage_automation.on_tick(&ap_reengage_automation);
    g_fake_time_us = 1700000;
    feed(2, 0, true, true);
    ap_reengage_automation.on_tick(&ap_reengage_automation);
    CHECK(s_sent == before, "mode off sends nothing (%d frames)", s_sent - before);
}

static void stops(ap_reengage_in_t in, ap_reengage_why_t why, const char *what)
{
    ap_reengage_sm_t sm;
    int64_t t = arm_at(&sm, 2, 8);
    go(&sm, t + 10000, in);
    CHECK(sm.st == AP_ST_COOLDOWN && sm.why == why, "%s", what);
}

static void stays(ap_reengage_in_t in, const char *what)
{
    ap_reengage_sm_t sm;
    int64_t t = arm_at(&sm, 2, 8);
    go(&sm, t + 10000, in);
    CHECK(sm.st == AP_ST_ARMED, "%s", what);
}

static void test_safeguards(void)
{
    ap_reengage_sm_t sm;
    ap_reengage_in_t in;
    int64_t t;

    in = car(2, 8);
    in.hazard_sw = 1;
    stops(in, AP_WHY_HAZARD, "hazard button");
    in = car(2, 8);
    in.hazard_das = 1;
    stops(in, AP_WHY_HAZARD, "DAS hazard request");
    in = car(2, 8);
    in.hazard_das = 2;
    stays(in, "DAS hazard UNUSED is not a request");
    in = car(2, 8);
    in.hazard_das = 3;
    stops(in, AP_WHY_STALE, "DAS hazard SNA is unknown");
    in = car(2, 8);
    in.hazard_front = 5;
    stops(in, AP_WHY_HAZARD, "front hazard crash request");
    in = car(2, 8);
    in.hazard_front = 1;
    stops(in, AP_WHY_HAZARD, "front hazard button request");

    in = car(2, 8);
    in.eac = 1;
    stays(in, "EAC available is fine");
    in.eac = 4;
    stays(in, "EAC lane-keep is fine");
    in.eac = 5;
    stays(in, "EAC emergency lane-keep is fine");
    in.eac = 0;
    stops(in, AP_WHY_EAC, "EAC inhibited");
    in = car(2, 8);
    in.eac = 3;
    stops(in, AP_WHY_EAC, "EAC fault");
    in = car(2, 8);
    in.eac = 7;
    stops(in, AP_WHY_EAC, "EAC SNA");

    in = car(2, 8);
    in.fcw = 1;
    stops(in, AP_WHY_COLLISION, "forward collision warning");
    in = car(2, 8);
    in.fcw = 3;
    stops(in, AP_WHY_COLLISION, "forward collision SNA");
    in = car(2, 8);
    in.side_warn = 2;
    stops(in, AP_WHY_COLLISION, "side collision warning");
    in = car(2, 8);
    in.side_inhibit = 1;
    stops(in, AP_WHY_COLLISION, "side collision inhibit");

    in = car(2, 8);
    in.esp_stab = 0;
    stays(in, "stability init is fine");
    in.esp_stab = 2;
    stops(in, AP_WHY_ESP, "stability engaged");
    in = car(2, 8);
    in.esp_stab = 3;
    stops(in, AP_WHY_ESP, "stability faulted");
    in = car(2, 8);
    in.abs_evt = 1;
    stops(in, AP_WHY_ABS, "ABS front and rear");
    in = car(2, 8);
    in.abs_evt = 3;
    stops(in, AP_WHY_ABS, "ABS rear");
    in = car(2, 8);
    in.act_fail = 2;
    stops(in, AP_WHY_ACT, "activation failure");
    in = car(2, 8);
    in.buckle = 1;
    stops(in, AP_WHY_BUCKLE, "seatbelt off");
    in = car(2, 8);
    in.buckle = 0;
    stops(in, AP_WHY_BUCKLE, "seatbelt SNA");
    in = car(2, 8);
    in.door = 1;
    stops(in, AP_WHY_DOOR, "driver door open");
    in = car(2, 8);
    in.door = 5;
    stops(in, AP_WHY_DOOR, "driver door ajar");
    in = car(2, 8);
    in.door = 8;
    stops(in, AP_WHY_DOOR, "driver door fault");
    in = car(2, 8);
    in.eac = -1;
    stops(in, AP_WHY_STALE, "stale EPAS");

    t = arm_at(&sm, 1, 8);
    in = car(2, 0);
    in.steer_rate_dps = 25;
    CHECK(go(&sm, t + 10000, in) == 0 && sm.st == AP_ST_SETTLE, "high rate still enters settle");
    CHECK(go(&sm, t + 410000, in) == 0 && sm.st == AP_ST_SETTLE, "high rate holds the settle timer");
    in.steer_rate_dps = 20;
    CHECK(go(&sm, t + 410000, in) == 0 && sm.st == AP_ST_SETTLE, "20 deg/s is calm enough to start the timer");
    CHECK(go(&sm, t + 810000, in) == 3 && sm.st == AP_ST_FIRE, "settle completes once the wheel is calm");
    in.steer_rate_dps = -21;
    CHECK(go(&sm, t + 820000, in) == 0 && sm.st == AP_ST_SETTLE, "a rate spike during the pull returns to settle");
    in.steer_rate_dps = 0;
    CHECK(go(&sm, t + 1220000, in) == 3 && sm.st == AP_ST_FIRE, "the pull starts again inside the arm window");

    t = arm_at(&sm, 1, 4);
    in = car(2, 0);
    in.steer_valid = 0;
    CHECK(go(&sm, t + 10000, in) == 0 && sm.st == AP_ST_SETTLE, "invalid steering angle enters settle");
    CHECK(go(&sm, t + 410000, in) == 0 && sm.st == AP_ST_SETTLE, "invalid steering angle holds settle");
    in.steer_valid = 1;
    CHECK(go(&sm, t + 810000, in) == 3 && sm.st == AP_ST_FIRE, "a valid calm wheel then fires");
}

static void lane(void)
{
    tick(1000000, 3, 4, true, true);
    tick(1020000, 2, 4, true, true);
    tick(1100000, 2, 4, true, true);
    tick(1200000, 2, 0, true, true);
    tick(1400000, 2, 0, true, true);
    tick(1590000, 2, 0, true, true);
    tick(1600000, 2, 0, true, true);
}

static void arm_lane(void)
{
    ap_reengage_automation.init(&ap_reengage_automation);
    ap_reengage_automation.on_config(&ap_reengage_automation, VC_CMD_AP_REENGAGE, 1);
    s_sent = 0;
    lane();
}

static void test_can_gates(void)
{
    static const int blocking[] = {
        FLIP_HAZARD_SW, FLIP_HAZARD_DAS, FLIP_HAZARD_FRONT, FLIP_EAC,
        FLIP_FCW, FLIP_SIDE_WARN, FLIP_SIDE_INHIBIT,
        FLIP_ESP, FLIP_ABS, FLIP_ACT, FLIP_BUCKLE, FLIP_DOOR, FLIP_MUX,
    };
    can_tagged_frame_t other;
    uint8_t d[8];
    int i, before;

    for (i = 0; i < (int)(sizeof blocking / sizeof blocking[0]); i++) {
        s_flip = blocking[i];
        arm_lane();
        CHECK(s_sent == 0, "flip %d blocks 0x229 (%d frames)", blocking[i], s_sent);
    }

    s_flip = FLIP_STEER_RATE;
    arm_lane();
    CHECK(s_sent == 0, "steering rate holds the pull (%d frames)", s_sent);
    s_flip = FLIP_NONE;
    tick(2000000, 2, 0, true, true);
    CHECK(s_sent == 1, "calm wheel then pulls");

    s_flip = FLIP_STEER_BAD;
    arm_lane();
    CHECK(s_sent == 0, "invalid steering angle holds the pull");
    s_flip = FLIP_NONE;

    s_poison = 1;
    arm_lane();
    CHECK(s_sent == 0, "EAC fault after the state machine still blocks 0x229");
    s_poison = 0;

    arm_lane();
    before = s_sent;
    g_fake_time_us = 1610000;
    feed(2, 0, true, true);
    memset(&other, 0, sizeof other);
    other.bus_id = 1;
    other.frame.id = 0x399;
    other.frame.dlc = 8;
    memset(d, 0, sizeof d);
    pack(d, "DAS_status", "DAS_forwardCollisionWarning", 1);
    memcpy(other.frame.data, d, 8);
    dbc_observe_frame(&other);
    ap_reengage_automation.on_tick(&ap_reengage_automation);
    CHECK(s_sent == before + 1, "bus 1 0x399 is not the chassis collision warning");

    arm_lane();
    before = s_sent;
    g_fake_time_us = 1610000;
    feed(2, 0, true, true);
    memset(&other, 0, sizeof other);
    other.bus_id = 1;
    other.frame.id = 0x370;
    other.frame.dlc = 8;
    memset(d, 0, sizeof d);
    pack(d, "EPAS3S_sysStatus", "EPAS3S_eacStatus", 0);
    memcpy(other.frame.data, d, 8);
    dbc_observe_frame(&other);
    ap_reengage_automation.on_tick(&ap_reengage_automation);
    CHECK(s_sent == before + 1, "bus 1 0x370 is not chassis EPAS");

    s_flip = FLIP_MUX;
    s_latch = 1;
    arm_lane();
    CHECK(s_sent == 1, "a later switch mux page still uses the buckled sample (%d frames)", s_sent);
    s_latch = 0;
    s_flip = FLIP_NONE;
}

static void test_from_car(void)
{
    ap_reengage_sm_t sm;
    ap_reengage_in_t in;
    int64_t t = 1000000;

    ap_reengage_sm_init(&sm);
    sm.mode = 1;
    in = car(3, 8);
    go(&sm, t, in);
    in.stalk = 0;
    go(&sm, t + 10000, in);
    CHECK(sm.st == AP_ST_WATCH && sm.was_active, "idle stalk while Autosteer is active stays watched");
    in.ap = 1;
    CHECK(go(&sm, t + 342000, in) == 0 && sm.st == AP_ST_ARMED && sm.turn == 8,
          "stalk released 332 ms before the drop still arms");

    ap_reengage_sm_init(&sm);
    sm.mode = 1;
    in = car(3, 4);
    go(&sm, t, in);
    in.stalk = 0;
    go(&sm, t + 10000, in);
    in.ap = 2;
    go(&sm, t + 2110000, in);
    CHECK(sm.st == AP_ST_WATCH && sm.why == AP_WHY_STALK, "a stalk older than 2 s does not arm");

    ap_reengage_sm_init(&sm);
    sm.mode = 1;
    in = car(3, 8);
    go(&sm, t, in);
    in.stalk = 2;
    go(&sm, t + 20000, in);
    in.ap = 2;
    in.stalk = 0;
    go(&sm, t + 40000, in);
    CHECK(sm.st == AP_ST_WATCH && sm.why == AP_WHY_STALK, "the opposite stalk clears the remembered direction");

    ap_reengage_sm_init(&sm);
    sm.mode = 1;
    in = car(3, 4);
    go(&sm, t, in);
    in.ap = 2;
    in.blind_r = 1;
    in.eac = 0;
    CHECK(go(&sm, t + 20000, in) == 0 && sm.st == AP_ST_ARMED,
          "a blind-spot and EPAS sample at the drop still arms");
    in.blind_r = 0;
    in.eac = 1;
    in.stalk = 0;
    CHECK(go(&sm, t + 30000, in) == 0 && sm.st == AP_ST_SETTLE, "settle starts once that sample clears");
    CHECK(go(&sm, t + 430000, in) == 3 && sm.st == AP_ST_FIRE, "then the pull");

    ap_reengage_sm_init(&sm);
    sm.mode = 2;
    in = car(3, 0);
    go(&sm, t, in);
    in.ap = 2;
    go(&sm, t + 20000, in);
    CHECK(sm.st == AP_ST_WATCH && sm.why == AP_WHY_STALK, "watch decline: no full stalk");

    ap_reengage_sm_init(&sm);
    sm.mode = 2;
    in = car(3, 4);
    go(&sm, t, in);
    in.ap = 2;
    in.acc = 13;
    go(&sm, t + 20000, in);
    CHECK(sm.st == AP_ST_WATCH && sm.why == AP_WHY_ACC, "watch decline: acc");

    ap_reengage_sm_init(&sm);
    sm.mode = 2;
    in = car(3, 8);
    go(&sm, t, in);
    in.ap = 1;
    in.brake = 2;
    go(&sm, t + 20000, in);
    CHECK(sm.st == AP_ST_WATCH && sm.why == AP_WHY_BRAKE, "watch decline: brake");
}

static void test_retry_and_cancel(void)
{
    ap_reengage_sm_t sm;
    ap_reengage_in_t in;
    int64_t t = fire_at(&sm, 1, 4);
    in = car(2, 0);
    CHECK(go(&sm, t + 200000, in) == 0 && sm.st == AP_ST_RETRY, "attempt 1 waits");
    CHECK(go(&sm, t + 899000, in) == 0 && sm.st == AP_ST_RETRY, "699 ms is still the wait");
    CHECK(go(&sm, t + 900000, in) == 3 && sm.st == AP_ST_FIRE, "attempt 2 starts");
    CHECK(go(&sm, t + 1100000, in) == 0 && sm.st == AP_ST_RETRY, "attempt 2 waits");
    CHECK(go(&sm, t + 1800000, in) == 3 && sm.st == AP_ST_FIRE, "attempt 3 starts");
    CHECK(go(&sm, t + 2000000, in) == 0 && sm.st == AP_ST_COOLDOWN && sm.why == AP_WHY_DONE,
          "the third attempt is the last");

    t = fire_at(&sm, 1, 8);
    in = car(2, 0);
    CHECK(go(&sm, t + 200000, in) == 0 && sm.st == AP_ST_RETRY, "retry wait after attempt 1");
    in.ap = 3;
    CHECK(go(&sm, t + 400000, in) == 0 && sm.st == AP_ST_COOLDOWN && sm.why == AP_WHY_ACTIVE,
          "active during attempt 2's wait stops");

    t = fire_at(&sm, 1, 4);
    in = car(2, 0);
    go(&sm, t + 200000, in);
    in.acc = 13;
    CHECK(go(&sm, t + 300000, in) == 0 && sm.st == AP_ST_COOLDOWN && sm.why == AP_WHY_ACC,
          "a gate during the retry wait aborts");

    t = fire_at(&sm, 1, 4);
    in = car(2, 0);
    go(&sm, t + 200000, in);
    CHECK(go(&sm, t + 6000000, in) == 0 && sm.st == AP_ST_COOLDOWN && sm.why == AP_WHY_DONE,
          "the 6 s budget ends the retries");

    ap_reengage_sm_init(&sm);
    sm.mode = 1;
    t = 1000000;
    in = car(3, 8);
    in.brake = 2;
    go(&sm, t, in);
    in.brake = 1;
    go(&sm, t + 100000, in);
    in.ap = 2;
    CHECK(go(&sm, t + 200000, in) == 0 && sm.st == AP_ST_WATCH && sm.why == AP_WHY_BRAKE,
          "a brake released 200 ms ago still blocks arming");
    in.ap = 3;
    go(&sm, t + 200000 + 800000, in);
    in.ap = 2;
    CHECK(go(&sm, t + 200000 + 810000, in) == 0 && sm.st == AP_ST_ARMED,
          "arming works once the 750 ms brake latch expires");

    t = arm_at(&sm, 1, 4);
    in = car(2, 4);
    in.gear_stalk = 1;
    CHECK(go(&sm, t + 10000, in) == 0 && sm.st == AP_ST_ARMED, "stalk up while the blinker is on is remembered");
    in.gear_stalk = 0;
    in.stalk = 0;
    CHECK(go(&sm, t + 20000, in) == 0 && sm.st == AP_ST_SETTLE, "blinker off enters settle");
    CHECK(go(&sm, t + 30000, in) == 0 && sm.st == AP_ST_COOLDOWN && sm.why == AP_WHY_STALK,
          "stalk up 20 ms ago still aborts the settle");

    t = arm_at(&sm, 1, 8);
    in = car(2, 8);
    in.gear_stalk = 2;
    go(&sm, t + 10000, in);
    in.gear_stalk = 0;
    in.stalk = 0;
    CHECK(go(&sm, t + 10000 + 800000, in) == 0 && sm.st == AP_ST_SETTLE,
          "settle proceeds after the stalk-up latch expires");
    CHECK(go(&sm, t + 10000 + 1200000, in) == 3 && sm.st == AP_ST_FIRE, "and then the pull");

    t = arm_at(&sm, 1, 4);
    in = car(2, 4);
    in.autopark = 1;
    CHECK(go(&sm, t + 10000, in) == 0 && sm.st == AP_ST_COOLDOWN && sm.why == AP_WHY_AUTOPARK,
          "autopark ready aborts an arm");
    ap_reengage_sm_init(&sm);
    sm.mode = 1;
    in = car(3, 4);
    in.autopark = 1;
    go(&sm, t, in);
    in.ap = 2;
    CHECK(go(&sm, t + 20000, in) == 0 && sm.st == AP_ST_WATCH && sm.why == AP_WHY_AUTOPARK,
          "autopark blocks a new arm");
    in.autopark = 0;
    in.ap = 3;
    go(&sm, t + 30000, in);
    in.ap = 2;
    CHECK(go(&sm, t + 40000, in) == 0 && sm.st == AP_ST_ARMED, "idle autopark arms");
}

int main(void)
{
    dbc_init();
    test_buses();
    test_drop_and_half();
    test_gates();
    test_pulls();
    test_aborts();
    test_safeguards();
    test_from_car();
    test_retry_and_cancel();
    test_tick();
    test_can_gates();
    printf("%s\n", g_fail ? "TESTS FAILED" : "ALL TESTS PASSED");
    return g_fail ? 1 : 0;
}
