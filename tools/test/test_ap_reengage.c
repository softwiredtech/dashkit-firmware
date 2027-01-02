// Host tests for Autosteer re-engage: the state machine and one pass through the CAN tick.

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
    in.speed_kph = 50;
    in.stalk_tx_ok = true;
    in.brake = 1;        // ESP_driverBrakeApply NOT_APPLIED. 0 and 2 are unsafe.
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
    CHECK(listed(&g_dbc_hw_filters[0], 0x145),
          "ESP_status is decoded on bus 0");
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

    // A half tap with no blinker on is a lane change (many drivers use it); with one on, a cancel.
    for (int i = 0; i < 3; i++) {
        ap_reengage_sm_init(&sm);
        sm.mode = 2;
        in = car(3, i == 0 ? 2 : 6);
        in.lamp_r = i == 2;
        go(&sm, 0, in);
        in.ap = 2;
        go(&sm, 20000, in);
        if (i < 2) CHECK(sm.st == AP_ST_ARMED && sm.turn == (i == 0 ? 4 : 8), "half tap %s, no blinker on: armed", i ? "down" : "up");
    }
    CHECK(sm.st == AP_ST_WATCH, "half tap while a blinker is on (a cancel) does not arm");
    in = car(3, 7);
    in.lamp_r = 1;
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

    // Released 4 -> 2 -> 0 just as Autosteer dropped.
    {
        int64_t t = arm_at(&sm, 1, 4);
        in = car(1, 2);
        CHECK(go(&sm, t + 10000, in) == 0 && sm.st == AP_ST_ARMED, "release through half detent keeps the arm");
        in = car(2, 2);
        CHECK(go(&sm, t + 20000, in) == 0 && sm.st == AP_ST_ARMED, "same-side half detent is not a cancel");
        t = arm_at(&sm, 1, 8);
        in = car(1, 7);
        CHECK(go(&sm, t + 10000, in) == 0 && sm.st == AP_ST_ARMED, "left release through 7 keeps the arm");
        in = car(1, 2);
        CHECK(go(&sm, t + 20000, in) == 0 && sm.st == AP_ST_COOLDOWN && sm.why == AP_WHY_STALK,
              "opposite side still cancels");

        // A right half tap cancelling the left blinker that kept flashing.
        t = arm_at(&sm, 1, 8);
        in = car(2, 2);
        in.lamp_l = 1;
        CHECK(go(&sm, t + 10000, in) == 0 && sm.st == AP_ST_ARMED, "half tap the other way while our blinker flashes: kept");
        in = car(2, 0);
        CHECK(go(&sm, t + 20000, in) == 0 && sm.st == AP_ST_SETTLE, "blinker off: settle");
        CHECK(go(&sm, t + 420000, in) == 3 && sm.st == AP_ST_FIRE, "then the pull");
        t = arm_at(&sm, 1, 4);
        in = car(2, 7);
        in.lamp_r = 1;
        CHECK(go(&sm, t + 10000, in) == 0 && sm.st == AP_ST_ARMED, "right blinker, left tap: kept");
        in = car(2, 7);
        CHECK(go(&sm, t + 20000, in) == 0 && sm.st == AP_ST_COOLDOWN && sm.why == AP_WHY_STALK,
              "a half tap the other way with our blinker off is a new signal");
        // DOWN_1 (6) is the left half detent the car sends.
        t = arm_at(&sm, 1, 4);
        in = car(2, 6);
        in.lamp_r = 1;
        CHECK(go(&sm, t + 10000, in) == 0 && sm.st == AP_ST_ARMED, "right blinker, left tap (6): kept");
        t = arm_at(&sm, 1, 8);
        in = car(1, 6);
        CHECK(go(&sm, t + 10000, in) == 0 && sm.st == AP_ST_ARMED, "left release through 6 keeps the arm");
        t = arm_at(&sm, 1, 4);
        in = car(1, 1);
        CHECK(go(&sm, t + 10000, in) == 0 && sm.st == AP_ST_ARMED, "right release through 1 keeps the arm");
        t = arm_at(&sm, 1, 4);
        in = car(1, 6);
        in.lamp_r = 1;
        in.lamp_l = 1;
        CHECK(go(&sm, t + 10000, in) == 0 && sm.st == AP_ST_COOLDOWN && sm.why == AP_WHY_STALK,
              "a tap the other way (6) with that lamp lit is a new signal");
        t = arm_at(&sm, 1, 8);
        in = car(2, 4);
        in.lamp_l = 1;
        CHECK(go(&sm, t + 10000, in) == 0 && sm.st == AP_ST_COOLDOWN && sm.why == AP_WHY_STALK,
              "full detent the other way always cancels");
        t = arm_at(&sm, 1, 4);
        in = car(1, 0);
        CHECK(go(&sm, t + 600000, in) == 0 && sm.st == AP_ST_ARMED, "released, still waiting");
        in = car(1, 2);
        CHECK(go(&sm, t + 610000, in) == 0 && sm.st == AP_ST_COOLDOWN && sm.why == AP_WHY_STALK,
              "a same-side half tap long after the release is a new signal");
        for (int turn = 4; turn <= 8; turn += 4) {   // same-side half tap cancelling our own blinker
            t = arm_at(&sm, 1, turn);
            in = car(1, 0);
            CHECK(go(&sm, t + 600000, in) == 0 && sm.st == AP_ST_ARMED, "released, still waiting");
            in = car(1, turn == 4 ? 2 : 6);
            if (turn == 4) in.lamp_r = 1; else in.lamp_l = 1;
            CHECK(go(&sm, t + 610000, in) == 0 && sm.st == AP_ST_ARMED,
                  "same-side half tap with our blinker lit (%d): kept", turn);
        }
        t = arm_at(&sm, 1, 4);
        in = car(1, 7);
        in.lamp_r = 1;
        in.lamp_l = 1;
        CHECK(go(&sm, t + 10000, in) == 0 && sm.st == AP_ST_COOLDOWN && sm.why == AP_WHY_STALK,
              "a tap the other way with that lamp lit is a new signal");
        t = arm_at(&sm, 1, 4);
        in = car(1, 0);
        in.lamp_l = 1;
        CHECK(go(&sm, t + 10000, in) == 0 && sm.st == AP_ST_COOLDOWN && sm.why == AP_WHY_STALK,
              "the other lamp lighting while armed cancels");
    }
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
    CHECK(sm.st == AP_ST_ARMED, "right blind spot is not a gate any more");

    t = arm_at(&sm, 2, 8);
    in = car(2, 8);
    in.blind_r = 2;
    go(&sm, t + 10000, in);
    CHECK(sm.st == AP_ST_ARMED, "right blind spot does not block a left change");
    in.blind_l = 3;
    go(&sm, t + 20000, in);
    CHECK(sm.st == AP_ST_ARMED, "left blind spot is not a gate any more");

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
    CHECK(sm.st == AP_ST_ARMED, "speed is not a gate any more");
    in.speed_kph = -1;
    go(&sm, t + 30000, in);
    CHECK(sm.st == AP_ST_ARMED, "stale speed is not a gate any more");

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
    CHECK(sm.st == AP_ST_ARMED, "arms below 10 kph");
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
    if (stalk == 8) in.lamp_l = 1; else in.lamp_r = 1;   // our own blinker
    // Re-arm path: a lamp still lit is not off. Come back through armed.
    sm->st = AP_ST_ARMED;
    CHECK(go(sm, t + 10000, in) == 0 && sm->st == AP_ST_ARMED, "lamp still on holds the arm");
    in.lamp_l = in.lamp_r = 0;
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

    // UNAVAILABLE at the first frame, AVAILABLE again 0.68 s later (seen on the car).
    t = fire_at(&sm, 2, 4);
    in = car(1, 0);
    CHECK(go(&sm, t + 20000, in) == 0 && sm.st == AP_ST_RETRY, "UNAVAILABLE during the pull stops it and waits");
    CHECK(go(&sm, t + 700000, in) == 0 && sm.st == AP_ST_RETRY, "still UNAVAILABLE: nothing sent, still waiting");
    in = car(2, 0);
    CHECK(go(&sm, t + 710000, in) == 0 && sm.st == AP_ST_RETRY, "first AVAILABLE frame: no pull yet");
    CHECK(go(&sm, t + 1099000, in) == 0 && sm.st == AP_ST_RETRY, "399 ms after the last UNAVAILABLE: still waiting");
    CHECK(go(&sm, t + 1100000, in) == 3 && sm.st == AP_ST_FIRE, "400 ms after it (the settle time): retry pulls");
    in = car(1, 0);
    CHECK(go(&sm, t + 1120000, in) == 0 && sm.st == AP_ST_RETRY, "second UNAVAILABLE waits again");
    in = car(2, 0);
    CHECK(go(&sm, t + 1300000, in) == 0 && sm.st == AP_ST_RETRY, "AVAILABLE for 180 ms is not enough");
    CHECK(go(&sm, t + 1520000, in) == 3 && sm.st == AP_ST_FIRE, "attempt 3");
    in = car(1, 0);
    CHECK(go(&sm, t + 1540000, in) == 0 && sm.st == AP_ST_COOLDOWN && sm.why == AP_WHY_AP,
          "third UNAVAILABLE pull is the last");
    t = fire_at(&sm, 2, 4);
    in = car(1, 0);
    in.brake = 2;
    CHECK(go(&sm, t + 20000, in) == 0 && sm.st == AP_ST_COOLDOWN && sm.why == AP_WHY_BRAKE,
          "UNAVAILABLE and a brake on one tick: stopped by the brake");

    t = fire_at(&sm, 2, 4);
    in = car(1, 0);
    go(&sm, t + 20000, in);
    CHECK(go(&sm, t + 6000000, in) == 0 && sm.st == AP_ST_COOLDOWN && sm.why == AP_WHY_DONE,
          "UNAVAILABLE for the whole 6 s budget ends it");
    t = fire_at(&sm, 2, 4);
    in = car(1, 0);
    go(&sm, t + 20000, in);
    in.brake = 2;
    CHECK(go(&sm, t + 100000, in) == 0 && sm.st == AP_ST_COOLDOWN && sm.why == AP_WHY_BRAKE,
          "brake while waiting through UNAVAILABLE stops it");
    t = fire_at(&sm, 2, 4);
    in = car(0, 0);
    CHECK(go(&sm, t + 20000, in) == 0 && sm.st == AP_ST_COOLDOWN && sm.why == AP_WHY_AP,
          "other states during the pull still stop it");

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

static int s_poison;

static void feed_safe(uint8_t *d)
{
    memset(d, 0, 8);
    pack(d, "ESP_status", "ESP_driverBrakeApply", 1);
    observe("ESP_status", d);
}

static void feed(int ap, int stalk, bool das, bool right)
{
    uint8_t d[8];
    if (das) {
        memset(d, 0, sizeof d);
        pack(d, "DAS_status_39B", "DAS_autopilotState", ap);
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
    pack(d, "ESP_status", "ESP_driverBrakeApply", 2); // brake applied
    observe("ESP_status", d);
}

static void tick(int64_t t, int ap, int stalk, bool das, bool right)
{
    g_fake_time_us = t;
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
          "first pull %02X %02X %02X (want 4B 31 00)",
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
    ap_reengage_in_t in;

    // The gates that stay.
    in = car(2, 8);
    in.brake = 2;
    stops(in, AP_WHY_BRAKE, "brake stops it");
    in = car(2, 8);
    in.acc = 3;
    stops(in, AP_WHY_ACC, "ACC off stops it");
    in = car(2, 8);
    in.gear = 3;
    stops(in, AP_WHY_GEAR, "out of Drive stops it");
    in = car(2, 8);
    in.acc = -1;
    stops(in, AP_WHY_STALE, "stale ACC stops it");
    in = car(2, 8);
    in.brake = -1;
    stops(in, AP_WHY_STALE, "stale brake stops it");
    in = car(2, 8);
    in.gear = -1;
    stops(in, AP_WHY_STALE, "stale gear stops it");
    in = car(2, 8);
    in.speed_kph = 5;
    stays(in, "low speed: not a gate any more");
    in = car(2, 8);
    in.blind_l = 1;
    stays(in, "blind spot: not a gate any more");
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
    arm_lane();
    CHECK(s_sent == 1, "a clean lane change sends one 0x229");

    s_poison = 1;
    arm_lane();
    CHECK(s_sent == 0, "a brake after the state machine still blocks 0x229");
    s_poison = 0;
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
    in.stalk = 15;
    go(&sm, t + 20000, in);
    in.ap = 2;
    in.stalk = 0;
    go(&sm, t + 40000, in);
    CHECK(sm.st == AP_ST_ARMED && sm.turn == 4, "an unknown stalk value (15) is not the left side");

    for (int half = 5; half <= 7; half++) {   // DOWN_0_5 .. DOWN_1_5
        ap_reengage_sm_init(&sm);
        sm.mode = 1;
        in = car(3, 4);
        go(&sm, t, in);
        in.stalk = half;
        go(&sm, t + 20000, in);
        in.ap = 2;
        in.stalk = 0;
        go(&sm, t + 40000, in);
        CHECK(sm.st == AP_ST_WATCH && sm.why == AP_WHY_STALK, "half detent left (%d) clears a right latch", half);
    }

    ap_reengage_sm_init(&sm);
    sm.mode = 1;
    in = car(3, 4);
    go(&sm, t, in);
    in.ap = 2;
    in.blind_r = 1;
    CHECK(go(&sm, t + 20000, in) == 0 && sm.st == AP_ST_ARMED,
          "a blind-spot sample at the drop still arms");
    in.stalk = 0;
    CHECK(go(&sm, t + 30000, in) == 0 && sm.st == AP_ST_SETTLE, "settle starts with the blind spot still set");
    CHECK(go(&sm, t + 430000, in) == 3 && sm.st == AP_ST_FIRE, "then the pull");

    ap_reengage_sm_init(&sm);
    sm.mode = 2;
    in = car(3, 0);
    go(&sm, t, in);
    in.ap = 2;
    go(&sm, t + 20000, in);
    CHECK(sm.st == AP_ST_WATCH && sm.why == AP_WHY_STALK && sm.declined, "watch decline: no full stalk");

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
}

// Armed right, lamp blinking (held lit as read_inputs does), half tap from tap to tap_end.
static int blink_and_tap(ap_reengage_sm_t *sm, int64_t blink_end, int64_t restart, int64_t tap, int64_t tap_end)
{
    int64_t t0 = arm_at(sm, 1, 4), lit_at = 0;
    for (int64_t rel = 10000; rel < 8000000; rel += 10000) {
        ap_reengage_in_t in = car(2, rel >= tap && rel < tap_end ? 2 : 0);
        in.lit_r = (rel < blink_end || (restart && rel >= restart)) && (rel / 360000) % 2 == 0;
        if (in.lit_r) lit_at = rel;
        in.lamp_r = in.lit_r || (lit_at && rel - lit_at < AP_REENGAGE_LIT_HOLD_MS * 1000);
        int r = go(sm, t0 + rel, in);
        if (r || sm->st == AP_ST_COOLDOWN) return r;
    }
    return 0;
}

// Armed right, then stalk(rel) and our raw lamp lit(rel) (-1 stale) every 10 ms, with read_inputs' hold.
static int sim(ap_reengage_sm_t *sm, int (*stalk)(int64_t), int (*lit)(int64_t))
{
    int64_t t0 = arm_at(sm, 1, 4), lit_at = 0;
    for (int64_t rel = 10000; rel < 10000000; rel += 10000) {
        ap_reengage_in_t in = car(2, stalk(rel));
        in.lit_r = lit(rel);
        if (in.lit_r > 0) lit_at = rel;
        in.lamp_r = in.lit_r > 0 || (lit_at && rel - lit_at < AP_REENGAGE_LIT_HOLD_MS * 1000);
        int r = go(sm, t0 + rel, in);
        if (r || sm->st == AP_ST_COOLDOWN) return r;
    }
    return 0;
}

static bool phase_lit(int64_t rel) { return (rel / 360000) % 2 == 0; }
static bool within(int64_t rel, int64_t a, int64_t b) { return rel >= a && rel < b; }

// Cancel tap at 2.0 s, a new full detent at 2.5 s blinking to 5 s.
static int s_refull(int64_t r) { return within(r, 2000000, 2150000) ? 2 : within(r, 2500000, 2650000) ? 4 : 0; }
static int l_refull(int64_t r) { return r < 5000000 && phase_lit(r); }
// Two cancel taps in dark phases (2.6 s, 3.3 s), each followed by one more flash (2.88 s, 3.6 s).
static int s_twice(int64_t r) { return within(r, 2600000, 2700000) || within(r, 3300000, 3400000) ? 2 : 0; }
static int l_twice(int64_t r) { return (r < 3240000 || within(r, 3600000, 3960000)) && phase_lit(r); }
// Cancel tap in a dark phase (2.6 s), one more flash (2.88-3.24 s) with a stale frame inside it.
static int s_stale(int64_t r) { return within(r, 2600000, 2700000) ? 2 : 0; }
static int l_stale(int64_t r) { return r < 2520000 ? phase_lit(r) : within(r, 3100000, 3200000) ? -1 : within(r, 2880000, 3240000); }

// A new tap lights the lamp in the same tick, then one OFF frame is lost.
static int s_rise(int64_t r) { return within(r, 1800000, 1900000) ? 2 : 0; }
static int l_rise(int64_t r) { return r < 1080000 ? phase_lit(r) : within(r, 1800000, 2160000) || within(r, 2520000, 3600000); }
// Release of the full detent overshoots to the other side (5) for 50 ms; blinking to 3 s.
static int s_overshoot(int64_t r) { return within(r, 10000, 60000) ? 5 : 0; }
static int l_overshoot(int64_t r) { return r < 3000000 && phase_lit(r); }

static bool stalk_cooldown(const ap_reengage_sm_t *sm, int r)
{
    return r == 0 && sm->st == AP_ST_COOLDOWN && sm->why == AP_WHY_STALK;
}

static void test_cancel_tap_flashes(void)
{
    ap_reengage_sm_t sm;
    // Seen on the car: a half tap either way cancels the blinker, which then lights at most once more.
    CHECK(blink_and_tap(&sm, 2200000, 0, 2000000, 2200000) == 3, "same-side cancel tap in the lit phase: pull");
    CHECK(blink_and_tap(&sm, 2600000, 0, 2300000, 2500000) == 3, "cancel tap in the dark phase, one more flash: pull");
    CHECK(blink_and_tap(&sm, 3000000, 0, 10000, 100000) == 3,
          "release through the half detent is no tap: the blinker may keep going");
    CHECK(stalk_cooldown(&sm, blink_and_tap(&sm, 8000000, 0, 2300000, 2500000)),
          "the tap was a new signal (keeps blinking): cooldown");
    CHECK(stalk_cooldown(&sm, blink_and_tap(&sm, 8000000, 0, 2000000, 8000000)), "half detent held, blinking on: cooldown");
    CHECK(stalk_cooldown(&sm, blink_and_tap(&sm, 1500000, 1900000, 1900000, 2000000)),
          "tap just after the blinker ended (lamp still held) that starts blinking: cooldown");
    CHECK(sim(&sm, s_refull, l_refull) == 3, "a new full detent after a cancel tap ends the watch: pull");
    CHECK(sim(&sm, s_twice, l_twice) == 3, "two cancel taps, one more flash each: pull");
    CHECK(sim(&sm, s_stale, l_stale) == 3, "a stale lamp frame is not a dark lamp: pull");
    CHECK(stalk_cooldown(&sm, sim(&sm, s_rise, l_rise)),
          "a tap that lights the lamp counts that flash, even with a lost OFF frame: cooldown");
    CHECK(sim(&sm, s_overshoot, l_overshoot) == 3, "an overshoot on release starts no watch: pull");
}

// Full push right at 0, released at 0.2 s; lamp_r (held) on until lamp_off; Autosteer drops at drop.
static int64_t s_tap_at;   // a same-side half tap (2) for 100 ms from here, if set
static bool s_hazard;      // left lamp lit too

static ap_reengage_st_t late_drop(int64_t lamp_off, int64_t relit, int64_t drop)
{
    ap_reengage_sm_t sm;
    ap_reengage_in_t in = car(3, 4);
    int64_t t = 1000000;
    ap_reengage_sm_init(&sm);
    sm.mode = 1;
    for (int64_t rel = 0; rel <= drop; rel += 10000) {
        in.stalk = rel < 200000 ? 4 : s_tap_at && rel >= s_tap_at && rel < s_tap_at + 100000 ? 2 : 0;
        in.lamp_r = rel >= 200000 && (rel < lamp_off || (relit && rel >= relit));
        in.lamp_l = s_hazard && in.lamp_r;
        in.ap = rel < drop ? 3 : 1;
        go(&sm, t + rel, in);
    }
    return sm.st;
}

static void test_late_drop(void)
{
    // Seen on the car: blinker on, staying in the lane, Autosteer dropped 2.8 s after the release.
    CHECK(late_drop(10000000, 0, 3000000) == AP_ST_ARMED, "drop 2.8 s after release, blinker still on: armed");
    CHECK(late_drop(1500000, 0, 3000000) == AP_ST_WATCH, "drop 2.8 s after release, blinker off: not armed");
    CHECK(late_drop(1500000, 0, 2000000) == AP_ST_ARMED, "drop within 2 s of release, blinker off: armed");
    // lamp_r here is the held value: off means dark for over AP_REENGAGE_LIT_HOLD_MS.
    CHECK(late_drop(2400000, 2700000, 3000000) == AP_ST_WATCH,
          "blinker off past the latch, then on again: that push no longer counts");
    CHECK(late_drop(10000000, 0, 7000000) == AP_ST_ARMED, "drop 6.8 s into the signal: armed");
    CHECK(late_drop(10000000, 0, 9000000) == AP_ST_WATCH, "drop 8.8 s into the signal: not armed");
    s_tap_at = 1800000;   // full push, then a same-side half tap: a new signal
    CHECK(late_drop(10000000, 0, 3000000) == AP_ST_WATCH, "a same-side half tap after the release ends the latch");
    s_tap_at = 0;
    s_hazard = true;
    CHECK(late_drop(10000000, 0, 3000000) == AP_ST_WATCH, "hazards do not extend the latch");
    s_hazard = false;
}

// Half tap left with no blinker before it; Autosteer drops at `drop`.
static int64_t s_tap2_from, s_tap2_to;   // a second half tap left, if set
static int64_t s_lamp_from = 100000;

static int half_lane_change(int64_t tap_end, int64_t lamp_end, int64_t drop)
{
    ap_reengage_sm_t sm;
    ap_reengage_sm_init(&sm);
    sm.mode = 1;
    for (int64_t rel = 0; rel < 10000000; rel += 10000) {
        bool tap = rel < tap_end || (rel >= s_tap2_from && rel < s_tap2_to);
        ap_reengage_in_t in = car(rel < drop ? 3 : 2, tap ? 6 : 0);
        in.lamp_l = rel >= s_lamp_from && rel < lamp_end;
        in.lit_l = in.lamp_l && phase_lit(rel - s_lamp_from);
        int r = go(&sm, 1000000 + rel, in);
        if (r) return r;
        if (sm.st == AP_ST_COOLDOWN) return -1;
    }
    return sm.st == AP_ST_WATCH ? -2 : 0;
}

static void test_half_tap_lane_change(void)
{
    // Seen on the car: half tap left, Autosteer dropped 0.16 s later.
    CHECK(half_lane_change(110000, 2300000, 160000) == 3, "half-tap lane change: re-engaged after the blinker");
    CHECK(half_lane_change(3000000, 3100000, 2500000) == 3, "half detent held, drop while held: re-engaged");
    CHECK(half_lane_change(3000000, 3100000, 160000) == 3, "half detent held 3 s after the drop is the signal: re-engaged");
    CHECK(half_lane_change(110000, 3500000, 2500000) == 3, "drop 2.4 s after the tap, blinker still on: re-engaged");
    CHECK(half_lane_change(110000, 1000000, 2500000) == -2, "drop 2.4 s after the tap, blinker off: not armed");
    s_tap2_from = 300000;   // a second tap 0.2 s after the first, then the blinker keeps going: a new signal
    s_tap2_to = 400000;
    CHECK(half_lane_change(110000, 5000000, 160000) == -1, "a half-tap arm has no release grace: a new tap is watched");
    s_tap2_from = s_tap2_to = 0;
    s_lamp_from = 300000;   // Autosteer drops before the lamp lights, stalk still held
    CHECK(half_lane_change(3000000, 3300000, 160000) == 3, "the held arming tap before its lamp lights: re-engaged");
    s_lamp_from = 100000;

    ap_reengage_sm_t sm;
    ap_reengage_in_t in;
    ap_reengage_sm_init(&sm);
    sm.mode = 1;
    in = car(3, 1);   // a brush to UP_0_5: the car does not signal
    go(&sm, 0, in);
    in.stalk = 0;
    go(&sm, 100000, in);
    in.ap = 2;
    go(&sm, 200000, in);
    CHECK(sm.st == AP_ST_WATCH, "a brush to the 0.5 position does not arm");

    ap_reengage_sm_init(&sm);
    sm.mode = 1;
    in = car(3, 6);   // half-tap lane change left
    go(&sm, 0, in);
    in.stalk = 0;
    in.lamp_l = 1;
    go(&sm, 100000, in);
    in.stalk = 6;     // 300 ms later a second half tap left, blinker on: a cancel
    go(&sm, 400000, in);
    in.stalk = 0;
    go(&sm, 500000, in);
    in.ap = 2;
    go(&sm, 600000, in);
    CHECK(sm.st == AP_ST_WATCH, "a cancel tap soon after a half-tap signal ends it");

    ap_reengage_sm_init(&sm);
    sm.mode = 1;
    in = car(3, 0);
    go(&sm, 0, in);
    in.ap = 1;        // Autosteer drops with no signal
    go(&sm, 100000, in);
    in.stalk = 2;     // then a half tap for a manual lane change
    go(&sm, 300000, in);
    CHECK(sm.st != AP_ST_ARMED, "a half tap after Autosteer dropped does not arm");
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
    test_cancel_tap_flashes();
    test_late_drop();
    test_half_tap_lane_change();
    test_tick();
    test_can_gates();
    printf("%s\n", g_fail ? "TESTS FAILED" : "ALL TESTS PASSED");
    return g_fail ? 1 : 0;
}
