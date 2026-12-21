// Re-engage stock Autosteer after a lane change drops it: one or two down-pulls on 0x229.

#include "ap_reengage.h"
#include "automation.h"
#include "dbc.h"
#include "vehicle_control.h"

#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "nvs.h"
#include <string.h>

static const char *TAG = "ap_reengage";

#define NVS_NS   "ap_reengage"
#define NVS_KEY  "mode"
#define BUS_CH   0
#define BUS_VEH  1

#define DAS_FRESH_MS   1500 // 0x39B bus 1, ~490 ms
#define ACC_FRESH_MS   120  // 0x2B9 bus 0, 40 ms
#define DI_FRESH_MS    200
#define STALK_FRESH_MS 150  // 0x249, 50 ms
#define LAMP_FRESH_MS  1500 // lamps arrive on change
#define TX_FRESH_MS    180  // the car's 0x229, 100 ms
#define PULL_MAX_US    2000000 // a pull takes ~0.5 s; a longer clock is a fault

static portMUX_TYPE s_lock = portMUX_INITIALIZER_UNLOCKED;
static volatile uint8_t s_mode;
static ap_reengage_sm_t s_sm;
static can_follow_t s_follow;
static bool s_filling;
static int64_t s_last_tx_us;
static int s_tx_sent, s_tx_blocked; // 0x229 frames sent / refused by safe_to_pull() this arm
static int64_t s_lit_us[2];

// Test hook: runs just before a pull is sent. Undefined on the firmware.
extern void ap_reengage_pre_tx_hook(void) __attribute__((weak));

static bool ap_is_active(int ap)
{
    // 3 nominal, 4 restricted, 5 nav, 6 FSD.
    return ap == 3 || ap == 4 || ap == 5 || ap == 6;
}

static bool stalk_full(int stalk)
{
    return stalk == 4 || stalk == 8; // UP_2 right, DOWN_2 left
}

// 1-4 up (right), 5-8 down (left), 0 idle.
static int stalk_side(int stalk)
{
    if (stalk >= 1 && stalk <= 4) return 1;
    if (stalk >= 5 && stalk <= 8) return -1;
    return 0;
}

static bool stalk_half(int stalk) { return stalk_side(stalk) && !stalk_full(stalk); }

static void note_cancel(ap_reengage_sm_t *sm, int64_t now, const ap_reengage_in_t *in)
{
    if (in->brake >= 0 && in->brake != 1) sm->cancel_brake_us = now;
    // The driver's gear stalk; our own pull is never cached.
    if (in->gear_stalk >= 1 && in->gear_stalk <= 4) sm->cancel_stalk_us = now;
}

static bool cancel_recent(const ap_reengage_sm_t *sm, int64_t now, ap_reengage_why_t *why)
{
    int64_t limit = (int64_t)AP_REENGAGE_CANCEL_LATCH_MS * 1000;
    if (sm->cancel_brake_us && now - sm->cancel_brake_us <= limit) {
        *why = AP_WHY_BRAKE;
        return true;
    }
    if (sm->cancel_stalk_us && now - sm->cancel_stalk_us <= limit) {
        *why = AP_WHY_STALK;
        return true;
    }
    return false;
}

static bool lamps_off(const ap_reengage_in_t *in)
{
    return in->lamp_l == 0 && in->lamp_r == 0;
}

static bool blinker_off(const ap_reengage_in_t *in)
{
    return in->stalk == 0 && lamps_off(in);
}

static bool arm_ok(const ap_reengage_in_t *in, ap_reengage_why_t *why)
{
    if (in->acc < 0 || in->gear < 0 || in->brake < 0) { *why = AP_WHY_STALE; return false; }
    if (in->acc != 4) { *why = AP_WHY_ACC; return false; }
    if (in->gear != 4) { *why = AP_WHY_GEAR; return false; }
    if (in->brake != 1) { *why = AP_WHY_BRAKE; return false; }
    return true;
}

static bool gates(const ap_reengage_in_t *in, int turn, ap_reengage_why_t *why)
{
    if (!arm_ok(in, why)) return false;
    if (in->stalk < 0) { *why = AP_WHY_STALE; return false; }
    if (turn != 4 && turn != 8) { *why = AP_WHY_STALK; return false; }
    return true;
}

static void cooldown(ap_reengage_sm_t *sm, ap_reengage_why_t why)
{
    sm->st = AP_ST_COOLDOWN;
    sm->why = why;
    sm->glitch_us = 0;
    sm->was_active = false;
    sm->stalk_latched = 0;
    sm->half_held = false;
}

// UNAVAILABLE (1) waits, AVAILABLE (2) continues, anything else stops.
static bool ap_waiting(ap_reengage_sm_t *sm, int ap, bool *waiting)
{
    *waiting = false;
    if (ap < 0) { cooldown(sm, AP_WHY_STALE); return false; }
    if (ap_is_active(ap)) { cooldown(sm, AP_WHY_ACTIVE); return false; }
    if (ap == 1) { *waiting = true; return true; }
    if (ap != 2) { cooldown(sm, AP_WHY_AP); return false; }
    return true;
}

static void enter_armed(ap_reengage_sm_t *sm, int64_t now, int turn)
{
    sm->st = AP_ST_ARMED;
    sm->why = AP_WHY_NONE;
    sm->turn = turn;
    sm->arm_us = now;
    sm->full_us = now;
    sm->glitch_us = 0;
    sm->was_active = false;
    sm->stalk_latched = 0;
    sm->attempts = 0;
    sm->budget_us = 0;
    sm->tap_flashes = -1;
    sm->tap_held = false;
    sm->lamp_lit = false;
    sm->half_held = false;
    sm->lamp_rise_us = 0;
}

static int pull_gear(int mode, int elapsed_ms, bool *done)
{
    const int d1 = AP_REENGAGE_PULL_DOWN1_MS;
    const int d2 = AP_REENGAGE_PULL_DOWN2_MS;
    int t = elapsed_ms < 0 ? 0 : elapsed_ms;
    *done = false;
    if (t < d1) return 3;
    t -= d1;
    if (t < d2) return 4;
    t -= d2;
    if (mode != 2) { *done = true; return 0; }
    if (t < AP_REENGAGE_PULL_GAP_MS) return 0;
    t -= AP_REENGAGE_PULL_GAP_MS;
    if (t < d1) return 3;
    t -= d1;
    if (t < d2) return 4;
    *done = true;
    return 0;
}

static bool budget_spent(const ap_reengage_sm_t *sm, int64_t now)
{
    return sm->budget_us && now - sm->budget_us >= (int64_t)AP_REENGAGE_RETRY_BUDGET_MS * 1000;
}

static bool pull_ok(ap_reengage_sm_t *sm, int64_t now, const ap_reengage_in_t *in, bool unavailable_ok)
{
    ap_reengage_why_t why = AP_WHY_NONE;
    if (in->ap != 2 && !(unavailable_ok && in->ap == 1)) {
        cooldown(sm, in->ap < 0 ? AP_WHY_STALE : ap_is_active(in->ap) ? AP_WHY_ACTIVE : AP_WHY_AP);
        return false;
    }
    if (!gates(in, sm->turn, &why) || cancel_recent(sm, now, &why)) {
        cooldown(sm, why);
        return false;
    }
    if (!blinker_off(in)) {
        cooldown(sm, AP_WHY_STALK);
        return false;
    }
    return true;
}

// After UNAVAILABLE: retry once AVAILABLE holds for the settle time.
static void wait_for_available(ap_reengage_sm_t *sm, int64_t now)
{
    sm->retry_us = now - (int64_t)(AP_REENGAGE_RETRY_WAIT_MS - AP_REENGAGE_SETTLE_MS) * 1000;
}

static int step_fire(ap_reengage_sm_t *sm, int64_t now, const ap_reengage_in_t *in)
{
    bool done = false;
    int gear;
    int64_t age;
    if (!in->stalk_tx_ok) { cooldown(sm, AP_WHY_TX); return 0; }
    if (!pull_ok(sm, now, in, true)) return 0;
    if (in->ap == 1) {  // UNAVAILABLE mid-pull: stop, retry once AVAILABLE again
        if (++sm->attempts >= AP_REENGAGE_MAX_RETRIES) { cooldown(sm, AP_WHY_AP); return 0; }
        sm->st = AP_ST_RETRY;
        wait_for_available(sm, now);
        return 0;
    }
    if (budget_spent(sm, now)) { cooldown(sm, AP_WHY_DONE); return 0; }
    age = now - sm->fire_us;
    if (age < 0 || age > PULL_MAX_US) { cooldown(sm, AP_WHY_DONE); return 0; }
    gear = pull_gear(sm->mode, (int)(age / 1000), &done);
    if (!done) return gear;
    sm->attempts++;
    if (sm->attempts >= AP_REENGAGE_MAX_RETRIES) { cooldown(sm, AP_WHY_DONE); return 0; }
    sm->st = AP_ST_RETRY;
    sm->retry_us = now;
    return 0;
}

static int step_retry(ap_reengage_sm_t *sm, int64_t now, const ap_reengage_in_t *in)
{
    if (now - sm->arm_us >= (int64_t)AP_REENGAGE_ARM_MS * 1000) { cooldown(sm, AP_WHY_TIMEOUT); return 0; }
    if (budget_spent(sm, now)) { cooldown(sm, AP_WHY_DONE); return 0; }
    if (!pull_ok(sm, now, in, true)) return 0;
    if (!in->stalk_tx_ok) { cooldown(sm, AP_WHY_TX); return 0; }
    if (in->ap == 1) { wait_for_available(sm, now); return 0; }
    if (now - sm->retry_us < (int64_t)AP_REENGAGE_RETRY_WAIT_MS * 1000) return 0;
    sm->st = AP_ST_FIRE;
    sm->fire_us = now;
    return step_fire(sm, now, in);
}

// Full detent on our side, or its half detent just after it (the stalk passing on release).
static bool same_side(ap_reengage_sm_t *sm, int64_t now, int stalk)
{
    if (stalk == sm->turn) {
        sm->full_us = now;
        sm->tap_flashes = -1;   // a new full detent: blinking is expected again
    }
    return stalk == sm->turn ||
           (stalk_half(stalk) && stalk_side(stalk) == stalk_side(sm->turn) &&
            now - sm->full_us < (int64_t)AP_REENGAGE_RELEASE_MS * 1000);
}

static int own_lamp(const ap_reengage_in_t *in, int turn) { return turn == 8 ? in->lamp_l : in->lamp_r; }
static int other_lamp(const ap_reengage_in_t *in, int turn) { return turn == 8 ? in->lamp_r : in->lamp_l; }
static int own_lit(const ap_reengage_in_t *in, int turn) { return turn == 8 ? in->lit_l : in->lit_r; }

// Half tap either way while only our blinker is lit: it cancels the blinker, not a new signal.
static bool blinker_cancel_tap(const ap_reengage_in_t *in, int turn)
{
    return own_lamp(in, turn) > 0 && other_lamp(in, turn) <= 0 && stalk_half(in->stalk);
}

// A new cancel tap restarts the count.
static void watch_tap(ap_reengage_sm_t *sm, int64_t now)
{
    if (now - sm->full_us < (int64_t)AP_REENGAGE_RELEASE_MS * 1000) return;  // still the release
    if (!sm->tap_held) {
        sm->tap_flashes = sm->lamp_rise_us && now - sm->lamp_rise_us < (int64_t)AP_REENGAGE_TAP_RISE_MS * 1000;
    }
    sm->tap_held = true;
}

// True at our lamp's second flash after a cancel tap: a cancel allows one, a new signal keeps blinking.
static bool track_tap(ap_reengage_sm_t *sm, int64_t now, const ap_reengage_in_t *in)
{
    if (!stalk_half(in->stalk)) sm->tap_held = false;
    int lit = own_lit(in, sm->turn);
    if (lit >= 0) {   // stale: keep the last state rather than see a dark lamp
        if (lit > 0 && !sm->lamp_lit) {
            sm->lamp_rise_us = now;
            if (sm->tap_flashes >= 0) sm->tap_flashes++;
        }
        sm->lamp_lit = lit > 0;
    }
    return sm->tap_flashes >= 2;
}

static int step_settle(ap_reengage_sm_t *sm, int64_t now, const ap_reengage_in_t *in)
{
    ap_reengage_why_t why = AP_WHY_NONE;
    bool waiting = false;
    if (now - sm->arm_us >= (int64_t)AP_REENGAGE_ARM_MS * 1000) { cooldown(sm, AP_WHY_TIMEOUT); return 0; }
    if (!ap_waiting(sm, in->ap, &waiting)) return 0;
    if (!gates(in, sm->turn, &why) || cancel_recent(sm, now, &why)) { cooldown(sm, why); return 0; }
    if (track_tap(sm, now, in)) { cooldown(sm, AP_WHY_STALK); return 0; }
    if (waiting) { sm->st = AP_ST_ARMED; return 0; }
    if (same_side(sm, now, in->stalk)) { sm->st = AP_ST_ARMED; return 0; }
    if (blinker_cancel_tap(in, sm->turn)) { watch_tap(sm, now); sm->st = AP_ST_ARMED; return 0; }
    if (in->stalk != 0) { cooldown(sm, AP_WHY_STALK); return 0; }
    if (!lamps_off(in)) { sm->st = AP_ST_ARMED; return 0; }
    if (now - sm->settle_us >= (int64_t)AP_REENGAGE_SETTLE_MS * 1000) {
        sm->st = AP_ST_FIRE;
        sm->fire_us = now;
        if (!sm->budget_us) sm->budget_us = now;
        sm->glitch_us = 0;
        return step_fire(sm, now, in);
    }
    return 0;
}

static int step_armed(ap_reengage_sm_t *sm, int64_t now, const ap_reengage_in_t *in)
{
    ap_reengage_why_t why = AP_WHY_NONE;
    bool waiting = false;
    if (now - sm->arm_us >= (int64_t)AP_REENGAGE_ARM_MS * 1000) { cooldown(sm, AP_WHY_TIMEOUT); return 0; }
    if (!ap_waiting(sm, in->ap, &waiting)) return 0;
    if (!gates(in, sm->turn, &why)) { cooldown(sm, why); return 0; }
    if (track_tap(sm, now, in)) { cooldown(sm, AP_WHY_STALK); return 0; }
    bool held = sm->tap_held && stalk_side(in->stalk) == stalk_side(sm->turn);   // still the arming tap
    if (in->stalk != 0 && !same_side(sm, now, in->stalk) && !held) {
        if (!blinker_cancel_tap(in, sm->turn)) { cooldown(sm, AP_WHY_STALK); return 0; }
        watch_tap(sm, now);
    }
    if (other_lamp(in, sm->turn) > 0) { cooldown(sm, AP_WHY_STALK); return 0; }  // signalling the other way
    if (!waiting && blinker_off(in)) {
        sm->st = AP_ST_SETTLE;
        sm->settle_us = now;
    }
    return 0;
}

// A full detent, or a half tap that started with no blinker on (with one on, it cancels it).
static void note_stalk(ap_reengage_sm_t *sm, int64_t now, const ap_reengage_in_t *in, bool active)
{
    int side = stalk_side(in->stalk);
    int latched = stalk_side(sm->stalk_latched);
    int64_t age = now - sm->stalk_latched_us;
    if (stalk_full(in->stalk)) {
        sm->stalk_latched = in->stalk;
        sm->stalk_latched_us = now;
        sm->latch_full = true;
        return;
    }
    if (side && latched && side != latched) {   // the other way
        sm->stalk_latched = 0;
        return;
    }
    if (side && !sm->half_dark) {               // a cancel tap, unless our full detent's release
        if (latched && !(sm->latch_full && age <= (int64_t)AP_REENGAGE_RELEASE_MS * 1000)) sm->stalk_latched = 0;
        return;
    }
    if (side && active && !latched && (in->stalk == 2 || in->stalk == 6)) {   // UP_1 / DOWN_1, not a brush
        sm->stalk_latched = side > 0 ? 4 : 8;
        sm->stalk_latched_us = now;
        sm->latch_full = false;
        return;
    }
    if (latched && age > (int64_t)AP_REENGAGE_STALK_LATCH_MS * 1000) {
        // Autosteer can drop seconds into the signal when the car stays in its lane.
        bool signalling = own_lamp(in, sm->stalk_latched) == 1 && other_lamp(in, sm->stalk_latched) == 0 &&
                          age <= (int64_t)AP_REENGAGE_SIGNAL_MS * 1000;
        if (!signalling) sm->stalk_latched = 0;
    }
}

// Runs under s_lock: no logging here.
static void watch_decline(ap_reengage_sm_t *sm, ap_reengage_why_t why)
{
    sm->was_active = false;
    sm->glitch_us = 0;
    sm->stalk_latched = 0;
    sm->why = why;
    sm->declined = true;
}

static int step_watch(ap_reengage_sm_t *sm, int64_t now, const ap_reengage_in_t *in)
{
    ap_reengage_why_t why = AP_WHY_NONE;
    int turn;
    // Was a blinker on when this tap started?
    if (stalk_half(in->stalk) && !sm->half_held) sm->half_dark = lamps_off(in);
    sm->half_held = stalk_half(in->stalk);
    if (ap_is_active(in->ap)) {
        sm->was_active = true;
        sm->glitch_us = 0;
        note_stalk(sm, now, in, true);
        return 0;
    }
    if ((in->ap == 1 || in->ap == 2) && sm->was_active) {
        note_stalk(sm, now, in, false);
        turn = sm->stalk_latched;   // set and expired by note_stalk
        if (turn && cancel_recent(sm, now, &why)) {
            watch_decline(sm, why);
            return 0;
        }
        if (turn && arm_ok(in, &why)) {
            enter_armed(sm, now, turn);
            sm->tap_held = stalk_half(in->stalk);   // a half detent still held is the signal, not a cancel
            if (!sm->latch_full) sm->full_us = 0;   // a half tap has no full-detent release
            return 0;
        }
        if (turn) {
            watch_decline(sm, why);
            return 0;
        }
        // No full detent yet; ap 1 can still be a short dip.
        if (in->ap == 1) {
            if (sm->glitch_us == 0) sm->glitch_us = now;
            if (now - sm->glitch_us > (int64_t)AP_REENGAGE_GLITCH_MS * 1000) {
                watch_decline(sm, AP_WHY_STALK);
            }
            return 0;
        }
        watch_decline(sm, AP_WHY_STALK);
        return 0;
    }
    if (in->ap != 1 && in->ap != 2) {
        sm->was_active = false;
        sm->glitch_us = 0;
        sm->stalk_latched = 0;
    }
    return 0;
}

void ap_reengage_sm_init(ap_reengage_sm_t *sm)
{
    memset(sm, 0, sizeof(*sm));
    sm->tap_flashes = -1;
}

void ap_reengage_sm_reset(ap_reengage_sm_t *sm)
{
    int mode = sm->mode;
    ap_reengage_sm_init(sm);
    sm->mode = mode;
}

int ap_reengage_sm_step(ap_reengage_sm_t *sm, int64_t now_us, const ap_reengage_in_t *in)
{
    if (!sm || !in) return 0;
    if (sm->mode != 1 && sm->mode != 2) {
        ap_reengage_sm_reset(sm);
        return 0;
    }
    note_cancel(sm, now_us, in);
    switch (sm->st) {
    case AP_ST_ARMED:    return step_armed(sm, now_us, in);
    case AP_ST_SETTLE:   return step_settle(sm, now_us, in);
    case AP_ST_FIRE:     return step_fire(sm, now_us, in);
    case AP_ST_RETRY:    return step_retry(sm, now_us, in);
    case AP_ST_COOLDOWN:
        if (ap_is_active(in->ap)) {
            sm->st = AP_ST_WATCH;
            sm->was_active = true;
            sm->glitch_us = 0;
        }
        return 0;
    case AP_ST_WATCH:
    default:
        return step_watch(sm, now_us, in);
    }
}

static int raw_fresh(uint8_t bus, const char *msg, const char *sig, uint32_t age_ms)
{
    double v;
    if (!can_msg_fresh(msg, age_ms) || can_get(bus, msg, sig, &v, false) != ESP_OK) return -1;
    return (int)v;
}

static void read_inputs(ap_reengage_in_t *in)
{
    memset(in, 0, sizeof(*in));
    in->ap = raw_fresh(BUS_VEH, "DAS_status_39B", "DAS_autopilotState", DAS_FRESH_MS);
    in->acc = raw_fresh(BUS_CH, "DAS_control", "DAS_accState", ACC_FRESH_MS);
    in->gear = raw_fresh(BUS_CH, "DI_systemStatus", "DI_gear", DI_FRESH_MS);
    // 1 = not applied. Not DI_brakePedalState (0x118): it reads 2 with the pedal up.
    in->brake = raw_fresh(BUS_CH, "ESP_status", "ESP_driverBrakeApply", AP_REENGAGE_ESP_FRESH_MS);
    // The car's own frame only: can_send does not write the cache, and a pull is 3 or 4.
    in->gear_stalk = raw_fresh(BUS_VEH, "SCCM_rightStalk", "SCCM_gearStalkStatus", TX_FRESH_MS);
    in->stalk = raw_fresh(BUS_VEH, "SCCM_leftStalk", "SCCM_turnIndicatorStalkStatus", STALK_FRESH_MS);
    in->lamp_l = raw_fresh(BUS_VEH, "VCLEFT_lightStatus", "VCLEFT_turnSignalStatus", LAMP_FRESH_MS);
    in->lamp_r = raw_fresh(BUS_VEH, "VCRIGHT_lightStatus", "VCRIGHT_turnSignalStatus", LAMP_FRESH_MS);
    in->lit_l = in->lamp_l;
    in->lit_r = in->lamp_r;
    {
        int64_t now = esp_timer_get_time();
        int *lamp[2] = { &in->lamp_l, &in->lamp_r };
        for (int i = 0; i < 2; i++) {
            if (*lamp[i] > 0) s_lit_us[i] = now;
            else if (*lamp[i] == 0 && s_lit_us[i] && now - s_lit_us[i] < AP_REENGAGE_LIT_HOLD_MS * 1000) *lamp[i] = 1;
        }
    }
    in->stalk_tx_ok = can_msg_fresh("SCCM_rightStalk", TX_FRESH_MS);
}

// Shown in log lines only, so read just before one prints.
static void read_log_extras(ap_reengage_in_t *in)
{
    double kph;
    in->blind_l = raw_fresh(BUS_VEH, "DAS_status_39B", "DAS_blindSpotRearLeft", DAS_FRESH_MS);
    in->blind_r = raw_fresh(BUS_VEH, "DAS_status_39B", "DAS_blindSpotRearRight", DAS_FRESH_MS);
    if (!can_msg_fresh("DI_speed", DI_FRESH_MS) || can_get(BUS_CH, "DI_speed", "DI_vehicleSpeed", &kph, true) != ESP_OK ||
        kph < 0.0 || kph > 250.0) {
        in->speed_kph = -1;
    } else {
        in->speed_kph = kph;
    }
}

// A pull can shift into Drive: read every gate again right before the frame.
static bool safe_to_pull(int turn)
{
    ap_reengage_in_t in;
    ap_reengage_why_t why;
    read_inputs(&in);
    return in.ap == 2 && gates(&in, turn, &why) && blinker_off(&in) && in.stalk_tx_ok && in.gear_stalk == 0;
}

static void send_gear(int gear, int turn)
{
    int64_t now = esp_timer_get_time();
    bool opened, fill;
    if (s_mode == 0 || (gear != 3 && gear != 4)) return;
    if (!safe_to_pull(turn)) { s_tx_blocked++; return; }
    opened = can_follow_due("SCCM_rightStalk", &s_follow);
    fill = !opened && s_filling && can_msg_clear("SCCM_rightStalk") && now - s_last_tx_us >= 10000;
    if (!opened && !fill) return;
    if (opened) {
        dbc_counter_seed_from_bus(BUS_VEH, "SCCM_rightStalk");
        s_filling = true;
    }
    if (can_send(BUS_VEH, "SCCM_rightStalk", "SCCM_gearStalkStatus", gear, false) == ESP_OK) {
        s_last_tx_us = now;
        s_tx_sent++;
    }
}

static const char *why_name(ap_reengage_why_t why)
{
    switch (why) {
    case AP_WHY_ACC: return "acc";
    case AP_WHY_GEAR: return "gear";
    case AP_WHY_BRAKE: return "brake";
    case AP_WHY_STALE: return "stale";
    case AP_WHY_TIMEOUT: return "timeout";
    case AP_WHY_ACTIVE: return "re-engaged";
    case AP_WHY_AP: return "autopilot";
    case AP_WHY_STALK: return "stalk";
    case AP_WHY_TX: return "stalk tx";
    case AP_WHY_DONE: return "done";
    default: return "none";
    }
}

static const char *mode_name(uint8_t mode)
{
    return mode == 1 ? "single" : mode == 2 ? "double" : "off";
}

static void load_mode(void)
{
    nvs_handle_t nvs;
    uint8_t mode = 0;
    if (nvs_open(NVS_NS, NVS_READONLY, &nvs) == ESP_OK) {
        if (nvs_get_u8(nvs, NVS_KEY, &mode) != ESP_OK || mode > 2) mode = 0;
        nvs_close(nvs);
    }
    s_mode = mode;
    s_sm.mode = mode;
}

static void save_mode(uint8_t mode)
{
    nvs_handle_t nvs;
    esp_err_t err = nvs_open(NVS_NS, NVS_READWRITE, &nvs);
    if (err == ESP_OK) {
        err = nvs_set_u8(nvs, NVS_KEY, mode);
        if (err == ESP_OK) err = nvs_commit(nvs);
        nvs_close(nvs);
    }
    if (err != ESP_OK) ESP_LOGW(TAG, "failed to persist mode");
}

static void ap_reengage_init(automation_t *self)
{
    (void)self;
    ap_reengage_sm_init(&s_sm);
    load_mode();
    ESP_LOGI(TAG, "ready (%s)", mode_name(s_mode));
}

static void log_decline(ap_reengage_why_t why, const ap_reengage_in_t *in)
{
    ESP_LOGI(TAG, "watch: autosteer dropped, not armed (%s) ap=%d stalk=%d acc=%d gear=%d kph=%d brake=%d",
             why_name(why), in->ap, in->stalk, in->acc, in->gear, (int)in->speed_kph, in->brake);
}

static void ap_reengage_on_tick(automation_t *self)
{
    ap_reengage_in_t in;
    ap_reengage_st_t before, st;
    ap_reengage_why_t why;
    int gear, turn;
    bool firing, declined;
    (void)self;
    if (s_mode == 0) {
        // Off: stay reset, skip the CAN reads.
        portENTER_CRITICAL(&s_lock);
        ap_reengage_sm_reset(&s_sm);
        portEXIT_CRITICAL(&s_lock);
        return;
    }
    read_inputs(&in);
    portENTER_CRITICAL(&s_lock);
    if (s_mode == 0) {
        ap_reengage_sm_reset(&s_sm);
        portEXIT_CRITICAL(&s_lock);
        return;
    }
    before = s_sm.st;
    s_sm.mode = s_mode;
    gear = ap_reengage_sm_step(&s_sm, esp_timer_get_time(), &in);
    st = s_sm.st;
    why = s_sm.why;
    turn = s_sm.turn;
    firing = st == AP_ST_FIRE;
    declined = s_sm.declined;
    s_sm.declined = false;
    portEXIT_CRITICAL(&s_lock);
    // All logging after the unlock.
    if (declined || st != before) read_log_extras(&in);
    if (declined) log_decline(why, &in);
    if (before == AP_ST_WATCH && st != AP_ST_WATCH) {
        s_tx_sent = 0; // counts cover the whole arm, retries included
        s_tx_blocked = 0;
    }
    if (firing && before != AP_ST_FIRE) {
        s_follow = (can_follow_t){ 0 };
        s_filling = false;
        s_last_tx_us = 0;
    }
    if (st != before) {
        if (st == AP_ST_ARMED && before == AP_ST_WATCH) { // not again on each SETTLE -> ARMED
            ESP_LOGI(TAG, "armed (%s) ap=%d acc=%d kph=%d", turn == 8 ? "left" : "right", in.ap, in.acc,
                     (int)in.speed_kph);
        } else if (st == AP_ST_FIRE) {
            ESP_LOGW(TAG, "pulling (%s)", mode_name(s_mode));
        } else if (st == AP_ST_RETRY && in.ap == 1) {
            ESP_LOGI(TAG, "autosteer unavailable mid-pull, retry when available (sent=%d)", s_tx_sent);
        } else if (st == AP_ST_COOLDOWN) {
            ESP_LOGW(TAG, "%s (%s) sent=%d blocked=%d ap=%d acc=%d gear=%d kph=%d brake=%d stalk=%d lamps=%d/%d "
                     "blind=%d/%d tx=%d",
                     why == AP_WHY_DONE ? "pull done" : "stopped", why_name(why), s_tx_sent, s_tx_blocked,
                     in.ap, in.acc, in.gear, (int)in.speed_kph, in.brake, in.stalk, in.lamp_l, in.lamp_r,
                     in.blind_l, in.blind_r, in.stalk_tx_ok);
        }
    }
    if (!firing || (gear != 3 && gear != 4)) return;
    portENTER_CRITICAL(&s_lock);
    firing = s_mode != 0 && s_sm.st == AP_ST_FIRE;
    portEXIT_CRITICAL(&s_lock);
    if (firing) {
        if (ap_reengage_pre_tx_hook) ap_reengage_pre_tx_hook();
        send_gear(gear, turn);
    }
}

static void ap_reengage_on_config(automation_t *self, uint8_t opcode, uint16_t value)
{
    uint8_t mode;
    bool changed;
    (void)self;
    if (opcode != VC_CMD_AP_REENGAGE || value > 2) return;
    mode = (uint8_t)value;
    portENTER_CRITICAL(&s_lock);
    changed = s_mode != mode;
    if (changed) {
        s_mode = mode;
        s_sm.mode = mode;
        ap_reengage_sm_reset(&s_sm);
    }
    portEXIT_CRITICAL(&s_lock);
    if (!changed) return;
    ESP_LOGW(TAG, "mode %s", mode_name(mode));
    save_mode(mode);
}

automation_t ap_reengage_automation = {
    .name           = "ap_reengage",
    .tick_period_ms = 10,
    .init           = ap_reengage_init,
    .on_tick        = ap_reengage_on_tick,
    .on_config      = ap_reengage_on_config,
};
