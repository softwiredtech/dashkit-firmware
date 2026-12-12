// Re-engage stock Autosteer after a full-detent lane change drops it to AVAILABLE while ACC
// stays on: one down-pull (mode 1) or two (mode 2) on SCCM_rightStalk. Off by default; the
// mode is kept in NVS. A down-pull also shifts to Drive, so safe_to_pull() re-reads every
// gate right before each 0x229. Steering rate only holds the settle.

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
#define LIT_HOLD_US    1000000 // a blinking lamp is dark ~0.35 s at a time, as in signal_off
#define PULL_MAX_US    2000000 // a pull takes ~0.5 s; a longer clock is a fault

static portMUX_TYPE s_lock = portMUX_INITIALIZER_UNLOCKED;
static volatile uint8_t s_mode;
static ap_reengage_sm_t s_sm;
static can_follow_t s_follow;
static bool s_filling;
static int64_t s_last_tx_us;
// Last mux-0 page of 0x3C2; a later page must not read as an unbuckled belt.
static int s_hazard_sw, s_buckle;
static int64_t s_mux_us;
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
    return stalk == 4 || stalk == 8; // UP_2 right, DOWN_2 left; half detent is 2 and 6
}

static void note_cancel(ap_reengage_sm_t *sm, int64_t now, const ap_reengage_in_t *in)
{
    if (in->brake >= 0 && in->brake != 1) sm->cancel_brake_us = now;
    // The driver's own stalk (up 1, 2 or down 3, 4) on the car's 0x229. Our own pull is never cached.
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

static bool steer_settled(const ap_reengage_in_t *in)
{
    return in->steer_valid &&
           in->steer_rate_dps <= AP_REENGAGE_MAX_STEER_RATE_DPS &&
           in->steer_rate_dps >= -AP_REENGAGE_MAX_STEER_RATE_DPS;
}

static bool eac_allows(int eac)
{
    // 1 available, 2 active, 4 lane keep assist, 5 emergency lane keep.
    // Anything else (0 inhibited, 3 fault, 7 SNA) stops the pull.
    return eac == 1 || eac == 2 || eac == 4 || eac == 5;
}

static bool gates(const ap_reengage_in_t *in, int turn, ap_reengage_why_t *why)
{
    if (in->acc < 0 || in->gear < 0 || in->speed_kph < 0 || in->hands < 0 || in->lss < 0 ||
        in->brake < 0 || in->stalk < 0 || in->blind_l < 0 || in->blind_r < 0 ||
        in->hazard_sw < 0 || in->hazard_das < 0 || in->hazard_front < 0 || in->eac < 0 ||
        in->fcw < 0 || in->side_warn < 0 || in->side_inhibit < 0 ||
        in->esp_stab < 0 || in->abs_evt < 0 || in->act_fail < 0 || in->buckle < 0 ||
        in->door < 0 || in->autopark < 0 || in->hazard_das == 3) {
        *why = AP_WHY_STALE;
        return false;
    }
    if (in->acc != 4) { *why = AP_WHY_ACC; return false; }
    if (in->gear != 4) { *why = AP_WHY_GEAR; return false; }
    if (in->speed_kph < AP_REENGAGE_MIN_KPH) { *why = AP_WHY_SPEED; return false; }
    if (in->brake != 1) { *why = AP_WHY_BRAKE; return false; }
    if (in->hands != 0 && in->hands != 1) { *why = AP_WHY_HANDS; return false; }
    if (in->lss == 0) { *why = AP_WHY_LSS; return false; }
    if (in->hazard_sw == 1 || in->hazard_das == 1 || in->hazard_front != 0) {
        *why = AP_WHY_HAZARD;
        return false;
    }
    if (!eac_allows(in->eac)) { *why = AP_WHY_EAC; return false; }
    if (in->fcw != 0 || in->side_warn != 0 || in->side_inhibit != 0) {
        *why = AP_WHY_COLLISION;
        return false;
    }
    if (in->esp_stab == 2 || in->esp_stab == 3) { *why = AP_WHY_ESP; return false; }
    if (in->abs_evt != 0) { *why = AP_WHY_ABS; return false; }
    if (in->act_fail != 0) { *why = AP_WHY_ACT; return false; }
    if (in->buckle != 2) { *why = AP_WHY_BUCKLE; return false; }
    if (in->door != 2) { *why = AP_WHY_DOOR; return false; }
    if (in->autopark != 0) { *why = AP_WHY_AUTOPARK; return false; }
    if (turn != 4 && turn != 8) { *why = AP_WHY_STALK; return false; }
    if ((turn == 8 ? in->blind_l : in->blind_r) != 0) { *why = AP_WHY_BLIND; return false; }
    return true;
}

static void cooldown(ap_reengage_sm_t *sm, ap_reengage_why_t why)
{
    sm->st = AP_ST_COOLDOWN;
    sm->why = why;
    sm->glitch_us = 0;
    sm->was_active = false;
    sm->stalk_latched = 0;
}

// Armed and settle: UNAVAILABLE (1) waits, AVAILABLE (2) continues, anything else stops.
// *waiting is set for ap 1 so the caller does not treat it as AVAILABLE.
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
    sm->glitch_us = 0;
    sm->was_active = false;
    sm->stalk_latched = 0;
    sm->attempts = 0;
    sm->budget_us = 0;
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

// Fire and retry: still AVAILABLE, every gate passes, no cancel, blinker off.
static bool pull_ok(ap_reengage_sm_t *sm, int64_t now, const ap_reengage_in_t *in)
{
    ap_reengage_why_t why = AP_WHY_NONE;
    if (in->ap != 2) {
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

static int step_fire(ap_reengage_sm_t *sm, int64_t now, const ap_reengage_in_t *in)
{
    bool done = false;
    int gear;
    int64_t age;
    if (!in->stalk_tx_ok) { cooldown(sm, AP_WHY_TX); return 0; }
    if (!pull_ok(sm, now, in)) return 0;
    if (!steer_settled(in)) {
        sm->st = AP_ST_SETTLE;
        sm->settle_us = now;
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
    if (!pull_ok(sm, now, in)) return 0;
    if (!in->stalk_tx_ok) { cooldown(sm, AP_WHY_TX); return 0; }
    if (!steer_settled(in)) { sm->retry_us = now; return 0; }
    if (now - sm->retry_us < (int64_t)AP_REENGAGE_RETRY_WAIT_MS * 1000) return 0;
    sm->st = AP_ST_FIRE;
    sm->fire_us = now;
    return step_fire(sm, now, in);
}

static int step_settle(ap_reengage_sm_t *sm, int64_t now, const ap_reengage_in_t *in)
{
    ap_reengage_why_t why = AP_WHY_NONE;
    bool waiting = false;
    if (now - sm->arm_us >= (int64_t)AP_REENGAGE_ARM_MS * 1000) { cooldown(sm, AP_WHY_TIMEOUT); return 0; }
    if (!ap_waiting(sm, in->ap, &waiting)) return 0;
    if (!gates(in, sm->turn, &why) || cancel_recent(sm, now, &why)) { cooldown(sm, why); return 0; }
    if (waiting) { sm->st = AP_ST_ARMED; return 0; }
    if (in->stalk == sm->turn) { sm->st = AP_ST_ARMED; return 0; }
    if (in->stalk != 0) { cooldown(sm, AP_WHY_STALK); return 0; }
    if (!lamps_off(in)) { sm->st = AP_ST_ARMED; return 0; }
    // A fast wheel waits here; it does not cancel the arm.
    if (!steer_settled(in)) { sm->settle_us = now; return 0; }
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
    if (in->stalk != 0 && in->stalk != sm->turn) { cooldown(sm, AP_WHY_STALK); return 0; }
    // Stay armed through UNAVAILABLE; settle once the blinker is off and ap is AVAILABLE.
    if (!waiting && blinker_off(in)) {
        sm->st = AP_ST_SETTLE;
        sm->settle_us = now;
    }
    return 0;
}

// Arming needs only these; blind spot, EPAS and the rest are checked once armed.
static bool arm_ok(const ap_reengage_in_t *in, ap_reengage_why_t *why)
{
    if (in->acc != 4) { *why = AP_WHY_ACC; return false; }
    if (in->gear < 0 || in->brake < 0 || in->speed_kph < 0 || in->autopark < 0) {
        *why = AP_WHY_STALE;
        return false;
    }
    if (in->gear != 4) { *why = AP_WHY_GEAR; return false; }
    if (in->speed_kph < AP_REENGAGE_MIN_KPH) { *why = AP_WHY_SPEED; return false; }
    if (in->brake != 1) { *why = AP_WHY_BRAKE; return false; }
    if (in->autopark != 0) { *why = AP_WHY_AUTOPARK; return false; }
    return true;
}

static int stalk_side(int stalk)
{
    if (stalk >= 1 && stalk <= 4) return 1;  // up, right
    if (stalk >= 5 && stalk <= 8) return -1; // down, left
    return 0;
}

static void note_stalk(ap_reengage_sm_t *sm, int64_t now, int stalk)
{
    int side = stalk_side(stalk);
    int latched = stalk_side(sm->stalk_latched);
    if (stalk_full(stalk)) {
        sm->stalk_latched = stalk;
        sm->stalk_latched_us = now;
    } else if (side && latched && side != latched) {
        sm->stalk_latched = 0;
    }
}

static int held_turn(const ap_reengage_sm_t *sm, int64_t now, int stalk)
{
    if (stalk_full(stalk)) return stalk;
    if ((sm->stalk_latched == 4 || sm->stalk_latched == 8) &&
        now - sm->stalk_latched_us <= (int64_t)AP_REENGAGE_STALK_LATCH_MS * 1000) {
        return sm->stalk_latched;
    }
    return 0;
}

// Clears was_active, so each drop logs once (on_tick logs it).
static void watch_decline(ap_reengage_sm_t *sm, ap_reengage_why_t why)
{
    sm->was_active = false;
    sm->glitch_us = 0;
    sm->stalk_latched = 0;
    sm->why = why;
}

static int step_watch(ap_reengage_sm_t *sm, int64_t now, const ap_reengage_in_t *in)
{
    ap_reengage_why_t why = AP_WHY_NONE;
    int turn;
    if (ap_is_active(in->ap)) {
        sm->was_active = true;
        sm->glitch_us = 0;
        note_stalk(sm, now, in->stalk);
        return 0;
    }
    if ((in->ap == 1 || in->ap == 2) && sm->was_active) {
        note_stalk(sm, now, in->stalk);
        turn = held_turn(sm, now, in->stalk);
        if (turn && cancel_recent(sm, now, &why)) {
            watch_decline(sm, why);
            return 0;
        }
        if (turn && arm_ok(in, &why)) {
            enter_armed(sm, now, turn);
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
    if (can_get_fresh(bus, msg, sig, age_ms, &v, false) != ESP_OK) return -1;
    return (int)v;
}

static int switch_fresh(const char *sig, bool buckle)
{
    double v;
    esp_err_t err = can_get_fresh(BUS_VEH, "VCLEFT_switchStatus", sig, AP_REENGAGE_MUX_FRESH_MS, &v, false);
    if (err == ESP_OK) return (int)v;
    if (err == ESP_ERR_INVALID_STATE) {
        int val;
        int64_t at;
        portENTER_CRITICAL(&s_lock);
        at = s_mux_us;
        val = buckle ? s_buckle : s_hazard_sw;
        portEXIT_CRITICAL(&s_lock);
        if (at != 0 && esp_timer_get_time() - at <= (int64_t)AP_REENGAGE_MUX_FRESH_MS * 1000) return val;
    }
    return -1;
}

static void read_inputs(ap_reengage_in_t *in)
{
    double kph, phys;
    memset(in, 0, sizeof(*in));
    in->ap = raw_fresh(BUS_VEH, "DAS_status_39B", "DAS_autopilotState", DAS_FRESH_MS);
    in->blind_l = raw_fresh(BUS_VEH, "DAS_status_39B", "DAS_blindSpotRearLeft", DAS_FRESH_MS);
    in->blind_r = raw_fresh(BUS_VEH, "DAS_status_39B", "DAS_blindSpotRearRight", DAS_FRESH_MS);
    in->hands = raw_fresh(BUS_VEH, "DAS_status_39B", "DAS_autopilotHandsOnState", DAS_FRESH_MS);
    in->lss = raw_fresh(BUS_VEH, "DAS_status_39B", "DAS_lssState", DAS_FRESH_MS);
    in->acc = raw_fresh(BUS_CH, "DAS_control", "DAS_accState", ACC_FRESH_MS);
    in->gear = raw_fresh(BUS_CH, "DI_systemStatus", "DI_gear", DI_FRESH_MS);
    // 1 = not applied. Not DI_brakePedalState (0x118): it reads 2 with the pedal up.
    in->brake = raw_fresh(BUS_CH, "ESP_status", "ESP_driverBrakeApply", AP_REENGAGE_ESP_FRESH_MS);
    // The car's own frame only: can_send does not write the cache, and a pull is 3 or 4.
    in->gear_stalk = raw_fresh(BUS_VEH, "SCCM_rightStalk", "SCCM_gearStalkStatus", TX_FRESH_MS);
    in->stalk = raw_fresh(BUS_VEH, "SCCM_leftStalk", "SCCM_turnIndicatorStalkStatus", STALK_FRESH_MS);
    in->lamp_l = raw_fresh(BUS_VEH, "VCLEFT_lightStatus", "VCLEFT_turnSignalStatus", LAMP_FRESH_MS);
    in->lamp_r = raw_fresh(BUS_VEH, "VCRIGHT_lightStatus", "VCRIGHT_turnSignalStatus", LAMP_FRESH_MS);
    {
        int64_t now = esp_timer_get_time();
        int *lamp[2] = { &in->lamp_l, &in->lamp_r };
        for (int i = 0; i < 2; i++) {
            if (*lamp[i] > 0) s_lit_us[i] = now;
            else if (*lamp[i] == 0 && s_lit_us[i] && now - s_lit_us[i] < LIT_HOLD_US) *lamp[i] = 1;
        }
    }
    if (can_get_fresh(BUS_CH, "DI_speed", "DI_vehicleSpeed", DI_FRESH_MS, &kph, true) != ESP_OK ||
        kph < 0.0 || kph > 250.0) {
        in->speed_kph = -1;
    } else {
        in->speed_kph = kph;
    }
    in->stalk_tx_ok = can_msg_fresh("SCCM_rightStalk", TX_FRESH_MS);
    in->hazard_sw = switch_fresh("VCLEFT_hazardButtonPressed", false);
    in->buckle = switch_fresh("VCLEFT_frontBuckleSwitch", true);
    in->hazard_das = raw_fresh(BUS_VEH, "DAS_bodyControls", "DAS_hazardLightRequest", AP_REENGAGE_BODY_FRESH_MS);
    in->hazard_front = raw_fresh(BUS_VEH, "VCFRONT_lighting", "VCFRONT_hazardLightRequest", AP_REENGAGE_LIGHT_FRESH_MS);
    // Chassis 0x370 only. Bus 1 0x372 is a different mux; bus 1 0x370 is ignored.
    in->eac = raw_fresh(BUS_CH, "EPAS3S_sysStatus", "EPAS3S_eacStatus", AP_REENGAGE_EPAS_FRESH_MS);
    in->fcw = raw_fresh(BUS_CH, "DAS_status", "DAS_forwardCollisionWarning", AP_REENGAGE_DAS_CH_FRESH_MS);
    in->side_warn = raw_fresh(BUS_CH, "DAS_status", "DAS_sideCollisionWarning", AP_REENGAGE_DAS_CH_FRESH_MS);
    in->side_inhibit = raw_fresh(BUS_CH, "DAS_status", "DAS_sideCollisionInhibit", AP_REENGAGE_DAS_CH_FRESH_MS);
    // 0x39B has no autopark field; chassis DAS_status byte 3 bits 0-2 do.
    {
        int ready = raw_fresh(BUS_CH, "DAS_status", "DAS_autoparkReady", AP_REENGAGE_DAS_CH_FRESH_MS);
        int parked = raw_fresh(BUS_CH, "DAS_status", "DAS_autoParked", AP_REENGAGE_DAS_CH_FRESH_MS);
        int wait = raw_fresh(BUS_CH, "DAS_status", "DAS_autoparkWaitingForBrake", AP_REENGAGE_DAS_CH_FRESH_MS);
        if (ready < 0 || parked < 0 || wait < 0) in->autopark = -1;
        else in->autopark = (ready || parked || wait) ? 1 : 0;
    }
    if (raw_fresh(BUS_CH, "SCCM_steeringAngleSensor", "SCCM_steeringAngleValidity",
                  AP_REENGAGE_STEER_FRESH_MS) == 1 &&
        can_get_fresh(BUS_CH, "SCCM_steeringAngleSensor", "SCCM_steeringAngleSpeed",
                      AP_REENGAGE_STEER_FRESH_MS, &phys, true) == ESP_OK) {
        in->steer_valid = 1;
        in->steer_rate_dps = phys;
    }
    in->esp_stab = raw_fresh(BUS_CH, "ESP_status", "ESP_stabilityControlSts2", AP_REENGAGE_ESP_FRESH_MS);
    in->abs_evt = raw_fresh(BUS_CH, "ESP_status", "ESP_absBrakeEvent2", AP_REENGAGE_ESP_FRESH_MS);
    in->act_fail = raw_fresh(BUS_CH, "DAS_status2", "DAS_activationFailureStatus", AP_REENGAGE_ACT_FRESH_MS);
    in->door = raw_fresh(BUS_VEH, "VCLEFT_doorStatus", "VCLEFT_frontLatchStatus", AP_REENGAGE_DOOR_FRESH_MS);
}

// Last check before a frame that can shift the car into Drive. The tick's snapshot can be stale,
// so every gate is read again.
static bool safe_to_pull(int turn)
{
    ap_reengage_in_t in;
    ap_reengage_why_t why;
    read_inputs(&in);
    return in.ap == 2 && gates(&in, turn, &why) && blinker_off(&in) && steer_settled(&in) && in.stalk_tx_ok &&
           in.gear_stalk == 0;
}

static void send_gear(int gear, int turn)
{
    int64_t now = esp_timer_get_time();
    bool opened, fill;
    if (s_mode == 0 || (gear != 3 && gear != 4)) return;
    if (!safe_to_pull(turn)) return;
    opened = can_follow_due("SCCM_rightStalk", &s_follow);
    fill = !opened && s_filling && can_msg_clear("SCCM_rightStalk") && now - s_last_tx_us >= 10000;
    if (!opened && !fill) return;
    if (opened) {
        dbc_counter_seed_from_bus(BUS_VEH, "SCCM_rightStalk");
        s_filling = true;
    }
    if (can_send(BUS_VEH, "SCCM_rightStalk", "SCCM_gearStalkStatus", gear, false) == ESP_OK) {
        s_last_tx_us = now;
    }
}

static const char *why_name(ap_reengage_why_t why)
{
    switch (why) {
    case AP_WHY_ACC: return "acc";
    case AP_WHY_GEAR: return "gear";
    case AP_WHY_SPEED: return "speed";
    case AP_WHY_BLIND: return "blind spot";
    case AP_WHY_HANDS: return "hands";
    case AP_WHY_LSS: return "lss";
    case AP_WHY_BRAKE: return "brake";
    case AP_WHY_STALE: return "stale";
    case AP_WHY_TIMEOUT: return "timeout";
    case AP_WHY_ACTIVE: return "re-engaged";
    case AP_WHY_AP: return "autopilot";
    case AP_WHY_STALK: return "stalk";
    case AP_WHY_TX: return "stalk tx";
    case AP_WHY_DONE: return "done";
    case AP_WHY_HAZARD: return "hazard";
    case AP_WHY_EAC: return "steering";
    case AP_WHY_COLLISION: return "collision";
    case AP_WHY_ESP: return "stability";
    case AP_WHY_ABS: return "abs";
    case AP_WHY_ACT: return "activation";
    case AP_WHY_BUCKLE: return "seatbelt";
    case AP_WHY_DOOR: return "door";
    case AP_WHY_AUTOPARK: return "autopark";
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

static void note_switch(const can_tagged_frame_t *frame)
{
    dbc_msg_t msg;
    dbc_sig_t mux, haz, buck;
    int h, b;
    if (!frame || frame->bus_id != BUS_VEH || frame->frame.id != 0x3C2 || frame->frame.extended ||
        frame->frame.dlc < 8) {
        return;
    }
    msg = dbc_msg("VCLEFT_switchStatus");
    mux = dbc_sig(msg, "VCLEFT_switchStatusIndex");
    haz = dbc_sig(msg, "VCLEFT_hazardButtonPressed");
    buck = dbc_sig(msg, "VCLEFT_frontBuckleSwitch");
    if (mux < 0 || haz < 0 || buck < 0) return;
    if (dbc_unpack(frame->frame.data, mux) != g_dbc_signals[haz].mux_val) return;
    h = (int)dbc_unpack(frame->frame.data, haz);
    b = (int)dbc_unpack(frame->frame.data, buck);
    portENTER_CRITICAL(&s_lock);
    s_hazard_sw = h;
    s_buckle = b;
    s_mux_us = esp_timer_get_time();
    portEXIT_CRITICAL(&s_lock);
}

static void ap_reengage_on_frame(automation_t *self, const can_tagged_frame_t *frame)
{
    (void)self;
    note_switch(frame);
}

static void ap_reengage_on_tick(automation_t *self)
{
    ap_reengage_in_t in;
    ap_reengage_st_t before, st;
    ap_reengage_why_t why;
    int gear, turn;
    bool firing;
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
    if (before == AP_ST_WATCH) s_sm.why = AP_WHY_NONE;
    s_sm.mode = s_mode;
    gear = ap_reengage_sm_step(&s_sm, esp_timer_get_time(), &in);
    st = s_sm.st;
    why = s_sm.why;
    turn = s_sm.turn;
    firing = st == AP_ST_FIRE;
    portEXIT_CRITICAL(&s_lock);
    if (firing && before != AP_ST_FIRE) {
        s_follow = (can_follow_t){ 0 };
        s_filling = false;
        s_last_tx_us = 0;
    }
    if (st == AP_ST_WATCH && before == AP_ST_WATCH && why != AP_WHY_NONE) ESP_LOGI(TAG, "watch: %s", why_name(why));
    if (st != before) {
        if (st == AP_ST_ARMED) ESP_LOGI(TAG, "armed (%s)", turn == 8 ? "left" : "right");
        else if (st == AP_ST_FIRE) ESP_LOGW(TAG, "pulling (%s)", mode_name(s_mode));
        else if (st == AP_ST_COOLDOWN && why == AP_WHY_DONE) ESP_LOGI(TAG, "pull done");
        else if (st == AP_ST_COOLDOWN) ESP_LOGW(TAG, "stopped (%s)", why_name(why));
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
    .on_frame       = ap_reengage_on_frame,
    .on_tick        = ap_reengage_on_tick,
    .on_config      = ap_reengage_on_config,
};
