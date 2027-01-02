#pragma once

// Autosteer re-engage. The host tests drive the state machine; ap_reengage.c reads CAN and sends.

#include <stdbool.h>
#include <stdint.h>

#define AP_REENGAGE_GLITCH_MS       1000  // watch: unavailable with no full-detent blinker
#define AP_REENGAGE_SETTLE_MS       400   // ap AVAILABLE must hold this long before a pull
#define AP_REENGAGE_ARM_MS          20000 // give up if the blinker never finishes
#define AP_REENGAGE_PULL_DOWN1_MS   80    // DOWN_1, then DOWN_2: one 200 ms pull
#define AP_REENGAGE_PULL_DOWN2_MS   120
#define AP_REENGAGE_PULL_GAP_MS     120   // idle between the two pulls
#define AP_REENGAGE_STALK_LATCH_MS  2000  // remember a signal after the stalk returns to idle,
#define AP_REENGAGE_SIGNAL_MS       8000  // or while only its blinker stays on, up to this long
#define AP_REENGAGE_CANCEL_LATCH_MS 750   // after a brake apply or stalk up
#define AP_REENGAGE_RELEASE_MS      500   // half detent this soon after full detent is the release
#define AP_REENGAGE_MAX_RETRIES     3     // pull attempts per arm
#define AP_REENGAGE_RETRY_WAIT_MS   700   // pause between attempts
#define AP_REENGAGE_RETRY_BUDGET_MS 6000  // from the first pull of the arm
#define AP_REENGAGE_LIT_HOLD_MS     1000  // hold lamp_l/r lit through a blink's dark phase
#define AP_REENGAGE_TAP_RISE_MS     100   // our lamp lit this soon before a cancel tap: count that flash

// Freshness limits, about three periods of each message.
#define AP_REENGAGE_ESP_FRESH_MS     100  // 0x145 bus 0, ~20 ms

typedef enum {
    AP_ST_WATCH = 0,
    AP_ST_ARMED,
    AP_ST_SETTLE,
    AP_ST_FIRE,
    AP_ST_RETRY,
    AP_ST_COOLDOWN,
} ap_reengage_st_t;

typedef enum {
    AP_WHY_NONE = 0,
    AP_WHY_ACC,
    AP_WHY_GEAR,
    AP_WHY_BRAKE,
    AP_WHY_STALE,
    AP_WHY_TIMEOUT,
    AP_WHY_ACTIVE, // driver re-engaged
    AP_WHY_AP,     // left AVAILABLE and stayed there
    AP_WHY_STALK,
    AP_WHY_TX,     // car's 0x229 not fresh
    AP_WHY_DONE,
} ap_reengage_why_t;

// One snapshot per tick; -1 = missing or stale.
typedef struct {
    int ap, acc, gear, stalk, blind_l, blind_r, brake, lamp_l, lamp_r;  // lamps held lit 1 s after dark
    int lit_l, lit_r;                                                   // lamps as the car sends them, -1 stale
    int gear_stalk;
    double speed_kph;
    bool stalk_tx_ok;
} ap_reengage_in_t;

typedef struct {
    ap_reengage_st_t st;
    ap_reengage_why_t why;
    int mode; // 0 off, 1 single pull, 2 double pull
    int turn; // 4 or 8, latched at arm
    bool was_active;
    bool declined;     // a drop did not arm; on_tick logs it outside the lock
    int stalk_latched; // 4 or 8 (a full detent, or a half tap with no blinker on) while Autosteer was active
    bool half_held;    // the stalk was in a half detent on the last watch tick
    bool half_dark;    // that half tap started with no blinker on
    bool latch_full;   // stalk_latched came from a full detent
    int attempts;      // finished pull attempts this arm
    int tap_flashes;   // our lamp's flashes since the last cancel tap; -1 before one
    bool tap_held;     // the stalk is still in that tap's half detent
    bool lamp_lit;     // our lamp's raw state on the last fresh tick
    int64_t lamp_rise_us; // when our raw lamp last lit
    int64_t stalk_latched_us, cancel_brake_us, cancel_stalk_us;
    int64_t glitch_us, arm_us, settle_us, fire_us, retry_us, budget_us, full_us;
} ap_reengage_sm_t;

void ap_reengage_sm_init(ap_reengage_sm_t *sm);
void ap_reengage_sm_reset(ap_reengage_sm_t *sm);
// Gear to send this step: 0 idle, 3 DOWN_1, 4 DOWN_2.
int ap_reengage_sm_step(ap_reengage_sm_t *sm, int64_t now_us, const ap_reengage_in_t *in);
