#pragma once

// Re-engage stock Autosteer after a full-detent lane change drops it.
// The host tests drive the state machine directly; ap_reengage.c reads CAN and sends.

#include <stdbool.h>
#include <stdint.h>

#define AP_REENGAGE_MIN_KPH         10.0
#define AP_REENGAGE_GLITCH_MS       1000  // watch: unavailable with no full-detent blinker
#define AP_REENGAGE_SETTLE_MS       400   // ap AVAILABLE must hold this long before a pull
#define AP_REENGAGE_ARM_MS          20000 // give up if the blinker never finishes
#define AP_REENGAGE_PULL_DOWN1_MS   80    // DOWN_1, then DOWN_2: one 200 ms pull
#define AP_REENGAGE_PULL_DOWN2_MS   120
#define AP_REENGAGE_PULL_GAP_MS     120   // idle between the two pulls
#define AP_REENGAGE_STALK_LATCH_MS  2000  // remember a full detent after the stalk returns to idle
#define AP_REENGAGE_CANCEL_LATCH_MS 750   // after a brake apply or stalk up
#define AP_REENGAGE_MAX_RETRIES     3     // pull attempts per arm
#define AP_REENGAGE_RETRY_WAIT_MS   700   // pause between attempts
#define AP_REENGAGE_RETRY_BUDGET_MS 6000  // from the first pull of the arm

// |SCCM_steeringAngleSpeed|, deg/s (scale 0.5, offset -4096).
#define AP_REENGAGE_MAX_STEER_RATE_DPS    20.0

// Freshness limits, about three periods of each message.
#define AP_REENGAGE_EPAS_FRESH_MS    80   // 0x370 bus 0, ~10 ms
#define AP_REENGAGE_STEER_FRESH_MS   80   // 0x129 bus 0, ~10 ms
#define AP_REENGAGE_ESP_FRESH_MS     100  // 0x145 bus 0, ~20 ms
#define AP_REENGAGE_DAS_CH_FRESH_MS  1500 // 0x399 bus 0, ~490 ms
#define AP_REENGAGE_ACT_FRESH_MS     1500 // 0x389 bus 0, ~490 ms
#define AP_REENGAGE_BODY_FRESH_MS    1500 // 0x3E9 bus 1, ~490 ms
#define AP_REENGAGE_LIGHT_FRESH_MS   800  // 0x3F1 bus 1, ~250 ms (the DBC says 100)
#define AP_REENGAGE_DOOR_FRESH_MS    400  // 0x102 bus 1, ~100 ms
#define AP_REENGAGE_MUX_FRESH_MS     500  // 0x3C2 mux 0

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
    AP_WHY_SPEED,
    AP_WHY_BLIND,
    AP_WHY_HANDS,
    AP_WHY_LSS,
    AP_WHY_BRAKE,
    AP_WHY_STALE,
    AP_WHY_TIMEOUT,
    AP_WHY_ACTIVE, // driver re-engaged
    AP_WHY_AP,     // left AVAILABLE and stayed there
    AP_WHY_STALK,
    AP_WHY_TX,     // car's 0x229 not fresh
    AP_WHY_DONE,
    AP_WHY_HAZARD,
    AP_WHY_EAC,
    AP_WHY_COLLISION,
    AP_WHY_ESP,
    AP_WHY_ABS,
    AP_WHY_ACT,
    AP_WHY_BUCKLE,
    AP_WHY_DOOR,
    AP_WHY_AUTOPARK,
} ap_reengage_why_t;

// One snapshot per tick. -1 (speed_kph < 0) is missing or stale and stops the pull.
// stalk: turn stalk, 4 = right full detent, 8 = left. brake: ESP_driverBrakeApply, 1 = not applied.
// gear_stalk: the car's own 0x229, 1 and 2 = stalk up. autopark: 0 = idle.
// hazard_sw: button; hazard_das: DAS request (3 = SNA); hazard_front: any nonzero reason.
// eac: EPAS3S_eacStatus. fcw, side_warn, side_inhibit: chassis DAS_status.
// steer_valid: 0x129 fresh and valid. esp_stab: 2 engaged, 3 faulted. buckle 2 = buckled. door 2 = closed.
typedef struct {
    int ap, acc, gear, stalk, blind_l, blind_r, hands, lss, brake, lamp_l, lamp_r;
    int gear_stalk, autopark;
    double speed_kph;
    bool stalk_tx_ok;
    int hazard_sw, hazard_das, hazard_front;
    int eac;
    int fcw, side_warn, side_inhibit;
    int steer_valid;
    double steer_rate_dps;
    int esp_stab, abs_evt, act_fail, buckle, door;
} ap_reengage_in_t;

typedef struct {
    ap_reengage_st_t st;
    ap_reengage_why_t why;
    int mode; // 0 off, 1 single pull, 2 double pull
    int turn; // 4 or 8, latched at arm
    bool was_active;
    int stalk_latched; // 4 or 8 while Autosteer was active, else 0
    int attempts;      // finished pull attempts this arm
    int64_t stalk_latched_us, cancel_brake_us, cancel_stalk_us;
    int64_t glitch_us, arm_us, settle_us, fire_us, retry_us, budget_us;
} ap_reengage_sm_t;

void ap_reengage_sm_init(ap_reengage_sm_t *sm);
void ap_reengage_sm_reset(ap_reengage_sm_t *sm);
// Gear to send this step: 0 idle, 3 DOWN_1, 4 DOWN_2.
int ap_reengage_sm_step(ap_reengage_sm_t *sm, int64_t now_us, const ap_reengage_in_t *in);
