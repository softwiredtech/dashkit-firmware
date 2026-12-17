// Regen limit: RMW UI_regenTorqueMax onto the car's live UI_powertrainControl
// frame. At 0 % only the friction brakes stop the car. Use it to burnish new
// pads, so that salted brakes do not seize, or on very slippery roads.
//
// Frame layout: car firmware 2022.45.15 and later moved UI_regenTorqueMax to
// bits 16-20 in 5 % steps (tm3diag, talas9 DBC for 2026.26.6.5, a live capture
// by wattline). The 2021 position, bits 24-31, now holds UI_motorOnMode and
// UI_stoppingMode. pt_layout_ok checks each car frame, and the module injects
// only when the frame matches the new layout.
//
// Behavior:
// - Car default at every boot. The selected limit is not saved.
// - Injects only in R, N or D. A limit set in P waits for the car to leave P.
// - Goes back to the car default when the car shifts to P, like a reset when
//   the driver leaves.
// - Goes back to the car default when DI_systemStatus stops (car asleep or
//   bus lost), also for a limit set in P.
// - While DI_systemStatus is silent, a new limit is refused, because the rule
//   above would reset it at once. The report tells the app, so that the app can
//   disable the selection.
// - A DI_gear value that is not P, R, N or D (INVALID, SNA) keeps the last
//   state. One bad frame does not drop the limit.
// - Injects only while the car sends UI_powertrainControl. It never sends a
//   stale copy of the frame.
// - Injects only while the car frame passes pt_layout_ok.
// - Never asks for more regen than the car itself sends (cold pack limits).
// - When the limit goes up while the car moves, ramps over RAMP_UP_MS, so a large
//   step of regen does not hit a slippery road at once. Lower limits apply
//   at once.
// - Reports the selected limit, and if a limit can be selected now, to the app
//   in the CAN stream (CAN_STATUS_REGEN_LIMIT_ID) at each change, after a
//   refused selection and every STATUS_PERIOD_MS.
//   The app then shows the limit also after a multi-finger tap.
//
// Threads: the vehicle control task changes the limit through on_config. The
// inject task reads it and also resets it. s_lock guards the limit and the
// ramp state.

#include "regen_limit.h"

#include "automation.h"
#include "can_manager.h"
#include "dbc.h"
#include "vehicle_control.h"

#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "regen_limit";

#define GEAR_BUS        0
#define GEAR_MSG        "DI_systemStatus"
#define GEAR_SIG        "DI_gear"
#define GEAR_MAX_AGE_MS 500

#define GEAR_P          1
#define GEAR_R          2
#define GEAR_N          3
#define GEAR_D          4

#define PT_BUS          1
#define PT_MSG          "UI_powertrainControl"
#define PT_SIG          "UI_regenTorqueMax"   // raw, 5 % per bit
// The DBC says 500 ms. A capture on a current car saw about 1.1 Hz.
#define PT_MAX_AGE_MS   1500

#define PCT_PER_RAW     5
#define REGEN_RAW_MAX   20   // 100 %

#define LIMIT_NONE      -1   // car default, no injection
#define LIMIT_MAX_PCT   100
#define RAMP_UP_MS      3000

#define INJECT_MS       2    // ours goes out within 2 ms of the car's frame
#define STATUS_PERIOD_MS 1000 // repeat, so an app that connects later gets it
#define TX_LOG_EVERY    8

// Steps for VC_CMD_REGEN_LIMIT_CYCLE. After the last step: car default.
static const int8_t k_cycle[] = { 0, 25, 50, 75 };
#define CYCLE_LEN  ((int)(sizeof(k_cycle) / sizeof(k_cycle[0])))

static portMUX_TYPE s_lock = portMUX_INITIALIZER_UNLOCKED;

// Guarded by s_lock. Plain reads of s_limit_pct outside the lock are for logs
// and status only.
static volatile int s_limit_pct = LIMIT_NONE;  // selected limit
static bool         s_was_driving = false;     // in R/N/D since the limit was set
static int64_t      s_ramp_start_us = 0;       // 0 = no ramp
static int          s_ramp_from_raw = -1;

// Written by the inject task only.
static volatile int s_out_raw = -1;            // value injected now, -1 = idle
static bool         s_driving = false;         // last gear state: R, N or D
static int          s_status_sent = -2;        // last reported limit, -2 = none yet
static int          s_selectable_sent = -1;    // last reported "can select", -1 = none yet
static int64_t      s_status_sent_us = 0;
static int          s_layout_state = -1;       // last pt_layout_ok result, -1 = none yet

// Set by the vehicle control task after a refused selection, so that the app
// gets a report at once. Cleared by the inject task.
static volatile bool s_status_now = false;

// One follow state for both senders of UI_powertrainControl (this module and
// sport kick-down), so that at most one injected frame follows each car frame.
static portMUX_TYPE s_pt_lock = portMUX_INITIALIZER_UNLOCKED;
static can_follow_t s_pt_follow;

bool pt_layout_ok(const uint8_t *data)
{
    // UI_regenTorqueMax (16|5) is 0..20. Bits 30-31 are never both set: on
    // 2022-2025 firmware they hold UI_stoppingMode (0..2), on 2026 firmware
    // they are not used. A 2021-layout frame fails one of the two checks: its
    // byte 2 is UI_speedLimit (SNA 255) and its byte 3 is UI_regenTorqueMax
    // (100 % = 0xC8).
    return (data[2] & 0x1F) <= REGEN_RAW_MAX && (data[3] & 0xC0) != 0xC0;
}

bool pt_frame_due(void)
{
    if (!can_msg_fresh(PT_MSG, PT_MAX_AGE_MS)) {
        return false;
    }
    portENTER_CRITICAL(&s_pt_lock);
    bool due = can_follow_due(PT_MSG, &s_pt_follow);
    portEXIT_CRITICAL(&s_pt_lock);
    if (due) {
        // Seed for each frame, so that our counter is always the car's + 1. A
        // seed at the start only is one behind if the injection starts late in
        // the car's period, or after a car frame that we did not receive. Our
        // frame then repeats the car's counter, and the limit has no effect.
        dbc_counter_seed_from_bus(PT_BUS, PT_MSG);
    }
    return due;
}

// Caller holds s_lock. Returns true if the limit changed.
static bool set_limit_locked(int pct, int64_t now)
{
    if (pct > LIMIT_MAX_PCT) {
        pct = LIMIT_NONE;
    }
    if (pct == s_limit_pct) {
        return false;
    }
    // Ramp up from the value on the bus now, if the new limit is higher.
    int out = s_out_raw;
    int new_raw = (pct == LIMIT_NONE) ? REGEN_RAW_MAX + 1 : pct / PCT_PER_RAW;
    if (out >= 0 && new_raw > out) {
        s_ramp_from_raw = out;
        s_ramp_start_us = now;
    } else {
        s_ramp_start_us = 0;
    }
    if (s_limit_pct == LIMIT_NONE) {
        s_was_driving = false;
    }
    s_limit_pct = pct;
    return true;
}

static void log_limit(int pct, const char *why)
{
    if (pct == LIMIT_NONE) {
        ESP_LOGW(TAG, "car default (%s)", why);
    } else {
        ESP_LOGW(TAG, "limit %d%% (%s)", pct, why);
    }
}

static void set_limit(int pct, const char *why)
{
    if (pct > LIMIT_MAX_PCT) {
        pct = LIMIT_NONE;
    }
    int64_t now = esp_timer_get_time();
    portENTER_CRITICAL(&s_lock);
    bool changed = set_limit_locked(pct, now);
    portEXIT_CRITICAL(&s_lock);
    if (changed) {
        log_limit(pct, why);
    }
}

// Goes back to the car default. With only_if_driven, only if the car was in
// R, N or D since the limit was set.
static void reset_limit(bool only_if_driven, const char *why)
{
    int64_t now = esp_timer_get_time();
    portENTER_CRITICAL(&s_lock);
    bool changed = (!only_if_driven || s_was_driving)
                && set_limit_locked(LIMIT_NONE, now);
    portEXIT_CRITICAL(&s_lock);
    if (changed) {
        log_limit(LIMIT_NONE, why);
    }
}

static int next_cycle(int cur)
{
    if (cur == LIMIT_NONE) {
        return k_cycle[0];
    }
    for (int i = 0; i < CYCLE_LEN - 1; i++) {
        if (cur < k_cycle[i + 1]) {
            return k_cycle[i + 1];
        }
    }
    return LIMIT_NONE;
}

static void cycle_limit(void)
{
    int64_t now = esp_timer_get_time();
    portENTER_CRITICAL(&s_lock);
    int next = next_cycle(s_limit_pct);
    bool changed = set_limit_locked(next, now);
    portEXIT_CRITICAL(&s_lock);
    if (changed) {
        log_limit(next, "cycle");
    }
}

bool regen_limit_injecting(void)
{
    return s_out_raw >= 0;
}

void regen_limit_apply(uint8_t *data)
{
    int out = s_out_raw;
    if (out < 0 || !pt_layout_ok(data)) {
        return;
    }
    dbc_pack(data, dbc_sig(dbc_msg(PT_MSG), PT_SIG), out);
}

// True while the car sends the gear. Without it, a limit resets at once.
static bool gear_fresh(void)
{
    return can_msg_fresh(GEAR_MSG, GEAR_MAX_AGE_MS);
}

// Reports the state to the app when it changed, after a refused selection, or
// when the period ended.
static void publish_status(int64_t now)
{
    int limit = s_limit_pct;
    int selectable = gear_fresh();
    if (!s_status_now && limit == s_status_sent && selectable == s_selectable_sent
            && now - s_status_sent_us < STATUS_PERIOD_MS * 1000LL) {
        return;
    }
    s_status_now = false;
    uint8_t data[2] = { (uint8_t)(limit == LIMIT_NONE ? 0xFF : limit), (uint8_t)selectable };
    if (can_manager_push_status(CAN_STATUS_REGEN_LIMIT_ID, data, sizeof(data)) == ESP_OK) {
        s_status_sent = limit;
        s_selectable_sent = selectable;
        s_status_sent_us = now;
    } else {
        s_status_now = true;
    }
}

// Reads the gear and resets the limit on P or when DI_systemStatus stops.
// Returns true if the gear allows injection.
static bool update_gear(void)
{
    double gear_d;
    bool fresh = gear_fresh()
              && can_get(GEAR_BUS, GEAR_MSG, GEAR_SIG, &gear_d, false) == ESP_OK;
    if (!fresh) {
        s_driving = false;
        reset_limit(false, "DI_systemStatus stopped");
        return false;
    }
    int gear = (int)gear_d;
    if (gear == GEAR_R || gear == GEAR_N || gear == GEAR_D) {
        s_driving = true;
    } else if (gear == GEAR_P) {
        s_driving = false;
        reset_limit(true, "shifted to P");
    }
    // Other values (INVALID, SNA) keep the last state.
    if (s_driving) {
        portENTER_CRITICAL(&s_lock);
        s_was_driving = true;
        portEXIT_CRITICAL(&s_lock);
    }
    return s_driving;
}

// The raw value to inject now, or -1 for none.
static int target_raw(int car_raw, bool driving, int64_t now)
{
    int out = -1;
    portENTER_CRITICAL(&s_lock);
    if (!driving) {
        s_ramp_start_us = 0;
    } else {
        int limit = s_limit_pct;
        int lim_raw = limit / PCT_PER_RAW;
        int target = (limit == LIMIT_NONE) ? car_raw
                   : (lim_raw < car_raw) ? lim_raw : car_raw;
        out = (limit == LIMIT_NONE) ? -1 : target;
        if (s_ramp_start_us != 0) {
            // now can be a little older than a ramp that started on another task.
            int64_t elapsed_ms = (now - s_ramp_start_us) / 1000;
            if (elapsed_ms < 0) {
                elapsed_ms = 0;
            }
            int from = s_ramp_from_raw;
            if (elapsed_ms < RAMP_UP_MS && from >= 0 && from < target) {
                out = from + (int)((target - from) * elapsed_ms / RAMP_UP_MS);
            } else {
                s_ramp_start_us = 0;
            }
        }
    }
    portEXIT_CRITICAL(&s_lock);
    return out;
}

// Logs when the layout check result changes.
static void note_layout(bool ok, const uint8_t *d)
{
    if (s_layout_state == (int)ok) {
        return;
    }
    s_layout_state = ok;
    if (ok) {
        ESP_LOGI(TAG, "0x334 layout ok (2022.45+)");
    } else {
        ESP_LOGE(TAG, "0x334 layout unknown, no injection: %02X %02X %02X %02X %02X %02X %02X %02X",
                 d[0], d[1], d[2], d[3], d[4], d[5], d[6], d[7]);
    }
}

// The raw value to inject now, or -1 for none. Reads the gear and the car's
// UI_powertrainControl frame. car_raw gets the car's own regen value.
static int next_out(int64_t now, int *car_raw)
{
    bool driving = update_gear();
    double car_d = 0;
    can_frame_t f;
    bool pt_ok = can_msg_fresh(PT_MSG, PT_MAX_AGE_MS)
              && can_frame_live(PT_BUS, PT_MSG, &f) == ESP_OK
              && can_get(PT_BUS, PT_MSG, PT_SIG, &car_d, false) == ESP_OK;
    if (pt_ok) {
        pt_ok = pt_layout_ok(f.data);
        note_layout(pt_ok, f.data);
    }
    *car_raw = (int)car_d;
    return target_raw(*car_raw, driving && pt_ok, now);
}

static void inject_task(void *arg)
{
    (void)arg;
    dbc_sig_t sig = dbc_sig(dbc_msg(PT_MSG), PT_SIG);
    uint32_t count = 0;

    while (true) {
        int car_raw;
        int out = next_out(esp_timer_get_time(), &car_raw);

        if (out >= 0 && s_out_raw < 0) {
            count = 0;
            ESP_LOGW(TAG, "START injection: car regen %d%% -> %d%%",
                     car_raw * PCT_PER_RAW, out * PCT_PER_RAW);
        } else if (out < 0 && s_out_raw >= 0) {
            ESP_LOGW(TAG, "STOP injection");
        }
        s_out_raw = out;

        // While sport kick-down injects, it packs our value into its frame.
        if (out >= 0 && !sport_kickdown_injecting() && pt_frame_due()) {
            can_frame_t f;
            if (can_frame_live(PT_BUS, PT_MSG, &f) != ESP_OK) {
                set_limit(LIMIT_NONE, "live frame lost");
            } else if (!pt_layout_ok(f.data)) {
                note_layout(false, f.data);
            } else {
                dbc_pack(f.data, sig, out);
                esp_err_t err = can_frame_send(PT_BUS, PT_MSG, &f);
                if ((count++ % TX_LOG_EVERY) == 0) {
                    ESP_LOGI(TAG, "TX 0x334 regen=%d%% %02X %02X %02X %02X %02X %02X %02X %02X (%s)",
                             out * PCT_PER_RAW, f.data[0], f.data[1], f.data[2], f.data[3],
                             f.data[4], f.data[5], f.data[6], f.data[7],
                             err == ESP_OK ? "ok" : "SEND-FAIL");
                }
            }
        }
        publish_status(esp_timer_get_time());
        vTaskDelay(pdMS_TO_TICKS(INJECT_MS));
    }
}

static void regen_limit_init(automation_t *self)
{
    (void)self;
    s_limit_pct = LIMIT_NONE;
    s_was_driving = false;
    s_driving = false;
    s_out_raw = -1;
    s_ramp_start_us = 0;
    s_layout_state = -1;
    xTaskCreatePinnedToCore(inject_task, "regen_lim_inj", 4096, NULL, 5, NULL, 0);
    ESP_LOGI(TAG, "regen limit READY (car default)");
}

static void regen_limit_on_config(automation_t *self, uint8_t opcode, uint16_t value)
{
    (void)self;
    if (opcode != VC_CMD_REGEN_LIMIT_SET && opcode != VC_CMD_REGEN_LIMIT_CYCLE) {
        return;
    }
    if (!gear_fresh()) {
        ESP_LOGW(TAG, "selection refused: no DI_systemStatus, drive system asleep");
        s_status_now = true;
        return;
    }
    if (opcode == VC_CMD_REGEN_LIMIT_SET) {
        set_limit((value > LIMIT_MAX_PCT) ? LIMIT_NONE : (int)value, "requested");
    } else {
        cycle_limit();
    }
}

automation_t regen_limit_automation = {
    .name           = "regen_limit",
    .tick_period_ms = 0,
    .init           = regen_limit_init,
    .on_config      = regen_limit_on_config,
};
