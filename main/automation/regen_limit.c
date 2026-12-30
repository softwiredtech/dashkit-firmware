// Regen limit: RMW UI_regenTorqueMax onto the car's live UI_powertrainControl
// frame. At 0 % only the friction brakes stop the car. Use it to burnish new
// pads, so that salted brakes do not seize, or on very slippery roads.
//
// A limit requires a known layout, fresh R/N/D data and a valid frame.
// The firmware rejects requests in Park.
// - Never sends a stale copy of UI_powertrainControl.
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
#ifdef ESP_PLATFORM
#include "sdkconfig.h"
#endif
#include <stdatomic.h>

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
static _Atomic int s_limit_pct = LIMIT_NONE;  // selected limit
static int64_t      s_ramp_start_us = 0;       // 0 = no ramp
static int          s_ramp_from_raw = -1;

// Written by the inject task only.
static _Atomic int s_out_raw = -1;            // value injected now, -1 = idle
static int          s_status_sent = -2;        // last reported limit, -2 = none yet
static int          s_selectable_sent = -1;    // last reported "can select", -1 = none yet
static int64_t      s_status_sent_us = 0;
static int          s_layout_state = -1;       // last pt_layout_ok result, -1 = none yet

// Set by the vehicle control task after a refused selection, so that the app
// gets a report at once. Cleared by the inject task.
static _Atomic bool s_status_now = false;

// One follow state for both senders of UI_powertrainControl (this module and
// sport kick-down), so that at most one injected frame follows each car frame.
static portMUX_TYPE s_pt_lock = portMUX_INITIALIZER_UNLOCKED;
static can_follow_t s_pt_follow;

#define SPEED_LIMIT_UNSET 0x1FF  // UI_speedLimit, bits 32–43 in the new layout.
#ifdef CONFIG_DASHKIT_REGEN_LAYOUT_2022_45
#define REGEN_SET_OPCODE VC_CMD_REGEN_LIMIT_SET
#else
#define REGEN_SET_OPCODE 0
#endif

bool pt_layout_ok(const can_frame_t *frame)
{
    if (REGEN_SET_OPCODE == 0 || frame->dlc != 8) return false;
    const uint8_t *data = frame->data;
    int speed_limit = data[4] | ((data[5] & 0x0F) << 8);
    return (data[2] & 0x1F) <= REGEN_RAW_MAX && (data[3] & 0xC0) != 0xC0
        && speed_limit == SPEED_LIMIT_UNSET;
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

// Never interpret a stale, truncated or unrecognized gear as a driving gear.
static int current_gear(void)
{
    can_frame_t frame;
    if (!can_msg_fresh(GEAR_MSG, GEAR_MAX_AGE_MS)
        || can_frame_live(GEAR_BUS, GEAR_MSG, &frame) != ESP_OK || frame.dlc != 8) {
        return -1;
    }
    return (int)dbc_unpack(frame.data, dbc_sig(dbc_msg(GEAR_MSG), GEAR_SIG));
}

static bool in_drive_gear(int gear)
{
    return gear == GEAR_R || gear == GEAR_N || gear == GEAR_D;
}

static bool live_pt(can_frame_t *frame)
{
    return can_msg_fresh(PT_MSG, PT_MAX_AGE_MS)
        && can_frame_live(PT_BUS, PT_MSG, frame) == ESP_OK;
}

static bool can_select(void)
{
    can_frame_t frame;
    return REGEN_SET_OPCODE != 0 && in_drive_gear(current_gear()) && live_pt(&frame) && pt_layout_ok(&frame);
}

bool regen_limit_apply(can_frame_t *frame)
{
    int out = s_out_raw;
    if (out < 0 || !pt_layout_ok(frame) || !in_drive_gear(current_gear())) return false;
    // A newer frame can arrive between computing the ramp and either sender.
    dbc_sig_t sig = dbc_sig(dbc_msg(PT_MSG), PT_SIG);
    int cap = (int)dbc_unpack(frame->data, sig);
    dbc_pack(frame->data, sig, out < cap ? out : cap);
    return true;
}

// Reports the state to the app when it changed, after a refused selection, or
// when the period ended.
static void publish_status(int64_t now)
{
    int limit = s_limit_pct;
    int selectable = can_select();
    if (!atomic_exchange(&s_status_now, false) && limit == s_status_sent && selectable == s_selectable_sent
            && now - s_status_sent_us < STATUS_PERIOD_MS * 1000LL) {
        return;
    }
    uint8_t data[3] = { (uint8_t)(limit == LIMIT_NONE ? 0xFF : limit), (uint8_t)selectable, REGEN_SET_OPCODE };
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
    int gear = current_gear();
    if ((gear < 0 || gear == GEAR_P) && s_limit_pct != LIMIT_NONE) {
        set_limit(LIMIT_NONE, gear == GEAR_P ? "shifted to P" : "gear unavailable");
    }
    return in_drive_gear(gear);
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
    can_frame_t f;
    bool pt_ok = live_pt(&f);
    if (pt_ok) {
        pt_ok = pt_layout_ok(&f);
        note_layout(pt_ok, f.data);
    }
    *car_raw = pt_ok ? (int)dbc_unpack(f.data, dbc_sig(dbc_msg(PT_MSG), PT_SIG)) : 0;
    return target_raw(*car_raw, driving && pt_ok, now);
}

static void inject_task(void *arg)
{
    (void)arg;
    uint32_t count = 0;

    while (true) {
        if (REGEN_SET_OPCODE == 0) {
            publish_status(esp_timer_get_time());
            vTaskDelay(pdMS_TO_TICKS(STATUS_PERIOD_MS));
            continue;
        }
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
            if (!live_pt(&f)) {
                set_limit(LIMIT_NONE, "live frame lost");
            } else if (regen_limit_apply(&f)) {
                esp_err_t err = can_frame_send(PT_BUS, PT_MSG, &f);
                if ((count++ % TX_LOG_EVERY) == 0) {
                    ESP_LOGI(TAG, "TX 0x334 regen=%d%% %02X %02X %02X %02X %02X %02X %02X %02X (%s)",
                             (f.data[2] & 0x1F) * PCT_PER_RAW, f.data[0], f.data[1], f.data[2], f.data[3],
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
    if (!can_select()) {
        ESP_LOGW(TAG, "selection refused: need fresh R/N/D and verified powertrain layout");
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
