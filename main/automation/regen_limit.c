// Regen limit: RMW UI_regenTorqueMax onto the car's live UI_powertrainControl
// frame. At 0 % the friction brakes do all the stopping. Use it to burnish new
// pads, to keep salted brakes from seizing, or on very slippery roads.
//
// Not confirmed on a car. Test it on a closed area at low speed first.
//
// Behavior:
// - Car default at every boot. The selected limit is not saved.
// - Injects only in R, N or D. A limit set in P waits for the car to leave P.
// - Goes back to the car default when the car shifts to P, like a reset when
//   the driver leaves.
// - Goes back to the car default when DI_systemStatus stops (car asleep or
//   bus lost).
// - Never asks for more regen than the car itself sends (cold pack limits).
// - When the limit goes up while driving, ramps over RAMP_UP_MS, so a large
//   step of regen does not hit a slippery road at once. Lower limits apply
//   at once.

#include "regen_limit.h"

#include "automation.h"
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
#define PT_SIG          "UI_regenTorqueMax"   // raw, 0.5 % per bit

#define LIMIT_NONE      -1   // car default, no injection
#define LIMIT_MAX_PCT   100
#define RAMP_UP_MS      3000

#define INJECT_MS       2    // ours goes out within 2 ms of the car's frame
#define TX_LOG_EVERY    8

// Steps for VC_CMD_REGEN_LIMIT_CYCLE. After the last step: car default.
static const int8_t k_cycle[] = { 0, 25, 50, 75 };
#define CYCLE_LEN  ((int)(sizeof(k_cycle) / sizeof(k_cycle[0])))

static volatile int     s_limit_pct = LIMIT_NONE;  // selected limit
static volatile bool    s_was_driving = false;     // in R/N/D since the limit was set
static volatile int     s_out_raw = -1;            // value injected now, -1 = idle
static volatile int64_t s_ramp_start_us = 0;       // 0 = no ramp
static volatile int     s_ramp_from_raw = -1;

static void set_limit(int pct, const char *why)
{
    if (pct > LIMIT_MAX_PCT) {
        pct = LIMIT_NONE;
    }
    if (pct == s_limit_pct) {
        return;
    }
    // Ramp up from the value on the bus now, if the new limit is higher.
    int out = s_out_raw;
    int new_raw = (pct == LIMIT_NONE) ? 255 : pct * 2;
    if (out >= 0 && new_raw > out) {
        s_ramp_from_raw = out;
        s_ramp_start_us = esp_timer_get_time();
    } else {
        s_ramp_start_us = 0;
    }
    if (s_limit_pct == LIMIT_NONE) {
        s_was_driving = false;
    }
    s_limit_pct = pct;
    if (pct == LIMIT_NONE) {
        ESP_LOGW(TAG, "car default (%s)", why);
    } else {
        ESP_LOGW(TAG, "limit %d%% (%s)", pct, why);
    }
}

static void cycle_limit(void)
{
    int cur = s_limit_pct;
    int next = k_cycle[0];
    if (cur != LIMIT_NONE) {
        next = LIMIT_NONE;
        for (int i = 0; i < CYCLE_LEN - 1; i++) {
            if (cur < k_cycle[i + 1]) {
                next = k_cycle[i + 1];
                break;
            }
        }
    }
    set_limit(next, "cycle");
}

void regen_limit_apply(uint8_t *data)
{
    int out = s_out_raw;
    if (out < 0) {
        return;
    }
    dbc_pack(data, dbc_sig(dbc_msg(PT_MSG), PT_SIG), out);
}

// Reads the gear and resets the limit on P or a silent drive inverter.
// Returns true if the gear allows injection.
static bool update_gear(void)
{
    double gear_d;
    bool fresh = can_msg_fresh(GEAR_MSG, GEAR_MAX_AGE_MS)
              && can_get(GEAR_BUS, GEAR_MSG, GEAR_SIG, &gear_d, false) == ESP_OK;
    if (!fresh) {
        if (s_limit_pct != LIMIT_NONE && s_was_driving) {
            set_limit(LIMIT_NONE, "drive inverter silent");
        }
        return false;
    }
    int gear = (int)gear_d;
    bool driving = (gear == GEAR_R || gear == GEAR_N || gear == GEAR_D);
    if (driving) {
        s_was_driving = true;
    } else if (gear == GEAR_P && s_limit_pct != LIMIT_NONE && s_was_driving) {
        set_limit(LIMIT_NONE, "shifted to P");
    }
    return driving;
}

// The raw value to inject now, or -1 for none.
static int target_raw(int car_raw, bool driving, int64_t now)
{
    if (!driving) {
        s_ramp_start_us = 0;
        return -1;
    }
    int limit = s_limit_pct;
    int target = (limit == LIMIT_NONE) ? car_raw
               : (limit * 2 < car_raw) ? limit * 2 : car_raw;
    if (s_ramp_start_us != 0) {
        int64_t elapsed_ms = (now - s_ramp_start_us) / 1000;
        int from = s_ramp_from_raw;
        if (elapsed_ms < RAMP_UP_MS && from >= 0 && from < target) {
            return from + (int)((target - from) * elapsed_ms / RAMP_UP_MS);
        }
        s_ramp_start_us = 0;
    }
    return (limit == LIMIT_NONE) ? -1 : target;
}

static void inject_task(void *arg)
{
    (void)arg;
    dbc_sig_t sig = dbc_sig(dbc_msg(PT_MSG), PT_SIG);
    can_follow_t follow = { 0 };
    uint32_t count = 0;

    while (true) {
        bool driving = update_gear();
        int out = -1;
        double car_d = 0;
        if ((s_limit_pct != LIMIT_NONE || s_ramp_start_us != 0)
            && can_get(PT_BUS, PT_MSG, PT_SIG, &car_d, false) == ESP_OK) {
            out = target_raw((int)car_d, driving, esp_timer_get_time());
        }

        if (out >= 0 && s_out_raw < 0) {
            dbc_counter_seed_from_bus(PT_BUS, PT_MSG);
            follow = (can_follow_t){ 0 };
            count = 0;
            ESP_LOGW(TAG, "START injection: car regen %.1f%% -> %.1f%%",
                     car_d * 0.5, out * 0.5);
        } else if (out < 0 && s_out_raw >= 0) {
            ESP_LOGW(TAG, "STOP injection");
        }
        s_out_raw = out;

        // While sport kick-down injects, it packs our value into its frame.
        if (out >= 0 && !sport_kickdown_injecting() && can_follow_due(PT_MSG, &follow)) {
            can_frame_t f;
            if (can_frame_live(PT_BUS, PT_MSG, &f) != ESP_OK) {
                set_limit(LIMIT_NONE, "live frame lost");
            } else {
                dbc_pack(f.data, sig, out);
                esp_err_t err = can_frame_send(PT_BUS, PT_MSG, &f);
                if ((count++ % TX_LOG_EVERY) == 0) {
                    ESP_LOGI(TAG, "TX 0x334 regen=%.1f%% %02X %02X %02X %02X %02X %02X %02X %02X (%s)",
                             out * 0.5, f.data[0], f.data[1], f.data[2], f.data[3],
                             f.data[4], f.data[5], f.data[6], f.data[7],
                             err == ESP_OK ? "ok" : "SEND-FAIL");
                }
            }
        }
        vTaskDelay(pdMS_TO_TICKS(INJECT_MS));
    }
}

static void regen_limit_init(automation_t *self)
{
    (void)self;
    s_limit_pct = LIMIT_NONE;
    s_out_raw = -1;
    s_ramp_start_us = 0;
    xTaskCreatePinnedToCore(inject_task, "regen_lim_inj", 4096, NULL, 5, NULL, 0);
    ESP_LOGI(TAG, "regen limit READY (car default)");
}

static void regen_limit_on_config(automation_t *self, uint8_t opcode, uint16_t value)
{
    (void)self;
    if (opcode == VC_CMD_REGEN_LIMIT_SET) {
        set_limit((value > LIMIT_MAX_PCT) ? LIMIT_NONE : (int)value, "requested");
    } else if (opcode == VC_CMD_REGEN_LIMIT_CYCLE) {
        cycle_limit();
    }
}

automation_t regen_limit_automation = {
    .name           = "regen_limit",
    .tick_period_ms = 0,
    .init           = regen_limit_init,
    .on_config      = regen_limit_on_config,
};
