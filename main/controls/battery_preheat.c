// Battery-preheat automation. Sends the UI_tripPlanning (0x347) frame the car
// itself sends while the app's "Precondition for Fast Charging" is on, so the car
// preconditions/heats the battery with no faked navigation.
//
// CAN ID history: UI_tripPlanning lived at 0x082 until the 2026 Tesla firmware
// update moved it to 0x347 (839). The byte layout is unchanged. The car sends
// an idle frame `00 7F FF 80 FF 03 00 80` at 1 Hz; with the app's precondition on
// it sends `A0 50 AC 80 FF 07 00 80`, and the battery heating request (0x268)
// rises ~1.3 s later (2026-12-16 capture, three on/off cycles). The earlier
// faked Supercharger-nav frame was `AE 50 C8 28 FF 03 00 80` (comma rlog, 2026-09-06).
//
// Runs on the shared automation timer (2 ms tick). After each of the car's
// UI_tripPlanning frames it rewrites the frame with the preheat fields set.

#include "automation.h"
#include "battery_preheat.h"
#include "vehicle_control.h"  // VC_CMD_BATTERY_PREHEAT
#include "dbc.h"

#include "esp_log.h"

#include <string.h>

static const char *TAG = "bat_preheat";

#define BUS  1

// Log every other frame sent (one a second) so the bus log isn't flooded.
#define PREHEAT_LOG_EVERY  2

// The car's idle 0x347, used when no live frame has been seen yet.
static const uint8_t TRIP_PLANNING_IDLE[8] = {
    0x00, 0x7F, 0xFF, 0x80, 0xFF, 0x03, 0x00, 0x80,
};

static volatile bool s_enabled = false;

bool battery_preheat_enabled(void)
{
    return s_enabled;
}

// ---- Automation hooks ----
static void battery_preheat_init(automation_t *self)
{
    (void)self;
    s_enabled = false;
    // The DBC value cache keeps the live UI_tripPlanning frame automatically
    // (used as the read-modify-write base in on_tick); no watch needed.
    ESP_LOGI(TAG, "battery preheat injector ready (disabled)");
}

static void battery_preheat_on_tick(automation_t *self)
{
    (void)self;
    // Send right after each of the car's frames (every 1 s).
    static can_follow_t follow;
    if (!s_enabled) {
        follow = (can_follow_t){ 0 };
        return;
    }
    if (!can_follow_due("UI_tripPlanning", &follow)) {
        return;
    }

    can_frame_t f;
    bool live = (can_frame_live(BUS, "UI_tripPlanning", &f) == ESP_OK);
    if (live && battery_preheat_car_navigating(f.data)) {
        return;
    }
    if (!live) {
        if (can_frame_init("UI_tripPlanning", &f) != ESP_OK) {
            return;
        }
        memcpy(f.data, TRIP_PLANNING_IDLE, sizeof(TRIP_PLANNING_IDLE));
    }

    // The rest of the live frame (bytes 4-7 apart from byte 5 bit 2) is kept.
    battery_preheat_fill(f.data);

    esp_err_t err = can_frame_send(BUS, "UI_tripPlanning", &f);

    static uint32_t count = 0;
    if ((count++ % PREHEAT_LOG_EVERY) == 0) {
        ESP_LOGI(TAG, "TX 0x347 %02X %02X %02X %02X %02X %02X %02X %02X (%s, %s)",
                 f.data[0], f.data[1], f.data[2],
                 f.data[3], f.data[4], f.data[5],
                 f.data[6], f.data[7],
                 live ? "live" : "synth",
                 err == ESP_OK ? "ok" : "SEND-FAIL");
    }
}

static void battery_preheat_on_config(automation_t *self, uint8_t opcode, uint16_t value)
{
    (void)self;
    if (opcode != VC_CMD_BATTERY_PREHEAT) {
        return;
    }
    bool enable = (value != 0);
    if (enable != s_enabled) {
        ESP_LOGW(TAG, "UI_tripPlanning preheat injection %s",
                 enable ? "ENABLED" : "disabled");
    }
    s_enabled = enable;
}

automation_t battery_preheat_automation = {
    .name           = "battery_preheat",
    .tick_period_ms = 2,
    .init           = battery_preheat_init,
    .on_tick        = battery_preheat_on_tick,
    .on_config      = battery_preheat_on_config,
};
