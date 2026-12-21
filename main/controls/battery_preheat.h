#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "dbc.h"

#ifdef __cplusplus
extern "C" {
#endif

// Whether the battery-preheat injection is currently enabled. Exposed so the
// multi-finger automation can toggle it. The automation itself (and its 0x35
// BLE config opcode) lives in battery_preheat.c as battery_preheat_automation.
bool battery_preheat_enabled(void);

// Sets the precondition fields in a UI_tripPlanning (0x347) frame. On the car's idle
// frame (00 7F FF 80 FF 03 00 80) this gives A0 50 AC 80 FF 07 00 80, the frame the
// car sends itself for the app's "Precondition for Fast Charging" (2026-12-16).
// No navigation; bytes 1-3 are opaque values from that capture.
static inline void battery_preheat_fill(uint8_t *d)
{
    dbc_msg_t m = dbc_msg("UI_tripPlanning");
    dbc_pack(d, dbc_sig(m, "UI_tripPlanningActive"),          0);
    dbc_pack(d, dbc_sig(m, "UI_navToSupercharger"),           0);
    dbc_pack(d, dbc_sig(m, "UI_navSuperchargerType"),         0);
    dbc_pack(d, dbc_sig(m, "UI_batteryPreconditioningState"), 1);
    dbc_pack(d, dbc_sig(m, "UI_requestBatteryHeating"),       1);
    dbc_pack(d, dbc_sig(m, "UI_someValueA"),                  0x50);
    dbc_pack(d, dbc_sig(m, "UI_someValueB"),                  0xAC);
    dbc_pack(d, dbc_sig(m, "UI_someValueC"),                  0x80);
    dbc_pack(d, dbc_sig(m, "UI_preconditionForCharging"),     1);
}

// The car's own frame shows a trip or Supercharger nav: it preconditions itself, leave it alone.
static inline bool battery_preheat_car_navigating(const uint8_t *d)
{
    dbc_msg_t m = dbc_msg("UI_tripPlanning");
    return dbc_unpack(d, dbc_sig(m, "UI_tripPlanningActive")) || dbc_unpack(d, dbc_sig(m, "UI_navToSupercharger"));
}

#ifdef __cplusplus
}
#endif
