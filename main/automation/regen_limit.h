#pragma once

// Regen limit: overrides UI_regenTorqueMax on the car's UI_powertrainControl
// frame. Sport kick-down rewrites the same frame. While both run, sport
// kick-down sends the frame and calls regen_limit_apply on it.

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

// Packs the current regen override into a UI_powertrainControl payload.
// Does nothing while the regen limit is idle.
void regen_limit_apply(uint8_t *data);

// True while sport kick-down injects UI_powertrainControl. Defined in
// sport_kickdown.c.
bool sport_kickdown_injecting(void);

#ifdef __cplusplus
}
#endif
