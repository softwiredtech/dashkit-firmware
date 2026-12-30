#pragma once

// Regen limit: overrides UI_regenTorqueMax on the car's UI_powertrainControl
// frame. Sport kick-down rewrites the same frame. While both run, sport
// kick-down sends the frame and calls regen_limit_apply on it. Both senders
// use pt_frame_due, so that at most one injected frame follows each car frame.

#include "can_interface.h"
#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

// Packs the current regen override into a UI_powertrainControl payload.
// Does nothing while the regen limit is idle, or if the payload fails
// pt_layout_ok.
bool regen_limit_apply(can_frame_t *frame);

// True once after each new car UI_powertrainControl frame, for all senders
// together. False while the car does not send the frame. Call it every few
// ms, and send an injected frame only when it returns true.
bool pt_frame_due(void);

// True if a UI_powertrainControl payload matches the layout of car firmware
// 2022.45.15 and later (UI_regenTorqueMax at bits 16-20, 5 % per bit). The
// regen limit sends 0x334 only when it is true.
bool pt_layout_ok(const can_frame_t *frame);

// True while the regen limit injects UI_powertrainControl.
bool regen_limit_injecting(void);

// True while sport kick-down injects UI_powertrainControl. Defined in
// sport_kickdown.c.
bool sport_kickdown_injecting(void);

#ifdef __cplusplus
}
#endif
