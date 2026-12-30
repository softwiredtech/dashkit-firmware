#pragma once

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    MULTI_FINGER_ACTION_NONE        = 0,  // unbound / disabled
    MULTI_FINGER_ACTION_GLOVEBOX    = 1,
    MULTI_FINGER_ACTION_PREHEAT     = 2,
    MULTI_FINGER_ACTION_MIRROR_FOLD = 3,
    MULTI_FINGER_ACTION_FRUNK       = 4,
    MULTI_FINGER_ACTION_TRUNK       = 5,
    MULTI_FINGER_ACTION_CHARGE_PORT = 6,
    MULTI_FINGER_ACTION_REAR_FAN    = 7,
    MULTI_FINGER_ACTION_MIRROR_DIP  = 8,
    MULTI_FINGER_ACTION_AC_SWING    = 9,
    MULTI_FINGER_ACTION_UNLATCH_FL  = 10,  // 10..13: door unlatch FL, FR, RL, RR
    MULTI_FINGER_ACTION_UNLATCH_RR  = 13,
    MULTI_FINGER_ACTION_REGEN_CYCLE = 14,  // regen limit 0 -> 25 -> 50 -> 75 -> car default
} multi_finger_action_t;

#define MULTI_FINGER_MIN_FINGERS  3
#define MULTI_FINGER_MAX_FINGERS  5

#ifdef __cplusplus
}
#endif
