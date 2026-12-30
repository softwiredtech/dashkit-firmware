#pragma once

#include "can_interface.h"
#include "esp_err.h"
#include <stdint.h>

// High-level Tesla vehicle-control commands.
//
// The Android app writes a small [opcode][value] packet to the BLE control
// characteristic (CADA0004); the firmware bit-packs the corresponding Tesla
// DBC signal into a CAN frame and transmits it on the vehicle bus.
typedef enum {
    // --- UI_vehicleControl (0x273) ---
    VC_CMD_CLOSURE           = 0x02,  // UI_remoteClosureRequest: 1=REAR_TRUNK 2=FRONT_TRUNK(frunk)
    VC_CMD_MIRROR_FOLD       = 0x04,  // UI_mirrorFoldRequest: 1=RETRACT(fold) 2=PRESENT(unfold)

    // --- UI_chargeRequest (0x333) ---
    VC_CMD_CHARGE_PORT_OPEN  = 0x0D,  // UI_openChargePortDoorRequest: 1=open
    VC_CMD_CHARGE_PORT_CLOSE = 0x0E,  // UI_closeChargePortDoorRequest: 1=close

    // --- UI_vehicleControl2 (0x3B3) ---
    VC_CMD_GLOVEBOX          = 0x0F,  // UI_gloveboxRequest: 1=open (latch release)

    // --- Battery preheat (UI_tripPlanning 0x347: the app's precondition frame; was 0x082 pre-2026 FW) ---
    VC_CMD_BATTERY_PREHEAT   = 0x35,  // 1=start preheat, 0=stop

    // --- Infotainment multi-finger tap binding ---
    // Not a CAN frame: configures which action the firmware runs when it sees an
    // N-finger tap on UI_status2.UI_activeTouchPoints. The 16-bit value packs the
    // finger count (3..5) in the high byte and the action in the low byte:
    //   value = (fingers << 8) | multi_finger_action_t
    // action: 0=none 1=glovebox 2=preheat 3=mirror_fold 4=frunk 5=trunk
    //         6=charge_port 7=rear_fan 8=mirror_dip 9=ac_swing
    //         10..13=door unlatch FL/FR/RL/RR 14=regen limit cycle.
    VC_CMD_MULTI_FINGER_ACTION = 0x40,

    // --- Auto wiper-off automation toggle ---
    // Not a CAN frame: arms/disarms the firmware's auto wiper-off automation.
    // value: 1=enable, 0=disable. Persisted in NVS by the wiper_off module.
    VC_CMD_WIPER_OFF_ENABLE = 0x41,

    // --- Enter BLE pairing mode ---
    // Not a CAN frame: opens a window during which one new (not-yet-bonded)
    // device may pair. Only an already-paired device can send this (the control
    // characteristic requires an encrypted link). value is ignored.
    VC_CMD_ENTER_PAIRING = 0x42,

    // --- Rear AC fan override toggle (UI_hvacRequest 0x2F3) ---
    VC_CMD_REAR_FAN_TOGGLE = 0x43,

    // --- Reboot the DashKit ---
    // Not a CAN frame: restarts the ESP32 (esp_restart). value is ignored.
    VC_CMD_REBOOT = 0x44,

    // --- Keepalive ping ---
    // Not a CAN frame: handled in the BLE layer, never queued. Sent every ~15 s;
    // after the first ping, 60 s of silence drops the link. value is ignored.
    VC_CMD_PING = 0x45,

    // --- Keep climate on after leaving the car (UI_hvacRequest 0x2F3) ---
    // Config only (not a CAN frame): enables/disables the climate-keep
    // automation. 1=enable, 0=disable. Persisted in NVS.
    VC_CMD_CLIMATE_KEEP_ENABLE = 0x46,

    // --- Climate-keep duration ---
    // Config only (not a CAN frame): how long the climate-keep automation runs
    // after the driver leaves, in minutes (clamped to 1..60). Persisted in NVS.
    VC_CMD_CLIMATE_KEEP_DURATION = 0x47,

    // --- Toggle mirror dip on reverse (UI_vehicleControl 0x273) ---
    // Flips UI_mirrorDipOnReverse to the opposite of its live value (continuous
    // RMW injection). Only acts while DI_gear == R; injection stops when the
    // car leaves reverse. value is ignored.
    VC_CMD_MIRROR_DIP_TOGGLE = 0x48,

    // --- Sport kick-down (UI_powertrainControl 0x334) ---
    // Config only, persisted in NVS. 1=enable, 0=disable.
    VC_CMD_SPORT_KICKDOWN_ENABLE = 0x49,
    // Config only, persisted in NVS. Trigger pedal percent, clamped 10..95.
    VC_CMD_SPORT_KICKDOWN_THRESHOLD = 0x4A,

    // --- AC swing (UI_ventPanelControlRequest 0x253) ---
    // 0x4B retired (persisted enable), don't reuse.
    // Config only, persisted in NVS. 0=driver, 1=passenger, 2=both.
    VC_CMD_AC_SWING_SIDE = 0x4C,
    // Config only, persisted in NVS. 0=low (3 positions), 1=medium (6 steps), 2=full sweep.
    VC_CMD_AC_SWING_INTENSITY = 0x4D,
    // Config only, not persisted. value is ignored.
    VC_CMD_AC_SWING_TOGGLE = 0x4E,

    // --- Turn signal off in Park (DAS_bodyControls 0x3E9) ---
    // Config only, persisted in NVS. 1=enable, 0=disable.
    // Not 0x4F: that is the BLE read-only role (upstream PR #87).
    VC_CMD_SIGNAL_OFF_ENABLE = 0x53,

    // --- Door unlatch (VCSEC_requests 0x1F9) ---
    // Pops one door latch like the Tesla app's "Unlatch Door": the per-door
    // ClosureRequest = OPEN with reason RKE, held ~800 ms at the car's own
    // 0x1F9 cadence. Refused while in R/N/D or moving.
    // value: 0=front left (driver), 1=front right, 2=rear left, 3=rear right.
    VC_CMD_DOOR_UNLATCH = 0x50,

    // Config only, persisted in NVS. 1=enable, 0=disable.
    VC_CMD_TOUCH_AUTO_HIGH_BEAM_ENABLE = 0x51,

    // --- Regen limit (UI_powertrainControl 0x334, UI_regenTorqueMax) ---
    // Config only, not persisted. Resets when the car shifts to P.
    // value: 0..100 = regen limit in percent (0 = regen off), >100 = car default.
    VC_CMD_REGEN_LIMIT_SET = 0x56,  // 0x54 belongs to Autosteer re-engage.
    // Config only, not persisted. Steps 0 -> 25 -> 50 -> 75 -> car default.
    // value is ignored.
    VC_CMD_REGEN_LIMIT_CYCLE = 0x55,
} vehicle_control_opcode_t;

// RX hook (called by can_manager for every received frame): phase-locks an
// in-progress door unlatch to the car's own VCSEC_requests frames.
void vehicle_control_on_frame(const can_tagged_frame_t *frame);

// Create the command queue and worker task. Call once at startup.
esp_err_t vehicle_control_init(void);

// Enqueue a control command for transmission. Non-blocking and safe to call
// from the BLE GATT write callback. Returns ESP_ERR_INVALID_ARG for an unknown
// opcode, ESP_ERR_INVALID_STATE if not initialized.
esp_err_t vehicle_control_submit(uint8_t opcode, uint16_t value);
