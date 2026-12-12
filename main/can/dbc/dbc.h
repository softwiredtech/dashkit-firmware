#pragma once

// DBC-driven CAN engine: send and read Tesla CAN messages by name, with the
// bit layout, rolling counter and checksum all taken from the generated tables
// (dbc_generated.{c,h}, produced from dbc/bus_1_tesla_vehicle.dbc). This
// replaces the hand-rolled per-feature pack()/checksum()/hardcoded-id code.
//
// Signals are little-endian (Intel) unless dbc_signal_t.big_endian is set
// (Motorola: start_bit is the MSB). See tools/gen_dbc.py.

#include "can_interface.h"
#include "dbc_generated.h"
#include "esp_err.h"

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

// Handles are plain table indices, resolved by name (lock-free, no allocation).
typedef int16_t dbc_msg_t;  // index into g_dbc_messages, or DBC_MSG_INVALID
typedef int16_t dbc_sig_t;  // index into g_dbc_signals, or DBC_SIG_INVALID

#define DBC_MSG_INVALID  ((dbc_msg_t)-1)
#define DBC_SIG_INVALID  ((dbc_sig_t)-1)

// Reset rolling counters. Call once at boot before any can_send.
void dbc_init(void);

// Resolve a message / signal name to a handle (linear scan of the small tables).
dbc_msg_t dbc_msg(const char *name);
dbc_sig_t dbc_sig(dbc_msg_t msg, const char *name);

// Low-level RAW pack/unpack on a data buffer (Intel, or Motorola when big_endian).
// "Raw" = the integer field as it sits on the wire, BEFORE scale/offset.
// dbc_pack overwrites only the signal's bits; dbc_unpack sign-extends signed
// signals. int64 carries any signal width (incl. 32-bit unsigned) and sign.
// Exposed for host unit tests and advanced callers.
void    dbc_pack(uint8_t *data, dbc_sig_t sig, int64_t value);
int64_t dbc_unpack(const uint8_t *data, dbc_sig_t sig);

// Raw <-> physical conversion: phys = raw * scale + offset. phys_to_raw rounds
// to the nearest integer raw value (llround). Used internally by the scaling
// path; exposed for tests / advanced callers.
double  dbc_raw_to_phys(dbc_sig_t sig, int64_t raw);
int64_t dbc_phys_to_raw(dbc_sig_t sig, double phys);

// ---- Read / send by name (mirrors cantools decode/encode + its `scaling`) ----
// `scaling` selects the value representation, exactly like cantools'
// decode_message/encode_message scaling kwarg:
//   true  -> PHYSICAL value (raw * scale + offset); for telemetry / scaled sigs.
//   false -> RAW value (exact on-wire integer bits); for flags / enums / counters.
// `double` carries both: raw integers are exact up to 2^53.

// Read a signal from the DBC value cache (the latest frame seen for the
// message). Mux-aware (returns ESP_ERR_INVALID_STATE if the live frame carries a
// different mux). ESP_ERR_NOT_FOUND if no frame for the message has arrived yet.
esp_err_t can_get(uint8_t bus, const char *msg, const char *sig, double *out, bool scaling);

// True if a frame for the message arrived within the last max_age_ms. The cache
// never expires on its own, so checks that gate actions on the car's current
// state (gear, speed) must not trust a value the bus stopped refreshing.
bool can_msg_fresh(const char *msg, uint32_t max_age_ms);

// can_get, but only from a frame younger than max_age_ms: ESP_ERR_TIMEOUT if it is older. max_age_ms 0 means three of
// the message's periods from the DBC table (stale if the period is unknown). One lookup and one cache read, so the
// value and its age come from the same frame. Use it where an automation acts on the car's current state.
esp_err_t can_get_fresh(uint8_t bus, const char *msg, const char *sig, uint32_t max_age_ms, double *out, bool scaling);

// ---- Sending beside the car's own frames ----
// A frame sent at the same moment as the car's frame with the same id collides
// with it. The car's period comes from dbc/used_messages.txt or the DBC.

// True if the car's next frame of `msg` is not due (or the car stopped sending it).
bool can_msg_clear(const char *msg);

// State of one repeating sender; zero it when the sender starts.
typedef struct {
    int64_t car_us;   // arrival time of the last car frame followed
    int64_t sent_us;  // when this sender last sent, 0 = not yet
} can_follow_t;

// True right after each new car frame, or once per period while the car is
// silent. Call it every few ms.
bool can_follow_due(const char *msg, can_follow_t *st);

// One-shot send: zeroed frame, pack one signal (auto-writing its mux selector),
// auto counter + checksum, transmit on `bus`. Names resolved internally.
esp_err_t can_send(uint8_t bus, const char *msg, const char *sig, double value, bool scaling);

// Read-modify-write one-shot: like can_send but seeds the frame from the live
// cached bytes so every other signal (including bits no DBC signal covers) is
// preserved. Returns ESP_ERR_NOT_FOUND if no live frame has been received yet.
esp_err_t can_send_live(uint8_t bus, const char *msg, const char *sig, double value, bool scaling);

// Feed a received frame into the DBC value cache. Called by the CAN RX path for
// every frame; frames whose id matches a generated message are kept as the
// latest value (the basis for can_get / can_send_live / can_frame_live). Frames
// with no DBC definition are ignored. No registration needed — like opendbc's
// CANParser keeping `vl` for every message in the loaded DBC.
void dbc_observe_frame(const can_tagged_frame_t *f);

// Seed a message's rolling counter from the live bus frame so the next send
// continues the car's sequence: counter is set to the last value seen, and the
// next send emits last+1. Requires the message watched.
esp_err_t dbc_counter_seed_from_bus(uint8_t bus, const char *msg);

// ---- Raw-frame helpers (for payloads spanning bits no DBC signal names) ----
// Only needed when you must write reserved/unnamed bytes directly (e.g. the
// battery-preheat magic payload). Normal signal traffic should use can_send /
// can_send_live. These are stateless: you own the can_frame_t.

// Zero `out` and set its id/dlc from the DBC (a from-scratch base).
esp_err_t can_frame_init(const char *msg, can_frame_t *out);

// Copy the live cached frame into `out` (RMW base). ESP_ERR_NOT_FOUND if none.
esp_err_t can_frame_live(uint8_t bus, const char *msg, can_frame_t *out);

// Apply the message's rolling counter (+1) and checksum to `f`, then transmit.
esp_err_t can_frame_send(uint8_t bus, const char *msg, can_frame_t *f);

#ifdef __cplusplus
}
#endif
