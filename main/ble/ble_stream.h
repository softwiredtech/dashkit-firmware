#pragma once

// CAN packet building and primary device choice. Plain C, host-tested (test_ble_stream.c).

#include "can_interface.h"
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

// Does this device get this frame?
typedef bool (*ble_stream_want_fn)(const can_tagged_frame_t *f, void *ctx);

// Packs wanted frames from *from until the buffer is full; advances *from. Returns the length, 0 if none.
// Format: [count][timestamp_us LE32, bus, addr LE32, len, data...]...  (18 bytes per 8-byte frame)
size_t ble_stream_build(const can_tagged_frame_t *frames, int count, int *from, uint8_t *buf, size_t buf_size,
                        ble_stream_want_fn want, void *ctx);

typedef struct {
    bool     receiver;   // encrypted and subscribed
    bool     writable;   // not read-only
    uint32_t sub_seq;    // last subscribe (higher = later)
    bool     claimed;    // sent 0x4F 00
    uint32_t claim_seq;  // last 0x4F 00 (higher = later)
} ble_stream_cand_t;

// Latest claimed writable device, else last writable subscriber, else last subscriber; -1 if none.
int ble_stream_pick_primary(const ble_stream_cand_t *c, int n);

// NimBLE's ATT packets (every notify's header, every ATT response) come from msys_1. A stream notify holds one
// msys_1 block, its ATT header, whatever its length: the payload stays in the device's stream pool and ACL
// fragments come from NimBLE's own fragment pool (the ESP32-S3 VHCI transport frees each before the next; EATT off).
#define STREAM_MSYS_PER_NOTIFY 1
#define STREAM_MSYS_RESERVE    12  // msys_1 blocks a device with packets in flight leaves free after its notify
#define STREAM_MSYS_MIN        4   // ... and a device with nothing in flight, so it is never starved

// May a device send a notify while pool_free msys_1 blocks are free? in_flight: it has packets in flight.
bool ble_stream_msys_ok(int pool_free, bool in_flight);
