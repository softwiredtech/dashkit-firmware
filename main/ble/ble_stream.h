#pragma once

// CAN packet building and primary device choice. Plain C, host-tested (test_ble_stream.c).

#include "can_interface.h"
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

// The devices after the primary one get a packet only while this many of NimBLE's 36 buffers are free (about
// one packet waiting): a slower link (an iPhone's 30 ms interval) then misses packets instead of holding the
// buffers the primary device needs, which would stall the stream to both.
#define BLE_STREAM_SPARE_BUFS 32

// Does this device get this frame?
typedef bool (*ble_stream_want_fn)(const can_tagged_frame_t *f, void *ctx);

// Packs wanted frames from *from until the buffer is full; advances *from. Returns the length, 0 if none.
// Format: [count][timestamp_us LE32, bus, addr LE32, len, data...]...  (18 bytes per 8-byte frame)
size_t ble_stream_build(const can_tagged_frame_t *frames, int count, int *from, uint8_t *buf, size_t buf_size,
                        ble_stream_want_fn want, void *ctx);

// One connected device, as the primary choice sees it.
typedef struct {
    bool     receiver;   // encrypted and subscribed to the CAN stream
    bool     writable;   // not in read-only mode
    uint32_t sub_seq;    // order of its last subscribe (higher = later)
} ble_stream_cand_t;

// The primary device: the writable receiver that subscribed last, which also drives the vehicle; with no writable
// one, the receiver that subscribed last (it gets the stream first, but drives nothing). -1 if none.
int ble_stream_pick_primary(const ble_stream_cand_t *c, int n);
