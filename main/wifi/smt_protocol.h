#pragma once

// Panda UDP protocol as spoken by CANserver, which is what Scan My Tesla's
// "WiFi CANserver" adapter option talks to (UDP port 1338, client initiates).
// https://github.com/joshwardell/CANserver/wiki/PandaProtocol
//
// Client -> server datagrams:
//   "hello"                   v1: stream every frame
//   "ehllo"                   v2: reply with an ACK frame, stream what the filters ask for
//   "bye"                     stop
//   0x0F {bus, id_hi, id_lo}* add filters (bus 0xFF = any bus)
//   0x0E {bus, id_hi, id_lo}* remove filters
//   0x18                      clear filters
//   0x0C                      stream every frame
// The client repeats its hello every <=5 s; the server stops after 10 s of silence.
//
// One departure from the CANserver spec, which sends a v2 client nothing until
// it adds a filter: Scan My Tesla (iOS, Dec 2026) says "ehllo", never sends a
// filter and waits for data. So a v2 client with no filters gets every frame.
//
// Server -> client datagrams: 1..SMT_MAX_RECORDS 16-byte records, little-endian:
//   u32 id << 21, u32 len | bus << 4, 8 data bytes

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#define SMT_UDP_PORT        1338
#define SMT_RECORD_SIZE     16
#define SMT_MAX_RECORDS     48      // 768 bytes, what CANserver sends at most
#define SMT_TIMEOUT_MS      10000
#define SMT_BUS_COUNT       2
#define SMT_BUS_ANY         0xFF
#define SMT_BUS_INTERNAL    15
#define SMT_ID_ACK          0x006

typedef enum {
    SMT_MODE_OFF = 0,
    SMT_MODE_FILTERED,
    SMT_MODE_ALL,
} smt_mode_t;

typedef enum {
    SMT_REPLY_NONE = 0,
    SMT_REPLY_ACK,
} smt_reply_t;

typedef struct {
    volatile uint8_t mode;
    volatile uint16_t filters;   // bits set in want[]
    volatile uint8_t want[SMT_BUS_COUNT][2048 / 8];
} smt_state_t;

static inline void smt_pack(uint8_t *rec, uint8_t bus, uint32_t id, uint8_t len, const uint8_t *data)
{
    if (len > 8) len = 8;
    const uint32_t f1 = id << 21;
    const uint32_t f2 = (uint32_t)len | ((uint32_t)bus << 4);
    for (int i = 0; i < 4; i++) {
        rec[i]     = (uint8_t)(f1 >> (8 * i));
        rec[4 + i] = (uint8_t)(f2 >> (8 * i));
    }
    memset(rec + 8, 0, 8);
    if (len) memcpy(rec + 8, data, len);
}

static inline void smt_pack_ack(uint8_t *rec)
{
    smt_pack(rec, SMT_BUS_INTERNAL, SMT_ID_ACK, 0, NULL);
}

static inline bool smt_wants(const smt_state_t *st, uint8_t bus, uint32_t id)
{
    if (bus >= SMT_BUS_COUNT || id > 0x7FF) return false;
    switch (st->mode) {
    case SMT_MODE_ALL:      return true;
    case SMT_MODE_FILTERED: return !st->filters || ((st->want[bus][id >> 3] >> (id & 7)) & 1);
    default:                return false;
    }
}

static inline void smt_clear_filters(smt_state_t *st)
{
    for (int b = 0; b < SMT_BUS_COUNT; b++) {
        for (size_t i = 0; i < sizeof(st->want[b]); i++) st->want[b][i] = 0;
    }
    st->filters = 0;
}

static inline void smt_edit_filters(smt_state_t *st, const uint8_t *p, size_t len, bool add)
{
    for (; len >= 3; p += 3, len -= 3) {
        const uint8_t bus = p[0];
        const uint32_t id = ((uint32_t)p[1] << 8) | p[2];
        if (id > 0x7FF) continue;
        for (uint8_t b = 0; b < SMT_BUS_COUNT; b++) {
            if (bus != b && bus != SMT_BUS_ANY) continue;
            if (add) st->want[b][id >> 3] |= (uint8_t)(1u << (id & 7));
            else     st->want[b][id >> 3] &= (uint8_t)~(1u << (id & 7));
        }
    }
    unsigned n = 0;
    for (int b = 0; b < SMT_BUS_COUNT; b++) {
        for (size_t i = 0; i < sizeof(st->want[b]); i++) n += (unsigned)__builtin_popcount(st->want[b][i]);
    }
    st->filters = (uint16_t)n;
}

static inline bool smt_is_hello(const uint8_t *p, size_t len)
{
    return len >= 5 && (memcmp(p, "hello", 5) == 0 || memcmp(p, "ehllo", 5) == 0);
}

// Apply one client datagram. `new_client` drops the previous client's filters
// on a v2 hello; a returning client keeps its own.
static inline smt_reply_t smt_on_datagram(smt_state_t *st, const uint8_t *p, size_t len, bool new_client)
{
    if (len == 0) return SMT_REPLY_NONE;
    if (len >= 5 && memcmp(p, "hello", 5) == 0) {
        st->mode = SMT_MODE_ALL;
        return SMT_REPLY_NONE;
    }
    if (len >= 5 && memcmp(p, "ehllo", 5) == 0) {
        if (new_client) smt_clear_filters(st);
        if (new_client || st->mode == SMT_MODE_OFF) st->mode = SMT_MODE_FILTERED;
        return SMT_REPLY_ACK;
    }
    if (len >= 3 && memcmp(p, "bye", 3) == 0) {
        st->mode = SMT_MODE_OFF;
        return SMT_REPLY_NONE;
    }
    if (st->mode == SMT_MODE_OFF) return SMT_REPLY_NONE;
    switch (p[0]) {
    case 0x0F:
        smt_edit_filters(st, p + 1, len - 1, true);
        break;
    case 0x0E:
        smt_edit_filters(st, p + 1, len - 1, false);
        break;
    case 0x18:
        smt_clear_filters(st);
        st->mode = SMT_MODE_FILTERED;
        break;
    case 0x0C:
        st->mode = SMT_MODE_ALL;
        break;
    default:
        break;
    }
    return SMT_REPLY_NONE;
}
