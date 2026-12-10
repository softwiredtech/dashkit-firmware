#include "ble_stream.h"

#include <string.h>

static void put_le32(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)v;
    p[1] = (uint8_t)(v >> 8);
    p[2] = (uint8_t)(v >> 16);
    p[3] = (uint8_t)(v >> 24);
}

size_t ble_stream_build(const can_tagged_frame_t *frames, int count, int *from, uint8_t *buf, size_t buf_size,
                        ble_stream_want_fn want, void *ctx)
{
    size_t pos = 1;
    uint8_t n = 0;
    for (; *from < count; (*from)++) {
        const can_tagged_frame_t *f = &frames[*from];
        if (want && !want(f, ctx)) continue;
        uint8_t len = f->frame.dlc > 8 ? 8 : f->frame.dlc;  // DashPilot expects classic CAN (max 8)
        // timestamp(4) + bus(1) + addr(4) + len(1) + data(n)
        if (pos + 10 + len > buf_size) break;
        put_le32(&buf[pos], f->timestamp_us);
        buf[pos + 4] = f->bus_id;
        put_le32(&buf[pos + 5], f->frame.id);
        buf[pos + 9] = len;
        memcpy(&buf[pos + 10], f->frame.data, len);
        pos += 10 + len;
        n++;
    }
    buf[0] = n;
    return n ? pos : 0;
}

// Claimed devices rank by claim order, so a resubscribe does not take control.
static uint32_t rank(const ble_stream_cand_t *c, int pass) { return pass == 0 ? c->claim_seq : c->sub_seq; }

int ble_stream_pick_primary(const ble_stream_cand_t *c, int n)
{
    int best = -1;
    for (int pass = 0; pass < 3 && best < 0; pass++) {
        for (int i = 0; i < n; i++) {
            if (!c[i].receiver || (pass < 2 && !c[i].writable) || (pass == 0 && !c[i].claimed)) continue;
            if (best < 0 || rank(&c[i], pass) > rank(&c[best], pass)) best = i;
        }
    }
    return best;
}

bool ble_stream_msys_ok(int pool_free, bool in_flight)
{
    return pool_free - STREAM_MSYS_PER_NOTIFY >= (in_flight ? STREAM_MSYS_RESERVE : STREAM_MSYS_MIN);
}
