#include <assert.h>
#include <stdio.h>
#include "smt_protocol.h"

static smt_reply_t send(smt_state_t *st, const void *p, size_t len, bool new_client)
{
    return smt_on_datagram(st, p, len, new_client);
}

static void check_pack(void)
{
    const uint8_t data[8] = { 1, 2, 3, 4, 5, 6, 7, 8 };
    uint8_t rec[SMT_RECORD_SIZE];

    /* The decode a CANserver client does: id = f1 >> 21, len = f2 & 0xF, bus = f2 >> 4. */
    smt_pack(rec, 1, 0x7FF, 8, data);
    const uint8_t full[SMT_RECORD_SIZE] = { 0x00, 0x00, 0xE0, 0xFF, 0x18, 0, 0, 0, 1, 2, 3, 4, 5, 6, 7, 8 };
    assert(memcmp(rec, full, sizeof(rec)) == 0);

    smt_pack(rec, 0, 0x132, 3, data);
    const uint8_t padded[SMT_RECORD_SIZE] = { 0x00, 0x00, 0x40, 0x26, 0x03, 0, 0, 0, 1, 2, 3 };
    assert(memcmp(rec, padded, sizeof(rec)) == 0);

    smt_pack_ack(rec);
    const uint8_t ack[SMT_RECORD_SIZE] = { 0x00, 0x00, 0xC0, 0x00, 0xF0 };
    assert(memcmp(rec, ack, sizeof(rec)) == 0);
}

static void check_v1(void)
{
    smt_state_t st = { 0 };
    assert(!smt_wants(&st, 0, 0x132));
    assert(send(&st, "hello", 5, true) == SMT_REPLY_NONE);
    assert(smt_wants(&st, 0, 0x132) && smt_wants(&st, 1, 0x7FF));
    assert(!smt_wants(&st, 2, 0x132) && !smt_wants(&st, 0, 0x800));
    assert(send(&st, "bye", 3, false) == SMT_REPLY_NONE);
    assert(!smt_wants(&st, 0, 0x132));
}

static void check_v2(void)
{
    smt_state_t st = { 0 };

    /* Filters before a hello are ignored. */
    send(&st, "\x0F\x00\x01\x32", 4, true);
    assert(st.mode == SMT_MODE_OFF);

    /* No filters yet: everything, which is what Scan My Tesla relies on. */
    assert(send(&st, "ehllo", 5, true) == SMT_REPLY_ACK);
    assert(st.mode == SMT_MODE_FILTERED && smt_wants(&st, 0, 0x132) && smt_wants(&st, 1, 0x7FF));
    assert(!smt_wants(&st, 2, 0x132) && !smt_wants(&st, 0, 0x800));

    /* Bus 0 only, any bus, and a truncated trailing entry. */
    send(&st, "\x0F\x00\x01\x32\xFF\x02\x52\x01\x03", 9, false);
    assert(smt_wants(&st, 0, 0x132) && !smt_wants(&st, 1, 0x132));
    assert(smt_wants(&st, 0, 0x252) && smt_wants(&st, 1, 0x252));
    assert(!smt_wants(&st, 1, 0x300) && st.filters == 3);

    /* Out-of-range ids and buses change nothing. */
    send(&st, "\x0F\x00\x08\x00\x02\x01\x32", 7, false);
    assert(!smt_wants(&st, 1, 0x132) && st.filters == 3);

    send(&st, "\x0E\xFF\x02\x52", 4, false);
    assert(!smt_wants(&st, 0, 0x252) && !smt_wants(&st, 1, 0x252) && smt_wants(&st, 0, 0x132));

    /* A heartbeat keeps mode and filters; so does the same client coming back after a timeout. */
    assert(send(&st, "ehllo", 5, false) == SMT_REPLY_ACK);
    assert(smt_wants(&st, 0, 0x132));
    st.mode = SMT_MODE_OFF;
    assert(!smt_wants(&st, 0, 0x132));
    assert(send(&st, "ehllo", 5, false) == SMT_REPLY_ACK);
    assert(smt_wants(&st, 0, 0x132));

    send(&st, "\x0C", 1, false);
    assert(smt_wants(&st, 1, 0x7FF));
    /* A heartbeat does not undo "send all". */
    send(&st, "ehllo", 5, false);
    assert(smt_wants(&st, 1, 0x7FF));

    send(&st, "\x18", 1, false);
    assert(st.mode == SMT_MODE_FILTERED && st.filters == 0);

    /* Another client starts with no filters. */
    send(&st, "\x0F\x00\x01\x32", 4, false);
    assert(!smt_wants(&st, 0, 0x252));
    assert(send(&st, "ehllo", 5, true) == SMT_REPLY_ACK);
    assert(st.mode == SMT_MODE_FILTERED && st.filters == 0 && smt_wants(&st, 0, 0x252));

    assert(send(&st, "", 0, false) == SMT_REPLY_NONE);
    assert(send(&st, "\x42", 1, false) == SMT_REPLY_NONE);
}

int main(void)
{
    check_pack();
    check_v1();
    check_v2();
    puts("smt protocol tests passed");
    return 0;
}
