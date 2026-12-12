// Host round-trip unit test for the DBC engine (main/can/dbc/dbc.c).
// Compiled with plain gcc (no ESP-IDF) using the shim headers in shim/.
//
//   gcc -I tools/test/shim -I main/can -I main/can/dbc \
//       tools/test/test_dbc.c main/can/dbc/dbc.c main/can/dbc/dbc_generated.c \
//       -o /tmp/test_dbc && /tmp/test_dbc
//
// Verifies pack/unpack, mux selector, signed extension, Tesla checksum+counter,
// and read-modify-write preservation against the values the old hand-rolled
// per-feature code produced.

#include "dbc.h"
#include "can_manager.h"

#include <stdio.h>
#include <string.h>

int64_t g_fake_time_us;   // esp_timer shim clock

// ---- can_manager stub (records the last sent frame) ----
static can_frame_t s_last_sent;
static int         s_sent_count;

esp_err_t can_manager_send(uint8_t bus, const can_frame_t *frame)
{
    (void)bus;
    s_last_sent = *frame;
    s_sent_count++;
    return ESP_OK;
}

// Push a frame into the DBC value cache, exactly as the CAN RX path would.
static void set_live(uint32_t id, uint8_t dlc, const uint8_t *data)
{
    can_tagged_frame_t f;
    memset(&f, 0, sizeof(f));
    f.bus_id = 1;
    f.frame.id = id;
    f.frame.dlc = dlc;
    memcpy(f.frame.data, data, dlc);
    dbc_observe_frame(&f);
}

// ---- reference implementations copied verbatim from the OLD code ----
static uint8_t ref_tesla_checksum(uint32_t addr, const uint8_t *dat, uint8_t len, uint8_t cb)
{
    uint8_t sum = (addr & 0xFF) + ((addr >> 8) & 0xFF);
    for (uint8_t i = 0; i < len; i++) if (i != cb) sum += dat[i];
    return sum;
}
static void ref_build_left_stalk(uint8_t out[3], uint8_t counter, uint8_t wash_wipe)
{
    out[1] = (counter & 0x0F) | ((wash_wipe & 0x03) << 6);
    out[2] = 0;
    out[0] = ref_tesla_checksum(0x249, out, 3, 0);
}

// ---- tiny test harness ----
static int g_fail;
#define CHECK(cond, ...) do { \
    if (!(cond)) { printf("FAIL: " __VA_ARGS__); printf("\n"); g_fail++; } \
    else { printf("ok:   " __VA_ARGS__); printf("\n"); } \
} while (0)

static dbc_sig_t sig(const char *m, const char *s)
{
    return dbc_sig(dbc_msg(m), s);
}

int main(void)
{
    dbc_init();

    // Filter-only ambient candidate must reach BLE on Vehicle CAN only.
    {
        for (unsigned bus = 0; bus < DBC_HW_FILTER_BUS_COUNT; bus++) {
            unsigned matches = 0;
            const dbc_hw_filter_set_t *fs = &g_dbc_hw_filters[bus];
            for (unsigned i = 0; i < fs->count; i++) {
                if (fs->ids[i] == 0x679) matches++;
            }
            CHECK(matches == (bus == 1 ? 1u : 0u),
                  "ambient id on bus %u: %u matches", bus, matches);
        }
        CHECK(dbc_msg("UI_ambientLightingCtrls") == DBC_MSG_INVALID,
              "ambient candidate remains filter-only");
    }

    // 1. Charge port open = bit0 of byte0 on a zeroed UI_chargeRequest.
    {
        uint8_t d[8] = {0};
        dbc_pack(d, sig("UI_chargeRequest", "UI_openChargePortDoorRequest"), 1);
        CHECK(d[0] == 0x01, "charge open -> data[0]=0x%02X (want 0x01)", d[0]);
    }

    // 2. Charge port close = bit1.
    {
        uint8_t d[8] = {0};
        dbc_pack(d, sig("UI_chargeRequest", "UI_closeChargePortDoorRequest"), 1);
        CHECK(d[0] == 0x02, "charge close -> data[0]=0x%02X (want 0x02)", d[0]);
    }

    // 3. RMW preserves UI_chargeEnableRequest (bit2) while setting open (bit0).
    {
        uint8_t live[4] = { 0x04, 0x00, 0x00, 0x00 };  // bit2 set
        set_live(0x333, 4, live);
        esp_err_t e = can_send_live(1, "UI_chargeRequest", "UI_openChargePortDoorRequest", 1, false);
        CHECK(e == ESP_OK && s_last_sent.data[0] == 0x05,
              "RMW open keeps enable bit2 -> data[0]=0x%02X (want 0x05)",
              s_last_sent.data[0]);
    }

    // 4. DAS_wiperSpeed nibble (byte0 high nibble).
    {
        uint8_t d[8] = {0}; d[0] = 0xF0;
        int64_t v = dbc_unpack(d, sig("DAS_bodyControls", "DAS_wiperSpeed"));
        CHECK(v == 15, "wiperSpeed 0xF0 -> %d (want 15)", (int)v);
        d[0] = 0x00;
        v = dbc_unpack(d, sig("DAS_bodyControls", "DAS_wiperSpeed"));
        CHECK(v == 0, "wiperSpeed 0x00 -> %d (want 0)", (int)v);
    }

    // 5. UI_status2 active touch points (byte3).
    {
        uint8_t d[8] = {0}; d[3] = 4;
        int64_t v = dbc_unpack(d, sig("UI_status2", "UI_activeTouchPoints"));
        CHECK(v == 4, "touchPoints byte3=4 -> %d (want 4)", (int)v);
    }

    // 6. Signed scroll -1 (6-bit) with auto mux selector, via one-shot send.
    {
        s_sent_count = 0;
        can_send(1, "VCLEFT_switchStatus", "VCLEFT_swcLeftScrollTicks", -1, false);
        bool sel_ok  = (s_last_sent.data[0] & 0x03) == 0x01;  // mux index 1
        bool bits_ok = s_last_sent.data[2] == 0x3F;           // -1 in 6 bits
        int64_t back = dbc_unpack(s_last_sent.data,
                                  sig("VCLEFT_switchStatus", "VCLEFT_swcLeftScrollTicks"));
        CHECK(sel_ok && bits_ok && back == -1,
              "scroll -1: sel=0x%02X data[2]=0x%02X unpack=%d (want sel.bit=1, 0x3F, -1)",
              s_last_sent.data[0], s_last_sent.data[2], (int)back);
    }

    // 7. Scaled signal raw round-trip (UI_chargeTerminationPct, scale 0.1, 10-bit).
    {
        uint8_t d[8] = {0};
        dbc_sig_t s = sig("UI_chargeRequest", "UI_chargeTerminationPct");
        dbc_pack(d, s, 800);  // raw -> 80.0%
        int64_t v = dbc_unpack(d, s);
        CHECK(v == 800, "chargeTerminationPct raw 800 round-trip -> %d", (int)v);
    }

    // 7b. PHYSICAL round-trip through scale 0.1: set 80.0% -> raw 800 on the
    // wire; can_get reads it back as 80.0 (physical). Exercises the double path.
    {
        dbc_sig_t s = sig("UI_chargeRequest", "UI_chargeTerminationPct");
        CHECK(dbc_phys_to_raw(s, 80.0) == 800,
              "phys 80.0%% -> raw %d (want 800)", (int)dbc_phys_to_raw(s, 80.0));
        uint8_t d[8] = {0};
        dbc_pack(d, s, dbc_phys_to_raw(s, 80.0));
        set_live(0x333, 4, d);
        double phys = -1.0;
        esp_err_t e = can_get(1, "UI_chargeRequest", "UI_chargeTerminationPct", &phys, true);
        CHECK(e == ESP_OK && phys > 79.99 && phys < 80.01,
              "can_get physical -> %.2f (want 80.00)", phys);
    }

    // 8. SCCM checksum + counter match the old build_left_stalk reference.
    {
        // SCCM not cached yet: counter starts at 0, first send emits 1.
        can_send(1, "SCCM_leftStalk", "SCCM_washWipeButtonStatus", 1, false);
        uint8_t ref[3];
        ref_build_left_stalk(ref, 1, 1);  // counter=1, wash_wipe=1
        bool match = s_last_sent.dlc == 3 &&
                     s_last_sent.data[0] == ref[0] &&
                     s_last_sent.data[1] == ref[1] &&
                     s_last_sent.data[2] == ref[2];
        CHECK(match, "SCCM frame %02X %02X %02X vs ref %02X %02X %02X",
              s_last_sent.data[0], s_last_sent.data[1], s_last_sent.data[2],
              ref[0], ref[1], ref[2]);
    }

    // 9. Counter seed-from-bus: cached counter=9 -> next send emits 10.
    {
        uint8_t live[3] = {0};
        dbc_pack(live, sig("SCCM_leftStalk", "SCCM_leftStalkCounter"), 9);
        set_live(0x249, 3, live);
        dbc_counter_seed_from_bus(1, "SCCM_leftStalk");
        can_send(1, "SCCM_leftStalk", "SCCM_washWipeButtonStatus", 1, false);
        int64_t c = dbc_unpack(s_last_sent.data, sig("SCCM_leftStalk", "SCCM_leftStalkCounter"));
        CHECK(c == 10, "seed 9 then send -> counter %d (want 10)", (int)c);
    }

    // 10. Freshness: a cached frame counts as fresh only within max_age_ms.
    {
        uint8_t d[3] = {0};
        g_fake_time_us = 10 * 1000 * 1000;
        set_live(0x249, 3, d);
        g_fake_time_us += 400 * 1000;
        CHECK(can_msg_fresh("SCCM_leftStalk", 500), "400 ms old frame should be fresh");
        g_fake_time_us += 200 * 1000;
        CHECK(!can_msg_fresh("SCCM_leftStalk", 500), "600 ms old frame should be stale");
        CHECK(!can_msg_fresh("EPBR_internalStatus", 500), "never-seen message should not be fresh");
        CHECK(!can_msg_fresh("NoSuchMessage", 500), "unknown message should not be fresh");
    }

    // 10b. can_get_fresh: the value only from a young enough frame; 0 = three DBC periods (SCCM_leftStalk: 50 ms).
    {
        uint8_t d[3] = {0};
        double v = -1;
        dbc_pack(d, sig("SCCM_leftStalk", "SCCM_washWipeButtonStatus"), 1);
        g_fake_time_us = 20 * 1000 * 1000;
        set_live(0x249, 3, d);
        g_fake_time_us += 140 * 1000;
        CHECK(can_get_fresh(1, "SCCM_leftStalk", "SCCM_washWipeButtonStatus", 0, &v, false) == ESP_OK && v == 1,
              "140 ms old frame is within 3 periods (150 ms)");
        g_fake_time_us += 20 * 1000;
        CHECK(can_get_fresh(1, "SCCM_leftStalk", "SCCM_washWipeButtonStatus", 0, &v, false) == ESP_ERR_TIMEOUT,
              "160 ms old frame is older than 3 periods");
        CHECK(can_get_fresh(1, "SCCM_leftStalk", "SCCM_washWipeButtonStatus", 500, &v, false) == ESP_OK,
              "an explicit 500 ms limit still takes it");
        CHECK(can_get(1, "SCCM_leftStalk", "SCCM_washWipeButtonStatus", &v, false) == ESP_OK,
              "can_get ignores age");
        CHECK(can_get_fresh(1, "EPBR_internalStatus", "EPBR_unitStatus", 0, &v, false) == ESP_ERR_NOT_FOUND,
              "never-seen message has no fresh value");
    }

    // 11. Following the car's frames: one send right after each, none while its next is due, our own clock while
    //     it is silent. UI_chargeRequest (0x333): the car sends it every 500 ms.
    {
        uint8_t d[4] = {0};
        can_follow_t st = {0};
        CHECK(g_dbc_messages[dbc_msg("UI_chargeRequest")].period_ms == 500, "UI_chargeRequest period from the DBC");
        g_fake_time_us = 20 * 1000 * 1000;
        set_live(0x333, 4, d);
        CHECK(can_follow_due("UI_chargeRequest", &st), "first call right after a car frame: due");
        g_fake_time_us += 5 * 1000;
        CHECK(!can_follow_due("UI_chargeRequest", &st), "same car frame: not due again");
        g_fake_time_us += 295 * 1000;
        CHECK(can_msg_clear("UI_chargeRequest"), "300 ms after the car's frame: clear");
        g_fake_time_us += 180 * 1000;
        CHECK(!can_msg_clear("UI_chargeRequest"), "480 ms after: the car's next frame is due");
        g_fake_time_us += 20 * 1000;
        set_live(0x333, 4, d);
        g_fake_time_us += 3 * 1000;
        CHECK(can_follow_due("UI_chargeRequest", &st), "after the car's next frame: due");
        g_fake_time_us += 1000 * 1000;
        CHECK(can_msg_clear("UI_chargeRequest"), "car silent for 2 periods: clear");
        CHECK(can_follow_due("UI_chargeRequest", &st), "car silent: due on our own clock");
        g_fake_time_us += 100 * 1000;
        CHECK(!can_follow_due("UI_chargeRequest", &st), "own clock: not again within the period");
        g_fake_time_us += 400 * 1000;
        CHECK(can_follow_due("UI_chargeRequest", &st), "own clock: due a period later");

        st = (can_follow_t){0};
        set_live(0x333, 4, d);
        g_fake_time_us += 450 * 1000;
        CHECK(!can_follow_due("UI_chargeRequest", &st), "first call while the car's next frame is due: wait");
        g_fake_time_us += 50 * 1000;
        set_live(0x333, 4, d);
        g_fake_time_us += 2 * 1000;
        CHECK(can_follow_due("UI_chargeRequest", &st), "then right after it: due");
        can_follow_t none = {0};
        CHECK(can_follow_due("EPBR_internalStatus", &none), "never seen: due at once");
    }

    // 12. Every message the DashKit sends beside the car's frames has a period.
    {
        const char *sent[] = { "UI_vehicleControl", "UI_vehicleControl2", "UI_hvacRequest", "UI_chargeRequest",
                               "UI_powertrainControl", "UI_ventPanelControlRequest", "UI_tripPlanning",
                               "DAS_bodyControls", "VCSEC_requests", "SCCM_leftStalk", "SCCM_rightStalk",
                               "VCLEFT_switchStatus" };
        for (size_t i = 0; i < sizeof(sent) / sizeof(sent[0]); i++) {
            dbc_msg_t m = dbc_msg(sent[i]);
            CHECK(m >= 0 && g_dbc_messages[m].period_ms > 0, "%s has a period", sent[i]);
        }
        CHECK(g_dbc_messages[dbc_msg("UI_tripPlanning")].period_ms == 1000, "UI_tripPlanning: 1000 ms from the manifest");
        CHECK(g_dbc_messages[dbc_msg("SCCM_leftStalk")].period_ms == 50, "SCCM_leftStalk: 50 ms from the manifest");
        CHECK(g_dbc_messages[dbc_msg("SCCM_rightStalk")].period_ms == 100, "SCCM_rightStalk: 100 ms from the manifest");
    }

    // 13. 0x229 checksum is a lookup; the left stalk stays byte-sum.
    {
        CHECK(g_dbc_messages[dbc_msg("SCCM_rightStalk")].checksum_algo == DBC_CKSUM_SCCM_RIGHT,
              "right stalk checksum is the lookup");
        CHECK(g_dbc_messages[dbc_msg("SCCM_leftStalk")].checksum_algo == DBC_CKSUM_TESLA_BYTESUM,
              "left stalk checksum stays byte-sum");
        // Seed N-1 so the next send emits counter N. The first four rows are real 0x229 frames.
        struct { unsigned seed, gear; uint8_t b0, b1; } frames[] = {
            { 15, 3, 0x49, 0x30 },
            { 1,  3, 0x5D, 0x32 },
            { 8,  4, 0x54, 0x49 },
            { 12, 3, 0x20, 0x3D },
            { 15, 1, 0xA6, 0x10 }, // 0x46 ^ 0xE0, counter 0
            { 15, 2, 0xA9, 0x20 }, // 0x46 ^ 0xEF, counter 0
        };
        for (size_t i = 0; i < sizeof(frames) / sizeof(frames[0]); i++) {
            uint8_t live[3] = { 0, (uint8_t)(frames[i].seed & 0x0F), 0 };
            set_live(0x229, 3, live);
            dbc_counter_seed_from_bus(1, "SCCM_rightStalk");
            can_send(1, "SCCM_rightStalk", "SCCM_gearStalkStatus", frames[i].gear, false);
            CHECK(s_last_sent.dlc == 3 && s_last_sent.data[0] == frames[i].b0 &&
                  s_last_sent.data[1] == frames[i].b1 && s_last_sent.data[2] == 0,
                  "right stalk gear %u -> %02X %02X %02X (want %02X %02X 00)",
                  frames[i].gear, s_last_sent.data[0], s_last_sent.data[1], s_last_sent.data[2],
                  frames[i].b0, frames[i].b1);
        }
        // Park pressed XORs 0xE9. Counter 0, gear idle: 0x46 ^ 0xE9 = 0xAF.
        {
            uint8_t live[3] = { 0, 0x0F, 0 };
            can_frame_t f;
            set_live(0x229, 3, live);
            dbc_counter_seed_from_bus(1, "SCCM_rightStalk");
            CHECK(can_frame_init("SCCM_rightStalk", &f) == ESP_OK, "right stalk frame init");
            dbc_pack(f.data, sig("SCCM_rightStalk", "SCCM_parkButtonStatus"), 1);
            CHECK(can_frame_send(1, "SCCM_rightStalk", &f) == ESP_OK, "right stalk park send");
            CHECK(f.data[0] == 0xAF && f.data[1] == 0x00 && f.data[2] == 0x01,
                  "park XOR -> %02X %02X %02X (want AF 00 01)", f.data[0], f.data[1], f.data[2]);
        }
    }

    // 14. Motorola torsion-bar torque. Bytes match cantools for raw 2050 (0 Nm) and 2300 (2.5 Nm).
    {
        dbc_sig_t tq = sig("EPAS3S_sysStatus", "EPAS3S_torsionBarTorque");
        dbc_sig_t eac = sig("EPAS3S_sysStatus", "EPAS3S_eacStatus");
        uint8_t d[8];
        const uint8_t nm0[8] = { 0x00, 0x00, 0x01, 0x00, 0x40, 0x00, 0x00, 0x00 };
        const uint8_t nm25[8] = { 0x00, 0x00, 0x01, 0x1f, 0x80, 0x00, 0x40, 0x00 };
        memset(d, 0, sizeof d);
        dbc_pack(d, tq, 2050);
        CHECK(memcmp(d, nm0, 8) == 0 && dbc_unpack(d, tq) == 2050 && dbc_raw_to_phys(tq, 2050) == 0.0,
              "0 Nm torsion bar packs and unpacks");
        memset(d, 0, sizeof d);
        dbc_pack(d, tq, 2300);
        dbc_pack(d, eac, 2);
        CHECK(memcmp(d, nm25, 8) == 0 && dbc_unpack(d, tq) == 2300 && dbc_unpack(d, eac) == 2,
              "2.5 Nm sits beside little-endian EAC_ACTIVE");
        CHECK(g_dbc_signals[tq].big_endian == 1 && g_dbc_signals[eac].big_endian == 0,
              "torque is Motorola, eac stays Intel");
        CHECK(dbc_phys_to_raw(tq, 2.5) == 2300, "2.5 Nm raw is 2300");
    }

    printf("\n%s\n", g_fail ? "TESTS FAILED" : "ALL TESTS PASSED");
    return g_fail ? 1 : 0;
}
