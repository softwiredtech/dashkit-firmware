// Host tests for the regen limit automation: limit steps, the P reset, the
// ramp up and the cold pack cap. Includes the module source to reach its
// static functions.

#include "../../main/automation/regen_limit.c"

#include <stdio.h>
#include <string.h>

int64_t g_fake_time_us;

static can_frame_t g_sent_frame;

esp_err_t can_manager_send(uint8_t bus, const can_frame_t *frame)
{
    (void)bus;
    g_sent_frame = *frame;
    return ESP_OK;
}

bool sport_kickdown_injecting(void) { return false; }

static int g_status_count;
static int g_status_value = -1;
static int g_status_selectable = -1;

esp_err_t can_manager_push_status(uint32_t id, const uint8_t *data, uint8_t len)
{
    if (id == CAN_STATUS_REGEN_LIMIT_ID && len == 2) {
        g_status_count++;
        g_status_value = data[0];
        g_status_selectable = data[1];
    }
    return ESP_OK;
}

static int g_fail;
#define CHECK(cond) do { if (!(cond)) { printf("FAIL %s:%d %s\n", __FILE__, __LINE__, #cond); g_fail = 1; } } while (0)

static void feed(uint8_t bus, const char *msg, const char *sig, int64_t raw)
{
    dbc_msg_t m = dbc_msg(msg);
    can_tagged_frame_t f = { 0 };
    can_frame_init(msg, &f.frame);
    dbc_pack(f.frame.data, dbc_sig(m, sig), raw);
    f.bus_id = bus;
    dbc_observe_frame(&f);
}

// The counter of the frame we send after the car frame with this counter, or
// -1 if no frame is due.
static int sent_counter(int car_counter)
{
    feed(PT_BUS, PT_MSG, "UI_powertrainControlCounter", car_counter);
    if (!pt_frame_due()) {
        return -1;
    }
    can_frame_t f;
    CHECK(can_frame_live(PT_BUS, PT_MSG, &f) == ESP_OK);
    CHECK(can_frame_send(PT_BUS, PT_MSG, &f) == ESP_OK);
    return (int)dbc_unpack(g_sent_frame.data, dbc_sig(dbc_msg(PT_MSG), "UI_powertrainControlCounter"));
}

static int g_gear = GEAR_P;

static void set_gear(int gear)
{
    g_gear = gear;
    feed(GEAR_BUS, GEAR_MSG, GEAR_SIG, gear);
}

// One pass of the inject loop without the send. The car sends the gear and
// the powertrain frame just before it.
static int step(int car_raw)
{
    feed(GEAR_BUS, GEAR_MSG, GEAR_SIG, g_gear);
    feed(PT_BUS, PT_MSG, PT_SIG, car_raw);
    int car;
    int out = next_out(esp_timer_get_time(), &car);
    CHECK(car == car_raw);
    s_out_raw = out;
    return out;
}

int main(void)
{
    dbc_init();
    g_fake_time_us = 1000000;
    regen_limit_init(NULL);

    // Car default: no injection.
    set_gear(GEAR_D);
    CHECK(step(20) == -1);

    // Layout check: the 2022.45+ layout passes, 2021-layout frames fail.
    {
        uint8_t ok[8]     = { 0x1F, 0x3F, 0x14, 0x08, 0xFF, 0x01, 0x00, 0x00 };  // 2026, HOLD
        uint8_t old_sna[8] = { 0x1F, 0x3F, 0xFF, 0xC8, 0x00, 0x00, 0x00, 0x00 }; // 2021, 100 %
        uint8_t old_lim[8] = { 0x1F, 0x3F, 0x23, 0xC8, 0x00, 0x00, 0x00, 0x00 }; // 2021, 85 kph
        uint8_t b_hold[8] = { 0x1F, 0x3F, 0x14, 0x80, 0x00, 0x00, 0x00, 0x00 };  // 2022-2025, HOLD
        CHECK(pt_layout_ok(ok));
        CHECK(pt_layout_ok(b_hold));
        CHECK(!pt_layout_ok(old_sna));
        CHECK(!pt_layout_ok(old_lim));
    }

    // Cycle: 0 -> 25 -> 50 -> 75 -> car default.
    regen_limit_on_config(NULL, VC_CMD_REGEN_LIMIT_CYCLE, 0);
    CHECK(s_limit_pct == 0);
    CHECK(step(20) == 0);
    regen_limit_on_config(NULL, VC_CMD_REGEN_LIMIT_CYCLE, 0);
    CHECK(s_limit_pct == 25);
    // A step up ramps from 0 to 5 raw (25 %) over RAMP_UP_MS.
    CHECK(step(20) == 0);
    g_fake_time_us += RAMP_UP_MS * 1000 / 2;
    CHECK(step(20) == 2);
    g_fake_time_us += RAMP_UP_MS * 1000;
    CHECK(step(20) == 5);
    regen_limit_on_config(NULL, VC_CMD_REGEN_LIMIT_CYCLE, 0);
    CHECK(s_limit_pct == 50);
    regen_limit_on_config(NULL, VC_CMD_REGEN_LIMIT_CYCLE, 0);
    CHECK(s_limit_pct == 75);
    regen_limit_on_config(NULL, VC_CMD_REGEN_LIMIT_CYCLE, 0);
    CHECK(s_limit_pct == LIMIT_NONE);
    // Back to car default ramps up. Then the injection stops.
    g_fake_time_us += RAMP_UP_MS * 1000;
    CHECK(step(20) == -1);

    // Lower limit applies at once.
    regen_limit_on_config(NULL, VC_CMD_REGEN_LIMIT_SET, 50);
    g_fake_time_us += RAMP_UP_MS * 1000;
    CHECK(step(20) == 10);
    regen_limit_on_config(NULL, VC_CMD_REGEN_LIMIT_SET, 0);
    CHECK(step(20) == 0);

    // Cold pack: never more than the car sends.
    regen_limit_on_config(NULL, VC_CMD_REGEN_LIMIT_SET, 75);
    g_fake_time_us += RAMP_UP_MS * 1000;
    CHECK(step(8) == 8);

    // Shift to P resets to car default.
    set_gear(GEAR_P);
    CHECK(step(20) == -1);
    CHECK(s_limit_pct == LIMIT_NONE);

    // A limit set in P waits for R/N/D and survives P until then.
    regen_limit_on_config(NULL, VC_CMD_REGEN_LIMIT_SET, 0);
    CHECK(step(20) == -1);
    CHECK(s_limit_pct == 0);
    set_gear(GEAR_R);
    CHECK(step(20) == 0);

    // A silent drive inverter resets to car default.
    g_fake_time_us += (GEAR_MAX_AGE_MS + 1) * 1000;
    feed(PT_BUS, PT_MSG, PT_SIG, 20);
    CHECK(!update_gear());
    CHECK(s_limit_pct == LIMIT_NONE);

    // Values above 100 mean car default.
    set_gear(GEAR_D);
    regen_limit_on_config(NULL, VC_CMD_REGEN_LIMIT_SET, 30);
    CHECK(s_limit_pct == 30);
    regen_limit_on_config(NULL, VC_CMD_REGEN_LIMIT_SET, 255);
    CHECK(s_limit_pct == LIMIT_NONE);

    // Status: reported at once on a change, then again only after the period.
    regen_limit_on_config(NULL, VC_CMD_REGEN_LIMIT_SET, 255);
    publish_status(g_fake_time_us);
    CHECK(g_status_value == 0xFF);
    int sent = g_status_count;
    publish_status(g_fake_time_us + 1000);
    CHECK(g_status_count == sent);
    regen_limit_on_config(NULL, VC_CMD_REGEN_LIMIT_CYCLE, 0);
    publish_status(g_fake_time_us + 2000);
    CHECK(g_status_count == sent + 1);
    CHECK(g_status_value == 0);
    publish_status(g_fake_time_us + 2000 + STATUS_PERIOD_MS * 1000LL);
    CHECK(g_status_count == sent + 2);
    CHECK(g_status_value == 0);

    // INVALID (0) and SNA (7) gear values keep the last state.
    set_gear(GEAR_D);
    regen_limit_on_config(NULL, VC_CMD_REGEN_LIMIT_SET, 0);
    CHECK(step(20) == 0);
    set_gear(7);
    CHECK(step(20) == 0);
    set_gear(0);
    CHECK(step(20) == 0);
    CHECK(s_limit_pct == 0);
    set_gear(GEAR_P);
    CHECK(step(20) == -1);
    set_gear(0);
    CHECK(step(20) == -1);

    // A stale car UI_powertrainControl frame stops the injection.
    set_gear(GEAR_D);
    regen_limit_on_config(NULL, VC_CMD_REGEN_LIMIT_SET, 0);
    CHECK(step(20) == 0);
    g_fake_time_us += (PT_MAX_AGE_MS + 1) * 1000;
    feed(GEAR_BUS, GEAR_MSG, GEAR_SIG, GEAR_D);
    int car;
    CHECK(next_out(g_fake_time_us, &car) == -1);
    CHECK(!pt_frame_due());
    CHECK(s_limit_pct == 0);

    // At most one injected frame follows each car frame.
    feed(PT_BUS, PT_MSG, PT_SIG, 20);
    CHECK(pt_frame_due());
    CHECK(!pt_frame_due());
    g_fake_time_us += 500 * 1000;
    feed(PT_BUS, PT_MSG, PT_SIG, 20);
    CHECK(pt_frame_due());
    CHECK(!pt_frame_due());

    // Our counter is always the car's counter + 1. The car sends about every
    // 900 ms. With an equal counter, the receiver can drop our frame as a
    // repeat, and the limit then has no effect.
    g_fake_time_us += 900 * 1000;
    CHECK(sent_counter(4) == 5);
    // An injection that starts late in the car's period waits for the next
    // car frame.
    g_fake_time_us += 900 * 1000;
    feed(PT_BUS, PT_MSG, "UI_powertrainControlCounter", 5);
    g_fake_time_us += 600 * 1000;
    dbc_counter_seed_from_bus(PT_BUS, PT_MSG);
    CHECK(!pt_frame_due());
    g_fake_time_us += 300 * 1000;
    CHECK(sent_counter(6) == 7);
    g_fake_time_us += 900 * 1000;
    CHECK(sent_counter(7) == 8);
    // A car frame that we did not receive (8) does not shift the counter.
    g_fake_time_us += 1800 * 1000;
    CHECK(sent_counter(9) == 10);
    // The counter wraps.
    g_fake_time_us += 900 * 1000;
    CHECK(sent_counter(15) == 0);

    // A limit set in P, never driven, resets when DI_systemStatus stops.
    set_gear(GEAR_P);
    CHECK(step(20) == -1);
    regen_limit_on_config(NULL, VC_CMD_REGEN_LIMIT_SET, 0);
    CHECK(step(20) == -1);
    CHECK(s_limit_pct == 0);
    g_fake_time_us += (GEAR_MAX_AGE_MS + 1) * 1000;
    CHECK(!update_gear());
    CHECK(s_limit_pct == LIMIT_NONE);

    // While DI_systemStatus is silent, a limit cannot be selected. The app
    // gets a report at once, also if the limit did not change.
    publish_status(g_fake_time_us);
    CHECK(g_status_value == 0xFF && g_status_selectable == 0);
    sent = g_status_count;
    regen_limit_on_config(NULL, VC_CMD_REGEN_LIMIT_SET, 0);
    CHECK(s_limit_pct == LIMIT_NONE);
    publish_status(g_fake_time_us + 1000);
    CHECK(g_status_count == sent + 1);
    CHECK(g_status_value == 0xFF && g_status_selectable == 0);
    regen_limit_on_config(NULL, VC_CMD_REGEN_LIMIT_CYCLE, 0);
    CHECK(s_limit_pct == LIMIT_NONE);
    publish_status(g_fake_time_us + 2000);
    CHECK(g_status_count == sent + 2);
    // The gear is back, also in P: reported at once, and a limit can be set.
    set_gear(GEAR_P);
    publish_status(g_fake_time_us + 3000);
    CHECK(g_status_count == sent + 3);
    CHECK(g_status_selectable == 1);
    regen_limit_on_config(NULL, VC_CMD_REGEN_LIMIT_SET, 0);
    CHECK(s_limit_pct == 0);
    CHECK(step(20) == -1);
    CHECK(s_limit_pct == 0);
    regen_limit_on_config(NULL, VC_CMD_REGEN_LIMIT_SET, 255);

    // A ramp that starts after the inject task read the time does not go
    // below its start value.
    s_out_raw = 0;
    set_gear(GEAR_D);
    regen_limit_on_config(NULL, VC_CMD_REGEN_LIMIT_SET, 50);
    CHECK(target_raw(20, true, g_fake_time_us - 1000) == 0);
    s_out_raw = -1;
    regen_limit_on_config(NULL, VC_CMD_REGEN_LIMIT_SET, 255);

    // A car frame in the 2021 layout stops the injection.
    set_gear(GEAR_D);
    regen_limit_on_config(NULL, VC_CMD_REGEN_LIMIT_SET, 0);
    CHECK(step(20) == 0);
    {
        can_tagged_frame_t f = { 0 };
        can_frame_init(PT_MSG, &f.frame);
        f.frame.data[2] = 0xFF;   // UI_speedLimit SNA
        f.frame.data[3] = 0xC8;   // UI_regenTorqueMax 100 %
        f.bus_id = PT_BUS;
        dbc_observe_frame(&f);
        feed(GEAR_BUS, GEAR_MSG, GEAR_SIG, GEAR_D);
        int car_old;
        CHECK(next_out(g_fake_time_us, &car_old) == -1);
        CHECK(s_layout_state == 0);
    }
    CHECK(step(20) == 0);
    CHECK(s_layout_state == 1);
    regen_limit_on_config(NULL, VC_CMD_REGEN_LIMIT_SET, 255);

    // regen_limit_apply packs the active value into bits 16-20 only, and
    // only into a frame that passes the layout check.
    uint8_t data[8];
    memset(data, 0x00, sizeof(data));
    data[3] = 0x08;   // UI_stoppingMode HOLD
    s_out_raw = -1;
    data[2] = 0x14;
    regen_limit_apply(data);
    CHECK(data[2] == 0x14);
    s_out_raw = 10;
    regen_limit_apply(data);
    CHECK(data[2] == 0x0A);
    CHECK(data[3] == 0x08);
    uint8_t old[8] = { 0x1F, 0x3F, 0xFF, 0xC8, 0, 0, 0, 0 };
    regen_limit_apply(old);
    CHECK(old[2] == 0xFF && old[3] == 0xC8);

    if (g_fail) {
        return 1;
    }
    printf("ALL TESTS PASSED\n");
    return 0;
}
