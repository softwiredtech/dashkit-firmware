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
static int g_status_opcode = -1;

esp_err_t can_manager_push_status(uint32_t id, const uint8_t *data, uint8_t len)
{
    if (id == CAN_STATUS_REGEN_LIMIT_ID && len == 3) {
        g_status_count++;
        g_status_value = data[0];
        g_status_selectable = data[1];
        g_status_opcode = data[2];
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
    if (strcmp(msg, PT_MSG) == 0) {
        f.frame.data[4] = 0xFF;
        f.frame.data[5] = 1;
    }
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
    if (REGEN_SET_OPCODE) CHECK(car == car_raw);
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

    CHECK(VC_CMD_REGEN_LIMIT_SET == 0x56);
    regen_limit_on_config(NULL, 0x54, 0);
    CHECK(s_limit_pct == LIMIT_NONE);
    publish_status(g_fake_time_us);
    CHECK(g_status_opcode == REGEN_SET_OPCODE);
    can_frame_t ok = { .dlc = 8, .data = {0x1F, 0x3F, 0x14, 0x08, 0xFF, 0x01} };
    if (REGEN_SET_OPCODE == 0) {
        CHECK(!pt_layout_ok(&ok));
        CHECK(!g_status_selectable);
        regen_limit_on_config(NULL, VC_CMD_REGEN_LIMIT_SET, 0);
        regen_limit_on_config(NULL, VC_CMD_REGEN_LIMIT_CYCLE, 0);
        CHECK(s_limit_pct == LIMIT_NONE);
        return g_fail;
    }
    CHECK(pt_layout_ok(&ok));
    CHECK(g_status_selectable == 1);
    // A legacy speed limit of 85 km/h and 50% regen passed both old tests.
    can_frame_t legacy = { .dlc = 8, .data = {0x1F, 0x3F, 0x23, 0x64} };
    CHECK(!pt_layout_ok(&legacy));
    legacy.data[2] = 0xFF;
    legacy.data[3] = 0xC8;
    CHECK(!pt_layout_ok(&legacy));
    can_frame_t short_frame = ok;
    short_frame.dlc = 7;
    CHECK(!pt_layout_ok(&short_frame));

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

    // Neither an app request nor a gesture in Park can arm the next drive.
    regen_limit_on_config(NULL, VC_CMD_REGEN_LIMIT_SET, 0);
    CHECK(s_limit_pct == LIMIT_NONE);
    regen_limit_on_config(NULL, VC_CMD_REGEN_LIMIT_CYCLE, 0);
    set_gear(GEAR_R);
    CHECK(step(20) == -1);
    regen_limit_on_config(NULL, VC_CMD_REGEN_LIMIT_SET, 0);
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
    CHECK(step(20) == -1);
    regen_limit_on_config(NULL, VC_CMD_REGEN_LIMIT_CYCLE, 0);
    set_gear(0);
    CHECK(step(20) == -1);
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

    set_gear(GEAR_P);
    CHECK(step(20) == -1);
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
    set_gear(GEAR_P);
    publish_status(g_fake_time_us + 3000);
    CHECK(g_status_selectable == 0);
    set_gear(GEAR_N);
    CHECK(step(20) == -1);
    publish_status(g_fake_time_us + 4000);
    CHECK(g_status_selectable == 1);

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

    // The outgoing frame can be newer and colder than the ramp's input.
    s_out_raw = -1;
    CHECK(!regen_limit_apply(&ok));
    s_out_raw = 10;
    CHECK(regen_limit_apply(&ok));
    CHECK(ok.data[2] == 10 && ok.data[3] == 0x08);
    ok.data[2] = 0xA4;
    CHECK(regen_limit_apply(&ok));
    CHECK(ok.data[2] == 0xA4);
    CHECK(!regen_limit_apply(&legacy));
    CHECK(!regen_limit_apply(&short_frame));
    set_gear(GEAR_P);
    CHECK(!regen_limit_apply(&ok));

    if (g_fail) {
        return 1;
    }
    printf("ALL TESTS PASSED\n");
    return 0;
}
