// Host tests for the regen limit automation: limit steps, the P reset, the
// ramp up and the cold pack cap. Includes the module source to reach its
// static functions.

#include "../../main/automation/regen_limit.c"

#include <stdio.h>
#include <string.h>

int64_t g_fake_time_us;

esp_err_t can_manager_send(uint8_t bus, const can_frame_t *frame)
{
    (void)bus; (void)frame;
    return ESP_OK;
}

bool sport_kickdown_injecting(void) { return false; }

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
    bool driving = update_gear();
    int out = target_raw(car_raw, driving, esp_timer_get_time());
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
    CHECK(step(200) == -1);

    // Cycle: 0 -> 25 -> 50 -> 75 -> car default.
    regen_limit_on_config(NULL, VC_CMD_REGEN_LIMIT_CYCLE, 0);
    CHECK(s_limit_pct == 0);
    CHECK(step(200) == 0);
    regen_limit_on_config(NULL, VC_CMD_REGEN_LIMIT_CYCLE, 0);
    CHECK(s_limit_pct == 25);
    // Going up ramps from 0 to 50 raw over RAMP_UP_MS.
    CHECK(step(200) == 0);
    g_fake_time_us += RAMP_UP_MS * 1000 / 2;
    CHECK(step(200) == 25);
    g_fake_time_us += RAMP_UP_MS * 1000;
    CHECK(step(200) == 50);
    regen_limit_on_config(NULL, VC_CMD_REGEN_LIMIT_CYCLE, 0);
    CHECK(s_limit_pct == 50);
    regen_limit_on_config(NULL, VC_CMD_REGEN_LIMIT_CYCLE, 0);
    CHECK(s_limit_pct == 75);
    regen_limit_on_config(NULL, VC_CMD_REGEN_LIMIT_CYCLE, 0);
    CHECK(s_limit_pct == LIMIT_NONE);
    // Back to car default ramps up, then stops injecting.
    g_fake_time_us += RAMP_UP_MS * 1000;
    CHECK(step(200) == -1);

    // Lower limit applies at once.
    regen_limit_on_config(NULL, VC_CMD_REGEN_LIMIT_SET, 50);
    g_fake_time_us += RAMP_UP_MS * 1000;
    CHECK(step(200) == 100);
    regen_limit_on_config(NULL, VC_CMD_REGEN_LIMIT_SET, 0);
    CHECK(step(200) == 0);

    // Cold pack: never more than the car sends.
    regen_limit_on_config(NULL, VC_CMD_REGEN_LIMIT_SET, 75);
    g_fake_time_us += RAMP_UP_MS * 1000;
    CHECK(step(80) == 80);

    // Shift to P resets to car default.
    set_gear(GEAR_P);
    CHECK(step(200) == -1);
    CHECK(s_limit_pct == LIMIT_NONE);

    // A limit set in P waits for R/N/D and survives P until then.
    regen_limit_on_config(NULL, VC_CMD_REGEN_LIMIT_SET, 0);
    CHECK(step(200) == -1);
    CHECK(s_limit_pct == 0);
    set_gear(GEAR_R);
    CHECK(step(200) == 0);

    // A silent drive inverter resets to car default.
    g_fake_time_us += (GEAR_MAX_AGE_MS + 1) * 1000;
    feed(PT_BUS, PT_MSG, PT_SIG, 200);
    CHECK(!update_gear());
    CHECK(s_limit_pct == LIMIT_NONE);

    // Values above 100 mean car default.
    set_gear(GEAR_D);
    regen_limit_on_config(NULL, VC_CMD_REGEN_LIMIT_SET, 30);
    CHECK(s_limit_pct == 30);
    regen_limit_on_config(NULL, VC_CMD_REGEN_LIMIT_SET, 255);
    CHECK(s_limit_pct == LIMIT_NONE);

    // regen_limit_apply packs the active value only.
    uint8_t data[8];
    memset(data, 0xAA, sizeof(data));
    s_out_raw = -1;
    regen_limit_apply(data);
    CHECK(data[3] == 0xAA);
    s_out_raw = 40;
    regen_limit_apply(data);
    CHECK(data[3] == 40);

    if (g_fail) {
        return 1;
    }
    printf("ALL TESTS PASSED\n");
    return 0;
}
