#include "vehicle_control.h"
#include "dbc.h"
#include "automation_manager.h"
#include "ble_server.h"

#include "esp_log.h"
#include "esp_system.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

static const char *TAG = "veh_ctrl";

#define VC_BUS  1

#define VC_BURST_REPEATS   10
#define VC_BURST_GAP_MS    20

#define VC_RMW_GAP_MS        20
#define VC_RMW_RELEASE_REPS   5

#define REAR_FAN_AUTO       0
#define REAR_FAN_OFF        1
#define REAR_FAN_HIGH       4

#define INJECT_TICK_MS      2   // ours goes out within 2 ms of the car's frame

#define GEAR_BUS      0
#define GEAR_REVERSE  2
#define GEAR_NEUTRAL  3
#define GEAR_DRIVE    4
#define EPB_PARK      3   // EPB{L,R}_unitStatus

// Ages of the car's frames the controls act on (recorded 2026-12-10, median / 99th percentile):
// DI_systemStatus 9 / 50 ms and DI_speed 19 / 71 ms while the drive inverter is awake; EPB{L,R}_internalStatus
// 100 / 230 ms, also while the drive inverter sleeps; UI_hvacRequest and UI_vehicleControl 500 / 750 ms
// (whole-bus pauses up to 2.1 s). UI_FRESH_MS is two periods: past that can_follow_due sends on its own
// cadence, which must not rewrite a stale frame.
#define DI_FRESH_MS      500
#define EPB_FRESH_MS     1000
#define UI_FRESH_MS      1000
#define INJECT_GIVE_UP_MS 5000  // no car frame for this long: the injector stops

// Door unlatch: VCSEC held OPEN for 8 consecutive 100 ms frames in captures,
// but it keeps sending its own all-zero 0x1F9 while we inject. Phase-lock to
// the car: send ours right after each of its frames (so its NONE is overwritten
// within ~1 ms) plus a 20 ms fill, for the same ~800 ms hold. Measured on a
// 2023 Model Y; a plain 20 ms burst also worked but less consistently.
// Reason RKE = remote keyless entry (what the Tesla app's request carries).
#define UNLATCH_FILL_MS     20
#define UNLATCH_HOLD_MS     800
#define CLOSURE_OPEN        3
#define REASON_RKE          1

typedef struct {
    uint8_t     opcode;
    const char *msg;
    const char *sig;
    bool        rmw;
    uint16_t    hold_ms;
} vc_command_t;

static const vc_command_t s_commands[] = {
    { VC_CMD_CLOSURE,           "UI_vehicleControl",  "UI_remoteClosureRequest",       false, 0    },
    { VC_CMD_MIRROR_FOLD,       "UI_vehicleControl",  "UI_mirrorFoldRequest",          false, 0    },
    { VC_CMD_GLOVEBOX,          "UI_vehicleControl2", "UI_gloveboxRequest",            true,  400  },
    { VC_CMD_CHARGE_PORT_OPEN,  "UI_chargeRequest",   "UI_openChargePortDoorRequest",  true,  1000 },
    { VC_CMD_CHARGE_PORT_CLOSE, "UI_chargeRequest",   "UI_closeChargePortDoorRequest", true,  1000 },
};
#define VC_COMMAND_COUNT  (sizeof(s_commands) / sizeof(s_commands[0]))

typedef struct {
    uint8_t  opcode;
    uint16_t value;
} vc_request_t;

static QueueHandle_t s_queue = NULL;
static SemaphoreHandle_t s_unlatch_sem = NULL;   // given on each car 0x1F9 while unlatching
static volatile uint32_t s_unlatch_id = 0;      // 0 = no unlatch in progress

// Overrides one signal on the car's live frame, after each of the car's frames,
// until the driver changes it on the screen or target is cleared.
typedef struct {
    const char  *name;
    const char  *msg;
    const char  *sig;
    can_follow_t follow;
    volatile int target;    // -1 = idle
    volatile int baseline;  // car's value when injection started
} injector_t;

static injector_t s_rear_fan   = { "rear fan",   "UI_hvacRequest",    "UI_hvacReqSecondRowState", { 0 }, -1, -1 };
static injector_t s_mirror_dip = { "mirror dip", "UI_vehicleControl", "UI_mirrorDipOnReverse",    { 0 }, -1, -1 };

// Config opcodes are not CAN frames: they route to an automation's on_config.
static bool is_config_opcode(uint8_t opcode)
{
    return opcode == VC_CMD_BATTERY_PREHEAT ||
           opcode == VC_CMD_MULTI_FINGER_ACTION ||
           opcode == VC_CMD_WIPER_OFF_ENABLE ||
           opcode == VC_CMD_TOUCH_AUTO_HIGH_BEAM_ENABLE ||
           opcode == VC_CMD_CLIMATE_KEEP_ENABLE ||
           opcode == VC_CMD_CLIMATE_KEEP_DURATION ||
           opcode == VC_CMD_SPORT_KICKDOWN_ENABLE ||
           opcode == VC_CMD_SPORT_KICKDOWN_THRESHOLD ||
           opcode == VC_CMD_AC_SWING_TOGGLE ||
           opcode == VC_CMD_AC_SWING_SIDE ||
           opcode == VC_CMD_AC_SWING_INTENSITY ||
           opcode == VC_CMD_SIGNAL_OFF_ENABLE ||
           opcode == VC_CMD_AP_REENGAGE;
}

static const vc_command_t *find_command(uint8_t opcode)
{
    for (size_t i = 0; i < VC_COMMAND_COUNT; i++) {
        if (s_commands[i].opcode == opcode) {
            return &s_commands[i];
        }
    }
    return NULL;
}

// Wait while the car's next frame of `msg` is due, so ours doesn't overlap it.
static void wait_clear(const char *msg)
{
    while (!can_msg_clear(msg)) {
        vTaskDelay(1);
    }
}

// On the car's live frame, so its other signals keep their values (zeroed until one is seen).
static void send_burst(const vc_command_t *cmd, uint16_t value)
{
    ESP_LOGI(TAG, "cmd 0x%02X -> %s.%s = %u", cmd->opcode, cmd->msg, cmd->sig, value);
    for (int i = 0; i < VC_BURST_REPEATS; i++) {
        wait_clear(cmd->msg);
        if (can_send_live(VC_BUS, cmd->msg, cmd->sig, value, false) == ESP_ERR_NOT_FOUND) {
            can_send(VC_BUS, cmd->msg, cmd->sig, value, false);
        }
        vTaskDelay(pdMS_TO_TICKS(VC_BURST_GAP_MS));
    }
}

// Hold the asserted value on the car's live frame for ~hold_ms (read-modify-
// write, so unrelated bits in the frame are preserved), then drive it back to 0.
// With no live frame seen yet (quiet bus), fall back to from-scratch frames.
static void send_rmw_pulse(const vc_command_t *cmd, uint16_t value)
{
    int hold_reps = cmd->hold_ms / VC_RMW_GAP_MS;
    if (hold_reps < 1) {
        hold_reps = 1;
    }

    can_frame_t probe;
    bool live = (can_frame_live(VC_BUS, cmd->msg, &probe) == ESP_OK);
    if (!live) {
        ESP_LOGW(TAG, "%s: no live %s frame, sending from scratch",
                 cmd->sig, cmd->msg);
    }

    for (int i = 0; i < hold_reps; i++) {
        wait_clear(cmd->msg);
        esp_err_t err = live ? can_send_live(VC_BUS, cmd->msg, cmd->sig, value, false)
                             : can_send(VC_BUS, cmd->msg, cmd->sig, value, false);
        if (err != ESP_OK) return;
        vTaskDelay(pdMS_TO_TICKS(VC_RMW_GAP_MS));
    }
    for (int i = 0; i < VC_RMW_RELEASE_REPS; i++) {
        wait_clear(cmd->msg);
        esp_err_t err = live ? can_send_live(VC_BUS, cmd->msg, cmd->sig, 0, false)
                             : can_send(VC_BUS, cmd->msg, cmd->sig, 0, false);
        if (err != ESP_OK) break;
        vTaskDelay(pdMS_TO_TICKS(VC_RMW_GAP_MS));
    }
    ESP_LOGI(TAG, "%s.%s pulse (val=%u, held %ums, released, live=%d)",
             cmd->msg, cmd->sig, value, cmd->hold_ms, live);
}

static void rear_fan_toggle(void)
{
    if (s_rear_fan.target >= 0) {
        ESP_LOGI(TAG, "rear fan: stop injecting (was %d)", s_rear_fan.target);
        s_rear_fan.target = -1;
        return;
    }
    double cur;
    if (can_get_fresh(VC_BUS, s_rear_fan.msg, s_rear_fan.sig, UI_FRESH_MS, &cur, false) != ESP_OK) {
        ESP_LOGW(TAG, "rear fan: no fresh UI_hvacRequest frame");
        return;
    }
    int s = (int)cur;
    int target = (s == REAR_FAN_AUTO || s == REAR_FAN_OFF) ? REAR_FAN_HIGH : REAR_FAN_OFF;
    s_rear_fan.baseline = s;
    ESP_LOGI(TAG, "rear fan: bus=%d, inject %d", s, target);
    s_rear_fan.follow = (can_follow_t){ 0 };
    s_rear_fan.target = target;
}

static int gear(void)
{
    double g;
    return can_get_fresh(GEAR_BUS, "DI_systemStatus", "DI_gear", DI_FRESH_MS, &g, false) == ESP_OK ? (int)g : -1;
}

// Pop one door latch. Builds a zero frame (never the car's live bytes, which
// may carry other requests), sets that door's ClosureRequest + RequestReason
// and repeats at the car's own cadence; the car's zero frames act as release.
static void door_unlatch(uint16_t door)
{
    static const char *const kClosure[4] = {
        "VCSEC_frontLeftClosureRequest", "VCSEC_frontRightClosureRequest",
        "VCSEC_rearLeftClosureRequest",  "VCSEC_rearRightClosureRequest" };
    static const char *const kReason[4] = {
        "VCSEC_frontLeftRequestReason", "VCSEC_frontRightRequestReason",
        "VCSEC_rearLeftRequestReason",  "VCSEC_rearRightRequestReason" };
    if (door > 3) return;
    // With live DI data: refuse in R/N/D or when moving (not "must be P": a
    // parked car's DI goes to standby and stops reporting P). Without fresh DI
    // frames (DI asleep, DashKit restarted while it sleeps, or the chassis bus
    // gone quiet), fail closed unless both parking-brake calipers report PARK
    // in a fresh frame.
    double g = -1, kph = -1, l = -1, r = -1;
    bool di = can_get_fresh(GEAR_BUS, "DI_systemStatus", "DI_gear", DI_FRESH_MS, &g, false) == ESP_OK
           && can_get_fresh(GEAR_BUS, "DI_speed", "DI_vehicleSpeed", DI_FRESH_MS, &kph, true) == ESP_OK;
    bool refuse = di ? ((int)g == GEAR_REVERSE || (int)g == GEAR_NEUTRAL || (int)g == GEAR_DRIVE || kph > 0.5)
                     : !(can_get_fresh(VC_BUS, "EPBL_internalStatus", "EPBL_unitStatus", EPB_FRESH_MS, &l, false) == ESP_OK
                         && can_get_fresh(VC_BUS, "EPBR_internalStatus", "EPBR_unitStatus", EPB_FRESH_MS, &r, false) == ESP_OK
                         && (int)l == EPB_PARK && (int)r == EPB_PARK);
    if (refuse) {
        ESP_LOGW(TAG, "door unlatch %u ignored: gear %d, %.1f kph, EPB %d/%d", door, (int)g, kph, (int)l, (int)r);
        return;
    }
    dbc_msg_t m = dbc_msg("VCSEC_requests");
    dbc_sig_t sc = dbc_sig(m, kClosure[door]), sr = dbc_sig(m, kReason[door]);
    if (sc < 0 || sr < 0) return;
    can_frame_t f;
    if (can_frame_init("VCSEC_requests", &f) != ESP_OK) return;
    dbc_pack(f.data, sc, CLOSURE_OPEN);
    dbc_pack(f.data, sr, REASON_RKE);
    ESP_LOGI(TAG, "door unlatch %u", door);
    xSemaphoreTake(s_unlatch_sem, 0);   // drop a stale give
    s_unlatch_id = f.id;
    TickType_t end = xTaskGetTickCount() + pdMS_TO_TICKS(UNLATCH_HOLD_MS);
    while ((int32_t)(end - xTaskGetTickCount()) > 0) {
        // Not while the car's next frame is due. A full TX FIFO (busy bus) just
        // costs one frame; keep the hold going.
        if (can_msg_clear("VCSEC_requests")) {
            can_frame_send(VC_BUS, "VCSEC_requests", &f);
        }
        xSemaphoreTake(s_unlatch_sem, pdMS_TO_TICKS(UNLATCH_FILL_MS));
    }
    s_unlatch_id = 0;
}

void vehicle_control_on_frame(const can_tagged_frame_t *frame)
{
    if (s_unlatch_id && frame->bus_id == VC_BUS && frame->frame.id == s_unlatch_id) {
        xSemaphoreGive(s_unlatch_sem);
    }
}

static bool in_reverse(void)
{
    return gear() == GEAR_REVERSE;
}

// Flip the bit relative to what is currently in effect (our injected value if
// active, else the car's). Injecting the car's own value is pointless, so a
// toggle back to it just stops the injector. Only meaningful in reverse; the
// injector drops out on its own once the car leaves reverse.
static void mirror_dip_toggle(void)
{
    if (!in_reverse()) {
        ESP_LOGI(TAG, "mirror dip: not in reverse, ignoring");
        return;
    }
    double cur;
    if (can_get_fresh(VC_BUS, s_mirror_dip.msg, s_mirror_dip.sig, UI_FRESH_MS, &cur, false) != ESP_OK) {
        ESP_LOGW(TAG, "mirror dip: no fresh UI_vehicleControl frame");
        return;
    }
    int bus = (int)cur;
    int effective = (s_mirror_dip.target >= 0) ? s_mirror_dip.target : bus;
    int target = effective ? 0 : 1;
    if (target == bus) {
        ESP_LOGI(TAG, "mirror dip: %d -> %d (car's value), stop injecting", effective, target);
        s_mirror_dip.target = -1;
        return;
    }
    s_mirror_dip.baseline = bus;
    s_mirror_dip.follow = (can_follow_t){ 0 };
    s_mirror_dip.target = target;
    ESP_LOGI(TAG, "mirror dip: %d -> %d", effective, target);
}

// Sends only while the car's frame is younger than UI_FRESH_MS (can_send_live rewrites the cached frame): a
// bus pause skips ticks, and INJECT_GIVE_UP_MS without a car frame stops the injector.
static void injector_step(injector_t *inj)
{
    int target = inj->target;
    double cur;
    if (target < 0) return;
    if (!can_follow_due(inj->msg, &inj->follow)) return;
    if (can_get_fresh(VC_BUS, inj->msg, inj->sig, UI_FRESH_MS, &cur, false) != ESP_OK) {
        if (!can_msg_fresh(inj->msg, INJECT_GIVE_UP_MS)) {
            ESP_LOGI(TAG, "%s: no %s frame for %d s, stop injecting", inj->name, inj->msg, INJECT_GIVE_UP_MS / 1000);
            inj->target = -1;
        }
        return;
    }
    if ((int)cur != inj->baseline) {
        ESP_LOGI(TAG, "%s: bus changed from baseline %d, stop injecting",
                 inj->name, inj->baseline);
        inj->target = -1;
        return;
    }
    can_send_live(VC_BUS, inj->msg, inj->sig, target, false);
}

static void inject_task(void *arg)
{
    (void)arg;
    while (true) {
        injector_step(&s_rear_fan);
        if (s_mirror_dip.target >= 0 && !in_reverse()) {
            ESP_LOGI(TAG, "mirror dip: left reverse, stop injecting");
            s_mirror_dip.target = -1;
        }
        injector_step(&s_mirror_dip);
        vTaskDelay(pdMS_TO_TICKS(INJECT_TICK_MS));
    }
}

static void vehicle_control_task(void *arg)
{
    (void)arg;
    vc_request_t req;
    while (true) {
        if (xQueueReceive(s_queue, &req, portMAX_DELAY) != pdTRUE) {
            continue;
        }
        if (req.opcode == VC_CMD_ENTER_PAIRING) {
            ble_server_enter_pairing_mode();
            continue;
        }
        if (req.opcode == VC_CMD_REAR_FAN_TOGGLE) {
            rear_fan_toggle();
            continue;
        }
        if (req.opcode == VC_CMD_MIRROR_DIP_TOGGLE) {
            mirror_dip_toggle();
            continue;
        }
        if (req.opcode == VC_CMD_DOOR_UNLATCH) {
            door_unlatch(req.value);
            continue;
        }
        if (req.opcode == VC_CMD_REBOOT) {
            ESP_LOGW(TAG, "reboot requested, restarting");
            vTaskDelay(pdMS_TO_TICKS(200));  // let the BLE write ack flush
            esp_restart();
        }
        if (is_config_opcode(req.opcode)) {
            automation_manager_config(req.opcode, req.value);
            continue;
        }
        const vc_command_t *cmd = find_command(req.opcode);
        if (!cmd) {
            ESP_LOGW(TAG, "unknown opcode 0x%02X", req.opcode);
            continue;
        }
        if (cmd->rmw) {
            send_rmw_pulse(cmd, req.value);
        } else {
            send_burst(cmd, req.value);
        }
    }
}

esp_err_t vehicle_control_init(void)
{
    s_queue = xQueueCreate(8, sizeof(vc_request_t));
    s_unlatch_sem = xSemaphoreCreateBinary();
    if (!s_queue || !s_unlatch_sem) {
        return ESP_ERR_NO_MEM;
    }
    xTaskCreatePinnedToCore(vehicle_control_task, "veh_ctrl", 4096, NULL, 5, NULL, 0);
    xTaskCreatePinnedToCore(inject_task, "vc_inject", 4096, NULL, 5, NULL, 0);
    if (CAN_LISTEN_ONLY) {
        ESP_LOGW(TAG, "listen-only build: vehicle controls disabled");
        return ESP_OK;
    }
    ESP_LOGI(TAG, "vehicle control initialized (%u commands)", (unsigned)VC_COMMAND_COUNT);
    return ESP_OK;
}

esp_err_t vehicle_control_submit(uint8_t opcode, uint16_t value)
{
    if (!s_queue) {
        return ESP_ERR_INVALID_STATE;
    }
    // Listen-only: only device management gets through; the rest is accepted and dropped.
    if (CAN_LISTEN_ONLY && opcode != VC_CMD_ENTER_PAIRING && opcode != VC_CMD_REBOOT) {
        return ESP_OK;
    }
    if (opcode != VC_CMD_ENTER_PAIRING &&
        opcode != VC_CMD_REAR_FAN_TOGGLE &&
        opcode != VC_CMD_MIRROR_DIP_TOGGLE &&
        opcode != VC_CMD_REBOOT &&
        opcode != VC_CMD_DOOR_UNLATCH &&
        !is_config_opcode(opcode) &&
        !find_command(opcode)) {
        ESP_LOGW(TAG, "reject unknown opcode 0x%02X", opcode);
        return ESP_ERR_INVALID_ARG;
    }
    vc_request_t req = { .opcode = opcode, .value = value };
    if (xQueueSend(s_queue, &req, 0) != pdTRUE) {
        ESP_LOGW(TAG, "queue full, dropping cmd 0x%02X", opcode);
        return ESP_ERR_NO_MEM;
    }
    return ESP_OK;
}
