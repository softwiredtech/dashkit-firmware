#include "dbc.h"
#include "can_manager.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"

#include <math.h>
#include <stdint.h>
#include <string.h>

static const char *TAG = "dbc";

// Rolling counter state, one slot per message (auto-incremented on send).
static uint32_t s_counter[DBC_MESSAGE_COUNT];
// Several tasks send (vehicle control, injectors, timers); the increment must
// not hand two frames of one message the same counter value.
static portMUX_TYPE s_counter_mux = portMUX_INITIALIZER_UNLOCKED;

// Latest-frame cache, one slot per DBC message (mirrors opendbc's CANParser
// `vl`): every received frame whose id matches a known message is kept by
// dbc_observe_frame, so reads (can_get) and RMW sends (can_send_live /
// can_frame_live) need no per-message registration.
static can_frame_t  s_cache[DBC_MESSAGE_COUNT];
static bool         s_cache_valid[DBC_MESSAGE_COUNT];
static int64_t      s_cache_us[DBC_MESSAGE_COUNT];   // arrival time (esp_timer)
static portMUX_TYPE s_cache_mux = portMUX_INITIALIZER_UNLOCKED;

void dbc_init(void)
{
    memset(s_counter, 0, sizeof(s_counter));
    memset(s_cache_valid, 0, sizeof(s_cache_valid));
    ESP_LOGI(TAG, "DBC engine ready (%d messages, %d signals)",
             DBC_MESSAGE_COUNT, DBC_SIGNAL_COUNT);
}

// Resolve the message a received frame belongs to (matched by id on its bus),
// or DBC_MSG_INVALID if the DBC has no definition for it.
static dbc_msg_t msg_by_frame(uint8_t bus, uint32_t id)
{
    for (int i = 0; i < DBC_MESSAGE_COUNT; i++) {
        if (g_dbc_messages[i].id == id && g_dbc_messages[i].default_bus == bus) {
            return (dbc_msg_t)i;
        }
    }
    return DBC_MSG_INVALID;
}

void dbc_observe_frame(const can_tagged_frame_t *f)
{
    dbc_msg_t mi = msg_by_frame(f->bus_id, f->frame.id);
    if (mi < 0) {
        return;  // no DBC definition for this frame: nothing to cache
    }
    int64_t now = esp_timer_get_time();
    portENTER_CRITICAL(&s_cache_mux);
    s_cache[mi] = f->frame;
    s_cache_valid[mi] = true;
    s_cache_us[mi] = now;
    portEXIT_CRITICAL(&s_cache_mux);
}

bool can_msg_fresh(const char *msg, uint32_t max_age_ms)
{
    dbc_msg_t mi = dbc_msg(msg);
    if (mi < 0) {
        return false;
    }
    portENTER_CRITICAL(&s_cache_mux);
    bool valid = s_cache_valid[mi];
    int64_t at = s_cache_us[mi];
    portEXIT_CRITICAL(&s_cache_mux);
    return valid && esp_timer_get_time() - at <= (int64_t)max_age_ms * 1000;
}

// Arrival time of the car's last frame of `msg` (0 if none yet) and how often
// the car sends it (0 if unknown).
static int64_t arrival_us(const char *msg, uint32_t *period_us)
{
    *period_us = 0;
    dbc_msg_t mi = dbc_msg(msg);
    if (mi < 0) {
        return 0;
    }
    *period_us = (uint32_t)g_dbc_messages[mi].period_ms * 1000;
    portENTER_CRITICAL(&s_cache_mux);
    int64_t at = s_cache_valid[mi] ? s_cache_us[mi] : 0;
    portEXIT_CRITICAL(&s_cache_mux);
    return at;
}

// The car's next frame counts as due from period/8 (at least 20 ms) before it is
// expected. No frame for two periods: the car stopped sending it.
static bool clear_at(int64_t now, int64_t at, uint32_t period_us)
{
    int64_t guard = period_us / 8 > 20000 ? period_us / 8 : 20000;
    int64_t age = now - at;
    return !at || age >= 2 * (int64_t)period_us || age < (int64_t)period_us - guard;
}

bool can_msg_clear(const char *msg)
{
    uint32_t period_us;
    int64_t at = arrival_us(msg, &period_us);
    if (!period_us) {
        return true;   // unknown period: nothing to wait for
    }
    return clear_at(esp_timer_get_time(), at, period_us);
}

bool can_follow_due(const char *msg, can_follow_t *st)
{
    uint32_t period_us;
    int64_t now = esp_timer_get_time(), at = arrival_us(msg, &period_us);
    if (!period_us) {
        return false;   // unknown period: never sent (test_dbc checks every sent message has one)
    }
    bool car = at && now - at < 2 * (int64_t)period_us;
    bool due;
    if (car && at != st->car_us) {
        st->car_us = at;   // a new car frame: send after it
        due = clear_at(now, at, period_us);
    } else if (!st->sent_us) {
        due = clear_at(now, at, period_us);   // first send: go now if the car's frame isn't due
    } else {
        due = !car && now - st->sent_us >= (int64_t)period_us;
    }
    if (due) {
        st->sent_us = now;
    }
    return due;
}

// Copy the cached frame for message `mi`, or ESP_ERR_NOT_FOUND if none yet.
static esp_err_t cache_get_at(dbc_msg_t mi, can_frame_t *out, int64_t *at_us)
{
    esp_err_t err = ESP_ERR_NOT_FOUND;
    portENTER_CRITICAL(&s_cache_mux);
    if (s_cache_valid[mi]) {
        *out = s_cache[mi];
        if (at_us) {
            *at_us = s_cache_us[mi];
        }
        err = ESP_OK;
    }
    portEXIT_CRITICAL(&s_cache_mux);
    return err;
}

static esp_err_t cache_get(dbc_msg_t mi, can_frame_t *out)
{
    return cache_get_at(mi, out, NULL);
}

dbc_msg_t dbc_msg(const char *name)
{
    for (int i = 0; i < DBC_MESSAGE_COUNT; i++) {
        if (strcmp(g_dbc_messages[i].name, name) == 0) {
            return (dbc_msg_t)i;
        }
    }
    return DBC_MSG_INVALID;
}

dbc_sig_t dbc_sig(dbc_msg_t msg, const char *name)
{
    if (msg < 0 || msg >= DBC_MESSAGE_COUNT) {
        return DBC_SIG_INVALID;
    }
    const dbc_message_t *m = &g_dbc_messages[msg];
    for (int i = 0; i < m->sig_count; i++) {
        int gi = m->sig_first + i;
        if (strcmp(g_dbc_signals[gi].name, name) == 0) {
            return (dbc_sig_t)gi;
        }
    }
    return DBC_SIG_INVALID;
}

// Motorola bit i: from the MSB walk down the byte, then to bit 7 of the next.
static int be_bit(int start, int i)
{
    int pos = start;
    for (int k = 0; k < i; k++) {
        pos = (pos % 8 == 0) ? pos + 15 : pos - 1;
    }
    return pos;
}

static int signal_bit(const dbc_signal_t *s, int i, int *value_bit)
{
    if (s->big_endian) {
        *value_bit = s->length - 1 - i;
        return be_bit(s->start_bit, i);
    }
    *value_bit = i;
    return s->start_bit + i;
}

// Little-endian: start_bit is the LSB; Motorola: the MSB. Overwrites only the signal's bits,
// so it is safe on a live read-modify-write frame.
void dbc_pack(uint8_t *data, dbc_sig_t sig, int64_t value)
{
    const dbc_signal_t *s = &g_dbc_signals[sig];
    uint64_t v = (uint64_t)value;
    for (int i = 0; i < s->length; i++) {
        int src, bit = signal_bit(s, i, &src);
        if ((v >> src) & 1u) {
            data[bit / 8] |= (uint8_t)(1u << (bit % 8));
        } else {
            data[bit / 8] &= (uint8_t)~(1u << (bit % 8));
        }
    }
}

// Sign-extended for signed signals.
int64_t dbc_unpack(const uint8_t *data, dbc_sig_t sig)
{
    const dbc_signal_t *s = &g_dbc_signals[sig];
    uint64_t v = 0;
    for (int i = 0; i < s->length; i++) {
        int dst, bit = signal_bit(s, i, &dst);
        if ((data[bit / 8] >> (bit % 8)) & 1u) {
            v |= ((uint64_t)1 << dst);
        }
    }
    if (s->is_signed && s->length < 64 && (v & ((uint64_t)1 << (s->length - 1)))) {
        v |= ~(((uint64_t)1 << s->length) - 1);  // sign-extend
    }
    return (int64_t)v;
}

double dbc_raw_to_phys(dbc_sig_t sig, int64_t raw)
{
    const dbc_signal_t *s = &g_dbc_signals[sig];
    return (double)raw * s->scale + s->offset;
}

int64_t dbc_phys_to_raw(dbc_sig_t sig, double phys)
{
    const dbc_signal_t *s = &g_dbc_signals[sig];
    double scale = (s->scale != 0.0) ? s->scale : 1.0;
    return (int64_t)llround((phys - s->offset) / scale);
}

// Pack a signal into `data` plus, if it is multiplexed, its selector value.
static void pack_signal(uint8_t *data, dbc_sig_t sig, int64_t raw)
{
    const dbc_signal_t *s = &g_dbc_signals[sig];
    dbc_pack(data, sig, raw);
    if (s->mux_sel_sig >= 0) {
        dbc_pack(data, (dbc_sig_t)s->mux_sel_sig, s->mux_val);
    }
}

// Interpret a caller-supplied value as the raw on-wire integer. With scaling it
// is a physical value (phys = raw*scale+offset); without, it is the raw bits.
static int64_t value_to_raw(dbc_sig_t sig, double value, bool scaling)
{
    return scaling ? dbc_phys_to_raw(sig, value) : (int64_t)llround(value);
}

// Fill the rolling counter (+1, masked to its width) then the checksum. Counter
// first so the checksum, which covers every byte but its own, includes it.
static void frame_finalize(dbc_msg_t mi, can_frame_t *f)
{
    const dbc_message_t *m = &g_dbc_messages[mi];

    if (m->counter_sig >= 0) {
        const dbc_signal_t *cs = &g_dbc_signals[m->counter_sig];
        uint32_t mask = (cs->length >= 32) ? ~0u : ((1u << cs->length) - 1u);
        portENTER_CRITICAL(&s_counter_mux);
        uint32_t counter = (s_counter[mi] + 1) & mask;
        s_counter[mi] = counter;
        portEXIT_CRITICAL(&s_counter_mux);
        dbc_pack(f->data, m->counter_sig, (int64_t)counter);
    }

    if (m->checksum_algo == DBC_CKSUM_TESLA_BYTESUM && m->checksum_sig >= 0) {
        // Tesla checksum: (id_lo + id_hi + sum of all data bytes except the
        // checksum byte) & 0xFF. The checksum signal is always a whole byte.
        int cidx = g_dbc_signals[m->checksum_sig].start_bit / 8;
        uint8_t sum = (uint8_t)((m->id & 0xFF) + ((m->id >> 8) & 0xFF));
        for (int i = 0; i < f->dlc; i++) {
            if (i != cidx) {
                sum += f->data[i];
            }
        }
        f->data[cidx] = sum;
    } else if (m->checksum_algo == DBC_CKSUM_SCCM_RIGHT && m->checksum_sig >= 0) {
        // 0x229: idle[counter] ^ gear, and ^ 0xE9 while park is pressed. Not the byte-sum.
        static const uint8_t idle[16] = {
            0x46, 0x44, 0x52, 0x6D, 0x43, 0x41, 0xDD, 0xF9,
            0x4C, 0xA5, 0xF6, 0x8C, 0x49, 0x2F, 0x31, 0x3B,
        };
        static const uint8_t gear_xor[8] = { 0x00, 0xE0, 0xEF, 0x0F, 0xF1, 0x00, 0x00, 0x00 };
        unsigned counter = f->data[1] & 0x0Fu;
        unsigned gear = (f->data[1] >> 4) & 0x07u;
        unsigned park = f->data[2] & 0x03u;
        uint8_t crc = idle[counter] ^ gear_xor[gear];
        if (park) {
            crc ^= 0xE9;
        }
        f->data[0] = crc;
    }
}

// Resolve msg+sig, pack `value` (raw or physical) into `f`, finalize, transmit.
static esp_err_t send_frame(uint8_t bus, const char *msg, const char *sig,
                            double value, bool scaling, can_frame_t *f)
{
    dbc_msg_t mi = dbc_msg(msg);
    if (mi < 0) {
        ESP_LOGW(TAG, "can_send: unknown message '%s'", msg);
        return ESP_ERR_NOT_FOUND;
    }
    dbc_sig_t si = dbc_sig(mi, sig);
    if (si < 0) {
        ESP_LOGW(TAG, "can_send: '%s.%s' not found", msg, sig);
        return ESP_ERR_NOT_FOUND;
    }
    pack_signal(f->data, si, value_to_raw(si, value, scaling));
    frame_finalize(mi, f);
    return can_manager_send(bus, f);
}

esp_err_t can_send(uint8_t bus, const char *msg, const char *sig, double value, bool scaling)
{
    dbc_msg_t mi = dbc_msg(msg);
    if (mi < 0) {
        ESP_LOGW(TAG, "can_send: unknown message '%s'", msg);
        return ESP_ERR_NOT_FOUND;
    }
    const dbc_message_t *m = &g_dbc_messages[mi];
    can_frame_t f = { .id = m->id, .dlc = m->dlc };  // zeroed payload
    return send_frame(bus, msg, sig, value, scaling, &f);
}

esp_err_t can_send_live(uint8_t bus, const char *msg, const char *sig, double value, bool scaling)
{
    dbc_msg_t mi = dbc_msg(msg);
    if (mi < 0) {
        ESP_LOGW(TAG, "can_send_live: unknown message '%s'", msg);
        return ESP_ERR_NOT_FOUND;
    }
    can_frame_t f;
    if (cache_get(mi, &f) != ESP_OK) {
        return ESP_ERR_NOT_FOUND;  // no live frame to read-modify-write yet
    }
    return send_frame(bus, msg, sig, value, scaling, &f);
}

// can_get and can_get_fresh. max_age_ms < 0: any age; 0: three of the message's DBC periods (stale if unknown).
static esp_err_t get_signal(const char *msg, const char *sig, int32_t max_age_ms, double *out, bool scaling)
{
    if (!out) {
        return ESP_ERR_INVALID_ARG;
    }
    dbc_msg_t mi = dbc_msg(msg);
    if (mi < 0) {
        return ESP_ERR_NOT_FOUND;
    }
    dbc_sig_t si = dbc_sig(mi, sig);
    if (si < 0) {
        return ESP_ERR_NOT_FOUND;
    }
    can_frame_t f;
    int64_t at = 0;
    if (cache_get_at(mi, &f, &at) != ESP_OK) {
        return ESP_ERR_NOT_FOUND;
    }
    if (max_age_ms >= 0) {
        int64_t max_us = (max_age_ms ? max_age_ms : 3 * (int64_t)g_dbc_messages[mi].period_ms) * 1000;
        if (esp_timer_get_time() - at > max_us) {
            return ESP_ERR_TIMEOUT;
        }
    }
    const dbc_signal_t *s = &g_dbc_signals[si];
    if (s->mux_sel_sig >= 0) {
        int64_t sel = dbc_unpack(f.data, (dbc_sig_t)s->mux_sel_sig);
        if (sel != s->mux_val) {
            return ESP_ERR_INVALID_STATE;  // signal not present in this mux frame
        }
    }
    int64_t raw = dbc_unpack(f.data, si);
    *out = scaling ? dbc_raw_to_phys(si, raw) : (double)raw;
    return ESP_OK;
}

esp_err_t can_get(uint8_t bus, const char *msg, const char *sig, double *out, bool scaling)
{
    (void)bus;  // cache slot is keyed by message (which carries its own bus)
    return get_signal(msg, sig, -1, out, scaling);
}

esp_err_t can_get_fresh(uint8_t bus, const char *msg, const char *sig, uint32_t max_age_ms, double *out, bool scaling)
{
    (void)bus;
    return get_signal(msg, sig, max_age_ms > INT32_MAX ? INT32_MAX : (int32_t)max_age_ms, out, scaling);
}

esp_err_t can_frame_init(const char *msg, can_frame_t *out)
{
    if (!out) {
        return ESP_ERR_INVALID_ARG;
    }
    dbc_msg_t mi = dbc_msg(msg);
    if (mi < 0) {
        return ESP_ERR_NOT_FOUND;
    }
    const dbc_message_t *m = &g_dbc_messages[mi];
    memset(out, 0, sizeof(*out));
    out->id = m->id;
    out->dlc = m->dlc;
    return ESP_OK;
}

esp_err_t can_frame_live(uint8_t bus, const char *msg, can_frame_t *out)
{
    (void)bus;
    if (!out) {
        return ESP_ERR_INVALID_ARG;
    }
    dbc_msg_t mi = dbc_msg(msg);
    if (mi < 0) {
        return ESP_ERR_NOT_FOUND;
    }
    return cache_get(mi, out);
}

esp_err_t can_frame_send(uint8_t bus, const char *msg, can_frame_t *f)
{
    if (!f) {
        return ESP_ERR_INVALID_ARG;
    }
    dbc_msg_t mi = dbc_msg(msg);
    if (mi < 0) {
        return ESP_ERR_NOT_FOUND;
    }
    frame_finalize(mi, f);
    return can_manager_send(bus, f);
}

esp_err_t dbc_counter_seed_from_bus(uint8_t bus, const char *msg)
{
    (void)bus;
    dbc_msg_t mi = dbc_msg(msg);
    if (mi < 0) {
        return ESP_ERR_NOT_FOUND;
    }
    const dbc_message_t *m = &g_dbc_messages[mi];
    if (m->counter_sig < 0) {
        return ESP_ERR_NOT_SUPPORTED;
    }
    can_frame_t f;
    if (cache_get(mi, &f) != ESP_OK) {
        return ESP_ERR_NOT_FOUND;
    }
    uint32_t seed = (uint32_t)dbc_unpack(f.data, (dbc_sig_t)m->counter_sig);
    portENTER_CRITICAL(&s_counter_mux);
    s_counter[mi] = seed;
    portEXIT_CRITICAL(&s_counter_mux);
    return ESP_OK;
}
