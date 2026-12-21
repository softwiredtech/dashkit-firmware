#pragma once
// Host stand-in: NVS is absent, so automations keep their defaults.
#include "esp_err.h"
#include <stdint.h>

typedef uint32_t nvs_handle_t;
#define NVS_READONLY  0
#define NVS_READWRITE 1

static inline esp_err_t nvs_open(const char *ns, int mode, nvs_handle_t *out)
{
    (void)ns; (void)mode; (void)out;
    return ESP_ERR_NOT_FOUND;
}
static inline esp_err_t nvs_get_u8(nvs_handle_t h, const char *key, uint8_t *v)
{
    (void)h; (void)key; (void)v;
    return ESP_ERR_NOT_FOUND;
}
static inline esp_err_t nvs_set_u8(nvs_handle_t h, const char *key, uint8_t v)
{
    (void)h; (void)key; (void)v;
    return ESP_ERR_NOT_FOUND;
}
static inline esp_err_t nvs_commit(nvs_handle_t h)
{
    (void)h;
    return ESP_ERR_NOT_FOUND;
}
static inline void nvs_close(nvs_handle_t h) { (void)h; }
