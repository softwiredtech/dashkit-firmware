#pragma once

#include "esp_err.h"
#include <stdbool.h>
#include <stddef.h>

// DashKit's own WiFi access point (WPA2, 192.168.4.1), off until the app turns
// it on. Carries the Scan My Tesla stream (smt_server). State and password are
// kept in NVS, so an enabled AP comes back after a reboot.

#define WIFI_AP_PASSWORD_MIN  8
#define WIFI_AP_PASSWORD_MAX  63

// Load the saved state and bring the AP up if it was left on.
esp_err_t wifi_ap_init(void);

// Turn the AP on or off. `password` (printable ASCII, 8..63 bytes, not
// NUL-terminated) replaces the saved one; len 0 keeps it. Applied
// asynchronously, safe to call from the BLE host task. ESP_ERR_INVALID_ARG for
// a bad password, ESP_ERR_INVALID_STATE when enabling with no password saved.
esp_err_t wifi_ap_configure(bool enable, const char *password, size_t password_len);
