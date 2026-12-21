#pragma once

#include "esp_err.h"
#include <stdbool.h>
#include <stddef.h>

// DashKit's own WiFi access point (WPA2, 192.168.4.1), carrying the Scan My
// Tesla stream (smt_server).
//
// WiFi and BLE do not run together: with both up the heap is down to ~28 KB
// before a single client connects. So WiFi is a boot mode. The app turns it on
// over BLE, DashKit saves that and reboots with WiFi instead of BLE, and once
// no WiFi client has been connected for WIFI_AP_IDLE_TIMEOUT_MIN it reboots
// back into BLE. The request covers one boot: a power cycle also returns to BLE.

#define WIFI_AP_PASSWORD_MIN      8
#define WIFI_AP_PASSWORD_MAX      63
#define WIFI_AP_IDLE_TIMEOUT_MIN  5

// True if this boot should run WiFi instead of BLE. Call once, after NVS init.
bool wifi_ap_boot_mode(void);

// WiFi mode: bring up the AP, the Scan My Tesla server and the idle timeout.
// BLE must not be started in this boot.
esp_err_t wifi_ap_run(void);

// BLE mode: start accepting wifi_ap_configure().
esp_err_t wifi_ap_init(void);

// BLE mode, from the app. `enable` saves the request and reboots into WiFi
// mode for that one boot. `password` (printable ASCII, 8..63 bytes, not
// NUL-terminated) replaces the saved one; len 0 keeps it. Applied
// asynchronously, safe to call from the BLE host task. ESP_ERR_INVALID_ARG for
// a bad password, ESP_ERR_INVALID_STATE when enabling with no password saved.
esp_err_t wifi_ap_configure(bool enable, const char *password, size_t password_len);
