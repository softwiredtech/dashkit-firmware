#include "board.h"
#include "led.h"
#include "can_interface.h"
#include "can_manager.h"
#ifdef CONFIG_DASHKIT_USB_STREAM
#include "usb_serial.h"
#endif
#include "can_filter.h"
#include "dbc.h"
#include "automation_manager.h"
#include "vehicle_control.h"
#include "mcp251xfd.h"
#include "ble_server.h"
#include "ble_ota.h"
#include "ble_appchan.h"
#ifdef CONFIG_DASHKIT_WIFI
#include "wifi_ap.h"
#endif
#include "tesla_ble_adapter.h"
#include "tesla_ble_client.h"
#include "tesla_pairing.h"

#include "esp_log.h"
#include "esp_ota_ops.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "nvs_flash.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <string.h>

#if !defined(CONFIG_BT_NIMBLE_NVS_PERSIST) || (CONFIG_BT_NIMBLE_NVS_PERSIST != 1)
#error "CONFIG_BT_NIMBLE_NVS_PERSIST must be enabled (bonds would be RAM-only)"
#endif

#if !defined(CONFIG_BOOTLOADER_APP_ROLLBACK_ENABLE) || (CONFIG_BOOTLOADER_APP_ROLLBACK_ENABLE != 1)
#error "CONFIG_BOOTLOADER_APP_ROLLBACK_ENABLE must be enabled (a crashing OTA image would brick the device)"
#endif

// Tesla BLE central client relies on the NimBLE central role (connect,
// discovery, write/indicate against the vehicle). No observer: the app
// provisions the car's address over the app channel.
#if defined(CONFIG_DASHKIT_TESLA_BLE) && \
    (!defined(CONFIG_BT_NIMBLE_ROLE_CENTRAL) || (CONFIG_BT_NIMBLE_ROLE_CENTRAL != 1))
#error "CONFIG_DASHKIT_TESLA_BLE requires CONFIG_BT_NIMBLE_ROLE_CENTRAL (set CONFIG_BT_NIMBLE_ROLE_CENTRAL=y)"
#endif

static const char *TAG = "main";

// Commit the running image after it has survived a stable boot window (OTA
// rollback: PENDING_VERIFY -> VALID, so the next reboot does not roll back).
#define MARK_VALID_DELAY_MS  10000

static void mark_app_valid_cb(void *arg)
{
    (void)arg;
    esp_err_t err = esp_ota_mark_app_valid_cancel_rollback();
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "mark app valid failed: %s", esp_err_to_name(err));
    } else {
        ESP_LOGI(TAG, "app confirmed valid (OTA rollback cleared)");
    }
}

#define BLE_BATCH_MAX_FRAMES  28   // 28 x 18 bytes fill a 512-byte MTU
#define BLE_BATCH_TIMEOUT_MS  20   // from when a batch's first frame is dequeued

// Build a DashPilot-compatible BLE packet from CAN frames.
// Format: [count][timestamp_us_LE32, bus, addr_LE32, len, data...]...
static size_t build_ble_packet(const can_tagged_frame_t *frames, int count, uint8_t *buf, size_t buf_size)
{
    size_t pos = 0;

    if (count <= 0 || pos >= buf_size) return 0;

    buf[pos++] = (uint8_t)count;

    for (int i = 0; i < count && pos < buf_size; i++) {
        const can_tagged_frame_t *f = &frames[i];
        uint8_t data_len = f->frame.dlc;
        if (data_len > 8) data_len = 8;  // DashPilot expects classic CAN (max 8)

        // Check we have room: timestamp(4) + bus(1) + addr(4) + len(1) + data(n)
        if (pos + 10 + data_len > buf_size) {
            buf[0] = (uint8_t)i;  // Adjust count to what we actually packed
            break;
        }

        // Timestamp in little-endian 32-bit (microseconds since boot)
        uint32_t ts = f->timestamp_us;
        buf[pos++] = (ts >>  0) & 0xFF;
        buf[pos++] = (ts >>  8) & 0xFF;
        buf[pos++] = (ts >> 16) & 0xFF;
        buf[pos++] = (ts >> 24) & 0xFF;

        buf[pos++] = f->bus_id;

        // Address in little-endian 32-bit
        uint32_t id = f->frame.id;
        buf[pos++] = (id >>  0) & 0xFF;
        buf[pos++] = (id >>  8) & 0xFF;
        buf[pos++] = (id >> 16) & 0xFF;
        buf[pos++] = (id >> 24) & 0xFF;

        buf[pos++] = data_len;
        memcpy(&buf[pos], f->frame.data, data_len);
        pos += data_len;
    }

    return pos;
}

// Task that bridges CAN frames to BLE notifications
static void can_to_ble_task(void *arg)
{
    (void)arg;
    static can_tagged_frame_t batch[BLE_BATCH_MAX_FRAMES];
    static uint8_t ble_buf[512];

    while (true) {
        int count = 0;

        if (can_manager_receive(&batch[0], 100) == ESP_OK) {
            count = 1;

            int64_t deadline = esp_timer_get_time() + BLE_BATCH_TIMEOUT_MS * 1000;
            while (count < BLE_BATCH_MAX_FRAMES) {
                int64_t left_us = deadline - esp_timer_get_time();
                if (left_us <= 0 ||
                    can_manager_receive(&batch[count], (uint32_t)((left_us + 999) / 1000)) != ESP_OK) {
                    break;
                }
                count++;
            }

            // Send over BLE if connected. NimBLE truncates a notification to
            // ATT_MTU - 3, so split the batch into packets that fit.
            size_t max = ble_server_notify_max();
            if (max > sizeof(ble_buf)) {
                max = sizeof(ble_buf);
            }
            int sent = 0;
            while (sent < count && max > 0) {
                size_t pkt_len = build_ble_packet(&batch[sent], count - sent, ble_buf, max);
                if (pkt_len == 0 || ble_buf[0] == 0) {
                    break;
                }
                ble_server_notify(ble_buf, pkt_len);
                sent += ble_buf[0];
            }
        }
    }
}

// Commit this image once it has survived the boot window (OTA rollback).
static void start_mark_valid_timer(void)
{
    const esp_timer_create_args_t mv_args = {
        .callback = mark_app_valid_cb,
        .name = "ota_mark_valid",
    };
    esp_timer_handle_t mv_timer;
    ESP_ERROR_CHECK(esp_timer_create(&mv_args, &mv_timer));
    ESP_ERROR_CHECK(esp_timer_start_once(mv_timer, MARK_VALID_DELAY_MS * 1000ULL));
}

void app_main(void)
{
#ifdef CONFIG_DASHKIT_USB_STREAM
    usb_serial_install_log_sink();
#endif
    ESP_LOGI(TAG, "DashKit firmware starting... (reset reason=%d)",
             (int)esp_reset_reason());

    // Initialize NVS (required for BLE)
    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        // Erases the bond store: a bonded phone then hits the iOS stale-bond wall
        // and can't re-pair to this address on its own. Loud on purpose.
        ESP_LOGE(TAG, "NVS re-init (%s): erasing — all bonds will be lost",
                 esp_err_to_name(err));
        nvs_flash_erase();
        err = nvs_flash_init();
    }
    ESP_ERROR_CHECK(err);

    ESP_ERROR_CHECK(led_init());
    led_set_color(LED_COLOR_BLUE);

    ESP_ERROR_CHECK(can_manager_init());

    ESP_ERROR_CHECK(can_filter_init());

    dbc_init();

    ESP_ERROR_CHECK(automation_manager_init());

    ESP_ERROR_CHECK(vehicle_control_init());

    // CAN interface 0 (MCP2518FD)
    mcp251xfd_config_t can0_cfg = {
        .spi_host     = CAN0_SPI_HOST,
        .pin_mosi     = CAN0_PIN_MOSI,
        .pin_sclk     = CAN0_PIN_SCLK,
        .pin_miso     = CAN0_PIN_MISO,
        .pin_cs       = CAN0_PIN_CS,
        .pin_int      = CAN0_PIN_INT,
        .spi_clock_hz = CAN0_SPI_CLOCK_HZ,
        .osc_freq_hz  = CAN0_OSC_FREQ_HZ,
        .bitrate      = CAN_NOMINAL_BITRATE,
        .bitrate_data = 0,
        .bus_id       = 0,
    };
    can_interface_t *can0 = mcp251xfd_create(&can0_cfg);
    if (!can0) {
        ESP_LOGE(TAG, "Failed to create CAN0 interface");
        led_set_color(LED_COLOR_RED);
        return;
    }
    ESP_ERROR_CHECK(can_manager_add_interface(can0));

    // CAN interface 1 (MCP2518FD, shares SPI2 bus with CAN0)
    mcp251xfd_config_t can1_cfg = {
        .spi_host     = CAN1_SPI_HOST,
        .pin_mosi     = CAN1_PIN_MOSI,
        .pin_sclk     = CAN1_PIN_SCLK,
        .pin_miso     = CAN1_PIN_MISO,
        .pin_cs       = CAN1_PIN_CS,
        .pin_int      = CAN1_PIN_INT,
        .spi_clock_hz = CAN1_SPI_CLOCK_HZ,
        .osc_freq_hz  = CAN1_OSC_FREQ_HZ,
        .bitrate      = CAN_NOMINAL_BITRATE,
        .bitrate_data = 0,
        .bus_id       = 1,
    };
    can_interface_t *can1 = mcp251xfd_create(&can1_cfg);
    if (!can1) {
        ESP_LOGE(TAG, "Failed to create CAN1 interface");
        led_set_color(LED_COLOR_RED);
        return;
    }
    ESP_ERROR_CHECK(can_manager_add_interface(can1));

    // Start CAN
    err = can_manager_start();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "CAN manager start failed");
        led_set_color(LED_COLOR_RED);
        return;
    }

#ifdef CONFIG_DASHKIT_WIFI
    // WiFi and BLE don't fit in RAM together: this boot runs one or the other.
    if (wifi_ap_boot_mode()) {
        ESP_LOGW(TAG, "WiFi mode: BLE is off until no WiFi client has been connected for %d min",
                 WIFI_AP_IDLE_TIMEOUT_MIN);
        ESP_ERROR_CHECK(wifi_ap_run());
        start_mark_valid_timer();
        led_set_color(LED_COLOR_GREEN);
        return;
    }
#endif

    // BLE
    ESP_ERROR_CHECK(ble_server_init());
    ESP_ERROR_CHECK(ble_ota_init());
    ESP_ERROR_CHECK(ble_appchan_init());
    ESP_ERROR_CHECK(ble_server_start());

#if defined(CONFIG_DASHKIT_TESLA_BLE)
    // Boot canary for the Tesla link: role state must be visible and a missing
    // key/link must not be silent. The app provisions the car (opcode 0x04)
    // and starts enrollment (0x01); until then the firmware only reports
    // "never enrolled".
    ESP_LOGI(TAG, "Tesla BLE: enabled (central=%d). Persistent VCSEC status "
                  "poll; enrollment is provisioned + started from the app.",
             CONFIG_BT_NIMBLE_ROLE_CENTRAL);
    ESP_ERROR_CHECK(tesla_pairing_init());
    ESP_ERROR_CHECK(tesla_ble_client_init());
#endif

#ifdef CONFIG_DASHKIT_WIFI
    ESP_ERROR_CHECK(wifi_ap_init());
#endif

    // Bridge task: CAN -> BLE
    xTaskCreatePinnedToCore(can_to_ble_task, "can2ble", 8192, NULL, 5, NULL, 0);

    ESP_LOGI(TAG, "DashKit firmware ready");

    start_mark_valid_timer();

    led_set_color(LED_COLOR_GREEN);
}
