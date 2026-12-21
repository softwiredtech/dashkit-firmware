#include "wifi_ap.h"
#include "smt_server.h"

#include "esp_bt.h"
#include "esp_event.h"
#include "esp_log.h"
#include "esp_mac.h"
#include "esp_netif.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "esp_wifi.h"
#include "nvs.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include <stdio.h>
#include <string.h>

static const char *TAG = "wifi_ap";

#define NVS_NAMESPACE  "wifi_ap"
#define NVS_KEY_ON     "on"
#define NVS_KEY_PASS   "pass"

#define AP_CHANNEL      1
#define AP_MAX_CLIENTS  2
#define IDLE_CHECK_US   (10 * 1000000LL)
#define IDLE_TIMEOUT_US (WIFI_AP_IDLE_TIMEOUT_MIN * 60 * 1000000LL)

typedef struct {
    bool enable;
    char password[WIFI_AP_PASSWORD_MAX + 1];  // "" = keep
} ap_request_t;

static QueueHandle_t s_requests;
static char s_password[WIFI_AP_PASSWORD_MAX + 1];
static volatile bool s_has_password;

static volatile int s_clients;
static volatile int64_t s_idle_since_us;

static bool password_valid(const char *p, size_t len)
{
    if (len < WIFI_AP_PASSWORD_MIN || len > WIFI_AP_PASSWORD_MAX) return false;
    for (size_t i = 0; i < len; i++) {
        if (p[i] < 0x20 || p[i] > 0x7e) return false;
    }
    return true;
}

static void save(bool on)
{
    nvs_handle_t nvs;
    esp_err_t err = nvs_open(NVS_NAMESPACE, NVS_READWRITE, &nvs);
    if (err == ESP_OK) {
        err = nvs_set_u8(nvs, NVS_KEY_ON, on);
        if (err == ESP_OK) err = nvs_set_str(nvs, NVS_KEY_PASS, s_password);
        if (err == ESP_OK) err = nvs_commit(nvs);
        nvs_close(nvs);
    }
    if (err != ESP_OK) ESP_LOGW(TAG, "save failed: %s", esp_err_to_name(err));
}

bool wifi_ap_boot_mode(void)
{
    uint8_t on = 0;
    nvs_handle_t nvs;
    if (nvs_open(NVS_NAMESPACE, NVS_READONLY, &nvs) == ESP_OK) {
        size_t len = sizeof(s_password);
        if (nvs_get_str(nvs, NVS_KEY_PASS, s_password, &len) != ESP_OK) s_password[0] = '\0';
        nvs_get_u8(nvs, NVS_KEY_ON, &on);
        nvs_close(nvs);
    }
    s_has_password = password_valid(s_password, strlen(s_password));

    // Build-time password, for builds with no app to turn WiFi on: every boot
    // is a WiFi boot except the software reset that follows the idle timeout,
    // so power-cycling the device brings WiFi back.
    const char *preset = CONFIG_DASHKIT_WIFI_DEFAULT_PASSWORD;
    if (password_valid(preset, strlen(preset))) {
        if (!s_has_password) {
            strlcpy(s_password, preset, sizeof(s_password));
            s_has_password = true;
        }
        if (esp_reset_reason() != ESP_RST_SW) on = 1;
    }
    return on && s_has_password;
}

static void on_wifi_event(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    (void)arg;
    (void)base;
    if (id == WIFI_EVENT_AP_STACONNECTED) {
        const wifi_event_ap_staconnected_t *e = data;
        s_clients++;
        ESP_LOGI(TAG, "client " MACSTR " joined", MAC2STR(e->mac));
    } else if (id == WIFI_EVENT_AP_STADISCONNECTED) {
        const wifi_event_ap_stadisconnected_t *e = data;
        if (s_clients > 0) s_clients--;
        s_idle_since_us = esp_timer_get_time();
        ESP_LOGI(TAG, "client " MACSTR " left", MAC2STR(e->mac));
    }
}

static void idle_check_cb(void *arg)
{
    (void)arg;
    if (s_clients > 0 || esp_timer_get_time() - s_idle_since_us < IDLE_TIMEOUT_US) return;
    ESP_LOGW(TAG, "no WiFi client for %d min, rebooting into BLE mode", WIFI_AP_IDLE_TIMEOUT_MIN);
    esp_restart();
}

static esp_err_t ap_start(void)
{
    esp_err_t err = esp_netif_init();
    if (err != ESP_OK) return err;
    err = esp_event_loop_create_default();
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) return err;
    if (!esp_netif_create_default_wifi_ap()) return ESP_ERR_NO_MEM;
    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    err = esp_wifi_init(&cfg);
    if (err != ESP_OK) return err;
    esp_wifi_set_storage(WIFI_STORAGE_RAM);
    esp_event_handler_instance_register(WIFI_EVENT, ESP_EVENT_ANY_ID, on_wifi_event, NULL, NULL);

    uint8_t mac[6];
    esp_read_mac(mac, ESP_MAC_WIFI_SOFTAP);
    wifi_config_t ap = {
        .ap = {
            .channel        = AP_CHANNEL,
            .max_connection = AP_MAX_CLIENTS,
            .authmode       = WIFI_AUTH_WPA2_PSK,
            .pmf_cfg        = { .required = false },
        },
    };
    ap.ap.ssid_len = (uint8_t)snprintf((char *)ap.ap.ssid, sizeof(ap.ap.ssid),
                                       "DashKit-%02X%02X", mac[4], mac[5]);
    strlcpy((char *)ap.ap.password, s_password, sizeof(ap.ap.password));

    err = esp_wifi_set_mode(WIFI_MODE_AP);
    if (err == ESP_OK) err = esp_wifi_set_config(WIFI_IF_AP, &ap);
    if (err == ESP_OK) err = esp_wifi_start();
    if (err != ESP_OK) return err;
    ESP_LOGI(TAG, "AP \"%s\" up on channel %d", (const char *)ap.ap.ssid, AP_CHANNEL);
    return ESP_OK;
}

esp_err_t wifi_ap_run(void)
{
    // BLE stays off for this boot; hand its reserved memory to the heap.
    esp_err_t err = esp_bt_mem_release(ESP_BT_MODE_BLE);
    if (err != ESP_OK) ESP_LOGW(TAG, "BT memory release failed: %s", esp_err_to_name(err));

    // The app's request is good for this boot only: any later boot is BLE.
    save(false);

    err = ap_start();
    if (err != ESP_OK) {
        // Don't strand the device in a mode nothing can reach.
        ESP_LOGE(TAG, "AP start failed (%s), rebooting into BLE mode", esp_err_to_name(err));
        esp_restart();
    }
    smt_server_start();

    s_idle_since_us = esp_timer_get_time();
    const esp_timer_create_args_t args = { .callback = idle_check_cb, .name = "wifi_idle" };
    esp_timer_handle_t timer;
    err = esp_timer_create(&args, &timer);
    if (err == ESP_OK) err = esp_timer_start_periodic(timer, IDLE_CHECK_US);
    return err;
}

static void wifi_ap_task(void *arg)
{
    (void)arg;
    ap_request_t req;
    while (true) {
        if (xQueueReceive(s_requests, &req, portMAX_DELAY) != pdTRUE) continue;
        if (req.password[0]) {
            strlcpy(s_password, req.password, sizeof(s_password));
            s_has_password = true;
        }
        save(req.enable);
        if (req.enable) {
            ESP_LOGW(TAG, "WiFi requested, rebooting into WiFi mode");
            vTaskDelay(pdMS_TO_TICKS(200));  // let the BLE write ack flush
            esp_restart();
        }
    }
}

esp_err_t wifi_ap_init(void)
{
    s_requests = xQueueCreate(1, sizeof(ap_request_t));
    if (!s_requests) return ESP_ERR_NO_MEM;
    if (xTaskCreatePinnedToCore(wifi_ap_task, "wifi_ap", 3072, NULL, 4, NULL, 0) != pdPASS) {
        return ESP_ERR_NO_MEM;
    }
    return ESP_OK;
}

esp_err_t wifi_ap_configure(bool enable, const char *password, size_t password_len)
{
    if (!s_requests) return ESP_ERR_INVALID_STATE;
    ap_request_t req = { .enable = enable };
    if (password_len) {
        if (!password_valid(password, password_len)) return ESP_ERR_INVALID_ARG;
        memcpy(req.password, password, password_len);
    } else if (enable && !s_has_password) {
        return ESP_ERR_INVALID_STATE;
    }
    xQueueOverwrite(s_requests, &req);
    return ESP_OK;
}
