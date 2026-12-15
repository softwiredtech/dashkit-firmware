#include "smt_server.h"
#include "smt_protocol.h"

#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "lwip/sockets.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include <errno.h>
#include <string.h>

static const char *TAG = "smt";

#define QUEUE_DEPTH       256
#define BATCH_TIMEOUT_MS  10
#define FW_BUS_VEHICLE    1

// Static: with BLE and WiFi both up the heap has no 4 KB block to spare.
static QueueHandle_t s_queue;
static StaticQueue_t s_queue_ctl;
static uint8_t s_queue_storage[QUEUE_DEPTH * SMT_RECORD_SIZE];
static smt_state_t s_state;
static uint32_t s_drops;

static int s_sock = -1;
static struct sockaddr_in s_client;   // last client, kept after a timeout so it gets its filters back
static bool s_have_client;
static int64_t s_last_heard_us;

// Scan My Tesla answers every ACK with another "ehllo"; one ACK per heartbeat
// interval keeps that from becoming a ping-pong.
#define ACK_INTERVAL_US  1000000
static int64_t s_last_ack_us;

// The first distinct datagrams of a session are logged in full: Scan My Tesla
// is closed source, so this is the record of what it actually sends.
#define RX_LOG_LIMIT  24
static unsigned s_rx_logged;
static uint8_t s_rx_prev[32];
static int s_rx_prev_len = -1;

// CANserver numbering: vehicle bus 0, chassis bus 1 (the firmware's are the other way round).
static inline uint8_t panda_bus(uint8_t fw_bus)
{
    return fw_bus == FW_BUS_VEHICLE ? 0 : 1;
}

void smt_server_submit(const can_tagged_frame_t *frame)
{
    if (!s_queue || s_state.mode == SMT_MODE_OFF) return;
    if (frame->frame.extended || frame->frame.dlc > 8 || frame->bus_id > 1) return;
    const uint8_t bus = panda_bus(frame->bus_id);
    if (!smt_wants(&s_state, bus, frame->frame.id)) return;
    uint8_t rec[SMT_RECORD_SIZE];
    smt_pack(rec, bus, frame->frame.id, frame->frame.dlc, frame->frame.data);
    if (xQueueSend(s_queue, rec, 0) != pdTRUE) s_drops++;
}

// CANserver always answers on port 1338, comma's panda on the port the client
// sent from. A client that sent from another port gets both.
static void send_to_client(const uint8_t *buf, size_t len)
{
    struct sockaddr_in to = s_client;
    sendto(s_sock, buf, len, 0, (struct sockaddr *)&to, sizeof(to));
    if (to.sin_port != htons(SMT_UDP_PORT)) {
        to.sin_port = htons(SMT_UDP_PORT);
        sendto(s_sock, buf, len, 0, (struct sockaddr *)&to, sizeof(to));
    }
}

static void poll_client(void)
{
    uint8_t buf[160];   // largest filter packet is 1 + 43 * 3 bytes
    struct sockaddr_in from;
    while (true) {
        socklen_t from_len = sizeof(from);
        const int n = recvfrom(s_sock, buf, sizeof(buf), MSG_DONTWAIT, (struct sockaddr *)&from, &from_len);
        if (n <= 0) return;

        const int head = n > (int)sizeof(s_rx_prev) ? (int)sizeof(s_rx_prev) : n;
        if (s_rx_logged < RX_LOG_LIMIT && (n != s_rx_prev_len || memcmp(buf, s_rx_prev, (size_t)head) != 0)) {
            s_rx_logged++;
            s_rx_prev_len = n;
            memcpy(s_rx_prev, buf, (size_t)head);
            ESP_LOGI(TAG, "rx %d bytes from %s:%u", n, inet_ntoa(from.sin_addr), (unsigned)ntohs(from.sin_port));
            ESP_LOG_BUFFER_HEXDUMP(TAG, buf, n > 32 ? 32 : n, ESP_LOG_INFO);
        }

        const bool hello = smt_is_hello(buf, (size_t)n);
        const bool same_host = s_have_client && from.sin_addr.s_addr == s_client.sin_addr.s_addr;
        if (!hello && !(same_host && from.sin_port == s_client.sin_port)) continue;

        const uint8_t mode_before = s_state.mode;
        const unsigned filters_before = s_state.filters;
        if (hello) {
            s_client = from;
            s_have_client = true;
        }
        s_last_heard_us = esp_timer_get_time();
        if (smt_on_datagram(&s_state, buf, (size_t)n, !same_host) == SMT_REPLY_ACK &&
            (mode_before == SMT_MODE_OFF || s_last_heard_us - s_last_ack_us >= ACK_INTERVAL_US)) {
            s_last_ack_us = s_last_heard_us;
            uint8_t ack[SMT_RECORD_SIZE];
            smt_pack_ack(ack);
            send_to_client(ack, sizeof(ack));
        }
        const unsigned filters = s_state.filters;
        if (s_state.mode != mode_before || filters != filters_before) {
            static const char *const names[] = { "off", "filtered", "all" };
            ESP_LOGI(TAG, "client %s:%u: \"%.5s\"/0x%02X -> %s, %u filters",
                     inet_ntoa(from.sin_addr), (unsigned)ntohs(from.sin_port),
                     hello ? (const char *)buf : "", buf[0], names[s_state.mode], filters);
        }
    }
}

static void smt_task(void *arg)
{
    (void)arg;
    static uint8_t batch[SMT_MAX_RECORDS * SMT_RECORD_SIZE];

    while (true) {
        int count = 0;
        if (xQueueReceive(s_queue, batch, pdMS_TO_TICKS(BATCH_TIMEOUT_MS)) == pdTRUE) {
            count = 1;
            const int64_t deadline = esp_timer_get_time() + BATCH_TIMEOUT_MS * 1000;
            while (count < SMT_MAX_RECORDS) {
                const int64_t left_us = deadline - esp_timer_get_time();
                if (left_us <= 0 ||
                    xQueueReceive(s_queue, batch + count * SMT_RECORD_SIZE,
                                  pdMS_TO_TICKS((left_us + 999) / 1000)) != pdTRUE) {
                    break;
                }
                count++;
            }
        }
        if (count && s_state.mode != SMT_MODE_OFF) {
            send_to_client(batch, (size_t)count * SMT_RECORD_SIZE);
        }

        poll_client();

        if (s_state.mode != SMT_MODE_OFF &&
            esp_timer_get_time() - s_last_heard_us > SMT_TIMEOUT_MS * 1000LL) {
            s_state.mode = SMT_MODE_OFF;
            xQueueReset(s_queue);
            ESP_LOGI(TAG, "client timed out (%u frames dropped on a full queue)", (unsigned)s_drops);
            s_drops = 0;
            s_rx_logged = 0;
            s_rx_prev_len = -1;
        }
    }
}

void smt_server_start(void)
{
    if (s_sock >= 0) return;
    if (!s_queue) s_queue = xQueueCreateStatic(QUEUE_DEPTH, SMT_RECORD_SIZE, s_queue_storage, &s_queue_ctl);
    const int sock = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    const struct sockaddr_in addr = {
        .sin_family = AF_INET,
        .sin_port = htons(SMT_UDP_PORT),
        .sin_addr.s_addr = htonl(INADDR_ANY),
    };
    if (sock < 0 || bind(sock, (const struct sockaddr *)&addr, sizeof(addr)) != 0) {
        ESP_LOGE(TAG, "socket/bind failed: errno %d", errno);
        if (sock >= 0) close(sock);
        return;
    }
    s_sock = sock;
    if (xTaskCreatePinnedToCore(smt_task, "smt", 4096, NULL, 5, NULL, 0) != pdPASS) {
        ESP_LOGE(TAG, "task create failed");
        close(sock);
        s_sock = -1;
        return;
    }
    ESP_LOGI(TAG, "Scan My Tesla server on UDP %d (heap free %u, largest block %u)", SMT_UDP_PORT,
             (unsigned)heap_caps_get_free_size(MALLOC_CAP_DEFAULT),
             (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_DEFAULT));
}
