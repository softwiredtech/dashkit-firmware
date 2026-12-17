#pragma once

#include "can_interface.h"
#include "esp_err.h"

#define CAN_MANAGER_MAX_INTERFACES  4

// Initialize the CAN manager (creates the shared frame queue)
esp_err_t can_manager_init(void);

// Register a CAN interface with the manager. Takes ownership of lifecycle.
esp_err_t can_manager_add_interface(can_interface_t *iface);

// Initialize and start all registered interfaces
esp_err_t can_manager_start(void);

// Stop all interfaces
esp_err_t can_manager_stop(void);

// Get the next received frame (blocks up to timeout_ms). Returns ESP_ERR_TIMEOUT if none.
esp_err_t can_manager_receive(can_tagged_frame_t *frame, uint32_t timeout_ms);

// Inject a frame into the RX queue (for simulator use). Timestamps automatically.
esp_err_t can_manager_inject(const can_tagged_frame_t *frame);

// DashKit status frames: state the firmware reports to the app in the CAN
// stream. They use a bus id that no CAN interface has, so the app can tell
// them from car frames. Apps that do not know them ignore them.
#define CAN_STATUS_BUS_ID         0xDA
// Regen limit. data[0]: 0..100 = limit in percent, 0xFF = car default.
// data[1]: 1 = a limit can be selected, 0 = the drive system is asleep and
// DashKit refuses a selection. Firmware before 0.3.3-rc6 sends only data[0].
#define CAN_STATUS_REGEN_LIMIT_ID 0x7DA

// Queue a status frame for the app. The app CAN filter does not apply.
esp_err_t can_manager_push_status(uint32_t id, const uint8_t *data, uint8_t len);

// Transmit a frame on the interface with the given bus_id.
// Returns ESP_ERR_NOT_FOUND if no interface matches bus_id.
esp_err_t can_manager_send(uint8_t bus_id, const can_frame_t *frame);
