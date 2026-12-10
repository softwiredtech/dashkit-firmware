#pragma once

#include <stdbool.h>
#include <stdint.h>

// Connection interval policy for a device that streams CAN: it should sit at <= 15 ms (1.25 ms units).
#define BLE_FAST_ITVL       12
#define BLE_REASK_MAX_TRIES 5
#define BLE_REASK_GAP_S     5
#define BLE_REASK_SLOW_S    60   // gap after BLE_REASK_MAX_TRIES accepted asks

// True if a streaming device at [itvl] (1.25 ms units) should be asked for 15 ms (again); [tries] counts
// accepted asks since it was last fast.
bool ble_conn_should_reask(uint16_t itvl, uint8_t tries, uint32_t since_last_ask_s);
