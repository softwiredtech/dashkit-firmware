#include "ble_conn_params.h"

bool ble_conn_should_reask(uint16_t itvl, uint8_t tries, uint32_t since_last_ask_s)
{
    if (itvl <= BLE_FAST_ITVL) return false;
    return since_last_ask_s >= (tries < BLE_REASK_MAX_TRIES ? BLE_REASK_GAP_S : BLE_REASK_SLOW_S);
}
