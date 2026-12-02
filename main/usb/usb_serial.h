#pragma once

#include "can_interface.h"

void usb_serial_install_log_sink(void);
esp_err_t usb_serial_init(void);
void usb_serial_submit(const can_tagged_frame_t *frame);
void usb_serial_account_overflows(uint8_t bus_id, uint32_t count);
void usb_serial_account_spi(uint8_t bus_id, uint32_t clock_bits);
