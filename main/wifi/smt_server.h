#pragma once

#include "can_interface.h"

// Scan My Tesla stream: a CANserver-compatible Panda UDP server on port 1338
// (see smt_protocol.h). Read-only: nothing a client sends reaches a CAN bus.

// Open the socket and start the server task. Idempotent; needs lwIP up.
void smt_server_start(void);

// Offer a received frame to the connected client. Non-blocking, called from
// the CAN RX tasks for every frame on the bus.
void smt_server_submit(const can_tagged_frame_t *frame);
