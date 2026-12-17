#ifndef CAN_H
#define CAN_H

#include <stdbool.h>
#include <stdint.h>

#define CAN_FD_ENABLE 0   /* 1: CAN-FD with bit-rate switch, 64-byte frames */

/*
 * CAN_FD_ENABLE 0: classic CAN, 1 Mbit/s, up to 8 data bytes.
 * CAN_FD_ENABLE 1: CAN-FD, 1 Mbit/s arbitration + 2 Mbit/s data phase, up to 64 data bytes.
 */
#if CAN_FD_ENABLE
#define CAN_MAX_LEN 64
#else
#define CAN_MAX_LEN 8
#endif

/*
 * Reset and configure the TCAN4550, then switch it to normal mode.
 * Every frame on the bus is accepted (no ID filters). Returns false on failure.
 */
bool can_init(void);

/*
 * Queue a frame with an 11-bit standard ID. len must be a valid CAN length:
 * 0..8, and with CAN-FD also 12, 16, 20, 24, 32, 48 or 64.
 * Returns false if the TX FIFO is full.
 */
bool can_send(uint32_t id, const uint8_t *data, uint8_t len);

/*
 * Take the oldest received frame, if any. data must hold CAN_MAX_LEN bytes.
 * Returns false if nothing was received.
 */
bool can_receive(uint32_t *id, uint8_t *data, uint8_t *len);

#endif
