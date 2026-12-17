#ifndef FRAM_H
#define FRAM_H

#include <stdbool.h>
#include <stdint.h>

/*
 * FM24V10 external I2C FRAM, lower 64 KB only (addresses 0x0000-0xFFFF).
 * The chip may not be fitted: fram_init() checks that it answers and returns false if not.
 * Call fram_read()/fram_write() only after fram_init() returned true, they wait without a timeout.
 */
bool fram_init(void);
void fram_read(uint16_t addr, uint8_t *buf, uint16_t len);
void fram_write(uint16_t addr, const uint8_t *buf, uint16_t len);

#endif
