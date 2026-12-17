#ifndef TEMP_H
#define TEMP_H

#include <stdint.h>

/* Two temperature readings with ADC12_B: the LM94022 on the board and the MCU's own sensor. */
void temp_init(void);

/* Board temperature from the LM94022, in tenths of a degree C (e.g. 253 = 25.3 C). */
int16_t temp_read_ext_c10(void);

/* MCU die temperature from the internal sensor, in whole degrees C. Runs warmer than ambient. */
int16_t temp_read_int_c(void);

#endif
