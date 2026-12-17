#ifndef TCAN_SPI_H
#define TCAN_SPI_H

/*
 * SPI link to the TCAN4550. tcan_spi.c implements the AHB_* register access
 * functions declared in tcan/TCAN4x5x_SPI.h, which the TI driver (TCAN4550.c) calls.
 */
#include "TCAN4x5x_SPI.h"

/* Configure the SPI pins, chip select and eUSCI_B1. */
void tcan_spi_init(void);

#endif
