#ifndef BRINGUP_H
#define BRINGUP_H

#include <stdbool.h>
#include <stdint.h>

/*
 * First power-on test for the MCS_ETH board (rev 1.3). Checks, in order:
 *
 *   1. MCU alive, reset cause, clock + 1 ms timer
 *   2. Power: 3V3 / 5V5 power-good and current (MAX4376), Lepton LDO outputs (1V2, 2V8, 3V lines)
 *   3. TCAN4550: device ID over SPI (eUSCI_A1) and a message-RAM write/read-back
 *   4. I2C: lines idle high, bus scan (Lepton CCI expected at 0x2A)
 *   5. Lepton 3.1R: answers at 0x2A and reports "booted" (the reset test is on key 'l')
 *   6. Optical camera 5V5 (J3): 5V5 current with the switch on vs. off
 *   7. Temperatures: LM94022 near the Lepton, LM94022 on the heater sheet, MCU internal sensor
 *
 * Output: debug UART through the MSP-FET (application serial, 9600 8N1) and the global
 * g_bringup, readable in the CCS Expressions view. There is no user LED on this board.
 *
 * Terminal commands after the run:
 *   r  run all tests again
 *   c  capture one Lepton frame into FRAM and print it as hex (use lepton_capture.py on the PC)
 *   l  Lepton reboot test through RESET_L (leaves the Lepton un-booted until the next power cycle)
 *   h  heater test: cameras OFF, heater ON for 5 s, temperatures printed, heater OFF, cameras back ON.
 *      Only with jumper X2 fitted and the heater bonded to something (never run it in free air).
 */

typedef struct
{
    uint16_t reset_cause;       /* SYSRSTIV at boot */
    bool     tick_ok;
    uint32_t tick_ms_per_s;     /* should be ~1000 */

    bool     pg_3v3;
    bool     pg_5v5;
    uint16_t i3v3_ma10;         /* rail currents at boot, in 0.1 mA */
    uint16_t i5v5_ma10;
    uint16_t rail_1v2_mv;       /* Lepton LDO outputs seen on the EN_FLT lines */
    uint16_t rail_2v8_mv;
    bool     rail_3v_high;
    bool     power_ok;

    bool     tcan_ok;
    uint32_t tcan_id0;          /* expect 0x4E414354 ("TCAN") */
    uint32_t tcan_id1;          /* expect 0x30353534 ("4550") */
    uint32_t tcan_status;
    uint32_t tcan_modes;
    bool     tcan_mram_ok;

    bool     i2c_lines_ok;      /* SDA and SCL both high when idle */
    uint8_t  i2c_count;
    uint8_t  i2c_found[8];

    bool     lepton_at_boot;    /* answered on I2C before we touched anything */
    uint16_t lepton_status;     /* CCI status register, 0x0006 = booted, not busy */
    uint16_t lepton_boot_ms;    /* time from RESET_L release to "booted" */
    uint16_t lepton_i3v3_off_ma10, lepton_i3v3_on_ma10;
    uint16_t lepton_i5v5_off_ma10, lepton_i5v5_on_ma10;
    bool     lepton_ok;

    uint16_t opt_i5v5_on_ma10;
    uint16_t opt_i5v5_off_ma10;

    bool     temp_ok;
    int16_t  temp_flir_c10;     /* tenths of a degree */
    int16_t  temp_opt_c10;
    int16_t  temp_int_c;

    bool     all_ok;
    uint16_t run_count;
} bringup_result_t;

extern bringup_result_t g_bringup;

/* Runs the whole bring-up test and never returns. Call it first thing in main(). */
void bringup_run(void);

#endif
