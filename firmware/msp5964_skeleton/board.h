#ifndef BOARD_H
#define BOARD_H

/*
 * MCS_ETH board, revision 1.3 (MSP430FR5964IRGZR, 48-pin QFN).
 * Every pin below is taken from the MCU sheet of "MCS_ETH Schematic.PDF" (22.10.2026).
 *
 * The original DPHI DevKit pinout is in git history (git checkout -- board.h board.c tcan_spi.c).
 */

#include "driverlib.h"

/* Clocks: DCO 16 MHz drives MCLK and SMCLK (see clock_init). No crystal on PJ.4-PJ.7. */
#define MCLK_HZ             16000000UL
#define SMCLK_HZ            16000000UL

/*
 * No user LED on the MCS board (D1 is a power LED on 3V3). LED2 is mapped to the unused
 * pin P3.6 only so the original demo in main.c still compiles; it blinks nothing.
 */
#define LED2_PORT           GPIO_PORT_P3
#define LED2_PIN            GPIO_PIN6

/*
 * Debug UART = MSP-FET application serial on JTG1 (pin 1 Tx, pin 3 Rx), eUSCI_A0.
 * NOTE: through R20/R21 (0R) these SAME nets are the Lepton MOSI (P2.0) and MISO (P2.1).
 * The UART only works while the Lepton does not drive MISO, i.e. Lepton /CS stays high.
 */
#define UART_BASE           EUSCI_A0_BASE
#define UART_PORT           GPIO_PORT_P2
#define UART_TX_PIN         GPIO_PIN0
#define UART_RX_PIN         GPIO_PIN1
#define UART_PIN_FUNCTION   GPIO_SECONDARY_MODULE_FUNCTION

/* TCAN4550-Q1 (U6), SPI on eUSCI_A1, 40 MHz oscillator Y1, VSUP = 5V5, VIO = 3V3 */
#define TCAN_SPI_BASE       EUSCI_A1_BASE
#define TCAN_SPI_PORT       GPIO_PORT_P2
#define TCAN_SIMO_PIN       GPIO_PIN5       /* P2.5 UCA1SIMO, pin 20 */
#define TCAN_SOMI_PIN       GPIO_PIN6       /* P2.6 UCA1SOMI, pin 21 */
#define TCAN_CLK_PIN        GPIO_PIN4       /* P2.4 UCA1CLK,  pin 40 */
#define TCAN_SPI_FUNCTION   GPIO_SECONDARY_MODULE_FUNCTION
#define TCAN_SPI_HZ         4000000UL       /* TCAN max is 18 MHz; kept low for first bring-up */
#define TCAN_CS_PORT        GPIO_PORT_P2
#define TCAN_CS_PIN         GPIO_PIN3       /* P2.3, pin 39, active low */
#define TCAN_NINT_PORT      GPIO_PORT_P1
#define TCAN_NINT_PIN       GPIO_PIN1       /* P1.1, pin 2, active low */
#define TCAN_RST_PORT       GPIO_PORT_P2
#define TCAN_RST_PIN        GPIO_PIN7       /* P2.7, pin 38, active HIGH */

/* I2C bus to the Lepton CCI (eUSCI_B0, 4.7k pull-ups R28/R33 to 3V3) */
#define FRAM_I2C_BASE       EUSCI_B0_BASE   /* name kept for fram.c; there is no FRAM on MCS */
#define FRAM_I2C_PORT       GPIO_PORT_P1
#define FRAM_SDA_PIN        GPIO_PIN6       /* P1.6, pin 31 */
#define FRAM_SCL_PIN        GPIO_PIN7       /* P1.7, pin 32 */
#define FRAM_I2C_FUNCTION   GPIO_SECONDARY_MODULE_FUNCTION
#define FRAM_I2C_ADDR       0x52            /* nothing answers here on MCS: fram_init() returns false */
#define LEPTON_I2C_ADDR     0x2A

/* FLIR Lepton 3.1R SPI (VoSPI) on eUSCI_A0 - shares P2.0/P2.1 with the debug UART, see above */
#define LEPTON_CS_PORT      GPIO_PORT_P1
#define LEPTON_CS_PIN       GPIO_PIN4       /* P1.4, pin 10 */
#define LEPTON_CLK_PORT     GPIO_PORT_P1
#define LEPTON_CLK_PIN      GPIO_PIN5       /* P1.5, pin 11 */
#define LEPTON_VSYNC_PORT   GPIO_PORT_P1
#define LEPTON_VSYNC_PIN    GPIO_PIN0       /* P1.0, pin 1 */

/* Lepton control: both pulled up to 3V_CAM by 100k (R25/R26). Drive LOW or release, never drive high. */
#define LEPTON_PWRDN_PORT   GPIO_PORT_P3
#define LEPTON_PWRDN_PIN    GPIO_PIN2       /* PWR_DOWN_L, P3.2, pin 6 */
#define LEPTON_RESET_PORT   GPIO_PORT_P3
#define LEPTON_RESET_PIN    GPIO_PIN3       /* RESET_L, P3.3, pin 7 */

/*
 * Lepton rail load switches (TPS22950 U1/U3/U5). ON and /FLT are tied together and pulled up
 * by 10k to the LDO output, so each rail is ON by default. The MCU turns a rail OFF by driving
 * the line LOW and back ON by releasing it (input). A switch fault pulls the line low by itself.
 * Never drive these high: the 1V2 and 2V8 lines would be back-fed from 3.3 V.
 */
#define EN_FLT_3V_PORT      GPIO_PORT_P4
#define EN_FLT_3V_PIN       GPIO_PIN4       /* P4.4, pin 33, digital only */
#define EN_FLT_2V8_PORT     GPIO_PORT_P4
#define EN_FLT_2V8_PIN      GPIO_PIN2       /* P4.2 / A10, pin 18 */
#define EN_FLT_2V8_ADC      ADC12_B_INPUT_A10
#define EN_FLT_1V2_PORT     GPIO_PORT_P4
#define EN_FLT_1V2_PIN      GPIO_PIN3       /* P4.3 / A11, pin 19 */
#define EN_FLT_1V2_ADC      ADC12_B_INPUT_A11

/*
 * Optical camera 5V5 load switch (U9, connector J3). Same ON=/FLT scheme, but R29 pulls the
 * line up to 5V5, above the MCU's 3.6 V limit. Drive LOW or release, never drive high.
 */
#define EN_OPT_5V5_PORT     GPIO_PORT_P4
#define EN_OPT_5V5_PIN      GPIO_PIN5       /* P4.5, pin 34 */

/* DC-DC power-good (LMQ66430, open drain, no external pull-up: use the MCU pull-up) */
#define PG_5V5_PORT         GPIO_PORT_P4
#define PG_5V5_PIN          GPIO_PIN0       /* P4.0, pin 16 */
#define PG_3V3_PORT         GPIO_PORT_P4
#define PG_3V3_PIN          GPIO_PIN1       /* P4.1, pin 17 */

/* MAX4376H current sense, 100 V/V over 2 x 100 mOhm in parallel: Vout = 5 V per A = 5 mV per mA */
#define IOUT_5V5_PORT       GPIO_PORT_P3
#define IOUT_5V5_PIN        GPIO_PIN0       /* P3.0 / A12, pin 4 */
#define IOUT_5V5_ADC        ADC12_B_INPUT_A12
#define IOUT_3V3_PORT       GPIO_PORT_P3
#define IOUT_3V3_PIN        GPIO_PIN1       /* P3.1 / A13, pin 5 */
#define IOUT_3V3_ADC        ADC12_B_INPUT_A13
#define IOUT_MV_PER_MA      5

/* Heater MOSFET Q1 gate (via 330R, 100k pull-down). HIGH = heater on. Heater needs jumper X2. */
#define HEATER_PORT         GPIO_PORT_P4
#define HEATER_PIN          GPIO_PIN7       /* MSP_GPIO, P4.7, pin 8 */

/* LM94022 temperature sensors, GS1 = 1 / GS0 = 0 (same gain as the DevKit) */
#define TEMP_PORT           GPIO_PORT_P1    /* U13 next to the Lepton (MSP_ADC_Flir) */
#define TEMP_PIN            GPIO_PIN3       /* P1.3 / A3, pin 9 */
#define TEMP_PIN_FUNCTION   GPIO_TERNARY_MODULE_FUNCTION
#define TEMP_ADC_INPUT      ADC12_B_INPUT_A3
#define TEMP_OPT_PORT       GPIO_PORT_P1    /* U15 on the heater sheet (MSP_ADC_Optical) */
#define TEMP_OPT_PIN        GPIO_PIN2       /* P1.2 / A2, pin 3 */
#define TEMP_OPT_ADC_INPUT  ADC12_B_INPUT_A2

void clock_init(void);
void gpio_init(void);

#endif
