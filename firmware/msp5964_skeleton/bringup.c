/*
 * Bring-up test for the MCS_ETH board (rev 1.3): is the MSP430 alive, and does every
 * peripheral on the board answer? See bringup.h for the list of tests.
 * Enable it with BRINGUP_TEST in main.c.
 *
 * Every wait in this file is bounded, so a missing or dead part gives a [FAIL] line
 * instead of hanging the board.
 *
 * Rules this file follows (from the schematic):
 *   - The EN_FLT_x, EN_OPT_5V5, RESET_L and PWR_DOWN_L lines are pulled up in hardware.
 *     The MCU only drives them LOW or releases them (input). It never drives them high.
 *   - The heater and the cameras are never on at the same time.
 *   - Lepton /CS is high while the Lepton is powered (so it never drives MISO = UART RX)
 *     and low while it is unpowered (so it is not back-powered through /CS).
 */
#include "board.h"          /* must come before the TCAN headers, see can.c */
#include "bringup.h"
#include "temp.h"
#include "tick.h"
#include "uart.h"
#include "tcan_spi.h"
#include "can.h"
#include "TCAN4x5x_Reg.h"

bringup_result_t g_bringup;

/* Last two 32-bit words of the TCAN4550's 2 KB message RAM. */
#define TCAN_MRAM_TEST_ADDR     (REG_MRAM + MRAM_SIZE - 8)

/*
 * ADC: 12-bit, AVCC (= 3V3 rail) as reference. The "3V3" DC-DC is set by R22 = 24k / R23 = 10k:
 * Vout = 1 V x (24k/10k + 1) = 3.4 V, not 3.3 V. Put your measured 3V3 value here (in mV).
 */
#define ADC_FULL_SCALE          4096L
#define AVCC_MV                 3400L

/* LM94022 with GS1 = 1, GS0 = 0: about 2100 mV at 0 C, -10.9 mV per C (same as temp.c). */
#define LM94022_MV_AT_0C        2100L

/* Lepton CCI */
#define LEPTON_REG_STATUS       0x0002
#define LEPTON_STATUS_BUSY      0x0001
#define LEPTON_STATUS_BOOTED    0x0004

#define HEATER_TEST_S           20

/*
 * R21 removed (board rev 1.3 rework): the MCU can no longer receive from the debug UART, and its RX pin
 * now only sees the Lepton MISO line, where noise could look like key presses (including 'h' = heater on).
 * So key input is switched off and the board captures a Lepton frame by itself, again and again.
 * Set to 0 if R21 is fitted again (as 1 kOhm) to get the keys back.
 */
#define AUTO_CAPTURE            1
#define AUTO_CAPTURE_PAUSE_MS   5000

/*
 * 1 = after the power-up checks, run the heater test once (cameras OFF, heater ON) instead of the
 * Lepton shutter test and image loop. The Lepton does not reboot cleanly after its rails were cycled,
 * so it stays unusable until the next power-up. Set back to 0 for imaging.
 */
#define AUTO_HEATER_TEST        0
#define HEATER_MAX_RISE_C10     150     /* cut off if U15 rises more than 15.0 C ... */
#define HEATER_MAX_TEMP_C10     600     /* ... or goes above 60.0 C */

/*
 * 1 = heater-only test: no other checks, BOTH CAMERAS STAY OFF the whole time (unplug them), the heater
 * goes on for HEATER_ONLY_S seconds once, after a HEATER_ONLY_DELAY_S countdown, then stays off.
 * Live output every second (works because the Lepton is unplugged). Power-cycle the board to run it again.
 * Takes priority over AUTO_CAPTURE / AUTO_HEATER_TEST. Set to 0 for the normal bring-up and imaging.
 */
#define HEATER_ONLY             0
#define HEATER_ONLY_S           10
#define HEATER_ONLY_DELAY_S     5

/*
 * Shaker (vibration) test. Takes priority over HEATER_ONLY / AUTO_CAPTURE. The heater stays OFF.
 *   0 = off: normal bring-up / imaging as set above
 *   1 = BEFORE/AFTER: one full check at power-up (including one Lepton image), PASS/FAIL summary,
 *       result kept in FRAM, then idle. Power-cycle before and after each axis.
 *   2 = CONTINUOUS: the full check at power-up, then a quick check every SHAKER_CYCLE_MS while the board
 *       is shaken, one line per check, failure counters and resets kept in FRAM, watchdog on.
 * The FRAM log is printed at every start and is cleared automatically when a new build is flashed.
 */
/*
 * New-board test: step by step, waits before each step (see the new-board section for how to continue).
 * Takes priority over everything else.
 *   NEWBOARD_INPUT 0 = press Continue in the CCS debugger (works on rev 1.3 without R21)
 *   NEWBOARD_INPUT 1 = keys on the serial console (needs UART RX: R21 fitted)
 *   NEWBOARD_INPUT 2 = no waiting, runs through by itself (heater step skipped)
 */
#define NEWBOARD_TEST           0
#define NEWBOARD_INPUT          1
#define NEWBOARD_AUTO_MS        3000

/*
 * Rails + CAN test (cameras unplugged, heater OFF): the normal power-up checks once (power-good, rail
 * currents, TCAN SPI/MRAM, I2C, temperatures), then every second one line with PG_3V3, PG_5V5 and both rail
 * currents, and the same values sent on CAN (ID RAILS_CAN_ID, 1 Mbit/s) to test the bus with an adapter.
 * Takes priority over SHAKER_MODE / HEATER_ONLY / AUTO_CAPTURE (only NEWBOARD_TEST comes before it).
 */
#define RAILS_CAN_TEST          0
#define RAILS_CAN_ID            0x152   /* data: count(2) PG bits(1) 0 I3V3 mA*10 (2) I5V5 mA*10 (2) */

#define SHAKER_MODE             1
#define SHAKER_IMAGE            1       /* mode 1: send one Lepton image; 0 = statistics only */
/*
 * Lepton image format on the UART. 1 = raw 16-bit values ("IMG16", radiometric: centi-kelvin with TLinear),
 * needed to compare before/after images; ~80 s per image at 9600 baud. 0 = 8-bit scaled min..max ("IMG",
 * ~40 s), enough for a quick look. Raw is used in the shaker/health-check mode, 8-bit everywhere else.
 */
#define LEPTON_DUMP_RAW16       (SHAKER_MODE != 0)
/*
 * 3V3 current sense U12 (MAX4376 -> A13). 1 = fitted (board with U12). 0 = removed (rev 1.3 QM: it clashed with a screw); the A13 input
 * then floats, so the 3V3 current is neither checked nor printed. The 3V3 rail itself is not affected.
 */
#define I3V3_SENSE_FITTED       1
#define SHAKER_DFM_FITTED       1       /* 1 = DFM camera on J3 during the test: its 5V5 current is checked */
#define SHAKER_DFM_MIN_MA10     500     /* camera counted as present above 50 mA */
#define SHAKER_CYCLE_MS         1000    /* mode 2: pause between quick checks */
#define SHAKER_CAPTURE_EVERY    10      /* mode 2: Lepton image check every N quick checks */
#define SHAKER_SUMMARY_EVERY    60      /* mode 2: print the FRAM counters every N quick checks */
/*
 * 1 = health-check output also goes out on CAN as text (ID 0x151, see uart.h), for running the checks with
 * the box closed and no MSP-FET: python shaker_log.py CANFD2 <stage>. The UART output is unchanged.
 */
#define SHAKER_CAN_CONSOLE      1
#define SHAKER_CAN_ID           0x150   /* status frame: fail mask, check #, starts, I3V3, I5V5, U13 temp */
/*
 * Mode 1 health checks: every start runs one check and gets the next unique number HC01, HC02, ...
 * (kept in FRAM, never reused until a new build is flashed). The board does not know the test stage:
 * the operator gives it to shaker_log.py (e.g. X_SINE), which names the files HCnn_<stage>_<time>.
 */

/* ================================================================== printing */

static void print_result(bool ok, const char *what)
{
    uart_puts(ok ? "[PASS] " : "[FAIL] ");
    uart_puts(what);
    uart_puts("\r\n");
}

static void print_info(const char *what)
{
    uart_puts("[INFO] ");
    uart_puts(what);
    uart_puts("\r\n");
}

static void print_hex32(const char *key, uint32_t v)
{
    uart_puts("       ");
    uart_puts(key);
    uart_puts(" = 0x");
    uart_put_hex32(v);
    uart_puts("\r\n");
}

/* Tenths printed as e.g. "24.7" or "-0.5". */
static void print_tenths(int32_t t)
{
    if (t < 0)
    {
        uart_putc('-');
        t = -t;
    }
    uart_put_dec((uint32_t)(t / 10));
    uart_putc('.');
    uart_put_dec((uint32_t)(t % 10));
}

static void print_ma(const char *label, int32_t ma10)
{
    uart_puts(label);
    print_tenths(ma10);
    uart_puts(" mA");
}

static void print_ascii32(uint32_t v)
{
    for (uint8_t i = 0; i < 4; i++)
    {
        char c = (char)(v >> (8 * i));
        uart_putc((c >= 0x20 && c < 0x7F) ? c : '.');
    }
}

static void print_reset_cause(uint16_t iv)
{
    uart_puts("Reset cause: SYSRSTIV = 0x");
    uart_put_hex8((uint8_t)(iv >> 8));
    uart_put_hex8((uint8_t)iv);
    switch (iv)
    {
    case 0x00: uart_puts(" (none)");                      break;
    case 0x02: uart_puts(" (brownout / power-on)");       break;
    case 0x04: uart_puts(" (RST pin, e.g. debugger)");    break;
    case 0x06: uart_puts(" (software BOR)");              break;
    case 0x16: uart_puts(" (WATCHDOG TIMEOUT)");          break;
    default:   uart_puts(" (see SYSRSTIV in the FR5xx user's guide)"); break;
    }
    uart_puts("\r\n");
}

static void delay_ms(uint16_t ms)
{
    while (ms--)
    {
        __delay_cycles(MCLK_HZ / 1000);
    }
}

/* ================================================================== ADC */

/* One polled conversion against AVCC, in mV. temp_init() must have run (it sets up ADC12_B). */
static uint16_t adc_mv(uint8_t input)
{
    ADC12_B_disableConversions(ADC12_B_BASE, ADC12_B_COMPLETECONVERSION);

    ADC12_B_configureMemoryParam mem = {0};
    mem.memoryBufferControlIndex = ADC12_B_MEMORY_0;
    mem.inputSourceSelect = input;
    mem.refVoltageSourceSelect = ADC12_B_VREFPOS_AVCC_VREFNEG_VSS;
    mem.endOfSequence = ADC12_B_NOTENDOFSEQUENCE;
    mem.windowComparatorSelect = ADC12_B_WINDOW_COMPARATOR_DISABLE;
    mem.differentialModeSelect = ADC12_B_DIFFERENTIAL_MODE_DISABLE;
    ADC12_B_configureMemory(ADC12_B_BASE, &mem);

    /* Average 8 conversions. */
    int32_t sum = 0;
    for (uint8_t i = 0; i < 8; i++)
    {
        ADC12_B_startConversion(ADC12_B_BASE, ADC12_B_START_AT_ADC12MEM0, ADC12_B_SINGLECHANNEL);
        for (uint16_t guard = 10000; guard && ADC12_B_getInterruptStatus(ADC12_B_BASE, 0, ADC12_B_IFG0) == 0; guard--)
        {
        }
        sum += ADC12_B_getResults(ADC12_B_BASE, ADC12_B_MEMORY_0);
    }
    return (uint16_t)((sum / 8) * AVCC_MV / ADC_FULL_SCALE);
}

/*
 * MAX4376 output -> current in 0.1 mA (5 mV per mA).
 * At light load the DC-DC runs in bursts, so the current through the sense resistors pulses.
 * Average 16 readings spread over ~16 ms to get the mean current instead of a random snapshot.
 */
static uint16_t read_ma10(uint8_t input)
{
    uint32_t sum_mv = 0;
    for (uint8_t i = 0; i < 16; i++)
    {
        sum_mv += adc_mv(input);
        __delay_cycles(MCLK_HZ / 1000);     /* 1 ms */
    }
    return (uint16_t)((sum_mv / 16) * 10 / IOUT_MV_PER_MA);
}

static int16_t lm94022_c10(uint8_t input)
{
    int32_t mv = adc_mv(input);
    return (int16_t)((LM94022_MV_AT_0C - mv) * 100L / 109L);
}

/* ================================================================== I2C (eUSCI_B0, bounded waits) */

static void i2c_init(void)
{
    GPIO_setAsPeripheralModuleFunctionInputPin(FRAM_I2C_PORT, FRAM_SDA_PIN | FRAM_SCL_PIN,
                                               FRAM_I2C_FUNCTION);
    EUSCI_B_I2C_initMasterParam param = {0};
    param.selectClockSource = EUSCI_B_I2C_CLOCKSOURCE_SMCLK;
    param.i2cClk = SMCLK_HZ;
    param.dataRate = EUSCI_B_I2C_SET_DATA_RATE_100KBPS;
    param.byteCounterThreshold = 0;
    param.autoSTOPGeneration = EUSCI_B_I2C_NO_AUTO_STOP;
    EUSCI_B_I2C_initMaster(FRAM_I2C_BASE, &param);
    EUSCI_B_I2C_enable(FRAM_I2C_BASE);
}

/* Wait for an IFG flag. Returns false on NACK or timeout. */
static bool i2c_wait(uint16_t flag)
{
    for (uint16_t guard = 20000; guard; guard--)
    {
        if (UCB0IFG & UCNACKIFG)
        {
            return false;
        }
        if (UCB0IFG & flag)
        {
            return true;
        }
    }
    return false;
}

static void i2c_stop(void)
{
    UCB0CTLW0 |= UCTXSTP;
    for (uint16_t guard = 20000; guard && (UCB0CTLW0 & UCTXSTP); guard--)
    {
    }
    UCB0IFG &= ~(UCNACKIFG | UCTXIFG0 | UCRXIFG0);
}

/* START + address + STOP. True if the address was ACKed. */
static bool i2c_probe(uint8_t addr)
{
    for (uint16_t guard = 10000; guard && (UCB0STATW & UCBBUSY); guard--)
    {
    }
    UCB0I2CSA = addr;
    UCB0IFG &= ~(UCNACKIFG | UCTXIFG0);
    UCB0CTLW0 |= UCTR | UCTXSTT;

    /* TXIFG0 = START sent. Requesting STOP before writing data sends only the address. */
    for (uint16_t guard = 10000; guard && !(UCB0IFG & UCTXIFG0); guard--)
    {
    }
    UCB0CTLW0 |= UCTXSTP;
    uint16_t guard;
    for (guard = 20000; guard && (UCB0CTLW0 & UCTXSTP); guard--)
    {
    }
    bool acked = guard && !(UCB0IFG & UCNACKIFG);
    UCB0IFG &= ~(UCNACKIFG | UCTXIFG0);
    return acked;
}

/* Lepton CCI register read: 16-bit address, 16-bit data, both MSB first. */
static bool i2c_read16(uint8_t addr, uint16_t reg, uint16_t *val)
{
    UCB0I2CSA = addr;
    UCB0IFG &= ~(UCNACKIFG | UCTXIFG0 | UCRXIFG0);
    UCB0CTLW0 |= UCTR | UCTXSTT;

    if (!i2c_wait(UCTXIFG0)) { i2c_stop(); return false; }
    UCB0TXBUF = (uint8_t)(reg >> 8);
    if (!i2c_wait(UCTXIFG0)) { i2c_stop(); return false; }
    UCB0TXBUF = (uint8_t)reg;
    if (!i2c_wait(UCTXIFG0)) { i2c_stop(); return false; }

    /* Repeated START, receive. */
    UCB0CTLW0 &= ~UCTR;
    UCB0CTLW0 |= UCTXSTT;
    uint16_t guard;
    for (guard = 20000; guard && (UCB0CTLW0 & UCTXSTT); guard--)
    {
    }
    if (!guard || (UCB0IFG & UCNACKIFG)) { i2c_stop(); return false; }

    /* Two bytes: request STOP while the second (last) byte is being received. */
    if (!i2c_wait(UCRXIFG0)) { i2c_stop(); return false; }
    UCB0CTLW0 |= UCTXSTP;
    uint8_t hi = (uint8_t)UCB0RXBUF;
    if (!i2c_wait(UCRXIFG0)) { i2c_stop(); return false; }
    uint8_t lo = (uint8_t)UCB0RXBUF;
    for (guard = 20000; guard && (UCB0CTLW0 & UCTXSTP); guard--)
    {
    }

    *val = ((uint16_t)hi << 8) | lo;
    return true;
}

/* ================================================================== Lepton image capture (VoSPI) */

/*
 * Lepton 3.x video over SPI: 164-byte packets (2-byte ID, 2-byte CRC, 160-byte payload = 80 pixels,
 * 16-bit big-endian), 60 packets per segment, 4 segments per 160 x 120 frame. Packet 20 carries the
 * segment number (1..4, 0 = no new frame). The Lepton must be read at about 1 MB/s or it loses sync,
 * so the payload is moved by DMA straight into FRAM, at SMCLK / LEPTON_SPI_DIV.
 *
 * LEPTON_SPI_DIV: 1 = 16 MHz, 2 = 8 MHz, 3 = 5.33 MHz, 4 = 4 MHz (SMCLK is 16 MHz, only whole dividers).
 * 8 MHz is 1 MB/s, right at the rate the Lepton needs: if captures fail with many discards / resyncs,
 * go back to 1 (16 MHz, the setting the earlier captures were made with).
 *
 * eUSCI_A0 is shared with the debug UART: it is switched to SPI for the capture and back to UART after.
 * While capturing, the UART TX pin carries the SPI MOSI (held at 0xFF, so the line looks idle).
 */
#define LEPTON_SPI_DIV          1U      /* 16 MHz (8 MHz tried 2 Dec: capture failed) */
#define VOSPI_PAYLOAD           160U
#define VOSPI_PKTS_PER_SEG      60U
#define LEPTON_W                160U
#define LEPTON_H                120U
#define LEPTON_SEG_BYTES        (VOSPI_PAYLOAD * VOSPI_PKTS_PER_SEG)    /* 9600 (unsigned: int is 16-bit here) */
#define LEPTON_IMG_BYTES        (LEPTON_SEG_BYTES * 4)                  /* 38400 */
#define LEPTON_CAPTURE_MS       5000

/* One frame, row-major, 16-bit big-endian per pixel. In FRAM, so it survives a reset. */
#pragma PERSISTENT(lepton_img)
uint8_t lepton_img[LEPTON_IMG_BYTES] = {0};

/*
 * Capture diagnostics, kept in FRAM so they survive a reset: if the MCU resets during a capture,
 * the next boot prints how far it got. During the capture the RST pin is switched to NMI mode, so
 * a pulse on RST is counted instead of resetting the MCU.
 */
#define CAPDIAG_MAGIC           0xCA97
#define CAPDIAG_STARTED         1
#define CAPDIAG_STREAMING       2
#define CAPDIAG_DONE_OK         3
#define CAPDIAG_DONE_FAIL       4

typedef struct
{
    uint16_t magic;
    uint16_t stage;
    uint32_t packets;
    uint32_t discards;
    uint16_t resyncs;
    uint16_t segments;
    uint16_t rst_pulses;
} capdiag_t;

#pragma PERSISTENT(capdiag)
capdiag_t capdiag = {0};

static volatile uint16_t rst_pulses = 0;

#pragma vector = UNMI_VECTOR
__interrupt void unmi_isr(void)
{
    if (SYSUNIV == SYSUNIV__NMIIFG)     /* reading SYSUNIV clears the flag */
    {
        rst_pulses++;
    }
}

static void rst_pin_as_nmi(bool on)
{
    if (on)
    {
        SFRRPCR |= SYSNMIIES;           /* NMI on a falling edge (RST pulled low) */
        SFRRPCR |= SYSNMI;              /* RST pin -> NMI instead of reset */
        SFRIFG1 &= ~NMIIFG;
        SFRIE1 |= NMIIE;
    }
    else
    {
        SFRIE1 &= ~NMIIE;
        SFRRPCR &= ~SYSNMI;             /* back to a normal reset pin */
        SFRIFG1 &= ~NMIIFG;
    }
}

static void capdiag_report_interrupted(void)
{
    if (capdiag.magic != CAPDIAG_MAGIC)
    {
        return;
    }
    if (capdiag.stage == CAPDIAG_STARTED || capdiag.stage == CAPDIAG_STREAMING)
    {
        uart_puts("\r\n!! The previous Lepton capture was cut short by a reset.\r\n   It had reached: ");
        uart_puts(capdiag.stage == CAPDIAG_STARTED ? "start (before streaming)" : "streaming");
        uart_puts(", packets ");
        uart_put_dec(capdiag.packets);
        uart_puts(", discards ");
        uart_put_dec(capdiag.discards);
        uart_puts(", segments ");
        uart_put_dec(capdiag.segments);
        uart_puts(", resyncs ");
        uart_put_dec(capdiag.resyncs);
        uart_puts(", RST pulses ");
        uart_put_dec(capdiag.rst_pulses);
        uart_puts("\r\n");
    }
    capdiag.magic = 0;
}

static uint8_t vospi_junk[VOSPI_PAYLOAD];
/* Clocked out on MOSI = the UART TX line. 0xFF keeps it high like an idle UART: clocking out zeros
 * held it low (a UART "break"), which reset the MCU through the MSP-FET. The Lepton ignores MOSI. */
static uint8_t vospi_fill = 0xFF;

static void vospi_spi_init(void)
{
    UCA0CTLW0 = UCSWRST;
    /* SPI mode 3 (clock idles high, data captured on the rising edge), MSB first, master, SMCLK / LEPTON_SPI_DIV */
    UCA0CTLW0 |= UCMST | UCSYNC | UCMSB | UCCKPL | UCSSEL__SMCLK;
    UCA0BRW = LEPTON_SPI_DIV;
    UCA0MCTLW = 0;
    GPIO_setAsPeripheralModuleFunctionOutputPin(LEPTON_CLK_PORT, LEPTON_CLK_PIN, GPIO_SECONDARY_MODULE_FUNCTION);
    UCA0CTLW0 &= ~UCSWRST;

    /* DMA0: RX buffer -> memory, DMA1: 0xFF -> TX buffer (clocks the bus). DMA0 has priority. */
    DMACTL0 = DMA0TSEL__UCA0RXIFG | DMA1TSEL__UCA0TXIFG;
}

static void vospi_spi_release(void)
{
    DMA0CTL = 0;
    DMA1CTL = 0;
    uart_init();                                                /* eUSCI_A0 back to UART */
    GPIO_setOutputLowOnPin(LEPTON_CLK_PORT, LEPTON_CLK_PIN);
    GPIO_setAsOutputPin(LEPTON_CLK_PORT, LEPTON_CLK_PIN);
}

static uint8_t spi_byte(uint8_t out)
{
    while (!(UCA0IFG & UCTXIFG))
    {
    }
    UCA0TXBUF = out;
    while (!(UCA0IFG & UCRXIFG))
    {
    }
    return (uint8_t)UCA0RXBUF;
}

/* Clock n bytes in by DMA. Returns false on timeout. */
static bool vospi_dma_read(uint8_t *dst, uint16_t n)
{
    DMA_setSrcAddress(DMA_CHANNEL_0, (uint32_t)(uintptr_t)&UCA0RXBUF, DMA_DIRECTION_UNCHANGED);
    DMA_setDstAddress(DMA_CHANNEL_0, (uint32_t)(uintptr_t)dst, DMA_DIRECTION_INCREMENT);
    DMA0SZ = n;
    DMA_setSrcAddress(DMA_CHANNEL_1, (uint32_t)(uintptr_t)&vospi_fill, DMA_DIRECTION_UNCHANGED);
    DMA_setDstAddress(DMA_CHANNEL_1, (uint32_t)(uintptr_t)&UCA0TXBUF, DMA_DIRECTION_UNCHANGED);
    DMA1SZ = n;

    DMA0CTL = DMADT_0 | DMADSTINCR_3 | DMASRCINCR_0 | DMADSTBYTE | DMASRCBYTE | DMAEN;
    DMA1CTL = DMADT_0 | DMADSTINCR_0 | DMASRCINCR_0 | DMADSTBYTE | DMASRCBYTE | DMAEN;

    /* The DMA triggers on a rising edge of TXIFG: make one to start. */
    UCA0IFG &= ~UCTXIFG;
    UCA0IFG |= UCTXIFG;

    for (uint16_t guard = 20000; guard; guard--)
    {
        if (DMA0CTL & DMAIFG)
        {
            DMA0CTL = 0;
            DMA1CTL = 0;
            return true;
        }
    }
    DMA0CTL = 0;
    DMA1CTL = 0;
    return false;
}

/* Deassert /CS for >185 ms so the Lepton restarts its packet stream, then assert it. */
static void vospi_resync(void)
{
    GPIO_setOutputHighOnPin(LEPTON_CS_PORT, LEPTON_CS_PIN);
    delay_ms(200);
    GPIO_setOutputLowOnPin(LEPTON_CS_PORT, LEPTON_CS_PIN);
}

typedef struct
{
    uint32_t packets;
    uint32_t discards;
    uint16_t resyncs;
    uint16_t dma_timeouts;
    uint16_t segments;
    bool     ok;
    uint8_t  nbad;              /* diagnostics: the first out-of-step headers */
    uint8_t  bad[4][5];         /* [0] = packet number expected, [1..4] = the 4 header bytes received */
} vospi_stats_t;

/* Capture one complete frame (segments 1..4 in a row) into lepton_img. */
static vospi_stats_t lepton_capture(void)
{
    vospi_stats_t st = {0};
    uint8_t hdr[4];
    uint8_t expected = 1;       /* segment we are filling: slot expected-1 */
    uint8_t next_pkt = 0;
    uint8_t seg = 0;

    capdiag.magic = CAPDIAG_MAGIC;
    capdiag.stage = CAPDIAG_STARTED;
    capdiag.packets = 0;
    capdiag.discards = 0;
    capdiag.resyncs = 0;
    capdiag.segments = 0;
    capdiag.rst_pulses = 0;
    rst_pulses = 0;
    rst_pin_as_nmi(true);

    vospi_spi_init();
    vospi_resync();
    capdiag.stage = CAPDIAG_STREAMING;
    uint32_t start = millis();

    while (millis() - start < LEPTON_CAPTURE_MS)
    {
        for (uint8_t i = 0; i < 4; i++)
        {
            hdr[i] = spi_byte(0xFF);
        }

        capdiag.rst_pulses = rst_pulses;
        if ((hdr[0] & 0x0F) == 0x0F)                            /* discard packet */
        {
            st.discards++;
            capdiag.discards = st.discards;
            if (!vospi_dma_read(vospi_junk, VOSPI_PAYLOAD))
            {
                st.dma_timeouts++;
            }
            continue;
        }

        uint16_t pkt = ((uint16_t)(hdr[0] & 0x0F) << 8) | hdr[1];
        if (pkt != next_pkt || pkt >= VOSPI_PKTS_PER_SEG)       /* out of step: start over */
        {
            if (st.nbad < 4)
            {
                st.bad[st.nbad][0] = next_pkt;
                for (uint8_t i = 0; i < 4; i++)
                {
                    st.bad[st.nbad][i + 1] = hdr[i];
                }
                st.nbad++;
            }
            st.resyncs++;
            capdiag.resyncs = st.resyncs;
            expected = 1;
            next_pkt = 0;
            vospi_resync();
            continue;
        }

        uint8_t *dst = &lepton_img[(uint16_t)(expected - 1) * LEPTON_SEG_BYTES + pkt * VOSPI_PAYLOAD];
        if (!vospi_dma_read(dst, VOSPI_PAYLOAD))
        {
            st.dma_timeouts++;
        }
        st.packets++;
        capdiag.packets = st.packets;

        if (pkt == 0)
        {
            seg = 0xFF;
        }
        if (pkt == 20)
        {
            seg = (hdr[0] >> 4) & 0x07;
        }

        next_pkt++;
        if (pkt == VOSPI_PKTS_PER_SEG - 1)                      /* end of a segment */
        {
            next_pkt = 0;
            st.segments++;
            capdiag.segments = st.segments;
            if (seg == expected)
            {
                if (expected == 4)
                {
                    st.ok = true;
                    break;
                }
                expected++;
            }
            else
            {
                expected = 1;       /* invalid segment (0) or out of order: wait for the next segment 1 */
            }
        }
    }

    GPIO_setOutputHighOnPin(LEPTON_CS_PORT, LEPTON_CS_PIN);
    vospi_spi_release();
    rst_pin_as_nmi(false);
    capdiag.rst_pulses = rst_pulses;
    capdiag.stage = st.ok ? CAPDIAG_DONE_OK : CAPDIAG_DONE_FAIL;
    return st;
}

static uint16_t lepton_pixel(uint16_t i)
{
    return ((uint16_t)lepton_img[2 * i] << 8) | lepton_img[2 * i + 1];
}

/*
 * Retry after a failed capture: about half of the power-ups give a "stuck" stream (exactly one good packet
 * after every resync, then out of step, for the whole 5 s window). A Lepton reboot through RESET_L, with
 * the rails left on, is tried to clear it. Only used by lepton_capture_and_dump (shaker mode 1, auto
 * capture), not by the continuous shaker mode, which runs under the 8.4 s watchdog.
 */
#define LEPTON_CAPTURE_TRIES    3
#define LEPTON_REBOOT_SETTLE_MS 2000    /* after the Lepton reports booted, before streaming again */

static void print_bad_headers(const vospi_stats_t *st)
{
    if (st->nbad == 0)
    {
        return;
    }
    uart_puts("       first out-of-step headers (expected packet: 4 header bytes):");
    for (uint8_t i = 0; i < st->nbad; i++)
    {
        uart_puts("  ");
        uart_put_dec(st->bad[i][0]);
        uart_puts(":");
        for (uint8_t j = 1; j < 5; j++)
        {
            uart_put_hex8(st->bad[i][j]);
        }
    }
    uart_puts("\r\n");
}

/* Hold RESET_L low 100 ms, release it, wait for the Lepton to report booted (up to 10 s). */
static bool lepton_reboot_wait(void)
{
    GPIO_setOutputLowOnPin(LEPTON_RESET_PORT, LEPTON_RESET_PIN);
    GPIO_setAsOutputPin(LEPTON_RESET_PORT, LEPTON_RESET_PIN);
    delay_ms(100);
    GPIO_setAsInputPin(LEPTON_RESET_PORT, LEPTON_RESET_PIN);  /* released: R25 pulls it high */

    uint32_t start = millis();
    while (millis() - start < 10000)
    {
        uint16_t st;
        if (i2c_read16(LEPTON_I2C_ADDR, LEPTON_REG_STATUS, &st) &&
            (st & LEPTON_STATUS_BOOTED) && !(st & LEPTON_STATUS_BUSY))
        {
            uart_puts("       Lepton booted again after ");
            uart_put_dec(millis() - start);
            uart_puts(" ms\r\n");
            delay_ms(LEPTON_REBOOT_SETTLE_MS);
            return true;
        }
        delay_ms(50);
    }
    return false;
}

/* Capture, then print the frame as 120 lines of 160 hex bytes (8-bit, scaled min..max). */
static void lepton_capture_and_dump(void)
{
    uart_puts("\r\nLepton capture...\r\n");
    delay_ms(20);

    uint16_t status = 0;
    bool st_ok = i2c_read16(LEPTON_I2C_ADDR, LEPTON_REG_STATUS, &status);
    uart_puts("Lepton status 0x");
    uart_put_hex8((uint8_t)(status >> 8));
    uart_put_hex8((uint8_t)status);
    uart_puts(st_ok ? "" : " (no I2C answer)");
    uart_puts("\r\n");
    delay_ms(20);

    vospi_stats_t st;
    for (uint8_t attempt = 1; ; attempt++)
    {
        st = lepton_capture();

        uart_puts("\r\nCAPTURE ");
        uart_puts(st.ok ? "OK" : "FAILED");
        uart_puts(" (attempt ");
        uart_put_dec(attempt);
        uart_puts("/");
        uart_put_dec(LEPTON_CAPTURE_TRIES);
        uart_puts("): packets ");
        uart_put_dec(st.packets);
        uart_puts(", discards ");
        uart_put_dec(st.discards);
        uart_puts(", segments ");
        uart_put_dec(st.segments);
        uart_puts(", resyncs ");
        uart_put_dec(st.resyncs);
        uart_puts(", DMA timeouts ");
        uart_put_dec(st.dma_timeouts);
        uart_puts(", RST pin pulses ");
        uart_put_dec(capdiag.rst_pulses);
        uart_puts("\r\n");
        print_bad_headers(&st);       /* also after a success with resyncs */
        if (st.ok)
        {
            break;
        }
        if (attempt >= LEPTON_CAPTURE_TRIES)
        {
            uart_puts("No complete frame. Many resyncs = corrupted SPI data (check R21 / MSP-FET serial on MISO);\r\n"
                      "only discards = the Lepton is not streaming (not booted?).\r\n");
            return;
        }
        uart_puts("       Resetting the Lepton (RESET_L, rails stay on) and trying again...\r\n");
        if (!lepton_reboot_wait())
        {
            uart_puts("       Lepton did not report booted within 10 s after the reset.\r\n");
            capdiag.stage = CAPDIAG_DONE_FAIL;
            return;
        }
    }

    uint16_t vmin = 0xFFFF, vmax = 0;
    for (uint16_t i = 0; i < LEPTON_W * LEPTON_H; i++)
    {
        uint16_t v = lepton_pixel(i);
        if (v < vmin) vmin = v;
        if (v > vmax) vmax = v;
    }
    uint16_t span = (vmax > vmin) ? (vmax - vmin) : 1;

#if LEPTON_DUMP_RAW16
    (void)span;
    uart_puts("IMG16 160 120 ");            /* rows of 160 x 4 hex digits, raw 16-bit, MSB first */
    uart_put_dec(vmin);
    uart_putc(' ');
    uart_put_dec(vmax);
    uart_puts("\r\n");
    for (uint16_t r = 0; r < LEPTON_H; r++)
    {
        for (uint16_t c = 0; c < LEPTON_W; c++)
        {
            uint16_t v = lepton_pixel(r * LEPTON_W + c);
            uart_put_hex8((uint8_t)(v >> 8));
            uart_put_hex8((uint8_t)v);
        }
        uart_puts("\r\n");
    }
    uart_puts("END\r\n");
    return;
#endif

    uart_puts("IMG 160 120 ");
    uart_put_dec(vmin);
    uart_putc(' ');
    uart_put_dec(vmax);
    uart_puts("\r\n");
    for (uint16_t r = 0; r < LEPTON_H; r++)
    {
        for (uint16_t c = 0; c < LEPTON_W; c++)
        {
            uint16_t v = lepton_pixel(r * LEPTON_W + c);
            uart_put_hex8((uint8_t)(((uint32_t)(v - vmin) * 255UL) / span));
        }
        uart_puts("\r\n");
    }
    uart_puts("END\r\n");
}

/* Lepton CCI register write: 16-bit address, 16-bit data, both MSB first. */
static bool i2c_write16(uint8_t addr, uint16_t reg, uint16_t val)
{
    UCB0I2CSA = addr;
    UCB0IFG &= ~(UCNACKIFG | UCTXIFG0 | UCRXIFG0);
    UCB0CTLW0 |= UCTR | UCTXSTT;

    uint8_t bytes[4] = { (uint8_t)(reg >> 8), (uint8_t)reg, (uint8_t)(val >> 8), (uint8_t)val };
    for (uint8_t i = 0; i < 4; i++)
    {
        if (!i2c_wait(UCTXIFG0)) { i2c_stop(); return false; }
        UCB0TXBUF = bytes[i];
    }
    if (!i2c_wait(UCTXIFG0)) { i2c_stop(); return false; }
    i2c_stop();
    return true;
}

/* ------------------------------------------------------------------ Lepton CCI commands */

#define CCI_REG_COMMAND         0x0004
#define CCI_REG_DATA_LENGTH     0x0006
#define CCI_REG_DATA0           0x0008

#define CCI_SYS_RUN_FFC         0x0242  /* SYS module, FFC normalization, RUN */
#define CCI_SYS_GET_FFC_STATUS  0x0244  /* SYS module, FFC status, GET (int32 enum) */
#define CCI_SYS_GET_SHUTTER_POS 0x0238  /* SYS module, shutter position, GET (int32 enum) */
#define CCI_SYS_GET_UPTIME      0x020C  /* SYS module, camera uptime in ms, GET (uint32) */
#define CCI_SYS_GET_FPA_TEMP    0x0214  /* SYS module, focal plane temperature in centi-kelvin, GET (uint16) */

/* Wait until the CCI is not busy. Returns the status register, or 0xFFFF on I2C failure / timeout. */
static uint16_t cci_wait_idle(uint16_t timeout_ms)
{
    uint32_t start = millis();
    uint16_t st = 0xFFFF;
    while (millis() - start < timeout_ms)
    {
        if (i2c_read16(LEPTON_I2C_ADDR, LEPTON_REG_STATUS, &st) && !(st & LEPTON_STATUS_BUSY))
        {
            return st;
        }
        delay_ms(2);
    }
    return 0xFFFF;
}

/* LEP_RESULT is the signed upper byte of the status register: 0 = OK. */
static int8_t cci_result(uint16_t status)
{
    return (int8_t)(status >> 8);
}

/* GET command returning one 32-bit value (data word 0 = low half). Returns false on error. */
static bool cci_get32(uint16_t cmd, int32_t *value)
{
    if (cci_wait_idle(500) == 0xFFFF) return false;
    if (!i2c_write16(LEPTON_I2C_ADDR, CCI_REG_DATA_LENGTH, 2)) return false;
    if (!i2c_write16(LEPTON_I2C_ADDR, CCI_REG_COMMAND, cmd)) return false;
    uint16_t st = cci_wait_idle(500);
    if (st == 0xFFFF || cci_result(st) != 0) return false;

    uint16_t lo, hi;
    if (!i2c_read16(LEPTON_I2C_ADDR, CCI_REG_DATA0, &lo)) return false;
    if (!i2c_read16(LEPTON_I2C_ADDR, CCI_REG_DATA0 + 2, &hi)) return false;
    *value = (int32_t)(((uint32_t)hi << 16) | lo);
    return true;
}

static bool cci_get16(uint16_t cmd, uint16_t *value)
{
    if (cci_wait_idle(500) == 0xFFFF) return false;
    if (!i2c_write16(LEPTON_I2C_ADDR, CCI_REG_DATA_LENGTH, 1)) return false;
    if (!i2c_write16(LEPTON_I2C_ADDR, CCI_REG_COMMAND, cmd)) return false;
    uint16_t st = cci_wait_idle(500);
    if (st == 0xFFFF || cci_result(st) != 0) return false;
    return i2c_read16(LEPTON_I2C_ADDR, CCI_REG_DATA0, value);
}

static bool cci_run(uint16_t cmd, int8_t *result)
{
    if (cci_wait_idle(500) == 0xFFFF) return false;
    if (!i2c_write16(LEPTON_I2C_ADDR, CCI_REG_DATA_LENGTH, 0)) return false;
    if (!i2c_write16(LEPTON_I2C_ADDR, CCI_REG_COMMAND, cmd)) return false;
    uint16_t st = cci_wait_idle(1000);
    if (st == 0xFFFF) return false;
    *result = cci_result(st);
    return true;
}

static const char *ffc_status_name(int32_t v)
{
    switch (v)
    {
    case -2: return "WRITE ERROR";
    case -1: return "ERROR";
    case 0:  return "ready";
    case 1:  return "busy";
    case 2:  return "averaging frames";
    default: return "?";
    }
}

static const char *shutter_name(int32_t v)
{
    switch (v)
    {
    case -1: return "unknown";
    case 0:  return "idle";
    case 1:  return "OPEN";
    case 2:  return "CLOSED";
    case 3:  return "brake on";
    default: return "?";
    }
}

/*
 * Trigger one flat-field correction (the shutter closes, the Lepton takes it as reference, the shutter
 * opens again) and follow it: FFC status, shutter position and the 5V5 current (VDDIO = 3V_CAM comes
 * from 5V5 through U2, so the shutter motor current shows up there). Polled every ~20 ms for 3 s.
 */
static void lepton_shutter_test(void)
{
    uart_puts("\r\n--- Lepton shutter / FFC test\r\n");

    uint16_t status = 0;
    if (!i2c_read16(LEPTON_I2C_ADDR, LEPTON_REG_STATUS, &status) || !(status & LEPTON_STATUS_BOOTED))
    {
        uart_puts("[FAIL] Lepton not booted, test skipped\r\n");
        return;
    }

    int32_t uptime = 0, ffc = 0, shutter = 0;
    uint16_t fpa = 0;
    bool ok_up = cci_get32(CCI_SYS_GET_UPTIME, &uptime);
    bool ok_fpa = cci_get16(CCI_SYS_GET_FPA_TEMP, &fpa);
    bool ok_ffc = cci_get32(CCI_SYS_GET_FFC_STATUS, &ffc);
    bool ok_sh = cci_get32(CCI_SYS_GET_SHUTTER_POS, &shutter);

    print_result(ok_up && ok_fpa && ok_ffc && ok_sh, "CCI commands answered");
    uart_puts("       uptime ");
    uart_put_dec((uint32_t)uptime / 1000);
    uart_puts(" s, FPA ");
    print_tenths(((int32_t)fpa - 27315) / 10);
    uart_puts(" C, FFC ");
    uart_puts(ok_ffc ? ffc_status_name(ffc) : "(read failed)");
    uart_puts(", shutter ");
    uart_puts(ok_sh ? shutter_name(shutter) : "(read failed)");
    uart_puts("\r\n");
    if (!(ok_up && ok_fpa && ok_ffc && ok_sh))
    {
        return;
    }

    uint16_t i5_idle = read_ma10(IOUT_5V5_ADC);

    int8_t res = 0;
    bool sent = cci_run(CCI_SYS_RUN_FFC, &res);
    print_result(sent && res == 0, "Run FFC command accepted");
    if (!sent || res != 0)
    {
        uart_puts("       LEP_RESULT = ");
        uart_put_dec_signed(res);
        uart_puts("\r\n");
        return;
    }

    /* Follow it for 3 s. */
    bool seen_closed = false, seen_busy = false, ended_ready = false, lost_i2c = false;
    uint16_t i5_peak = i5_idle;
    int32_t last_ffc = 99, last_sh = 99;
    uint32_t t0 = millis();
    uint32_t t_closed = 0, t_ready = 0;

    while (millis() - t0 < 3000)
    {
        uint16_t i5 = (uint16_t)((uint32_t)adc_mv(IOUT_5V5_ADC) * 10 / IOUT_MV_PER_MA);     /* single fast sample */
        if (i5 > i5_peak) i5_peak = i5;

        int32_t f, sh;
        if (!cci_get32(CCI_SYS_GET_FFC_STATUS, &f) || !cci_get32(CCI_SYS_GET_SHUTTER_POS, &sh))
        {
            lost_i2c = true;
            continue;
        }
        uint32_t t = millis() - t0;
        if (f != last_ffc || sh != last_sh)
        {
            uart_puts("       t=");
            uart_put_dec(t);
            uart_puts(" ms: FFC ");
            uart_puts(ffc_status_name(f));
            uart_puts(", shutter ");
            uart_puts(shutter_name(sh));
            uart_puts("\r\n");
            last_ffc = f;
            last_sh = sh;
        }
        if (f == 1 || f == 2) seen_busy = true;
        if (sh == 2 && !seen_closed) { seen_closed = true; t_closed = t; }
        if (seen_busy && f == 0) { ended_ready = true; t_ready = t; break; }
    }

    uint16_t st_after = 0;
    bool still_booted = i2c_read16(LEPTON_I2C_ADDR, LEPTON_REG_STATUS, &st_after) && (st_after & LEPTON_STATUS_BOOTED);

    print_result(seen_closed, "Shutter reported CLOSED during the FFC");
    if (seen_closed)
    {
        uart_puts("       closed at t=");
        uart_put_dec(t_closed);
        uart_puts(" ms\r\n");
    }
    print_result(ended_ready, "FFC finished (status back to ready)");
    if (ended_ready)
    {
        uart_puts("       after ");
        uart_put_dec(t_ready);
        uart_puts(" ms\r\n");
    }
    print_result(still_booted && !lost_i2c, "Lepton still running afterwards (no reset / no lost I2C)");
    print_ma("       5V5 current: idle ", i5_idle);
    print_ma(", peak seen ", i5_peak);
    uart_puts(" (a working shutter shows a clear peak)\r\n");
}

/* ================================================================== power switching */

static void lepton_power_off(void)
{
    /* Control pins low first, then the rails, IO rail first. */
    GPIO_setOutputLowOnPin(LEPTON_CS_PORT, LEPTON_CS_PIN);
    GPIO_setOutputLowOnPin(LEPTON_RESET_PORT, LEPTON_RESET_PIN);
    GPIO_setAsOutputPin(LEPTON_RESET_PORT, LEPTON_RESET_PIN);
    GPIO_setOutputLowOnPin(LEPTON_PWRDN_PORT, LEPTON_PWRDN_PIN);
    GPIO_setAsOutputPin(LEPTON_PWRDN_PORT, LEPTON_PWRDN_PIN);

    GPIO_setOutputLowOnPin(EN_FLT_3V_PORT, EN_FLT_3V_PIN);
    GPIO_setAsOutputPin(EN_FLT_3V_PORT, EN_FLT_3V_PIN);
    GPIO_setOutputLowOnPin(EN_FLT_2V8_PORT, EN_FLT_2V8_PIN);
    GPIO_setAsOutputPin(EN_FLT_2V8_PORT, EN_FLT_2V8_PIN);
    GPIO_setOutputLowOnPin(EN_FLT_1V2_PORT, EN_FLT_1V2_PIN);
    GPIO_setAsOutputPin(EN_FLT_1V2_PORT, EN_FLT_1V2_PIN);
}

/*
 * Rails on 1V2 (core) -> 2V8 -> 3V (IO), with RESET_L held low until all are up.
 * Check this order against the power-up section of the Lepton datasheet.
 * Leaves RESET_L and PWR_DOWN_L released, so the Lepton starts booting.
 */
static void lepton_power_on(void)
{
    GPIO_setAsPeripheralModuleFunctionInputPin(EN_FLT_1V2_PORT, EN_FLT_1V2_PIN,
                                               GPIO_TERNARY_MODULE_FUNCTION);
    delay_ms(10);
    GPIO_setAsPeripheralModuleFunctionInputPin(EN_FLT_2V8_PORT, EN_FLT_2V8_PIN,
                                               GPIO_TERNARY_MODULE_FUNCTION);
    delay_ms(10);
    GPIO_setAsInputPin(EN_FLT_3V_PORT, EN_FLT_3V_PIN);
    delay_ms(10);

    GPIO_setOutputHighOnPin(LEPTON_CS_PORT, LEPTON_CS_PIN);   /* powered now: deassert /CS */
    GPIO_setAsInputPin(LEPTON_PWRDN_PORT, LEPTON_PWRDN_PIN);  /* released: R26 pulls it high */
    delay_ms(1);                                              /* MASTER_CLK (Y2) is always running */
    GPIO_setAsInputPin(LEPTON_RESET_PORT, LEPTON_RESET_PIN);  /* released: R25 pulls it high */
}

static void optical_power(bool on)
{
    if (on)
    {
        GPIO_setAsInputPin(EN_OPT_5V5_PORT, EN_OPT_5V5_PIN);  /* released: R29 pulls it to 5V5 */
    }
    else
    {
        GPIO_setOutputLowOnPin(EN_OPT_5V5_PORT, EN_OPT_5V5_PIN);
        GPIO_setAsOutputPin(EN_OPT_5V5_PORT, EN_OPT_5V5_PIN);
    }
}

static void heater(bool on)
{
    if (on)
    {
        GPIO_setOutputHighOnPin(HEATER_PORT, HEATER_PIN);
    }
    else
    {
        GPIO_setOutputLowOnPin(HEATER_PORT, HEATER_PIN);
    }
}

/* ================================================================== tests */

static bool test_tick(void)
{
    uint32_t start = millis();
    __delay_cycles(MCLK_HZ);            /* exactly 1 s of CPU cycles */
    uint32_t delta = millis() - start;

    g_bringup.tick_ms_per_s = delta;
    g_bringup.tick_ok = (delta >= 950 && delta <= 1100);

    print_result(g_bringup.tick_ok, "Clock + 1 ms timer interrupt");
    uart_puts("       1 s of CPU cycles = ");
    uart_put_dec(delta);
    uart_puts(" ms of timer ticks (expect ~1000)\r\n");
    return g_bringup.tick_ok;
}

static bool test_power(void)
{
    bool ok = true;

    g_bringup.pg_3v3 = GPIO_getInputPinValue(PG_3V3_PORT, PG_3V3_PIN) == GPIO_INPUT_PIN_HIGH;
    g_bringup.pg_5v5 = GPIO_getInputPinValue(PG_5V5_PORT, PG_5V5_PIN) == GPIO_INPUT_PIN_HIGH;
    print_result(g_bringup.pg_3v3, "DCDC 3V3 power-good (PG_3V3, P4.1)");
    print_result(g_bringup.pg_5v5, "DCDC 5V5 power-good (PG_5V5, P4.0)");
    ok &= g_bringup.pg_3v3 && g_bringup.pg_5v5;

    /* Currents with everything in its power-on state (Lepton and optical camera powered by hardware). */
    g_bringup.i3v3_ma10 = read_ma10(IOUT_3V3_ADC);
    g_bringup.i5v5_ma10 = read_ma10(IOUT_5V5_ADC);

    /* The MCU, Y2 and the TCAN VIO alone draw a few mA from 3V3: a reading near 0 means the sense path is broken. */
#if I3V3_SENSE_FITTED
    bool i3_ok = g_bringup.i3v3_ma10 >= 10 && g_bringup.i3v3_ma10 <= 4000;
#else
    bool i3_ok = true;              /* U12 removed: 3V3 current not measured */
    g_bringup.i3v3_ma10 = 0;
#endif
    bool i5_ok = g_bringup.i5v5_ma10 <= 5000;
    print_result(i3_ok && i5_ok, "Rail currents (MAX4376) plausible");
#if I3V3_SENSE_FITTED
    print_ma("       3V3 = ", g_bringup.i3v3_ma10);
#else
    uart_puts("       3V3 = n/a (U12 removed)");
#endif
    print_ma("   5V5 = ", g_bringup.i5v5_ma10);
    uart_puts("\r\n");
    if (!i3_ok)
    {
        uart_puts(g_bringup.i3v3_ma10 < 10 ? "       3V3 current reads ~0: check U12_DCDC3V3 and its 3V3 supply\r\n"
                                           : "       3V3 current above 400 mA: look for a short or a hot part\r\n");
    }
    if (!i5_ok)
    {
        uart_puts("       5V5 current above 500 mA: look for a short or a hot part\r\n");
    }
    ok &= i3_ok && i5_ok;

    /*
     * Lepton LDO outputs. With the load switches released, each EN_FLT line is pulled up to its
     * LDO output, so the line voltage IS the LDO output. 0 V = LDO dead or switch reporting a fault.
     */
    g_bringup.rail_1v2_mv = adc_mv(EN_FLT_1V2_ADC);
    g_bringup.rail_2v8_mv = adc_mv(EN_FLT_2V8_ADC);
    g_bringup.rail_3v_high = GPIO_getInputPinValue(EN_FLT_3V_PORT, EN_FLT_3V_PIN) == GPIO_INPUT_PIN_HIGH;

    bool r12 = g_bringup.rail_1v2_mv >= 1100 && g_bringup.rail_1v2_mv <= 1300;
    bool r28 = g_bringup.rail_2v8_mv >= 2650 && g_bringup.rail_2v8_mv <= 2950;
    print_result(r12, "1V2 LDO (U4) output, read on EN_FLT_1V2");
    uart_puts("       1V2 line = ");
    uart_put_dec(g_bringup.rail_1v2_mv);
    uart_puts(" mV (expect ~1200)\r\n");

    print_result(r28, "2V8 LDO (U7) output, read on EN_FLT_2V8");
    uart_puts("       2V8 line = ");
    uart_put_dec(g_bringup.rail_2v8_mv);
    uart_puts(" mV (expect ~2800)\r\n");
    if (g_bringup.rail_2v8_mv > 3100)
    {
        uart_puts("       !! Looks like a 3.3 V LDO. The BOM lists U7 as TLV73333 (3.3 V), the schematic\r\n"
                  "       !! as TLV73328. Check U7 before the Lepton stays powered.\r\n");
    }
    if (g_bringup.rail_1v2_mv < 200 || g_bringup.rail_2v8_mv < 200)
    {
        uart_puts("       ~0 V: LDO not running, or the TPS22950 is pulling /FLT low (overcurrent/thermal)\r\n");
    }

    print_result(g_bringup.rail_3v_high, "3V LDO (U2) line high, read on EN_FLT_3V (digital only)");
    if (!g_bringup.rail_3v_high)
    {
        uart_puts("       Low: U2 not running (needs 5V5) or U1 is reporting a fault\r\n");
    }

    ok &= r12 && r28 && g_bringup.rail_3v_high;
    g_bringup.power_ok = ok;
    return ok;
}

static bool test_tcan_raw(void);

/* The TCAN test resets the TCAN4550: pause the CAN console around it and bring CAN back up afterwards. */
static bool test_tcan(void)
{
    bool console = uart_can_mirror(false);
    bool ok = test_tcan_raw();
    if (console && can_init())
    {
        uart_can_mirror(true);
        /* the detailed lines above went out on the UART only: repeat the verdict for the CAN logger */
        print_result(ok, "TCAN4550 SPI + message RAM test (detail on the UART only)");
    }
    return ok;
}

static bool test_tcan_raw(void)
{
    tcan_spi_init();

    /* Reset pulse (RST is active HIGH), then >700 us before the first SPI access. */
    GPIO_setOutputHighOnPin(TCAN_RST_PORT, TCAN_RST_PIN);
    delay_ms(1);
    GPIO_setOutputLowOnPin(TCAN_RST_PORT, TCAN_RST_PIN);
    delay_ms(1);

    uint32_t id0    = AHB_READ_32(REG_SPI_DEVICE_ID0);
    uint32_t id1    = AHB_READ_32(REG_SPI_DEVICE_ID1);
    uint32_t rev    = AHB_READ_32(REG_SPI_REVISION);
    uint32_t status = AHB_READ_32(REG_SPI_STATUS);
    uint32_t modes  = AHB_READ_32(REG_DEV_MODES_AND_PINS);

    g_bringup.tcan_id0    = id0;
    g_bringup.tcan_id1    = id1;
    g_bringup.tcan_status = status;
    g_bringup.tcan_modes  = modes;

    bool id_ok = (id0 == 0x4E414354UL && id1 == 0x30353534UL);

    bool mram_ok = false;
    if (id_ok)
    {
        AHB_WRITE_32(TCAN_MRAM_TEST_ADDR,     0xA55A3CC3UL);
        AHB_WRITE_32(TCAN_MRAM_TEST_ADDR + 4, 0x5AA5C33CUL);
        mram_ok = (AHB_READ_32(TCAN_MRAM_TEST_ADDR)     == 0xA55A3CC3UL) &&
                  (AHB_READ_32(TCAN_MRAM_TEST_ADDR + 4) == 0x5AA5C33CUL);
        AHB_WRITE_32(TCAN_MRAM_TEST_ADDR,     0);
        AHB_WRITE_32(TCAN_MRAM_TEST_ADDR + 4, 0);
    }
    g_bringup.tcan_mram_ok = mram_ok;
    g_bringup.tcan_ok = id_ok && mram_ok;

    print_result(id_ok, "TCAN4550 answers on SPI (device ID)");
    uart_puts("       ID = 0x");
    uart_put_hex32(id0);
    uart_puts(" 0x");
    uart_put_hex32(id1);
    uart_puts("  \"");
    print_ascii32(id0);
    print_ascii32(id1);
    uart_puts("\"  (expect \"TCAN4550\")\r\n");

    if (!id_ok)
    {
        if (id0 == 0 && id1 == 0)
        {
            uart_puts("       All zeros: SDO stuck low. TCAN not powered (VSUP = 5V5, VIO = 3V3),\r\n"
                      "       40 MHz Y1 not running, or SDO -> P2.6 not connected.\r\n");
        }
        else if (id0 == 0xFFFFFFFFUL && id1 == 0xFFFFFFFFUL)
        {
            uart_puts("       All ones: nobody drives SDO. Check /CS (P2.3), SCLK (P2.4), SDI (P2.5),\r\n"
                      "       TCAN supplies and that RST (P2.7) is low.\r\n");
        }
        else
        {
            uart_puts("       Garbled: SPI mode/speed or a bad connection. Try lowering TCAN_SPI_HZ.\r\n");
        }
        return false;
    }

    print_hex32("Revision    ", rev);
    print_hex32("SPI status  ", status);
    print_hex32("Modes & pins", modes);
    uint32_t mode = modes & REG_BITS_DEVICE_MODE_DEVICEMODE_MASK;
    uart_puts("       Mode: ");
    uart_puts(mode == REG_BITS_DEVICE_MODE_DEVICEMODE_STANDBY ? "standby (normal after reset)\r\n" :
              mode == REG_BITS_DEVICE_MODE_DEVICEMODE_NORMAL  ? "normal\r\n" :
              mode == REG_BITS_DEVICE_MODE_DEVICEMODE_SLEEP   ? "sleep\r\n" : "unknown\r\n");

    print_result(mram_ok, "TCAN4550 message RAM write/read-back over SPI");
    return g_bringup.tcan_ok;
}

static bool test_i2c(void)
{
    GPIO_setAsInputPin(FRAM_I2C_PORT, FRAM_SDA_PIN | FRAM_SCL_PIN);
    delay_ms(1);
    bool sda_high = GPIO_getInputPinValue(FRAM_I2C_PORT, FRAM_SDA_PIN) == GPIO_INPUT_PIN_HIGH;
    bool scl_high = GPIO_getInputPinValue(FRAM_I2C_PORT, FRAM_SCL_PIN) == GPIO_INPUT_PIN_HIGH;

    g_bringup.i2c_lines_ok = sda_high && scl_high;
    print_result(g_bringup.i2c_lines_ok, "I2C lines idle high (R28/R33 pull-ups)");
    if (!g_bringup.i2c_lines_ok)
    {
        uart_puts(sda_high ? "" : "       SDA (P1.6) is LOW\r\n");
        uart_puts(scl_high ? "" : "       SCL (P1.7) is LOW\r\n");
        uart_puts("       A short, or the Lepton holding the bus. Scan skipped.\r\n");
        g_bringup.i2c_count = 0;
        return false;
    }

    i2c_init();

    uint8_t count = 0;
    uart_puts("       I2C scan:");
    for (uint8_t addr = 0x08; addr <= 0x77; addr++)
    {
        if (i2c_probe(addr))
        {
            if (count < sizeof(g_bringup.i2c_found))
            {
                g_bringup.i2c_found[count] = addr;
            }
            count++;
            uart_puts(" 0x");
            uart_put_hex8(addr);
        }
    }
    g_bringup.i2c_count = count;
    uart_puts(count ? "  (Lepton = 0x2A)\r\n" : " nothing answered\r\n");

    g_bringup.lepton_at_boot = false;
    for (uint8_t i = 0; i < count && i < sizeof(g_bringup.i2c_found); i++)
    {
        if (g_bringup.i2c_found[i] == LEPTON_I2C_ADDR)
        {
            g_bringup.lepton_at_boot = true;
        }
    }
    print_result(g_bringup.lepton_at_boot, "Lepton answers at 0x2A (as powered by hardware at start-up)");
    if (g_bringup.lepton_at_boot)
    {
        uint16_t st = 0;
        bool rd = i2c_read16(LEPTON_I2C_ADDR, LEPTON_REG_STATUS, &st);
        g_bringup.lepton_status = st;
        g_bringup.lepton_ok = rd && (st & LEPTON_STATUS_BOOTED) && !(st & LEPTON_STATUS_BUSY);
        print_result(g_bringup.lepton_ok, "Lepton booted (CCI status register, expect 0x0006)");
        uart_puts("       status = 0x");
        uart_put_hex8((uint8_t)(st >> 8));
        uart_put_hex8((uint8_t)st);
        uart_puts(rd ? "\r\n" : " (read failed)\r\n");
        return g_bringup.lepton_ok;
    }
    return false;
}

/*
 * Lepton reboot test through RESET_L, with the rails left ON.
 *
 * Why not a power cycle: on MCS_ETH rev 1.3 the Lepton cannot be cleanly unpowered. While its rails are
 * off it is still fed through its I/O pins: UART TX -> R20 (0R) -> MOSI, the I2C pull-ups R28/R33 to 3V3,
 * and MASTER_CLK from Y2 (always on). It then sits half-powered, does not boot properly when the rails come
 * back, and it clamps the UART TX line so serial output is lost while it is off.
 */
static bool test_lepton(void)
{
    if (!g_bringup.lepton_at_boot)
    {
        print_result(false, "Lepton reboot test skipped: no Lepton at 0x2A");
        return false;
    }

    uint16_t i_running = read_ma10(IOUT_3V3_ADC);

    /* Hold RESET_L low for 100 ms (the MCU only ever drives it low), then release it. */
    GPIO_setOutputLowOnPin(LEPTON_RESET_PORT, LEPTON_RESET_PIN);
    GPIO_setAsOutputPin(LEPTON_RESET_PORT, LEPTON_RESET_PIN);
    delay_ms(100);
    uint16_t i_reset = read_ma10(IOUT_3V3_ADC);
    bool gone = !i2c_probe(LEPTON_I2C_ADDR);
    GPIO_setAsInputPin(LEPTON_RESET_PORT, LEPTON_RESET_PIN);  /* released: R25 pulls it high */

    print_result(gone, "Lepton held in reset (no answer at 0x2A while RESET_L is low)");
#if I3V3_SENSE_FITTED
    print_ma("       3V3 running ", i_running);
    print_ma(" -> in reset ", i_reset);
    uart_puts("\r\n");
#else
    (void)i_running;
#endif

    g_bringup.lepton_i3v3_off_ma10 = i_reset;

    /* Follow the boot for up to 10 s. */
    uint32_t start = millis();
    uint32_t last_print = 0;
    uint16_t status = 0;
    uint16_t acks = 0, tries = 0;
    uint16_t boot_ms = 0xFFFF;

    while (millis() - start < 10000)
    {
        uint16_t st;
        tries++;
        if (i2c_read16(LEPTON_I2C_ADDR, LEPTON_REG_STATUS, &st))
        {
            acks++;
            status = st;
            if ((st & LEPTON_STATUS_BOOTED) && !(st & LEPTON_STATUS_BUSY))
            {
                boot_ms = (uint16_t)(millis() - start);
                break;
            }
        }

        uint32_t t = millis() - start;
        if (t - last_print >= 1000)
        {
            last_print = t;
            uart_puts("       t=");
            uart_put_dec(t / 1000);
            uart_puts(" s: I2C answered ");
            uart_put_dec(acks);
            uart_puts("/");
            uart_put_dec(tries);
            uart_puts(", status 0x");
            uart_put_hex8((uint8_t)(status >> 8));
            uart_put_hex8((uint8_t)status);
#if I3V3_SENSE_FITTED
            print_ma(", 3V3 ", read_ma10(IOUT_3V3_ADC));
#endif
            uart_puts("\r\n");
        }
        delay_ms(50);
    }

    g_bringup.lepton_status = status;
    g_bringup.lepton_boot_ms = boot_ms;
    g_bringup.lepton_i3v3_on_ma10 = read_ma10(IOUT_3V3_ADC);
    g_bringup.lepton_i5v5_on_ma10 = read_ma10(IOUT_5V5_ADC);

    bool booted = (boot_ms != 0xFFFF);
    g_bringup.lepton_ok = booted;

    print_result(booted, "Lepton reboots after RESET_L (CCI status register)");
    uart_puts("       status = 0x");
    uart_put_hex8((uint8_t)(status >> 8));
    uart_put_hex8((uint8_t)status);
    uart_puts(", I2C answered ");
    uart_put_dec(acks);
    uart_puts(" of ");
    uart_put_dec(tries);
    uart_puts(" reads");
    if (booted)
    {
        uart_puts(", booted after ");
        uart_put_dec(boot_ms);
        uart_puts(" ms\r\n");
    }
    else
    {
        uart_puts(" in 10 s\r\n");
    }
#if I3V3_SENSE_FITTED
    print_ma("       Lepton running current on 3V3: ", (int32_t)g_bringup.lepton_i3v3_on_ma10 - (int32_t)i_reset);
    uart_puts(" more than in reset\r\n");
#endif
    return booted;
}

static void test_optical(void)
{
    /* The DFM camera is reached over Ethernet, not by the MCU: all we can see is its 5V5 current. */
    optical_power(true);
    delay_ms(200);
    g_bringup.opt_i5v5_on_ma10 = read_ma10(IOUT_5V5_ADC);

    optical_power(false);
    delay_ms(300);
    g_bringup.opt_i5v5_off_ma10 = read_ma10(IOUT_5V5_ADC);

    optical_power(true);        /* back to the power-on state */

    int32_t delta = (int32_t)g_bringup.opt_i5v5_on_ma10 - (int32_t)g_bringup.opt_i5v5_off_ma10;
    print_info("Optical camera 5V5 switch (U9, J3)");
    print_ma("       5V5 on = ", g_bringup.opt_i5v5_on_ma10);
    print_ma(", off = ", g_bringup.opt_i5v5_off_ma10);
    uart_puts(", camera draws ");
    print_tenths(delta);
    uart_puts(" mA\r\n");
    if (delta < 50)
    {
        uart_puts("       (under 5 mA: no camera on J3, or U9 is not switching)\r\n");
    }
}

static bool test_temp(void)
{
    g_bringup.temp_flir_c10 = lm94022_c10(TEMP_ADC_INPUT);
    g_bringup.temp_opt_c10  = lm94022_c10(TEMP_OPT_ADC_INPUT);
    g_bringup.temp_int_c    = temp_read_int_c();

    /* A missing or open LM94022 reads ~+190 C (0 V) or far below zero (3.3 V). */
    bool flir_ok = g_bringup.temp_flir_c10 > -400 && g_bringup.temp_flir_c10 < 850;
    bool opt_ok  = g_bringup.temp_opt_c10  > -400 && g_bringup.temp_opt_c10  < 850;
    bool int_ok  = g_bringup.temp_int_c    > -40  && g_bringup.temp_int_c    < 100;
    g_bringup.temp_ok = flir_ok && opt_ok && int_ok;

    print_result(flir_ok, "LM94022 U13 (Lepton side, A3) plausible");
    uart_puts("       ");
    print_tenths(g_bringup.temp_flir_c10);
    uart_puts(" C\r\n");

    print_result(opt_ok, "LM94022 U15 (heater sheet, A2) plausible");
    uart_puts("       ");
    print_tenths(g_bringup.temp_opt_c10);
    uart_puts(" C\r\n");

    print_result(int_ok, "MCU internal temperature plausible");
    uart_puts("       ");
    uart_put_dec_signed(g_bringup.temp_int_c);
    uart_puts(" C (runs a few degrees above ambient)\r\n");

    return g_bringup.temp_ok;
}

/* Interactive only ('h'). Cameras off, heater on for a few seconds, then everything restored. */
static void heater_test(void)
{
    uart_puts("\r\nHeater test: cameras OFF, heater ON for up to ");
    uart_put_dec(HEATER_TEST_S);
    uart_puts(" s (jumper X2 must be fitted, heater bonded).\r\n"
              "Watch the 28 V supply: it should rise by ~0.36 A (10 W) while the heater is on.\r\n"
              "Results are printed afterwards: serial output is unreliable while the Lepton is unpowered.\r\n");
    delay_ms(100);      /* let the text above leave the UART before the Lepton goes off */

    int16_t t[HEATER_TEST_S + 1];
    uint8_t n = 0;
    bool cut_off = false;

    optical_power(false);
    lepton_power_off();
    delay_ms(300);

    t[0] = lm94022_c10(TEMP_OPT_ADC_INPUT);
    heater(true);
    for (n = 1; n <= HEATER_TEST_S; n++)
    {
        delay_ms(1000);
        t[n] = lm94022_c10(TEMP_OPT_ADC_INPUT);
        if (t[n] - t[0] > HEATER_MAX_RISE_C10 || t[n] > HEATER_MAX_TEMP_C10)
        {
            cut_off = true;
            break;
        }
    }
    heater(false);
    if (n > HEATER_TEST_S)
    {
        n = HEATER_TEST_S;
    }

    /* Cameras back on, then report. */
    lepton_power_on();
    optical_power(true);
    delay_ms(200);

    for (uint8_t i = 0; i <= n; i++)
    {
        uart_puts("  t=");
        uart_put_dec(i);
        uart_puts(" s  U15 = ");
        print_tenths(t[i]);
        uart_puts(" C\r\n");
    }
    if (cut_off)
    {
        uart_puts("!! Heater switched off early by the safety limit (U15 rose >15 C or passed 60 C).\r\n");
    }
    int16_t rise = t[n] - t[0];
    uart_puts("Heater OFF. U15 rose by ");
    print_tenths(rise);
    uart_puts(rise >= 5 ? " C: heater path works.\r\n"
                        : " C: no clear rise. Check X2, Q1, the heater leads, or U15 is far from the heater.\r\n");
    uart_puts("Cameras back ON. Power-cycle the board before imaging again (the Lepton needs a clean boot).\r\n");
}

/*
 * Heater-only test (HEATER_ONLY = 1). Cameras unplugged and kept off, heater on for HEATER_ONLY_S s.
 * The heater runs from 28 V through Q1, so the board's 3V3/5V5 current sense does not see it:
 * the proof is the ~0.36 A jump on the 28 V supply while "HEATER ON" is printed.
 */
static void heater_only_test(void)
{
    optical_power(false);       /* DFM 5V5 off */
    lepton_power_off();         /* Lepton rails off */
    heater(false);

    uart_puts("\r\n========================================\r\n");
    uart_puts(" MCS_ETH rev 1.3 - HEATER ONLY test\r\n");
    uart_puts("========================================\r\n");
    print_reset_cause(g_bringup.reset_cause);
    uart_puts("Cameras: OFF (both camera supplies switched off; keep them unplugged)\r\n");

    bool pg3 = GPIO_getInputPinValue(PG_3V3_PORT, PG_3V3_PIN) == GPIO_INPUT_PIN_HIGH;
    bool pg5 = GPIO_getInputPinValue(PG_5V5_PORT, PG_5V5_PIN) == GPIO_INPUT_PIN_HIGH;
    print_result(pg3 && pg5, "DCDC 3V3 and 5V5 power-good");
    if (!(pg3 && pg5))
    {
        uart_puts("Power not good: heater test NOT run.\r\n");
        return;
    }

    uart_puts("Heater (P4.7 -> Q1, jumper X2 fitted) turns ON for ");
    uart_put_dec(HEATER_ONLY_S);
    uart_puts(" s. Watch the 28 V supply: expect about +0.36 A.\r\n");
    uart_puts("Unbonded heater: keep it pressed flat on metal, liner side down.\r\n");
    for (uint8_t i = HEATER_ONLY_DELAY_S; i > 0; i--)
    {
        uart_puts("  starting in ");
        uart_put_dec(i);
        uart_puts(" s\r\n");
        delay_ms(1000);
    }

    int16_t t0 = lm94022_c10(TEMP_OPT_ADC_INPUT);
    uart_puts(">>> HEATER ON\r\n");
    heater(true);
    uint8_t n;
    for (n = 1; n <= HEATER_ONLY_S; n++)
    {
        delay_ms(1000);
        int16_t t = lm94022_c10(TEMP_OPT_ADC_INPUT);
        uart_puts("  HEATER ON  t=");
        uart_put_dec(n);
        uart_puts(" s  U15 = ");
        print_tenths(t);
        uart_puts(" C\r\n");
        if (t - t0 > HEATER_MAX_RISE_C10 || t > HEATER_MAX_TEMP_C10)
        {
            uart_puts("!! U15 safety limit reached, switching off early\r\n");
            break;
        }
    }
    heater(false);
    uart_puts(">>> HEATER OFF (stays off). The 28 V current should be back to its earlier value.\r\n");
    uart_puts("Cameras stay OFF. Power-cycle the board to run the test again.\r\n");
}

/* ================================================================== shaker test (SHAKER_MODE 1 or 2) */

static void run_tests(void);

/*
 * Assumed during the shaker test: Lepton in its socket, DFM camera connected and powered from J3,
 * no heater (it stays off). Results go to the debug UART (COM3, 9600) and, in CAN mode, one status
 * frame per check to SHAKER_CAN_ID. A counter log is kept in FRAM, so resets and failures that
 * happened while nobody was watching are still visible at the next start. The log is cleared
 * automatically when a new build is flashed.
 */
enum
{
    CHK_PG = 0,         /* DC-DC power-good lines */
    CHK_I3V3,           /* 3V3 current in a sane range */
    CHK_I5V5,           /* 5V5 current in a sane range */
    CHK_LEP_RAILS,      /* Lepton LDOs 1V2 / 2V8 / 3V up */
    CHK_TCAN,           /* TCAN4550 answers on SPI */
    CHK_LEP_I2C,        /* Lepton answers on I2C and reports booted */
    CHK_LEP_IMG,        /* complete Lepton frame over VoSPI */
    CHK_TEMP,           /* LM94022 U13 / U15 plausible */
    CHK_DFM,            /* DFM camera still drawing its current from 5V5 */
    CHK_N
};

static const char *const chk_name[CHK_N] =
{
    "power-good", "3V3 current", "5V5 current", "Lepton LDO rails", "TCAN SPI",
    "Lepton I2C", "Lepton image", "temperatures", "DFM camera power"
};

#define SHAKER_LOG_MAGIC    0x5A4BU
#define SHAKER_HIST         16

typedef struct
{
    uint16_t magic;
    char     build[24];                 /* __DATE__ " " __TIME__ of the firmware that wrote it */
    uint16_t boots;
    uint16_t rst_power_on, rst_pin, rst_watchdog, rst_other;
    uint32_t cycles;                    /* continuous mode: check cycles done */
    uint32_t fails[CHK_N];              /* continuous mode: failed cycles per check */
    uint32_t first_fail[CHK_N];         /* continuous mode: cycle number of the first failure (0 = none) */
    uint16_t runs;                      /* before/after mode: number of full checks */
    uint16_t hist[SHAKER_HIST];         /* before/after mode: failed-check bit mask of the last runs */
} shaker_log_t;

#pragma PERSISTENT(shaker_log)
shaker_log_t shaker_log = {0};

static const char shaker_build[] = __DATE__ " " __TIME__;

static bool shaker_same_build(void)
{
    for (uint8_t i = 0; i < sizeof(shaker_log.build); i++)
    {
        if (shaker_log.build[i] != shaker_build[i])
        {
            return false;
        }
        if (shaker_build[i] == '\0')
        {
            return true;
        }
    }
    return true;
}

/* Prints e.g. "HC07" */
static void hc_put_id(uint16_t n)
{
    uart_puts("HC");
    if (n < 10)
    {
        uart_putc('0');
    }
    uart_put_dec(n);
}

/* Count this boot in the FRAM log (cleared first if this is a new build). */
static void shaker_log_boot(uint16_t reset_cause)
{
    if (shaker_log.magic != SHAKER_LOG_MAGIC || !shaker_same_build())
    {
        uint8_t *p = (uint8_t *)&shaker_log;
        for (uint16_t i = 0; i < sizeof(shaker_log); i++)
        {
            p[i] = 0;
        }
        for (uint8_t i = 0; i < sizeof(shaker_log.build) - 1 && shaker_build[i]; i++)
        {
            shaker_log.build[i] = shaker_build[i];
        }
        shaker_log.magic = SHAKER_LOG_MAGIC;
    }
    shaker_log.boots++;
    if (reset_cause == 0x02)
    {
        shaker_log.rst_power_on++;
    }
    else if (reset_cause == 0x04)
    {
        shaker_log.rst_pin++;
    }
    else if (reset_cause == 0x16)
    {
        shaker_log.rst_watchdog++;
    }
    else
    {
        shaker_log.rst_other++;
    }
}

static void shaker_print_fail_list(uint16_t mask)
{
    bool first = true;
    for (uint8_t c = 0; c < CHK_N; c++)
    {
        if (mask & (1U << c))
        {
            uart_puts(first ? "" : ", ");
            uart_puts(chk_name[c]);
            first = false;
        }
    }
    if (first)
    {
        uart_puts("none");
    }
}

static void shaker_print_log(void)
{
    uart_puts("\r\n--- Shaker log in FRAM (since firmware ");
    uart_puts(shaker_log.build);
    uart_puts(" was flashed)\r\n");
    uart_puts("Starts: ");
    uart_put_dec(shaker_log.boots);
    uart_puts("  (power-on ");
    uart_put_dec(shaker_log.rst_power_on);
    uart_puts(", RST pin/debugger ");
    uart_put_dec(shaker_log.rst_pin);
    uart_puts(", WATCHDOG ");
    uart_put_dec(shaker_log.rst_watchdog);
    uart_puts(", other ");
    uart_put_dec(shaker_log.rst_other);
    uart_puts(")\r\n");
    if (shaker_log.rst_watchdog || shaker_log.rst_other)
    {
        uart_puts("!! Unexpected resets recorded (watchdog/other): the MCU hung or browned out at some point.\r\n");
    }

    if (shaker_log.cycles)
    {
        uart_puts("Continuous checks done: ");
        uart_put_dec(shaker_log.cycles);
        uart_puts("\r\n");
        for (uint8_t c = 0; c < CHK_N; c++)
        {
            uart_puts("  ");
            uart_puts(chk_name[c]);
            uart_puts(": ");
            uart_put_dec(shaker_log.fails[c]);
            uart_puts(" failed");
            if (shaker_log.first_fail[c])
            {
                uart_puts(" (first at check #");
                uart_put_dec(shaker_log.first_fail[c]);
                uart_puts(")");
            }
            uart_puts("\r\n");
        }
    }

    if (shaker_log.runs)
    {
        uart_puts("Health checks since flashing: ");
        uart_put_dec(shaker_log.runs);
        uart_puts(". Last ones (oldest first):\r\n");
        uint16_t n = shaker_log.runs < SHAKER_HIST ? shaker_log.runs : SHAKER_HIST;
        for (uint16_t k = 0; k < n; k++)
        {
            uint16_t run = shaker_log.runs - n + k + 1;
            uint16_t mask = shaker_log.hist[(run - 1) % SHAKER_HIST];
            uart_puts("  ");
            hc_put_id(run);
            uart_puts(mask ? ": FAIL (" : ": PASS");
            if (mask)
            {
                shaker_print_fail_list(mask);
                uart_puts(")");
            }
            uart_puts("\r\n");
        }
    }
    uart_puts("---\r\n");
}

/* One 8-byte CAN status frame (classic CAN). */
static void shaker_can_status(bool can_ok, uint16_t fail_mask, uint32_t n, uint16_t i3, uint16_t i5, int16_t t13)
{
    if (!can_ok)
    {
        return;
    }
    uint8_t d[8];
    d[0] = (uint8_t)fail_mask;                  /* bit = failed check, see chk_name order */
    d[1] = (uint8_t)(fail_mask >> 8);
    d[2] = (uint8_t)(n >> 8);                   /* check number */
    d[3] = (uint8_t)n;
    d[4] = (uint8_t)shaker_log.boots;           /* starts since flashing */
    d[5] = (uint8_t)((i3 / 10) > 255 ? 255 : (i3 / 10));     /* 3V3 current, mA */
    d[6] = (uint8_t)((i5 / 20) > 255 ? 255 : (i5 / 20));     /* 5V5 current, 2 mA steps */
    d[7] = (uint8_t)(int8_t)(t13 / 10);         /* U13 temperature, deg C */
    (void)can_send(SHAKER_CAN_ID, d, 8);        /* full TX FIFO = nobody acknowledging on the bus: ignored */
}

typedef struct
{
    bool     pg3, pg5;
    uint16_t i3, i5;                    /* 0.1 mA */
    uint16_t r12, r28;                  /* mV */
    bool     r3;
    bool     tcan;
    bool     lep_rd;
    uint16_t lep_status;
    int8_t   img;                       /* -1 not tried this cycle, 0 failed, 1 ok */
    int16_t  t13, t15;                  /* 0.1 C */
} shaker_meas_t;

/* DFM camera: 5V5 current must stay above this (set from the camera's draw measured at start). */
static uint16_t shaker_dfm_min_ma10 = 0;

/* One quick pass over everything. Returns the bit mask of failed checks. */
static uint16_t shaker_checks(shaker_meas_t *m, bool capture)
{
    uint16_t fail = 0;

    m->pg3 = GPIO_getInputPinValue(PG_3V3_PORT, PG_3V3_PIN) == GPIO_INPUT_PIN_HIGH;
    m->pg5 = GPIO_getInputPinValue(PG_5V5_PORT, PG_5V5_PIN) == GPIO_INPUT_PIN_HIGH;
    if (!(m->pg3 && m->pg5)) fail |= 1U << CHK_PG;

#if I3V3_SENSE_FITTED
    m->i3 = read_ma10(IOUT_3V3_ADC);
    if (m->i3 < 10 || m->i3 > 4000) fail |= 1U << CHK_I3V3;
#else
    m->i3 = 0;                      /* U12 removed */
#endif
    m->i5 = read_ma10(IOUT_5V5_ADC);
    if (m->i5 > 5000) fail |= 1U << CHK_I5V5;
    if (shaker_dfm_min_ma10 && m->i5 < shaker_dfm_min_ma10) fail |= 1U << CHK_DFM;

    m->r12 = adc_mv(EN_FLT_1V2_ADC);
    m->r28 = adc_mv(EN_FLT_2V8_ADC);
    m->r3  = GPIO_getInputPinValue(EN_FLT_3V_PORT, EN_FLT_3V_PIN) == GPIO_INPUT_PIN_HIGH;
    if (m->r12 < 1100 || m->r12 > 1300 || m->r28 < 2650 || m->r28 > 2950 || !m->r3) fail |= 1U << CHK_LEP_RAILS;

    m->tcan = AHB_READ_32(REG_SPI_DEVICE_ID0) == 0x4E414354UL && AHB_READ_32(REG_SPI_DEVICE_ID1) == 0x30353534UL;
    if (!m->tcan) fail |= 1U << CHK_TCAN;

    m->lep_status = 0;
    m->lep_rd = i2c_read16(LEPTON_I2C_ADDR, LEPTON_REG_STATUS, &m->lep_status);
    if (!m->lep_rd || !(m->lep_status & LEPTON_STATUS_BOOTED) || (m->lep_status & LEPTON_STATUS_BUSY))
    {
        fail |= 1U << CHK_LEP_I2C;
        i2c_init();                 /* recover the bus for the next cycle */
    }

    m->img = -1;
    if (capture)
    {
        vospi_stats_t st = lepton_capture();
        m->img = st.ok ? 1 : 0;
        if (!st.ok) fail |= 1U << CHK_LEP_IMG;
    }

    m->t13 = lm94022_c10(TEMP_ADC_INPUT);
    m->t15 = lm94022_c10(TEMP_OPT_ADC_INPUT);
    if (m->t13 <= -400 || m->t13 >= 850 || m->t15 <= -400 || m->t15 >= 850) fail |= 1U << CHK_TEMP;

    return fail;
}

static void shaker_print_line(uint32_t n, const shaker_meas_t *m, uint16_t fail)
{
    uart_puts("#");
    uart_put_dec(n);
    uart_puts(" t=");
    uart_put_dec(millis() / 1000);
    uart_puts("s PG ");
    uart_puts(m->pg3 && m->pg5 ? "ok" : "LOW");
#if I3V3_SENSE_FITTED
    uart_puts(" 3V3 ");
    print_tenths(m->i3);
#endif
    uart_puts(" 5V5 ");
    print_tenths(m->i5);
    uart_puts(" mA CAN ");
    uart_puts(m->tcan ? "ok" : "FAIL");
    uart_puts(" LEP ");
    uart_put_hex8((uint8_t)(m->lep_status >> 8));
    uart_put_hex8((uint8_t)m->lep_status);
    if (m->img >= 0)
    {
        uart_puts(m->img ? " IMG ok" : " IMG FAIL");
    }
    uart_puts(" T ");
    print_tenths(m->t13);
    uart_puts("/");
    print_tenths(m->t15);
    uart_puts(fail ? " !! FAIL: " : " ok");
    if (fail)
    {
        shaker_print_fail_list(fail);
    }
    uart_puts("\r\n");
}

/* Watchdog: SMCLK (16 MHz) / 2^27 = 8.4 s. Longest check cycle (Lepton capture timeout) is ~5.5 s. */
static void shaker_wdt_kick(void)
{
    WDTCTL = WDTPW | WDTSSEL_0 | WDTIS_1 | WDTCNTCL;
}

static void shaker_header(const char *what)
{
    capdiag_report_interrupted();
    uart_puts("\r\n########################################\r\n");
    uart_puts(" MCS_ETH rev 1.3 - SHAKER TEST: ");
    uart_puts(what);
    uart_puts("\r\n########################################\r\n");
    print_reset_cause(g_bringup.reset_cause);
    shaker_print_log();
}

/* SHAKER_MODE 1: one full check after power-up, result kept in FRAM, then idle. Run it before and after each axis. */
static void shaker_before_after(void)
{
    shaker_header("BEFORE/AFTER CHECK");

    uint16_t hc = shaker_log.runs + 1;          /* this check's unique number */
    uart_puts("\r\n========================================\r\n HEALTH CHECK ");
    hc_put_id(hc);
    uart_puts("\r\n========================================\r\n");
    uart_puts("HCID ");                         /* machine-readable line for shaker_log.py */
    hc_put_id(hc);
    uart_puts("\r\n");

    run_tests();                                /* full bring-up checks, detailed [PASS]/[FAIL] lines */

    uart_puts("\r\n--- Lepton shutter / FFC\r\n");
    lepton_shutter_test();

    bool img_ok;
#if SHAKER_IMAGE
    uart_puts("\r\n--- Lepton image (run lepton_capture.py or shaker_log.py on the PC to save it)\r\n");
    lepton_capture_and_dump();
    img_ok = capdiag.stage == CAPDIAG_DONE_OK;
#else
    uart_puts("\r\n--- Lepton image (statistics only)\r\n");
    vospi_stats_t st = lepton_capture();
    img_ok = st.ok;
    print_result(img_ok, "Lepton complete frame over VoSPI");
#endif

    uint16_t fail = 0;
    if (!(g_bringup.pg_3v3 && g_bringup.pg_5v5)) fail |= 1U << CHK_PG;
#if I3V3_SENSE_FITTED
    if (g_bringup.i3v3_ma10 < 10 || g_bringup.i3v3_ma10 > 4000) fail |= 1U << CHK_I3V3;
#endif
    if (g_bringup.i5v5_ma10 > 5000) fail |= 1U << CHK_I5V5;
    if (g_bringup.rail_1v2_mv < 1100 || g_bringup.rail_1v2_mv > 1300 ||
        g_bringup.rail_2v8_mv < 2650 || g_bringup.rail_2v8_mv > 2950 || !g_bringup.rail_3v_high) fail |= 1U << CHK_LEP_RAILS;
    if (!g_bringup.tcan_ok) fail |= 1U << CHK_TCAN;
    if (!g_bringup.lepton_ok) fail |= 1U << CHK_LEP_I2C;
    if (!img_ok) fail |= 1U << CHK_LEP_IMG;
    if (!g_bringup.temp_ok) fail |= 1U << CHK_TEMP;
#if SHAKER_DFM_FITTED
    if (g_bringup.opt_i5v5_on_ma10 < g_bringup.opt_i5v5_off_ma10 + SHAKER_DFM_MIN_MA10) fail |= 1U << CHK_DFM;
#endif

    bool can_ok = uart_can_mirror_active() || can_init();     /* already up when the CAN console runs */
    shaker_can_status(can_ok, fail, hc, g_bringup.i3v3_ma10, g_bringup.i5v5_ma10, g_bringup.temp_flir_c10);

    shaker_log.hist[(hc - 1) % SHAKER_HIST] = fail;
    shaker_log.runs = hc;

    uart_puts("\r\n========================================\r\n HEALTH CHECK ");
    hc_put_id(hc);
    uart_puts(fail ? "  RESULT: FAIL\r\n" : "  RESULT: PASS\r\n");
    uart_puts("========================================\r\n");
    for (uint8_t c = 0; c < CHK_N; c++)
    {
#if !I3V3_SENSE_FITTED
        if (c == CHK_I3V3)
        {
            uart_puts("[SKIP] 3V3 current (U12 removed)\r\n");
            continue;
        }
#endif
        print_result(!(fail & (1U << c)), chk_name[c]);
    }
#if I3V3_SENSE_FITTED
    print_ma("3V3 ", g_bringup.i3v3_ma10);
#else
    uart_puts("3V3 n/a");
#endif
    print_ma("  5V5 ", g_bringup.i5v5_ma10);
    print_ma("  DFM draw ", (int32_t)g_bringup.opt_i5v5_on_ma10 - (int32_t)g_bringup.opt_i5v5_off_ma10);
    uart_puts("\r\nU13 ");
    print_tenths(g_bringup.temp_flir_c10);
    uart_puts(" C  U15 ");
    print_tenths(g_bringup.temp_opt_c10);
    uart_puts(" C\r\nCAN status frame ");
    uart_puts(can_ok ? "sent" : "not sent (CAN init failed)");
    uart_puts(".\r\nThe PC logger now takes the DFM picture and checks link and ping.\r\n");
    uart_puts("Wait for its TABLE ROW, write ");
    hc_put_id(hc);
    uart_puts(" in your table, then switch the 28 V supply OFF.\r\n");
}

/* SHAKER_MODE 2: start-up check, then quick checks every SHAKER_CYCLE_MS while shaking, with a watchdog. */
static void shaker_continuous(void)
{
    shaker_header("CONTINUOUS (powered while shaking)");
    run_tests();

    bool can_ok = can_init();
    print_result(can_ok, "CAN ready for status frames");

#if SHAKER_DFM_FITTED
    if (g_bringup.opt_i5v5_on_ma10 >= g_bringup.opt_i5v5_off_ma10 + SHAKER_DFM_MIN_MA10)
    {
        /* Fail if the 5V5 current drops below "Lepton etc." + half of the camera's draw. */
        shaker_dfm_min_ma10 = g_bringup.opt_i5v5_off_ma10 +
                              (g_bringup.opt_i5v5_on_ma10 - g_bringup.opt_i5v5_off_ma10) / 2;
    }
    else
    {
        print_result(false, "DFM camera draws no current at start: DFM check disabled");
    }
#endif

    uart_puts("\r\nContinuous checks start now: one line per check, summary every ");
    uart_put_dec(SHAKER_SUMMARY_EVERY);
    uart_puts(" checks.\r\nLepton image every ");
    uart_put_dec(SHAKER_CAPTURE_EVERY);
    uart_puts(" checks. Watchdog on (8 s).\r\n\r\n");

    shaker_wdt_kick();
    uint32_t n = 0;
    while (1)
    {
        n++;
        shaker_meas_t m;
        uint16_t fail = shaker_checks(&m, (n % SHAKER_CAPTURE_EVERY) == 0);
        shaker_wdt_kick();

        shaker_log.cycles++;
        for (uint8_t c = 0; c < CHK_N; c++)
        {
            if (fail & (1U << c))
            {
                shaker_log.fails[c]++;
                if (!shaker_log.first_fail[c])
                {
                    shaker_log.first_fail[c] = shaker_log.cycles;
                }
            }
        }

        shaker_print_line(n, &m, fail);
        shaker_can_status(can_ok, fail, n, m.i3, m.i5, m.t13);

        if ((n % SHAKER_SUMMARY_EVERY) == 0)
        {
            shaker_print_log();
        }
        shaker_wdt_kick();
        delay_ms(SHAKER_CYCLE_MS);
        shaker_wdt_kick();
    }
}

static void shaker_run(void)
{
#if SHAKER_CAN_CONSOLE && SHAKER_MODE == 1
    if (can_init())
    {
        uart_can_mirror(true);
        uart_puts("CAN console on: this output is also sent on CAN, ID 0x151, 1 Mbit/s\r\n");
    }
    else
    {
        uart_puts("CAN console: CAN init failed, UART only\r\n");
    }
#endif
    shaker_log_boot(g_bringup.reset_cause);
#if SHAKER_MODE == 1
    (void)shaker_continuous;
    shaker_before_after();
    while (1)
    {
    }
#else
    (void)shaker_before_after;
    shaker_continuous();
#endif
}

/* ================================================================== new-board test (NEWBOARD_TEST 1) */

/*
 * Step-by-step first test of a freshly assembled board. Before every step the board prints what the step
 * does and what to prepare or measure, then waits:
 *   NEWBOARD_INPUT 0 (debugger): set ONE breakpoint on the marked line in newboard_pause() and press
 *       Continue (F5) in CCS for each step. To repeat or skip, set g_nb_cmd in the Expressions view
 *       before pressing Continue: 0 = run the step, 1 = skip it, 2 = repeat the previous step.
 *   NEWBOARD_INPUT 1 (keys): needs UART RX (R21 fitted, or a board with its own debug RX):
 *       Enter = run the step, s = skip it, r = repeat the previous step.
 *       With R21 fitted the Lepton image step can fail (MSP-FET TX on the MISO line): skip it there.
 *   NEWBOARD_INPUT 2 (auto): no waiting, NEWBOARD_AUTO_MS between steps, heater step skipped.
 * A PASS / FAIL / SKIP / CHECK table is printed at the end. CHECK = judge it yourself from the output.
 */
#define NB_PASS     0
#define NB_FAIL     1
#define NB_SKIP     2
#define NB_CHECK    3

#define NB_CMD_RUN      0
#define NB_CMD_SKIP     1
#define NB_CMD_REPEAT   2
#define NB_CMD_CONFIRM  3       /* heater step only: confirms the test load is fitted */

volatile uint8_t g_nb_cmd = NB_CMD_RUN;     /* debugger mode: set before pressing Continue */
volatile uint8_t g_nb_step = 0;             /* step about to run, for the Expressions view */

typedef struct
{
    const char *title;
    const char *prepare;    /* what to do before pressing Continue */
} nb_step_t;

static const nb_step_t nb_steps[] =
{
    { "MCU, clock and UART",
      "Board powered from 28 V with a current limit (~0.3 A). You are reading this, so UART output works." },
    { "Power rails and current sense",
      "After the readings, MEASURE with the multimeter and compare: 3V3 ~3.4 V, 5V5 ~5.5 V,\r\n"
      "       Lepton LDOs 1V2 / 2V8 / 3V. Note the 28 V supply current." },
    { "Temperature sensors U13, U15, MCU",
      "Nothing to prepare." },
    { "TCAN4550 over SPI",
      "Nothing to prepare." },
    { "CAN bus TX and RX",
      "Connect the CAN adapter (CANFDToolPro, 1 Mbit/s classic) with termination. The board sends 5 frames\r\n"
      "       with ID 0x123, then listens 15 s: send any frame from the PC during that time." },
    { "I2C bus and Lepton boot",
      "Lepton must be in its socket (fit it only with the board OFF). Without Lepton: skip this and the next 2." },
    { "Lepton shutter / FFC",
      "Listen: the shutter should click. Look for 'FFC done' in the output." },
    { "Lepton image",
      "Close the Serial Console and run on the PC:  python shaker_log.py COM3 newboard\r\n"
      "       (or lepton_capture.py). The image takes ~1.5 min at 9600 baud. Reopen the console afterwards." },
    { "DFM camera power (J3) and Ethernet",
      "DFM connected (FFC on J2, power on J3, Ethernet to the PC). After the reading, check on the PC:\r\n"
      "       Get-NetAdapter -> Up, 1 Gbps;  ping the camera (169.254.x.x, MAC 00-07-48);  IC4 viewer frame." },
    { "Heater switch Q1 (with a TEST LOAD)",
      "Put a 100 ohm / 10 W resistor on X2, NOT a heater. Both cameras are switched off, Q1 turns on for 5 s:\r\n"
      "       the 28 V supply must rise by ~0.28 A, then drop back. The Lepton stays off afterwards." },
};
#define NB_N    (sizeof(nb_steps) / sizeof(nb_steps[0]))

static const char *const nb_res_name[] = { "PASS ", "FAIL ", "SKIP ", "CHECK" };

/* Wait for the user before a step. Returns NB_CMD_RUN, NB_CMD_SKIP or NB_CMD_REPEAT. */
static uint8_t newboard_pause(void)
{
#if NEWBOARD_INPUT == 0
    uart_puts("   >> Press Continue (F5) in CCS.  [g_nb_cmd: 0 = run, 1 = skip, 2 = repeat previous]\r\n");
    g_nb_cmd = NB_CMD_RUN;
    __no_operation();       /* <<< SET ONE BREAKPOINT ON THIS LINE (debugger mode) */
    uint8_t cmd = g_nb_cmd;
    return cmd > NB_CMD_CONFIRM ? NB_CMD_RUN : cmd;
#elif NEWBOARD_INPUT == 1
    uart_puts("   >> Enter = run, s = skip, r = repeat previous step\r\n");
    char c;
    while (uart_getc(&c))
    {
        /* drop anything typed earlier */
    }
    while (1)
    {
        if (uart_getc(&c))
        {
            if (c == 's' || c == 'S') return NB_CMD_SKIP;
            if (c == 'r' || c == 'R') return NB_CMD_REPEAT;
            if (c == 'y' || c == 'Y') return NB_CMD_CONFIRM;
            if (c == '\r' || c == '\n' || c == ' ') return NB_CMD_RUN;
        }
    }
#else
    delay_ms(NEWBOARD_AUTO_MS);
    return NB_CMD_RUN;
#endif
}

static uint8_t nb_can_test(void)
{
    if (!can_init())
    {
        return NB_FAIL;
    }
    uint8_t d[8] = { 0xC0, 0xFF, 0xEE, 0x00, 0, 0, 0, 0 };
    uint8_t sent = 0;
    for (uint8_t i = 0; i < 5; i++)
    {
        d[3] = i;
        sent += can_send(0x123, d, 8) ? 1 : 0;
        delay_ms(200);
    }
    uart_puts("       queued ");
    uart_put_dec(sent);
    uart_puts("/5 frames with ID 0x123 (a full queue means nobody acknowledged them on the bus)\r\n");
    uart_puts("       listening 15 s for a frame from the PC...\r\n");

    uint8_t got = 0;
    uint32_t t0 = millis();
    while (millis() - t0 < 15000UL && got < 5)
    {
        uint32_t id;
        uint8_t rx[CAN_MAX_LEN], len;
        if (can_receive(&id, rx, &len))
        {
            got++;
            uart_puts("       RX id=0x");
            uart_put_hex32(id);
            uart_puts(" len=");
            uart_put_dec(len);
            uart_puts(" data=");
            for (uint8_t k = 0; k < len; k++)
            {
                uart_put_hex8(rx[k]);
                uart_putc(' ');
            }
            uart_puts("\r\n");
        }
    }
    print_result(got > 0, "Frame received from the bus");
    uart_puts("       Also check that CANFDToolPro showed the 0x123 frames.\r\n");
    return (got > 0 && sent == 5) ? NB_PASS : NB_FAIL;
}

static uint8_t nb_heater_load_test(void)
{
#if NEWBOARD_INPUT == 2
    uart_puts("       Skipped in auto mode (needs the test load and someone watching the supply).\r\n");
    return NB_SKIP;
#else
    optical_power(false);
    lepton_power_off();
    uart_puts("       Cameras OFF. X2 must carry the 100 ohm TEST LOAD, not a heater.\r\n");
#if NEWBOARD_INPUT == 0
    uart_puts("       To switch Q1 on: set g_nb_cmd = 3, then Continue. Anything else skips this step.\r\n");
#else
    uart_puts("       To switch Q1 on: press y. Anything else skips this step.\r\n");
#endif
    if (newboard_pause() != NB_CMD_CONFIRM)     /* never runs by itself, e.g. without the debugger */
    {
        optical_power(true);
        uart_puts("       Not confirmed: skipped, Q1 stays off.\r\n");
        return NB_SKIP;
    }
    uart_puts("       >>> Q1 ON (5 s) - watch the 28 V supply\r\n");
    heater(true);
    for (uint8_t s = 1; s <= 5; s++)
    {
        delay_ms(1000);
        uart_puts("       on ");
        uart_put_dec(s);
        uart_puts(" s\r\n");
    }
    heater(false);
    uart_puts("       >>> Q1 OFF. Supply back to its earlier current?\r\n");
    optical_power(true);
    uart_puts("       DFM power back on. The Lepton stays off until the next power cycle.\r\n");
    return NB_CHECK;
#endif
}

static uint8_t nb_run_step(uint8_t k)
{
    switch (k)
    {
    case 0:
        print_reset_cause(g_bringup.reset_cause);
        return test_tick() ? NB_PASS : NB_FAIL;
    case 1:
        return test_power() ? NB_PASS : NB_FAIL;
    case 2:
        return test_temp() ? NB_PASS : NB_FAIL;
    case 3:
        return test_tcan() ? NB_PASS : NB_FAIL;
    case 4:
        return nb_can_test();
    case 5:
        return test_i2c() ? NB_PASS : NB_FAIL;
    case 6:
        if (!g_bringup.lepton_ok)
        {
            uart_puts("       Lepton not booted (step 6): skipped.\r\n");
            return NB_SKIP;
        }
        lepton_shutter_test();
        return NB_CHECK;
    case 7:
        if (!g_bringup.lepton_ok)
        {
            uart_puts("       Lepton not booted (step 6): skipped.\r\n");
            return NB_SKIP;
        }
        lepton_capture_and_dump();
        return capdiag.stage == CAPDIAG_DONE_OK ? NB_PASS : NB_FAIL;
    case 8:
        test_optical();
        if ((int32_t)g_bringup.opt_i5v5_on_ma10 - (int32_t)g_bringup.opt_i5v5_off_ma10 < SHAKER_DFM_MIN_MA10)
        {
            return NB_FAIL;
        }
        uart_puts("       Now check the link and ping on the PC (see the step text).\r\n");
        return NB_CHECK;
    default:
        return nb_heater_load_test();
    }
}

static void newboard_run(void)
{
    uint8_t res[NB_N];
    for (uint8_t k = 0; k < NB_N; k++)
    {
        res[k] = NB_SKIP;
    }

    uart_puts("\r\n****************************************\r\n");
    uart_puts(" MCS_ETH - NEW BOARD TEST, step by step\r\n");
    uart_puts("****************************************\r\n");
    uart_puts("Before this: visual check, no shorts on 28V / 5V5 / 3V3 to GND (multimeter, board off).\r\n");
#if NEWBOARD_INPUT == 0
    uart_puts("Input: debugger. Breakpoint on the marked line in newboard_pause(), then Continue for each step.\r\n");
#elif NEWBOARD_INPUT == 1
    uart_puts("Input: keys on the serial console.\r\n");
#else
    uart_puts("Input: none (auto). Heater step is skipped.\r\n");
#endif

    uint8_t k = 0;
    while (k < NB_N)
    {
        g_nb_step = k + 1;
        uart_puts("\r\n=== Step ");
        uart_put_dec(k + 1);
        uart_puts("/");
        uart_put_dec(NB_N);
        uart_puts(": ");
        uart_puts(nb_steps[k].title);
        uart_puts("\r\n       ");
        uart_puts(nb_steps[k].prepare);
        uart_puts("\r\n");

        uint8_t cmd = newboard_pause();
        if (cmd == NB_CMD_REPEAT && k > 0)
        {
            k--;
            continue;
        }
        if (cmd == NB_CMD_SKIP)
        {
            res[k] = NB_SKIP;
            uart_puts("       skipped\r\n");
            k++;
            continue;
        }

        res[k] = nb_run_step(k);
        uart_puts("   -> step ");
        uart_put_dec(k + 1);
        uart_puts(": ");
        uart_puts(nb_res_name[res[k]]);
        uart_puts("\r\n");
        k++;
    }

    uint8_t n_fail = 0, n_check = 0;
    uart_puts("\r\n========================================\r\n");
    uart_puts(" NEW BOARD TEST - SUMMARY\r\n");
    uart_puts("========================================\r\n");
    for (k = 0; k < NB_N; k++)
    {
        uart_puts(nb_res_name[res[k]]);
        uart_puts("  ");
        uart_put_dec(k + 1);
        uart_puts(". ");
        uart_puts(nb_steps[k].title);
        uart_puts("\r\n");
        n_fail += res[k] == NB_FAIL;
        n_check += res[k] == NB_CHECK;
    }
    uart_puts("----------------------------------------\r\n");
    uart_puts(n_fail ? "RESULT: FAILED steps above need a look.\r\n" : "RESULT: no automatic failures.\r\n");
    if (n_check)
    {
        uart_puts("CHECK steps: confirm them from what you saw (shutter click, link/ping, supply current).\r\n");
    }
    uart_puts("Done. Power-cycle to run again.\r\n");
}

/* ================================================================== main sequence */

static void run_tests(void)
{
    g_bringup.run_count++;

    uart_puts("\r\n========================================\r\n");
    uart_puts(" MCS_ETH rev 1.3 bring-up test, run #");
    uart_put_dec(g_bringup.run_count);
    uart_puts("\r\n========================================\r\n");
    print_reset_cause(g_bringup.reset_cause);
    print_result(true, "MCU running, UART output works");

    bool ok = true;
    ok &= test_tick();
    uart_puts("--- power\r\n");
    ok &= test_power();
    uart_puts("--- CAN controller\r\n");
    ok &= test_tcan();
    uart_puts("--- I2C / Lepton\r\n");
    ok &= test_i2c();
    uart_puts("--- optical camera\r\n");
    test_optical();
    uart_puts("--- temperatures\r\n");
    ok &= test_temp();
    g_bringup.all_ok = ok;

    uart_puts("----------------------------------------\r\n");
    uart_puts(ok ? "RESULT: ALL PASSED\r\n" : "RESULT: SOMETHING FAILED (see [FAIL] lines)\r\n");
#if RAILS_CAN_TEST
    uart_puts("Rails + CAN test: live values every second follow.\r\n");
#elif SHAKER_MODE
    uart_puts("Shaker test mode (see the summary below).\r\n");
#elif AUTO_CAPTURE && AUTO_HEATER_TEST
    uart_puts("Heater test mode: the heater test starts in 2 s. (Key input is off: R21 removed.)\r\n");
#elif AUTO_CAPTURE
    uart_puts("Auto-capture: a Lepton frame is captured and sent now, then every few seconds.\r\n"
              "(Key input is off: R21 removed.)\r\n");
#else
    uart_puts("Keys: 'r' run again, 'c' capture a Lepton image, 'l' Lepton reset test, 'h' heater test.\r\n");
#endif
}

#if RAILS_CAN_TEST
static void rails_can_test(void)
{
    run_tests();

    uart_puts("\r\n--- live rails + CAN, every 1 s (heater OFF, nothing else switched)\r\n");
    bool can_ok = can_init();
    print_result(can_ok, "CAN controller started (normal mode, 1 Mbit/s)");
    uart_puts("       Frames go out on ID 0x152. 'CAN ok' = TX FIFO had room. If it turns to\r\n"
              "       'CAN FIFO full' after ~3 frames, nobody acknowledges: adapter, wiring or termination.\r\n");

    uint16_t n = 0;
    while (1)
    {
        bool pg3 = GPIO_getInputPinValue(PG_3V3_PORT, PG_3V3_PIN) == GPIO_INPUT_PIN_HIGH;
        bool pg5 = GPIO_getInputPinValue(PG_5V5_PORT, PG_5V5_PIN) == GPIO_INPUT_PIN_HIGH;
        uint16_t i3 = read_ma10(IOUT_3V3_ADC);
        uint16_t i5 = read_ma10(IOUT_5V5_ADC);

        uint8_t d[8];
        d[0] = (uint8_t)(n >> 8);
        d[1] = (uint8_t)n;
        d[2] = (uint8_t)((pg3 ? 1U : 0U) | (pg5 ? 2U : 0U));
        d[3] = 0;
        d[4] = (uint8_t)(i3 >> 8);
        d[5] = (uint8_t)i3;
        d[6] = (uint8_t)(i5 >> 8);
        d[7] = (uint8_t)i5;
        bool sent = can_ok && can_send(RAILS_CAN_ID, d, sizeof(d));

        uart_puts("#");
        uart_put_dec(n);
        uart_puts(pg3 ? "  PG3V3 ok" : "  PG3V3 LOW");
        uart_puts(pg5 ? "  PG5V5 ok" : "  PG5V5 LOW");
#if I3V3_SENSE_FITTED
        print_ma("  3V3 ", i3);
#else
        uart_puts("  3V3 n/a");
#endif
        print_ma("  5V5 ", i5);
        uart_puts(!can_ok ? "  CAN off\r\n" : (sent ? "  CAN ok\r\n" : "  CAN FIFO full\r\n"));

        n++;
        delay_ms(1000);
    }
}
#endif

void bringup_run(void)
{
    /* Read the reset cause before anything else can change it. */
    g_bringup.reset_cause = SYSRSTIV;

    clock_init();
    gpio_init();            /* heater OFF first, everything else in its hardware default */
    tick_init();
    uart_init();
    temp_init();            /* ADC12_B + internal reference, used by every analog reading */
    __enable_interrupt();

#if NEWBOARD_TEST
    (void)shaker_run;
    (void)heater_only_test;
    (void)heater_test;
    (void)test_lepton;
    (void)run_tests;
    newboard_run();
    while (1)
    {
    }
#elif RAILS_CAN_TEST
    (void)newboard_run;
    (void)shaker_run;
    (void)heater_only_test;
    (void)heater_test;
    (void)test_lepton;
    (void)lepton_shutter_test;
    (void)lepton_capture_and_dump;
    (void)capdiag_report_interrupted;
    rails_can_test();       /* never returns */
    while (1)
    {
    }
#elif SHAKER_MODE
    (void)newboard_run;
    (void)heater_only_test;
    (void)heater_test;
    (void)test_lepton;
    (void)lepton_shutter_test;
    (void)lepton_capture_and_dump;
    shaker_run();           /* never returns */
    while (1)
    {
    }
#elif HEATER_ONLY
    (void)newboard_run;
    (void)shaker_run;
    (void)capdiag_report_interrupted;
    (void)run_tests;
    (void)heater_test;
    (void)test_lepton;
    (void)lepton_shutter_test;
    (void)lepton_capture_and_dump;
    heater_only_test();
    while (1)
    {
    }
#else
    (void)heater_only_test;
    (void)shaker_run;
    (void)newboard_run;
    capdiag_report_interrupted();
    run_tests();
#endif

#if NEWBOARD_TEST || RAILS_CAN_TEST || SHAKER_MODE || HEATER_ONLY
    /* nothing: handled above */
#elif AUTO_CAPTURE && AUTO_HEATER_TEST
    (void)test_lepton;
    (void)lepton_shutter_test;
    (void)lepton_capture_and_dump;
    delay_ms(2000);
    heater_test();
    uart_puts("\r\nHeater test done. Set AUTO_HEATER_TEST to 0 and reflash for imaging.\r\n");
    while (1)
    {
    }
#elif AUTO_CAPTURE
    (void)heater_test;      /* not reachable without key input; kept for when R21 is back */
    (void)test_lepton;
    delay_ms(2000);
    lepton_shutter_test();
    delay_ms(1000);
    while (1)
    {
        lepton_capture_and_dump();
        delay_ms(AUTO_CAPTURE_PAUSE_MS);
    }
#else
    while (1)
    {
        char c;
        if (uart_getc(&c))
        {
            if (c == 'r' || c == 'R')
            {
                run_tests();
            }
            else if (c == 'h' || c == 'H')
            {
                heater_test();
            }
            else if (c == 'c' || c == 'C')
            {
                lepton_capture_and_dump();
            }
            else if (c == 'l' || c == 'L')
            {
                test_lepton();
            }
        }
    }
#endif
}
