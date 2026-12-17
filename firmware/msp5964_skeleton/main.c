/*
 * DPHI MSP430FR5964 DevKit skeleton
 *
 * Blinks LED2, prints uptime and temperatures on the UART every second,
 * sends a CAN frame every second, prints received CAN frames and echoes
 * characters typed on the UART. If the I2C FRAM is fitted, it keeps a boot counter.
 */
#include "board.h"
#include "bringup.h"
#include "can.h"
#include "fram.h"
#include "temp.h"
#include "tick.h"
#include "uart.h"

/*
 * 1 = run the bring-up test (bringup.c) instead of the demo below.
 * Set to 0 to get the original demo back.
 */
#define BRINGUP_TEST        1

#define CAN_TX_ID           0x123       /* 11-bit standard ID */
#define FRAM_BOOT_COUNT     0x0000      /* FRAM address of the uint32 boot counter */

/*
 * Called by the C startup code before global variables are initialized.
 * Stop the watchdog here so it cannot reset the MCU during a long startup.
 */
int _system_pre_init(void)
{
    WDT_A_hold(WDT_A_BASE);
    return 1;   /* 1 = go on and initialize global variables */
}

/* Print tenths of a degree as e.g. "24.7" or "-0.5". */
static void print_c10(int16_t t)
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

static void print_can_frame(uint32_t id, const uint8_t *data, uint8_t len)
{
    uint8_t shown = (len > 8) ? 8 : len;

    uart_puts("RX id=0x");
    uart_put_hex32(id);
    uart_puts(" len=");
    uart_put_dec(len);
    uart_puts(" data=");
    for (uint8_t i = 0; i < shown; i++)
    {
        uart_put_hex8(data[i]);
        uart_putc(' ');
    }
    if (len > shown)
    {
        uart_puts("...");
    }
    uart_puts("\r\n");
}

int main(void)
{
#if BRINGUP_TEST
    bringup_run();      /* never returns */
#endif

    clock_init();
    gpio_init();
    tick_init();
    uart_init();
    __enable_interrupt();

    uart_puts("\r\nDPHI MSP430FR5964 DevKit skeleton\r\n");
#if CAN_FD_ENABLE
    uart_puts("CAN mode: CAN-FD, 1 Mbit/s arbitration, 2 Mbit/s data\r\n");
#else
    uart_puts("CAN mode: classic CAN, 1 Mbit/s\r\n");
#endif

    /* Boot counter in the external FRAM survives power cycles. A new FRAM may start at any value. */
    if (fram_init())
    {
        uint32_t boots;
        fram_read(FRAM_BOOT_COUNT, (uint8_t *)&boots, sizeof(boots));
        boots++;
        fram_write(FRAM_BOOT_COUNT, (const uint8_t *)&boots, sizeof(boots));
        uart_puts("boot #");
        uart_put_dec(boots);
        uart_puts("\r\n");
    }
    else
    {
        uart_puts("FRAM not detected, boot counter skipped\r\n");
    }

    temp_init();

    bool can_ok = can_init();
    uart_puts(can_ok ? "CAN init OK\r\n" : "CAN init FAIL\r\n");

    uint8_t tx_data[CAN_MAX_LEN];
    uint8_t rx_data[CAN_MAX_LEN];
    uint32_t tx_counter = 0;
    uint32_t last_blink = millis();
    uint32_t last_report = millis();

    while (1)
    {
        uint32_t now = millis();

        if (now - last_blink >= 500)
        {
            last_blink += 500;
            GPIO_toggleOutputOnPin(LED2_PORT, LED2_PIN);
        }

        if (now - last_report >= 1000)
        {
            last_report += 1000;

            uart_puts("up ");
            uart_put_dec(now / 1000);
            uart_puts(" s  ext ");
            print_c10(temp_read_ext_c10());
            uart_puts(" C  int ");
            uart_put_dec_signed(temp_read_int_c());
            uart_puts(" C");

            if (can_ok)
            {
                /* Bytes 0-3: counter, most significant byte first. The rest: 4, 5, 6, ... */
                for (uint8_t i = 0; i < CAN_MAX_LEN; i++)
                {
                    tx_data[i] = i;
                }
                tx_data[0] = (uint8_t)(tx_counter >> 24);
                tx_data[1] = (uint8_t)(tx_counter >> 16);
                tx_data[2] = (uint8_t)(tx_counter >> 8);
                tx_data[3] = (uint8_t)tx_counter;

                if (can_send(CAN_TX_ID, tx_data, CAN_MAX_LEN))
                {
                    tx_counter++;
                }
                else
                {
                    /* Frames stay queued until another node acknowledges them. */
                    uart_puts("  (CAN TX FIFO full)");
                }
            }
            uart_puts("\r\n");
        }

        uint32_t rx_id;
        uint8_t rx_len;
        if (can_ok && can_receive(&rx_id, rx_data, &rx_len))
        {
            print_can_frame(rx_id, rx_data, rx_len);
        }

        char c;
        if (uart_getc(&c))
        {
            uart_putc(c);
        }
    }
}
