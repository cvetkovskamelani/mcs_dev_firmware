#include "uart.h"
#include "board.h"
#include "can.h"

static bool    s_can_on = false;
static uint8_t s_can_buf[8];
static uint8_t s_can_n = 0;
static uint8_t s_can_drops = 0;     /* frames dropped in a row because the TX FIFO stayed full */

bool uart_can_mirror(bool on)
{
    bool was = s_can_on;

    if (!on)
    {
        uart_can_flush();
    }
    s_can_on = on;
    s_can_n = 0;
    s_can_drops = 0;
    return was;
}

bool uart_can_mirror_active(void)
{
    return s_can_on;
}

void uart_can_flush(void)
{
    if (!s_can_on || s_can_n == 0)
    {
        return;
    }

    /* Wait up to ~5 ms for room in the TX FIFO. A frame takes ~0.13 ms at 1 Mbit/s, 8 characters ~8 ms at 9600 baud. */
    bool sent = false;
    for (uint8_t tries = 0; tries < 50 && !sent; tries++)
    {
        sent = can_send(UART_CAN_TEXT_ID, s_can_buf, s_can_n);
        if (!sent)
        {
            __delay_cycles(MCLK_HZ / 10000);    /* 0.1 ms */
        }
    }
    s_can_n = 0;

    if (sent)
    {
        s_can_drops = 0;
    }
    else if (++s_can_drops >= 3)
    {
        /* Nobody acknowledges our frames (no CAN adapter or no termination): stop, so the UART is not slowed. */
        s_can_on = false;
        uart_puts("\r\n[CAN console off: nobody acknowledges on the bus]\r\n");
    }
}

void uart_init(void)
{
    GPIO_setAsPeripheralModuleFunctionOutputPin(UART_PORT, UART_TX_PIN, UART_PIN_FUNCTION);
    GPIO_setAsPeripheralModuleFunctionInputPin(UART_PORT, UART_RX_PIN, UART_PIN_FUNCTION);

    /*
     * 9600 baud from SMCLK = 16 MHz (FR5xx user's guide baud rate table: UCOS16 = 1,
     * UCBRx = 104, UCBRFx = 2, UCBRSx = 0xD6). The MSP-FET application UART dropped
     * characters at 115200; 9600 is reliable. For 115200 use 8 / 10 / 0xF7.
     */
    EUSCI_A_UART_initParam param = {0};
    param.selectClockSource = EUSCI_A_UART_CLOCKSOURCE_SMCLK;
    param.clockPrescalar = 104;
    param.firstModReg = 2;
    param.secondModReg = 0xD6;
    param.overSampling = EUSCI_A_UART_OVERSAMPLING_BAUDRATE_GENERATION;
    param.parity = EUSCI_A_UART_NO_PARITY;
    param.msborLsbFirst = EUSCI_A_UART_LSB_FIRST;
    param.numberofStopBits = EUSCI_A_UART_ONE_STOP_BIT;
    param.uartMode = EUSCI_A_UART_MODE;

    EUSCI_A_UART_init(UART_BASE, &param);
    EUSCI_A_UART_enable(UART_BASE);
}

void uart_putc(char c)
{
    /* Waits until the transmit buffer is free, then writes the byte. */
    EUSCI_A_UART_transmitData(UART_BASE, (uint8_t)c);

    if (s_can_on)
    {
        s_can_buf[s_can_n++] = (uint8_t)c;
        if (s_can_n == sizeof(s_can_buf) || c == '\n')
        {
            uart_can_flush();
        }
    }
}

void uart_puts(const char *s)
{
    while (*s != '\0')
    {
        uart_putc(*s++);
    }
}

void uart_put_hex8(uint8_t v)
{
    const char digits[] = "0123456789ABCDEF";

    uart_putc(digits[v >> 4]);
    uart_putc(digits[v & 0x0F]);
}

void uart_put_hex32(uint32_t v)
{
    uart_put_hex8((uint8_t)(v >> 24));
    uart_put_hex8((uint8_t)(v >> 16));
    uart_put_hex8((uint8_t)(v >> 8));
    uart_put_hex8((uint8_t)v);
}

void uart_put_dec(uint32_t v)
{
    char buf[10];   /* 4294967295 has 10 digits */
    uint8_t n = 0;

    do
    {
        buf[n++] = (char)('0' + (v % 10));
        v /= 10;
    } while (v != 0);

    while (n > 0)
    {
        uart_putc(buf[--n]);
    }
}

void uart_put_dec_signed(int32_t v)
{
    if (v < 0)
    {
        uart_putc('-');
        uart_put_dec((uint32_t)0 - (uint32_t)v);
    }
    else
    {
        uart_put_dec((uint32_t)v);
    }
}

bool uart_getc(char *c)
{
    if (EUSCI_A_UART_getInterruptStatus(UART_BASE, EUSCI_A_UART_RECEIVE_INTERRUPT_FLAG) == 0)
    {
        return false;
    }

    /* Reading RXBUF clears the receive flag. */
    *c = (char)EUSCI_A_UART_receiveData(UART_BASE);
    return true;
}
