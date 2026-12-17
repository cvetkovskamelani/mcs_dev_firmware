#include "fram.h"
#include "board.h"

/*
 * Address the FRAM without sending any data and check that it answers (ACK).
 * The loops are bounded so a missing chip, or a bus with no pull-ups, cannot hang the demo.
 */
static bool fram_probe(void)
{
    uint16_t guard;

    EUSCI_B_I2C_clearInterrupt(FRAM_I2C_BASE, EUSCI_B_I2C_NAK_INTERRUPT);
    EUSCI_B_I2C_setMode(FRAM_I2C_BASE, EUSCI_B_I2C_TRANSMIT_MODE);
    EUSCI_B_I2C_masterSendStart(FRAM_I2C_BASE);

    /* TXIFG0 means START went out. Requesting STOP before writing a data byte sends only the address. */
    for (guard = 10000; guard && !EUSCI_B_I2C_getInterruptStatus(FRAM_I2C_BASE, EUSCI_B_I2C_TRANSMIT_INTERRUPT0); guard--)
    {
    }
    HWREG16(FRAM_I2C_BASE + OFS_UCBxCTLW0) |= UCTXSTP;
    for (; guard && EUSCI_B_I2C_masterIsStopSent(FRAM_I2C_BASE); guard--)
    {
    }

    bool acked = guard && !EUSCI_B_I2C_getInterruptStatus(FRAM_I2C_BASE, EUSCI_B_I2C_NAK_INTERRUPT);

    /* A leftover TXIFG0 would make the next transfer write its first byte too early. */
    EUSCI_B_I2C_clearInterrupt(FRAM_I2C_BASE, EUSCI_B_I2C_TRANSMIT_INTERRUPT0 | EUSCI_B_I2C_NAK_INTERRUPT);
    return acked;
}

bool fram_init(void)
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
    EUSCI_B_I2C_setSlaveAddress(FRAM_I2C_BASE, FRAM_I2C_ADDR);
    EUSCI_B_I2C_enable(FRAM_I2C_BASE);

    if (!fram_probe())
    {
        EUSCI_B_I2C_disable(FRAM_I2C_BASE);
        return false;
    }
    return true;
}

/* START + device address (write) + 2-byte memory address, big endian. */
static void send_mem_addr(uint16_t addr)
{
    EUSCI_B_I2C_masterSendMultiByteStart(FRAM_I2C_BASE, (uint8_t)(addr >> 8));
    EUSCI_B_I2C_masterSendMultiByteNext(FRAM_I2C_BASE, (uint8_t)addr);
}

void fram_write(uint16_t addr, const uint8_t *buf, uint16_t len)
{
    send_mem_addr(addr);
    for (uint16_t i = 0; i < len; i++)
    {
        EUSCI_B_I2C_masterSendMultiByteNext(FRAM_I2C_BASE, buf[i]);
    }

    /* Waits for the last byte to leave the buffer, then requests STOP. */
    EUSCI_B_I2C_masterSendMultiByteStop(FRAM_I2C_BASE);
    while (EUSCI_B_I2C_masterIsStopSent(FRAM_I2C_BASE))
    {
    }
}

void fram_read(uint16_t addr, uint8_t *buf, uint16_t len)
{
    send_mem_addr(addr);

    /* Wait until the address low byte is shifting out, then send a repeated START for reading. */
    while (EUSCI_B_I2C_getInterruptStatus(FRAM_I2C_BASE, EUSCI_B_I2C_TRANSMIT_INTERRUPT0) == 0)
    {
    }
    EUSCI_B_I2C_masterReceiveStart(FRAM_I2C_BASE);

    /*
     * The STOP request must be set while the LAST byte is being received,
     * otherwise the master acknowledges it and clocks one byte too many.
     */
    if (len == 1)
    {
        while (EUSCI_B_I2C_masterIsStartSent(FRAM_I2C_BASE))
        {
        }
        EUSCI_B_I2C_masterReceiveMultiByteStop(FRAM_I2C_BASE);
    }

    for (uint16_t i = 0; i < len; i++)
    {
        while (EUSCI_B_I2C_getInterruptStatus(FRAM_I2C_BASE, EUSCI_B_I2C_RECEIVE_INTERRUPT0) == 0)
        {
        }
        if (i + 2 == len)
        {
            /* Byte len-2 is ready and the last byte is now arriving. */
            EUSCI_B_I2C_masterReceiveMultiByteStop(FRAM_I2C_BASE);
        }
        buf[i] = EUSCI_B_I2C_masterReceiveMultiByteNext(FRAM_I2C_BASE);
    }

    while (EUSCI_B_I2C_masterIsStopSent(FRAM_I2C_BASE))
    {
    }
}
