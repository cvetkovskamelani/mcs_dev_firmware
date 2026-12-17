#include "tcan_spi.h"
#include "board.h"

/*
 * Every TCAN4550 SPI transaction:
 *   CS low, 4 header bytes (opcode, address high, address low, word count),
 *   then <word count> 32-bit words sent MSB first, CS high.
 * The TI driver builds bursts from the *_START / *_WRITE or *_READ / *_END calls below.
 */

void tcan_spi_init(void)
{
    GPIO_setOutputHighOnPin(TCAN_CS_PORT, TCAN_CS_PIN);
    GPIO_setAsOutputPin(TCAN_CS_PORT, TCAN_CS_PIN);

    GPIO_setAsPeripheralModuleFunctionOutputPin(TCAN_SPI_PORT, TCAN_SIMO_PIN | TCAN_CLK_PIN,
                                                TCAN_SPI_FUNCTION);
    GPIO_setAsPeripheralModuleFunctionInputPin(TCAN_SPI_PORT, TCAN_SOMI_PIN, TCAN_SPI_FUNCTION);

    /* MCS board: eUSCI_A1. SPI mode 0 (clock idles low, data captured on the first edge). */
    EUSCI_A_SPI_initMasterParam param = {0};
    param.selectClockSource = EUSCI_A_SPI_CLOCKSOURCE_SMCLK;
    param.clockSourceFrequency = SMCLK_HZ;
    param.desiredSpiClock = TCAN_SPI_HZ;
    param.msbFirst = EUSCI_A_SPI_MSB_FIRST;
    param.clockPhase = EUSCI_A_SPI_PHASE_DATA_CAPTURED_ONFIRST_CHANGED_ON_NEXT;
    param.clockPolarity = EUSCI_A_SPI_CLOCKPOLARITY_INACTIVITY_LOW;
    param.spiMode = EUSCI_A_SPI_3PIN;

    EUSCI_A_SPI_initMaster(TCAN_SPI_BASE, &param);
    EUSCI_A_SPI_enable(TCAN_SPI_BASE);
}

/* Send one byte and return the byte clocked in at the same time. */
static uint8_t spi_transfer(uint8_t out)
{
    EUSCI_A_SPI_transmitData(TCAN_SPI_BASE, out);
    /* RXIFG is set when the byte has been clocked in; reading RXBUF clears it. */
    while (!EUSCI_A_SPI_getInterruptStatus(TCAN_SPI_BASE, EUSCI_A_SPI_RECEIVE_INTERRUPT))
    {
    }
    return EUSCI_A_SPI_receiveData(TCAN_SPI_BASE);
}

static void send_header(uint8_t opcode, uint16_t address, uint8_t words)
{
    GPIO_setOutputLowOnPin(TCAN_CS_PORT, TCAN_CS_PIN);
    spi_transfer(opcode);
    spi_transfer((uint8_t)(address >> 8));
    spi_transfer((uint8_t)address);
    spi_transfer(words);
}

void AHB_WRITE_BURST_START(uint16_t address, uint8_t words)
{
    send_header(AHB_WRITE_OPCODE, address, words);
}

void AHB_WRITE_BURST_WRITE(uint32_t data)
{
    spi_transfer((uint8_t)(data >> 24));
    spi_transfer((uint8_t)(data >> 16));
    spi_transfer((uint8_t)(data >> 8));
    spi_transfer((uint8_t)data);
}

void AHB_WRITE_BURST_END(void)
{
    GPIO_setOutputHighOnPin(TCAN_CS_PORT, TCAN_CS_PIN);
}

void AHB_READ_BURST_START(uint16_t address, uint8_t words)
{
    send_header(AHB_READ_OPCODE, address, words);
}

uint32_t AHB_READ_BURST_READ(void)
{
    uint32_t data = 0;

    for (uint8_t i = 0; i < 4; i++)
    {
        data = (data << 8) | spi_transfer(0x00);
    }
    return data;
}

void AHB_READ_BURST_END(void)
{
    GPIO_setOutputHighOnPin(TCAN_CS_PORT, TCAN_CS_PIN);
}

void AHB_WRITE_32(uint16_t address, uint32_t data)
{
    AHB_WRITE_BURST_START(address, 1);
    AHB_WRITE_BURST_WRITE(data);
    AHB_WRITE_BURST_END();
}

uint32_t AHB_READ_32(uint16_t address)
{
    AHB_READ_BURST_START(address, 1);
    uint32_t data = AHB_READ_BURST_READ();
    AHB_READ_BURST_END();
    return data;
}
