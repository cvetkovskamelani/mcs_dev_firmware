/*
 * board.h (which pulls in the MSP430 device header) must be included BEFORE
 * TCAN4550.h: the device header defines a Timer_A macro called "ID", which
 * TCAN4x5x_Data_Structs.h #undefs so that header.ID below compiles.
 */
#include "board.h"
#include "can.h"
#include "tcan_spi.h"
#include "uart.h"
#include "TCAN4550.h"

#if CAN_FD_ENABLE
#define CAN_ELEMENT_SIZE MRAM_64_Byte_Data
#else
#define CAN_ELEMENT_SIZE MRAM_8_Byte_Data
#endif

/* Smallest DLC code whose payload holds len bytes (DLC 9..15 = 12..64 bytes in CAN-FD). */
static uint8_t len_to_dlc(uint8_t len)
{
    uint8_t dlc = 0;

    while (TCAN4x5x_MCAN_DLCtoBytes(dlc) < len)
    {
        dlc++;
    }
    return dlc;
}

bool can_init(void)
{
    tcan_spi_init();

    /* RST is active HIGH. After the pulse the TCAN4550 needs ~700 us before SPI access. */
    GPIO_setOutputLowOnPin(TCAN_RST_PORT, TCAN_RST_PIN);
    GPIO_setAsOutputPin(TCAN_RST_PORT, TCAN_RST_PIN);
    GPIO_setOutputHighOnPin(TCAN_RST_PORT, TCAN_RST_PIN);
    __delay_cycles(MCLK_HZ / 1000);     /* 1 ms */
    GPIO_setOutputLowOnPin(TCAN_RST_PORT, TCAN_RST_PIN);
    __delay_cycles(MCLK_HZ / 1000);

    /* The ID registers hold the text "TCAN4550", first character in the lowest byte. */
    uint32_t id0 = AHB_READ_32(REG_SPI_DEVICE_ID0);
    uint32_t id1 = AHB_READ_32(REG_SPI_DEVICE_ID1);
    uart_puts("TCAN device ID: ");
    uart_put_hex32(id0);
    uart_putc(' ');
    uart_put_hex32(id1);
    if (id0 != 0x4E414354UL || id1 != 0x30353534UL)
    {
        uart_puts(" (expected 4E414354 30353534, check SPI/power)\r\n");
        return false;
    }
    uart_puts(" = \"TCAN4550\"\r\n");

    TCAN4x5x_Device_ClearSPIERR();

    /* Device-level interrupts (undervoltage, thermal, ...) are not used here. */
    TCAN4x5x_Device_Interrupt_Enable dev_ie = {0};
    TCAN4x5x_Device_ConfigureInterruptEnable(&dev_ie);

    /* Clears PWRON, which is set after every power-up/reset. */
    TCAN4x5x_Device_ClearInterruptsAll();

    TCAN4x5x_MCAN_CCCR_Config cccr = {0};
#if CAN_FD_ENABLE
    cccr.FDOE = 1;      /* CAN-FD frames */
    cccr.BRSE = 1;      /* bit-rate switch for the data phase */
#endif

    /* No ID filters: accept every data frame into RX FIFO0, reject remote frames. */
    TCAN4x5x_MCAN_Global_Filter_Configuration gfc = {0};
    gfc.RRFE = 1;
    gfc.RRFS = 1;
    gfc.ANFE = TCAN4x5x_GFC_ACCEPT_INTO_RXFIFO0;
    gfc.ANFS = TCAN4x5x_GFC_ACCEPT_INTO_RXFIFO0;

    /*
     * Timing fields are "value minus 1". Clock is the 40 MHz TCAN oscillator.
     * Nominal: 40 MHz / 2 = 20 MHz quanta, 1 sync + 14 + 5 = 20 tq -> 1 Mbit/s, sample point 75 %.
     */
    TCAN4x5x_MCAN_Nominal_Timing_Raw nom = {0};
    nom.NominalBitRatePrescaler = 1;
    nom.NominalTimeSeg1andProp = 13;
    nom.NominalTimeSeg2 = 4;
    nom.NominalSyncJumpWidth = 3;

#if CAN_FD_ENABLE
    /* Data phase: 40 MHz / 1 = 40 MHz quanta, 1 sync + 14 + 5 = 20 tq -> 2 Mbit/s, sample point 75 %. */
    TCAN4x5x_MCAN_Data_Timing_Raw data = {0};
    data.DataBitRatePrescaler = 0;
    data.DataTimeSeg1andProp = 13;
    data.DataTimeSeg2 = 4;
    data.DataSyncJumpWidth = 4;
    /*
     * Transmitter delay compensation, in 40 MHz clock periods: put the secondary
     * sample point at the primary one, (1 + 14) tq * 1 = 15. A non-zero offset
     * is what makes the TI driver switch TDC on.
     */
    data.TDCOffset = 15;
    data.TDCFilter = 0;
#endif

    /*
     * Message RAM (2 KB): RX FIFO0 with 8 elements and a 4-element TX FIFO.
     * Each element is 8 header bytes + payload: (8 + 4) * (8 + 64) = 864 bytes in FD mode.
     */
    TCAN4x5x_MRAM_Config mram = {0};
    mram.SIDNumElements = 0;
    mram.XIDNumElements = 0;
    mram.Rx0NumElements = 8;
    mram.Rx0ElementSize = CAN_ELEMENT_SIZE;
    mram.Rx1NumElements = 0;
    mram.RxBufNumElements = 0;
    mram.TxEventFIFONumElements = 0;
    mram.TxBufferNumElements = 4;
    mram.TxBufferElementSize = CAN_ELEMENT_SIZE;
    mram.TxBufferQueueMode = 0;     /* 0 = FIFO: frames go out in the order they were queued */

    /* Configuration registers are writable only while "protected registers" are enabled. */
    bool ok = TCAN4x5x_MCAN_EnableProtectedRegisters();
    ok &= TCAN4x5x_MCAN_ConfigureCCCRRegister(&cccr);
    ok &= TCAN4x5x_MCAN_ConfigureGlobalFilter(&gfc);
    ok &= TCAN4x5x_MCAN_ConfigureNominalTiming_Raw(&nom);
#if CAN_FD_ENABLE
    ok &= TCAN4x5x_MCAN_ConfigureDataTiming_Raw(&data);
#endif
    TCAN4x5x_MRAM_Clear();
    ok &= TCAN4x5x_MRAM_Configure(&mram);
    ok &= TCAN4x5x_MCAN_DisableProtectedRegisters();

    /* nINT (P3.6) goes low when a frame arrives. This demo polls the FIFO and does not use nINT. */
    TCAN4x5x_MCAN_Interrupt_Enable mcan_ie = {0};
    mcan_ie.RF0NE = 1;
    TCAN4x5x_MCAN_ConfigureInterruptEnable(&mcan_ie);

    ok &= TCAN4x5x_Device_SetMode(TCAN4x5x_DEVICE_MODE_NORMAL);
    /* The TCAN4550 watchdog would otherwise expect to be serviced periodically. */
    ok &= TCAN4x5x_WDT_Disable();
    TCAN4x5x_MCAN_ClearInterruptsAll();

    return ok;
}

bool can_send(uint32_t id, const uint8_t *data, uint8_t len)
{
    TCAN4x5x_MCAN_TX_Header header = {0};
    header.ID = id;
    header.DLC = len_to_dlc(len);
#if CAN_FD_ENABLE
    header.FDF = 1;
    header.BRS = 1;
#endif

    /* TXFQS says whether the TX FIFO is full and which element to fill next (put index). */
    uint32_t txfqs = AHB_READ_32(REG_MCAN_TXFQS);
    if (txfqs & REG_BITS_MCAN_TXFQS_TFQF)
    {
        return false;
    }
    uint8_t put = (uint8_t)((txfqs & REG_BITS_MCAN_TXFQS_TFQPI_MASK) >> REG_BITS_MCAN_TXFQS_TFQPI_SHIFT);

    /* The TI function takes a non-const pointer but only reads the payload. */
    TCAN4x5x_MCAN_WriteTXBuffer(put, &header, (uint8_t *)data);
    TCAN4x5x_MCAN_TransmitBufferContents(put);
    return true;
}

bool can_receive(uint32_t *id, uint8_t *data, uint8_t *len)
{
    /* RXF0S bits 6:0 = number of frames waiting in RX FIFO0. */
    if ((AHB_READ_32(REG_MCAN_RXF0S) & 0x7F) == 0)
    {
        return false;
    }

    TCAN4x5x_MCAN_RX_Header header = {0};
    TCAN4x5x_MCAN_ReadNextFIFO(RXFIFO0, &header, data);

    uint8_t n = TCAN4x5x_MCAN_DLCtoBytes(header.DLC);
    if (!header.FDF && n > 8)
    {
        n = 8;      /* classic frames never carry more than 8 bytes, whatever the DLC */
    }

    *id = header.ID;
    *len = n;
    return true;
}
