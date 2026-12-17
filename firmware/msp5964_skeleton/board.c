#include "board.h"

void clock_init(void)
{
    /* FRAM needs one wait state above 8 MHz: set it before raising the clock. */
    FRCTL0 = FRCTLPW | NWAITS_1;

    /*
     * Erratum CS12: switching the DCO to 16 MHz can overshoot. Run MCLK/SMCLK
     * at DCO/4 while the DCO settles, then restore the dividers.
     */
    uint16_t saved_csctl3;
    CSCTL0_H = CSKEY_H;                                     /* unlock CS registers */
    saved_csctl3 = CSCTL3;
    CSCTL3 = (CSCTL3 & ~(DIVS | DIVM)) | DIVS__4 | DIVM__4;
    CSCTL1 = DCOFSEL_4 | DCORSEL;                           /* DCO = 16 MHz */
    __delay_cycles(60);                                     /* ~10 us at 4 MHz + margin */
    CSCTL3 = saved_csctl3;
    CSCTL0_H = 0;                                           /* lock CS registers */

    CS_initClockSignal(CS_ACLK, CS_LFMODOSC_SELECT, CS_CLOCK_DIVIDER_1);
    CS_initClockSignal(CS_SMCLK, CS_DCOCLK_SELECT, CS_CLOCK_DIVIDER_1);
    CS_initClockSignal(CS_MCLK, CS_DCOCLK_SELECT, CS_CLOCK_DIVIDER_1);
}

/*
 * Safe power-on state for the MCS board. Everything that the hardware turns on by itself
 * (camera rails, optical camera 5V5, Lepton out of reset) is left as the hardware sets it:
 * those lines are only released (input), never driven high.
 */
void gpio_init(void)
{
    /* 1. Heater OFF first. */
    GPIO_setOutputLowOnPin(HEATER_PORT, HEATER_PIN);
    GPIO_setAsOutputPin(HEATER_PORT, HEATER_PIN);

    /* 2. Released lines (hardware pull-ups decide): camera rail switches, Lepton control. */
    GPIO_setAsInputPin(EN_FLT_3V_PORT, EN_FLT_3V_PIN);
    GPIO_setAsPeripheralModuleFunctionInputPin(EN_FLT_2V8_PORT, EN_FLT_2V8_PIN,
                                               GPIO_TERNARY_MODULE_FUNCTION);   /* analog: line sits at 2.8 V */
    GPIO_setAsPeripheralModuleFunctionInputPin(EN_FLT_1V2_PORT, EN_FLT_1V2_PIN,
                                               GPIO_TERNARY_MODULE_FUNCTION);   /* analog: line sits at 1.2 V */
    GPIO_setAsInputPin(EN_OPT_5V5_PORT, EN_OPT_5V5_PIN);
    GPIO_setAsInputPin(LEPTON_PWRDN_PORT, LEPTON_PWRDN_PIN);
    GPIO_setAsInputPin(LEPTON_RESET_PORT, LEPTON_RESET_PIN);

    /* 3. Power-good inputs (open drain, no external pull-up). */
    GPIO_setAsInputPinWithPullUpResistor(PG_3V3_PORT, PG_3V3_PIN);
    GPIO_setAsInputPinWithPullUpResistor(PG_5V5_PORT, PG_5V5_PIN);

    /* 4. Analog inputs: current sense and the two LM94022. */
    GPIO_setAsPeripheralModuleFunctionInputPin(IOUT_3V3_PORT, IOUT_3V3_PIN | IOUT_5V5_PIN,
                                               GPIO_TERNARY_MODULE_FUNCTION);
    GPIO_setAsPeripheralModuleFunctionInputPin(TEMP_PORT, TEMP_PIN | TEMP_OPT_PIN,
                                               GPIO_TERNARY_MODULE_FUNCTION);

    /* 5. Lepton SPI: /CS high (deasserted) so the Lepton never drives MISO = UART RX. */
    GPIO_setOutputHighOnPin(LEPTON_CS_PORT, LEPTON_CS_PIN);
    GPIO_setAsOutputPin(LEPTON_CS_PORT, LEPTON_CS_PIN);
    GPIO_setOutputLowOnPin(LEPTON_CLK_PORT, LEPTON_CLK_PIN);
    GPIO_setAsOutputPin(LEPTON_CLK_PORT, LEPTON_CLK_PIN);
    GPIO_setAsInputPinWithPullDownResistor(LEPTON_VSYNC_PORT, LEPTON_VSYNC_PIN);

    /* 6. TCAN4550: /CS high, RST low (running), nINT input with pull-up. */
    GPIO_setOutputHighOnPin(TCAN_CS_PORT, TCAN_CS_PIN);
    GPIO_setAsOutputPin(TCAN_CS_PORT, TCAN_CS_PIN);
    GPIO_setOutputLowOnPin(TCAN_RST_PORT, TCAN_RST_PIN);
    GPIO_setAsOutputPin(TCAN_RST_PORT, TCAN_RST_PIN);
    GPIO_setAsInputPinWithPullUpResistor(TCAN_NINT_PORT, TCAN_NINT_PIN);

    /* 7. Unconnected pins: pull-down so they do not float. */
    GPIO_setAsInputPinWithPullDownResistor(GPIO_PORT_P2, GPIO_PIN2);
    GPIO_setAsInputPinWithPullDownResistor(GPIO_PORT_P3, GPIO_PIN4 | GPIO_PIN5 | GPIO_PIN6 | GPIO_PIN7);
    GPIO_setAsInputPinWithPullDownResistor(GPIO_PORT_P4, GPIO_PIN6);
    GPIO_setAsInputPinWithPullDownResistor(GPIO_PORT_PJ, GPIO_PIN0 | GPIO_PIN1 | GPIO_PIN2 | GPIO_PIN3);

    /* Release the pins from the power-on high-impedance lock so the settings take effect. */
    PMM_unlockLPM5();
}
