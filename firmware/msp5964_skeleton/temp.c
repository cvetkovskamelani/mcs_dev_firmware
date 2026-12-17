#include "temp.h"
#include "board.h"

#define ADC_FULL_SCALE  4096L       /* 12-bit */
#define AVCC_MV         3300L

/* LM94022 with gain select GS=10: 2100 mV at 0 C, -10.9 mV per C. */
#define LM94022_MV_AT_0C    2100L

/*
 * Factory calibration in the TLV area: ADC result of the internal sensor at
 * 30 C and 85 C, measured with the 1.2 V reference (device datasheet, TLV table).
 */
#define CAL_ADC_12V_30C     (*(const uint16_t *)0x1A1A)
#define CAL_ADC_12V_85C     (*(const uint16_t *)0x1A1C)

void temp_init(void)
{
    GPIO_setAsPeripheralModuleFunctionInputPin(TEMP_PORT, TEMP_PIN, TEMP_PIN_FUNCTION);

    /* Internal 1.2 V reference, needed by the internal sensor. Left on. */
    while (Ref_A_isRefGenBusy(REF_A_BASE))
    {
    }
    Ref_A_setReferenceVoltage(REF_A_BASE, REF_A_VREF1_2V);
    Ref_A_enableReferenceVoltage(REF_A_BASE);

    ADC12_B_initParam init = {0};
    init.sampleHoldSignalSourceSelect = ADC12_B_SAMPLEHOLDSOURCE_SC;
    init.clockSourceSelect = ADC12_B_CLOCKSOURCE_ADC12OSC;          /* MODOSC, ~4.8 MHz */
    init.clockSourceDivider = ADC12_B_CLOCKDIVIDER_1;
    init.clockSourcePredivider = ADC12_B_CLOCKPREDIVIDER__1;
    init.internalChannelMap = ADC12_B_TEMPSENSEMAP;                 /* A30 = internal sensor */
    ADC12_B_init(ADC12_B_BASE, &init);
    ADC12_B_enable(ADC12_B_BASE);

    /* The internal sensor needs >= 30 us sampling: 192 cycles is >= 35 us at up to 5.4 MHz. */
    ADC12_B_setupSamplingTimer(ADC12_B_BASE, ADC12_B_CYCLEHOLD_192_CYCLES,
                               ADC12_B_CYCLEHOLD_4_CYCLES, ADC12_B_MULTIPLESAMPLESDISABLE);

    while (!Ref_A_isVariableReferenceVoltageOutputReady(REF_A_BASE))
    {
    }
}

/* One polled conversion of input against ref. Both sensors share MEM0. */
static int32_t adc_convert(uint8_t input, uint16_t ref)
{
    /* MCTL0 can only be changed while conversions are disabled (ENC = 0). */
    ADC12_B_disableConversions(ADC12_B_BASE, ADC12_B_COMPLETECONVERSION);

    ADC12_B_configureMemoryParam mem = {0};
    mem.memoryBufferControlIndex = ADC12_B_MEMORY_0;
    mem.inputSourceSelect = input;
    mem.refVoltageSourceSelect = ref;
    mem.endOfSequence = ADC12_B_NOTENDOFSEQUENCE;
    mem.windowComparatorSelect = ADC12_B_WINDOW_COMPARATOR_DISABLE;
    mem.differentialModeSelect = ADC12_B_DIFFERENTIAL_MODE_DISABLE;
    ADC12_B_configureMemory(ADC12_B_BASE, &mem);

    ADC12_B_startConversion(ADC12_B_BASE, ADC12_B_START_AT_ADC12MEM0, ADC12_B_SINGLECHANNEL);

    /* Wait for "MEM0 has a new result"; reading the result clears the flag. */
    while (ADC12_B_getInterruptStatus(ADC12_B_BASE, 0, ADC12_B_IFG0) == 0)
    {
    }
    return (int32_t)ADC12_B_getResults(ADC12_B_BASE, ADC12_B_MEMORY_0);
}

int16_t temp_read_ext_c10(void)
{
    int32_t raw = adc_convert(TEMP_ADC_INPUT, ADC12_B_VREFPOS_AVCC_VREFNEG_VSS);
    int32_t mv = raw * AVCC_MV / ADC_FULL_SCALE;

    /* T[C] = (2100 - mV) / 10.9, so tenths of C = (2100 - mV) * 100 / 109 */
    return (int16_t)((LM94022_MV_AT_0C - mv) * 100L / 109L);
}

int16_t temp_read_int_c(void)
{
    int32_t raw = adc_convert(ADC12_B_INPUT_TCMAP, ADC12_B_VREFPOS_INTBUF_VREFNEG_VSS);
    int32_t t30 = CAL_ADC_12V_30C;
    int32_t t85 = CAL_ADC_12V_85C;

    /* Straight line through the two calibration points. */
    return (int16_t)((raw - t30) * (85 - 30) / (t85 - t30) + 30);
}
