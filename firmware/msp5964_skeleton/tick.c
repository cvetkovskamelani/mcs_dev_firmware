#include "tick.h"
#include "board.h"

static volatile uint32_t ms_count;

void tick_init(void)
{
    /* SMCLK 16 MHz / 8 = 2 MHz; counting 0..1999 takes 1 ms. */
    Timer_A_initUpModeParam param = {0};
    param.clockSource = TIMER_A_CLOCKSOURCE_SMCLK;
    param.clockSourceDivider = TIMER_A_CLOCKSOURCE_DIVIDER_8;
    param.timerPeriod = (uint16_t)(SMCLK_HZ / 8 / 1000 - 1);
    param.timerInterruptEnable_TAIE = TIMER_A_TAIE_INTERRUPT_DISABLE;
    param.captureCompareInterruptEnable_CCR0_CCIE = TIMER_A_CCIE_CCR0_INTERRUPT_ENABLE;
    param.timerClear = TIMER_A_DO_CLEAR;
    param.startTimer = true;

    Timer_A_initUpMode(TA0_BASE, &param);
}

uint32_t millis(void)
{
    /* A 32-bit read takes two instructions on MSP430: block the tick ISR in between. */
    uint16_t state = __get_interrupt_state();
    __disable_interrupt();
    uint32_t now = ms_count;
    __set_interrupt_state(state);
    return now;
}

/* CCR0 has its own vector; its flag is cleared automatically when this runs. */
#pragma vector = TIMER0_A0_VECTOR
__interrupt void timer0_a0_isr(void)
{
    ms_count++;
}
