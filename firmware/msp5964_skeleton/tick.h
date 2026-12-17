#ifndef TICK_H
#define TICK_H

#include <stdint.h>

/* 1 ms system tick on Timer_A0. Needs interrupts enabled. */
void tick_init(void);

/* Milliseconds since tick_init(). Wraps after ~49 days. */
uint32_t millis(void);

#endif
