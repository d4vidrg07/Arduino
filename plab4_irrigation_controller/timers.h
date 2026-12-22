// timers.h - Set-up of timers 1 and 3

#ifndef TIMERS_H
#define TIMERS_H

void timer1_init();  // TIMER1_OVF interrupt every 0.5 s (LCD refresh)
void timer3_init();  // TIMER3_COMPC interrupt every 5 ms (display and keypad)

#endif
