// timers.cpp - Timers 1 and 3 (fclk = 16 MHz)

#include <Arduino.h>
#include "timers.h"

// TIMER 1: mode 15 (fast PWM, TOP = OCR1A), N = 1024, overflow interrupt.
//   T = N * (1 + OCR1A) / fclk  ->  0.5 s = 1024 * (1 + OCR1A) / 16 MHz
//   1 + OCR1A = 7812.5  ->  OCR1A = 7812 (T = 0.500032 s; 7811 would give 0.499968 s)
//   WGM13:0 = 1111 -> WGM11 and WGM10 in TCCR1A, WGM13 and WGM12 in TCCR1B
//   CS12:0  = 101  -> N = 1024. Outputs OC1A/B/C disconnected (COM = 00).
void timer1_init() {
  TCCR1A = 0; TCCR1B = 0; TCCR1C = 0;
  TCNT1  = 0;
  OCR1A  = 7812;
  TCCR1A = (1 << WGM11) | (1 << WGM10);  // B00000011
  TCCR1B = (1 << WGM13) | (1 << WGM12) | (1 << CS12) | (1 << CS10);  // B00011101
  TIFR1  = (1 << TOV1);                  // clear an old flag
  TIMSK1 = (1 << TOIE1);                 // overflow interrupt
}

// TIMER 3: mode 4 (CTC, TOP = OCR3A), N = 8, COMPC interrupt every 5 ms.
//   T = N * (1 + OCR3A) / fclk  ->  5 ms = 8 * (1 + OCR3A) / 16 MHz  ->  OCR3A = 9999
//   OCR3C = 0 (<= TOP): one match per period -> ISR(TIMER3_COMPC_vect)
//   WGM33:0 = 0100 -> WGM32 in TCCR3B. CS32:0 = 010 -> N = 8.
//   COM3C = 01: OC3C (pin 3) toggles (100 Hz signal to check it with the oscilloscope)
void timer3_init() {
  TCCR3A = 0; TCCR3B = 0; TCCR3C = 0;
  TCNT3  = 0;
  OCR3A  = 9999;
  OCR3C  = 0;
  pinMode(3, OUTPUT);                   // OC3C = pin 3
  TCCR3A = (1 << COM3C0);               // B00000100
  TCCR3B = (1 << WGM32) | (1 << CS31);  // B00001010
  TIFR3  = (1 << OCF3C);
  TIMSK3 = (1 << OCIE3C);
}
