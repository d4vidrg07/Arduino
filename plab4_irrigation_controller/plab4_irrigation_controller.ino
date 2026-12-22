// Lab 4: irrigation controller
//
// Weekly irrigation controller based on the ATmega2560 and the DS3232 clock.
//  - 7 days (D1 = Monday ... D7 = Sunday), 2 water lines (L0 and L1),
//    1 watering session per day and line.
//  - 4 modes with the rotary switch (PB3..PB0, PCINT0 interrupt):
//      0 MAN  : L/R choose the line (blinking cursor), ON/OFF open/close it.
//               All the valves are closed on the way out.
//      1 PROG : menu on the serial terminal (time, date and water lines).
//      2 VIEW : L/R go through the days D1..D7 to see their program.
//      3 AUTO : opens/closes the valves following the program of the day.
//  - Milford 4x20 LCD on Serial3, refreshed by Timer 1 every 0.5 s
//    (except in MAN, where loop() handles it).
//  - Buttons and valves on the PCA9555 expander (I2C). Its INT' goes to INT1 (pin 20).
//  - 7-segment display (time hh.mm) and 4x3 keypad with Timer 3 every 5 ms.
//  - Extra: the program is saved in the 24LC64 EEPROM and loaded at start.
//
// Created:   13 December 2026
// Author:    David Ramos García

#include "i2c.h"
#include "i2c_functions.h"
#include "timers.h"
#include "rtc_ds3232.h"
#include "pca9555.h"
#include "eeprom_24lc64.h"
#include "lcd.h"
#include "irrigation_data.h"  // time_of_day, watering_time and water_line


// ===========================================================================
// PART 1: MACROS, VARIABLES AND DATA STRUCTURES
// ===========================================================================

// ---- Push buttons and speaker (PORTC) ----
// PORTC: PC[7:0] --> PINS 30-31-32-33-34-35-36-37
#define PRIGHT   30  // PC[7] right button
#define PDOWN    31  // PC[6] down button
#define PLEFT    32  // PC[5] left button
#define PENTER   33  // PC[4] enter button
#define PUP      34  // PC[3] up button
#define SPEAKER  37  // PC[0] speaker

// ---- 4x3 keypad / display cathodes (PORTL) ----
// PORTL: PL[7:0] --> PINS 42..49 = R1-R2-R3-R4-D1-D2-D3-D4
#define D4          0xFE  // 1111 1110 turns on D4 (units)     + keypad column 1
#define D3          0xFD  // 1111 1101 turns on D3 (tens)      + column 2
#define D2          0xFB  // 1111 1011 turns on D2 (hundreds)  + column 3
#define D1          0xF7  // 1111 0111 turns on D1 (thousands)
#define DIGITS_OFF  0xFF  // all off
byte table_7seg[] = {0x3F, 0x06, 0x5B, 0x4F, 0x66, 0x6D, 0x7D, 0x07, 0x7F, 0x67};  // 0..9
#define SEG_POINT 0x80    // PA7 = decimal point

char keypad_map[][3] = { {'1','2','3'},
                          {'4','5','6'},
                          {'7','8','9'},
                          {'*','0','#'} };

// ---- Rotary switch (PORTB[3:0], pins 50..53, active low) ----
#define SWITCH_MAN   0x08  // PB3 (pin 50, PCINT3)
#define SWITCH_PROG  0x04  // PB2 (pin 51, PCINT2)
#define SWITCH_VIEW  0x02  // PB1 (pin 52, PCINT1)
#define SWITCH_AUTO  0x01  // PB0 (pin 53, PCINT0)

#define MODE_MAN   0
#define MODE_PROG  1
#define MODE_VIEW  2
#define MODE_AUTO  3
const char *mode_name[4] = {"MAN", "PROG", "VIEW", "AUTO"};

// ---- External interrupts ----
#define PIN_INT0_RTC  21  // INT'/SQW of the DS3232 -> INT0 (not used)
#define PIN_INT1_PCA  20  // INT' of the PCA9555    -> INT1

// ---- Water lines ----
#define NUM_DAYS    7
#define NUM_LINES   2  // L0 and L1 (could grow up to 8)
#define CURSOR_COL  4  // column (0..19) where the cursor blinks in MAN

// ---- Program of every water line: program[day][line] ----
// day 0..6 = D1..D7, line 0..1 = L0..L1
water_line program[NUM_DAYS][NUM_LINES];

// ---- EEPROM: where the program is saved (extra) ----
#define EE_MARK        0  // address 0: 0xA5 if the saved program is valid
#define EE_MARK_VALUE  0xA5
#define EE_PROGRAM     1  // from address 1: 6 bytes per day and line
#define LINE_BYTES     6

// ---- Global variables (volatile = used in an ISR and in loop) ----
volatile byte mode = MODE_PROG;   // 0 MAN, 1 PROG, 2 VIEW, 3 AUTO
volatile boolean p_left  = true;  // state of each push button
volatile boolean p_off   = true;  // (true = released, false = pressed,
volatile boolean p_on    = true;  //  the same as the level of the pin)
volatile boolean p_right = true;
volatile byte buttons_state = 0;                              // buttons pressed now (1 = pressed)
volatile byte buttons_new = 0;                                // presses that loop() has not served yet
volatile int  view_day = 1;                                   // day shown in VIEW mode (1..7)
volatile byte disp_seg[4] = {0x3F, 0x3F, 0x3F | 0x80, 0x3F};  // segments of D4, D3, D2, D1, already worked out
volatile byte digit_index = 0;                                // display digit to refresh now (0..3)
volatile char key_seen = 0;                                   // key seen in this scan
volatile char key_pressed = 0;                                // last new key of the 4x3 keypad
volatile bool key_free = true;
byte valves = 0;  // bit 0 = valve 0, bit 1 = valve 1 (1 = open)
bool has_eeprom = false;


// ---- Declarations of the functions defined below ----
void read_mode();
void serve_buttons();
byte take_buttons();
void set_valves(byte v);
void set_valve(int valve, int state);
void header_text(char *buf, int day, int hh, int mm, int ss);
void line_text(char *buf, int n, const water_line *l);
void manual_line_text(char *buf, int n);
void draw_lcd_isr();
void lcd_clear_from_loop();
void refresh_lcd_now();
void update_display(const date_time *f);
void keypad(int col);
void end_of_scan();
void default_program(int d, int l);
void load_program();
void save_line(int d, int l);
long day_seconds(int hh, int mm, int ss);
bool line_active(int d, int l, long now);
void manual_mode();
void programming_mode();
void view_mode();
void automatic_mode();
bool read_line(char *buf, int max);
bool read_number(const char *text, int min_value, int max_value, int *value);
void print_menu();
void option_time();
void option_date();
void option_lines();


// ===========================================================================
// PART 2: setup()
// ===========================================================================
void setup() {
  // 1. Serial ports: Serial (terminal) and Serial3 (LCD)
  Serial.begin(9600);
  lcd_init();  // Serial3 at 9600 8N1 and clear screen

  // 2. Display, keypad and button ports, and I2C bus
  DDRA = 0xFF;  PORTA = 0x00;  // display segments: outputs, off
  DDRL = 0x0F;  PORTL = 0xFF;  // PL7..4 rows (input + pull-up), PL3..0 cathodes (output, off)
  DDRC = B00000001;            // PORTC as input except PC0 (speaker)
  PORTC = B11111000;           // pull-up on PC7..PC3
  i2c_init();                  // pins 4, 39, 40, 41 and free bus

  // 3. Rotary switch: PB3..PB0 inputs with pull-up and PCINT[3:0] interrupt
  DDRB  &= ~0x0F;
  PORTB |=  0x0F;
  PCMSK0 |= (1 << PCINT3) | (1 << PCINT2) | (1 << PCINT1) | (1 << PCINT0);
  PCIFR   = (1 << PCIF0);  // clear an old flag
  PCICR  |= (1 << PCIE0);  // enable the PCINT0..7 group
  delayMicroseconds(10);   // give the pull-ups time to set the level
  read_mode();             // first mode, from the position of the switch

  // 4. PCA9555 expander and pin 20 (INT1) with pull-up, falling edge interrupt
  if (!pca_init()) Serial.println("WARNING: the PCA9555 does not answer (no ACK)");
  pinMode(PIN_INT1_PCA, INPUT_PULLUP);
  EICRA = (EICRA & ~((1 << ISC11) | (1 << ISC10))) | (1 << ISC11);  // ISC1 = 10: falling edge
  EIFR  = (1 << INTF1);
  EIMSK |= (1 << INT1);

  // 5. Program: from the EEPROM if it is saved, the default one if not
  load_program();

  // 6. INT0 (clock, not used in this lab) and timers 1 and 3
  pinMode(PIN_INT0_RTC, INPUT_PULLUP);
  EICRA = (EICRA & ~((1 << ISC01) | (1 << ISC00))) | (1 << ISC01);  // ISC0 = 10: falling edge
  EIFR  = (1 << INTF0);
  EIMSK |= (1 << INT0);
  timer3_init();  // display and keypad every 5 ms
  timer1_init();  // LCD refresh every 0.5 s

  sei();
  Serial.println("Irrigation controller ready. Turn the switch to PROG to set it up.");
}


// ===========================================================================
// PART 3: INTERRUPT SERVICE ROUTINES (ISR)
// ===========================================================================

// ---- Timer 3, every 5 ms: scan of the 7-segment display and the 4x3 keypad ----
// Each interrupt turns on ONE digit and looks at ONE keypad column.
// The segments are already in disp_seg[] (no divisions in here), so the ISR is
// very short and the display does not flicker.
ISR(TIMER3_COMPC_vect) {
  PORTL = DIGITS_OFF;  // turn off before changing the digit
  switch (digit_index) {
    case 0: PORTA = disp_seg[0]; PORTL = D4; keypad(0);    break;  // units of the minutes
    case 1: PORTA = disp_seg[1]; PORTL = D3; keypad(1);    break;  // tens of the minutes
    case 2: PORTA = disp_seg[2]; PORTL = D2; keypad(2);    break;  // units of the hours + point
    case 3: PORTA = disp_seg[3]; PORTL = D1; end_of_scan(); break;  // tens of the hours
  }
  digit_index++;
  if (digit_index > 3) digit_index = 0;
}

// ---- Timer 1, every 0.5 s: LCD refresh (disabled in MAN) ----
ISR(TIMER1_OVF_vect) {
  draw_lcd_isr();
}

// ---- INT0: INT'/SQW of the DS3232 (pin 21). Not used in this lab ----
ISR(INT0_vect) {
}

// ---- INT1: INT' of the PCA9555 (pin 20): a push button has changed ----
ISR(INT1_vect) {
  serve_buttons();
}

// ---- PCINT0: the rotary switch has moved ----
ISR(PCINT0_vect) {
  read_mode();
}


// ===========================================================================
// PART 4: FUNCTIONS
// ===========================================================================

// Reads PB3..PB0 and updates the mode. The chosen position pulls its pin low.
// If no pin is low (the switch is between two positions) the mode does not change.
void read_mode() {
  byte p = PINB & 0x0F;
  if      ((p & SWITCH_MAN)  == 0) mode = MODE_MAN;
  else if ((p & SWITCH_PROG) == 0) mode = MODE_PROG;
  else if ((p & SWITCH_VIEW)  == 0) mode = MODE_VIEW;
  else if ((p & SWITCH_AUTO) == 0) mode = MODE_AUTO;
}

// Reads the low 4 bits of port 0 of the PCA9555 (INT' goes back to 1 when read)
// and notes the buttons that have JUST been pressed (released before, pressed now).
// INT1 is masked during the read, so another read of the buttons cannot get in
// the middle (the STOP of the I2C bus enables the interrupts again).
void serve_buttons() {
  byte int1_enabled = EIMSK & (1 << INT1);
  EIMSK &= ~(1 << INT1);              // another edge stays pending (INTF1)
  byte pressed = pca_read_buttons();  // 1 = pressed (L, OFF, ON, R in bits 0..3)
  byte sreg = SREG;
  cli();
  buttons_new |= pressed & ~buttons_state;
  buttons_state  = pressed;
  p_left  = !(pressed & BUTTON_L);
  p_off   = !(pressed & BUTTON_OFF);
  p_on    = !(pressed & BUTTON_ON);
  p_right = !(pressed & BUTTON_R);
  SREG = sreg;
  EIMSK |= int1_enabled;  // leave INT1 as it was
}

// Returns (and clears) the pending presses (only used in MAN and VIEW).
// The INT1 ISR has usually read the buttons already. To be safe they are also
// read here if INT' is still low (the edge was lost) and every 50 ms (polling):
// no press is lost even if the interrupt fails.
byte take_buttons() {
  static unsigned long t_poll = 0;
  if (digitalRead(PIN_INT1_PCA) == LOW || millis() - t_poll >= 50) {
    t_poll = millis();
    serve_buttons();
  }
  cli();
  byte b = buttons_new;
  buttons_new = 0;
  sei();
  return b;
}

// Opens or closes one valve:
// valve 0..1, state 1 = open, 0 = close
void set_valve(int valve, int state) {
  if (state) set_valves(valves |  (1 << valve));
  else        set_valves(valves & ~(1 << valve));
}

// Opens/closes the valves (register 3 of the PCA9555) only if they change
void set_valves(byte v) {
  if (v != valves) {
    valves = v;
    pca_valves(valves);
  }
}

// ---- Texts of the LCD ----
// Row 1: "D7 18:58:49    PROG"
void header_text(char *buf, int day, int hh, int mm, int ss) {
  sprintf(buf, "D%d %02d:%02d:%02d    %s", day, hh, mm, ss, mode_name[mode]);
}

// Rows 3 and 4: "L0: OFF", "L0: ON" or "L0: 17:18:19  20:21"
void line_text(char *buf, int n, const water_line *l) {
  if (l->state == 0)      sprintf(buf, "L%d: OFF", n);
  else if (l->state == 1) sprintf(buf, "L%d: ON", n);
  else sprintf(buf, "L%d: %02d:%02d:%02d  %02d:%02d", n,
               l->start.hh, l->start.mm, l->start.ss, l->duration.mm, l->duration.ss);
}

// In MAN, rows 3 and 4 show if the valve is open (ON) or closed (OFF)
void manual_line_text(char *buf, int n) {
  if (valves & (1 << n)) sprintf(buf, "L%d: ON", n);
  else                     sprintf(buf, "L%d: OFF", n);
}

// Work of the Timer 1 ISR: read the clock and write rows 1, 3 and 4.
//  PROG and AUTO: day of the clock.  VIEW: the day chosen with L/R (view_day).
void draw_lcd_isr() {
  static date_time f = {0, 0, 0, 1, 1, 1, 0};
  rtc_read(&f);  // if it fails, the last time read stays
  sei();         // (the I2C STOP had already enabled them) the display,
                              // the UART and the buttons keep working while the LCD is written
  update_display(&f);

  int day = f.weekday;
  if (mode == MODE_VIEW) day = view_day;

  char buf[24];
  header_text(buf, day, f.hh, f.mm, f.ss);
  lcd_row(1, buf);
  for (int n = 0; n < NUM_LINES; n++) {
    line_text(buf, n, &program[day - 1][n]);
    lcd_row(3 + n, buf);
  }
}

// Clears the LCD from loop() without the Timer 1 ISR getting in the middle
void lcd_clear_from_loop() {
  byte t = TIMSK1;
  TIMSK1 = 0;
  lcd_clear();
  TIMSK1 = t;
}

// Moves Timer 1 forward so that the ISR writes the LCD in less than 1 ms
// (in VIEW the new day appears right after pressing L/R)
void refresh_lcd_now() {
  cli();
  if (TCNT1 < OCR1A - 16) TCNT1 = OCR1A - 16;  // 16 counts = 1 ms with N = 1024
  sei();
}

// Works out the segments of "hh.mm" OUTSIDE the Timer 3 ISR
void update_display(const date_time *f) {
  byte s0 = table_7seg[f->mm % 10];
  byte s1 = table_7seg[f->mm / 10];
  byte s2 = table_7seg[f->hh % 10] | SEG_POINT;
  byte s3 = table_7seg[f->hh / 10];
  byte sreg = SREG;
  cli();
  disp_seg[0] = s0;  disp_seg[1] = s1;  disp_seg[2] = s2;  disp_seg[3] = s3;
  SREG = sreg;
}

// ---- 4x3 keypad (same as in lab 2) ----
// 'col' is the column that is low now (0, 1 or 2)
void keypad(int col) {
  int rows = PINL >> 4;                           // the 4 rows in the low 4 bits (1111 = none)
  if (rows == 7)  key_seen = keypad_map[0][col];  // 0111 -> row 1
  if (rows == 11) key_seen = keypad_map[1][col];  // 1011 -> row 2
  if (rows == 13) key_seen = keypad_map[2][col];  // 1101 -> row 3
  if (rows == 14) key_seen = keypad_map[3][col];  // 1110 -> row 4
}

// After the 4 digits: a new key is left in key_pressed
// (ready for extensions; this version does not use the keypad)
void end_of_scan() {
  if (key_seen == 0) {
    key_free = true;
  } else if (key_free) {
    key_pressed = key_seen;
    key_free = false;
  }
  key_seen = 0;
}

// ---- Program and EEPROM (extra) ----
// Default program: a different time for each day and line
void default_program(int d, int l) {
  program[d][l].state = 2;  // 0: OFF  1: ON  2: hh:mm:ss and duration
  program[d][l].start.hh  = 11 + l + d;
  program[d][l].start.mm  = 12 + l + d;
  program[d][l].start.ss  = 13 + l + d;
  program[d][l].duration.mm   = 14 + l + d;
  program[d][l].duration.ss   = 15 + l + d;
}

// If the EEPROM has a saved program (mark 0xA5) it is loaded;
// if not, the default values are used and saved.
void load_program() {
  for (int d = 0; d < NUM_DAYS; d++)
    for (int l = 0; l < NUM_LINES; l++)
      default_program(d, l);

  has_eeprom = eeprom_present();
  if (!has_eeprom) {
    Serial.println("EEPROM not found: default program.");
    return;
  }

  byte mark = 0;
  eeprom_read(EE_MARK, &mark);
  if (mark == EE_MARK_VALUE) {
    byte b[NUM_DAYS * NUM_LINES * LINE_BYTES];
    if (eeprom_read_sequential(EE_PROGRAM, b, sizeof(b))) {
      for (int d = 0; d < NUM_DAYS; d++) {
        for (int l = 0; l < NUM_LINES; l++) {
          byte *p = &b[(d * NUM_LINES + l) * LINE_BYTES];
          // only accepted if every value is in range
          if (p[0] <= 2 && p[1] <= 23 && p[2] <= 59 && p[3] <= 59 && p[4] <= 59 && p[5] <= 59) {
            program[d][l].state = p[0];
            program[d][l].start.hh = p[1];  program[d][l].start.mm = p[2];  program[d][l].start.ss = p[3];
            program[d][l].duration.mm  = p[4];  program[d][l].duration.ss  = p[5];
          }
        }
      }
      Serial.println("Program loaded from the 24LC64 EEPROM.");
      return;
    }
  }

  // empty EEPROM: save the default program
  for (int d = 0; d < NUM_DAYS; d++)
    for (int l = 0; l < NUM_LINES; l++)
      save_line(d, l);
  eeprom_write(EE_MARK, EE_MARK_VALUE);
  Serial.println("Default program saved in the 24LC64 EEPROM.");
}

// Saves the 6 bytes of program[d][l] in the EEPROM
void save_line(int d, int l) {
  if (!has_eeprom) return;
  int addr = EE_PROGRAM + (d * NUM_LINES + l) * LINE_BYTES;
  eeprom_write(addr,     program[d][l].state);
  eeprom_write(addr + 1, program[d][l].start.hh);
  eeprom_write(addr + 2, program[d][l].start.mm);
  eeprom_write(addr + 3, program[d][l].start.ss);
  eeprom_write(addr + 4, program[d][l].duration.mm);
  eeprom_write(addr + 5, program[d][l].duration.ss);
}

// ---- Calculations of the AUTO mode ----
long day_seconds(int hh, int mm, int ss) {
  return hh * 3600L + mm * 60L + ss;
}

// true if line l must be watering on day d (0..6) at the time "now" (seconds)
bool line_active(int d, int l, long now) {
  const water_line *p = &program[d][l];
  if (p->state == 1) return true;  // ON all day
  if (p->state == 2) {             // scheduled watering
    long start_s = day_seconds(p->start.hh, p->start.mm, p->start.ss);
    long end    = start_s + p->duration.mm * 60L + p->duration.ss;  // [start, end): it lasts exactly the duration
    if (now >= start_s && now < end) return true;
  }
  // Watering of the day before that began before 00:00 and has not ended yet
  const water_line *a = &program[(d + NUM_DAYS - 1) % NUM_DAYS][l];
  if (a->state == 2) {
    long end_before = day_seconds(a->start.hh, a->start.mm, a->start.ss) + a->duration.mm * 60L + a->duration.ss;
    if (end_before > 86400L && now < end_before - 86400L) return true;
  }
  return false;  // state 0 (OFF) or out of time
}


// ===========================================================================
// OPERATING MODES
// ===========================================================================

// ---- MANUAL MODE ----
void manual_mode() {
  TIMSK1 = 0;  // stop the Timer 1 ISR (loop() handles the LCD)
  char buf[24];
  int sel = 0;  // selected line (0 = L0, 1 = L1)
  date_time f;

  set_valves(0);  // start with everything closed
  lcd_clear();
  for (int n = 0; n < NUM_LINES; n++) {
    manual_line_text(buf, n);
    lcd_row(3 + n, buf);
  }
  unsigned long t_clock = 0;
  int last_ss = -1;
  bool move_cursor = true;
  lcd_command(LCD_CURSOR_BLINK);  // 0xFE 13: blinking cursor
  take_buttons();                 // forget the presses of other modes

  while (mode == MODE_MAN) {
    byte b = take_buttons();

    if (b & BUTTON_L) {  // previous line
      sel = (sel + NUM_LINES - 1) % NUM_LINES;
      move_cursor = true;
    }
    if (b & BUTTON_R) {  // next line
      sel = (sel + 1) % NUM_LINES;
      move_cursor = true;
    }
    if (b & (BUTTON_ON | BUTTON_OFF)) {
      if (b & BUTTON_ON)  set_valve(sel, 1);  // open the valve of the selected line
      if (b & BUTTON_OFF) set_valve(sel, 0);  // close it
      manual_line_text(buf, sel);
      lcd_row(3 + sel, buf);
      move_cursor = true;
    }
    if (millis() - t_clock >= 200) {  // look at the clock 5 times per second
      t_clock = millis();
      if (rtc_read(&f) && f.ss != last_ss) {
        // only when the second changes: row 1 is written again and the cursor
        // goes back at once (the blinking is hardly interrupted)
        last_ss = f.ss;
        update_display(&f);
        header_text(buf, f.weekday, f.hh, f.mm, f.ss);
        lcd_row(1, buf);
        move_cursor = true;
      }
    }
    if (move_cursor) {  // leave the cursor in column 4 of the selected line
      lcd_cursor(3 + sel, CURSOR_COL);
      move_cursor = false;
    }
  }

  // On the way out of manual mode: close ALL the valves and stop the blinking
  set_valves(0);
  lcd_command(LCD_CURSOR_OFF);
  lcd_clear();
  TIFR1  = (1 << TOV1);
  TIMSK1 = (1 << TOIE1);  // the Timer 1 ISR writes the LCD again
}

// ---- PROGRAMMING MODE (menus on the serial terminal) ----
void programming_mode() {
  lcd_clear_from_loop();
  while (Serial.available() > 0) Serial.read();  // drop what was typed outside PROG
  Serial.write(12);                              // clear the terminal screen

  while (mode == MODE_PROG) {
    print_menu();
    int op;
    if (!read_number("Option: ", 1, 3, &op)) break;
    switch (op) {
      case 1: option_time();   break;
      case 2: option_date();  break;
      case 3: option_lines(); break;
    }
  }
  Serial.println();
  Serial.println("(End of PROG mode)");
}

// ---- VIEW MODE ----
void view_mode() {
  date_time f;
  int saved_day = 1;
  if (rtc_read(&f)) saved_day = f.weekday;  // remember the current day
  view_day = saved_day;                     // start with today
  lcd_clear_from_loop();
  take_buttons();

  while (mode == MODE_VIEW) {
    byte b = take_buttons();
    if (b & BUTTON_L) view_day = (view_day == 1) ? NUM_DAYS : view_day - 1;  // D1 <- D7 (cyclic)
    if (b & BUTTON_R) view_day = (view_day == NUM_DAYS) ? 1 : view_day + 1;  // D7 -> D1
    if (b & (BUTTON_L | BUTTON_R)) refresh_lcd_now();
    // the Timer 1 ISR writes program[view_day - 1][] (every 0.5 s or right after L/R)
  }
  view_day = saved_day;  // back to the current day
  lcd_clear_from_loop();
}

// ---- AUTOMATIC MODE ----
void automatic_mode() {
  date_time f;
  lcd_clear_from_loop();

  while (mode == MODE_AUTO) {
    if (rtc_read(&f)) {  // current day and time of the clock
      long now = day_seconds(f.hh, f.mm, f.ss);
      byte v = 0;
      for (int l = 0; l < NUM_LINES; l++) {
        if (line_active(f.weekday - 1, l, now)) v |= (1 << l);
      }
      set_valves(v);  // only writes to the PCA9555 if it changes
    }
    delay(100);  // check 10 times per second
  }
  set_valves(0);  // nobody controls the watering outside AUTO: close the valves
}


// ===========================================================================
// PART 5: loop()
// ===========================================================================
void loop() {
  switch (mode) {
    case MODE_MAN:  manual_mode();       break;
    case MODE_PROG: programming_mode(); break;
    case MODE_VIEW:  view_mode();          break;
    case MODE_AUTO: automatic_mode();   break;
  }
}


// ===========================================================================
// PROG MENU AND DATA INPUT ON THE TERMINAL
// ===========================================================================
void print_menu() {
  Serial.println();
  Serial.println("*** Irrigation controller set-up ***");
  Serial.println("1.- Set the time");
  Serial.println("2.- Set the date");
  Serial.println("3.- Program the water lines");
}

// Reads a line from the terminal with echo; ends with Enter, and backspace
// deletes. Returns false if the switch leaves PROG while it waits.
bool read_line(char *buf, int max) {
  int n = 0;
  while (true) {
    while (Serial.available() == 0) {
      if (mode != MODE_PROG) return false;
    }
    char c = Serial.read();
    if (c == '\r') {  // Enter: end of the line
      buf[n] = '\0';
      Serial.println();
      return true;
    } else if (c == '\n') {
      continue;
    } else if (c == 8 || c == 127) {  // backspace
      if (n > 0) {
        n--;
        Serial.write(8); Serial.write(' '); Serial.write(8);
      }
    } else if (c >= 32 && c < 127 && n < max - 1) {
      buf[n++] = c;
      Serial.write(c);  // echo
    }
  }
}

// Asks for a number between min_value and max_value; asks again if it is not valid.
// Returns false if the switch leaves PROG.
bool read_number(const char *text, int min_value, int max_value, int *value) {
  char line[8];
  while (true) {
    Serial.print(text);
    if (!read_line(line, sizeof(line))) return false;

    bool valid = (line[0] != '\0');
    long v = 0;
    for (int i = 0; line[i] != '\0' && valid; i++) {
      if (line[i] < '0' || line[i] > '9') valid = false;
      else v = v * 10 + (line[i] - '0');
    }
    if (valid && v >= min_value && v <= max_value) {
      *value = (int)v;
      return true;
    }
    Serial.print("  Error: it must be a number between ");
    Serial.print(min_value); Serial.print(" and "); Serial.println(max_value);
  }
}

// Option 1: time (24 h) and day of the week -> registers 00h..03h of the DS3232
void option_time() {
  int hh, mm, ss, ds;
  if (!read_number("Hour (0-23): ", 0, 23, &hh)) return;
  if (!read_number("Minutes (0-59): ", 0, 59, &mm)) return;
  if (!read_number("Seconds (0-59): ", 0, 59, &ss)) return;
  if (!read_number("Day of the week (1-7): ", 1, 7, &ds)) return;

  if (rtc_set_time(hh, mm, ss, ds)) {
    char buf[40];
    sprintf(buf, "Time set: D%d %02d:%02d:%02d", ds, hh, mm, ss);
    Serial.println(buf);
  } else {
    Serial.println("Error: the clock does not answer (no ACK)");
  }
}

// Option 2: date day-month-year -> registers 04h..06h of the DS3232
void option_date() {
  int day, month, year;
  if (!read_number("Day (1-31): ", 1, 31, &day)) return;
  if (!read_number("Month (1-12): ", 1, 12, &month)) return;
  if (!read_number("Year (0-99): ", 0, 99, &year)) return;

  int month_days[12] = {31, 28, 31, 30, 31, 30, 31, 31, 30, 31, 30, 31};
  if (year % 4 == 0) month_days[1] = 29;  // leap year (2000-2099)
  if (day > month_days[month - 1]) {
    Serial.print("Error: that month only has ");
    Serial.print(month_days[month - 1]);
    Serial.println(" days. The date has not changed.");
    return;
  }

  if (rtc_set_date(day, month, year)) {
    char buf[40];
    sprintf(buf, "Date set: %02d/%02d/%02d", day, month, year);
    Serial.println(buf);
  } else {
    Serial.println("Error: the clock does not answer (no ACK)");
  }
}

// Option 3: program a water line for one day
void option_lines() {
  int d, l, e;
  int hh = 0, mm = 0, ss = 0, tm = 0, ts = 0;
  if (!read_number("Day (1-7): ", 1, 7, &d)) return;
  if (!read_number("Water line (0-1): ", 0, NUM_LINES - 1, &l)) return;
  if (!read_number("State (0-2): ", 0, 2, &e)) return;
  if (e == 2) {
    if (!read_number("Start hour (0-23): ", 0, 23, &hh)) return;
    if (!read_number("Start minutes (0-59): ", 0, 59, &mm)) return;
    if (!read_number("Start seconds (0-59): ", 0, 59, &ss)) return;
    if (!read_number("Duration, minutes (0-59): ", 0, 59, &tm)) return;
    if (!read_number("Duration, seconds (0-59): ", 0, 59, &ts)) return;
  }

  // Copied with the Timer 1 ISR stopped, so that it does not show half a line
  byte t = TIMSK1;
  TIMSK1 = 0;
  program[d - 1][l].state = e;
  program[d - 1][l].start.hh = hh;  program[d - 1][l].start.mm = mm;  program[d - 1][l].start.ss = ss;
  program[d - 1][l].duration.mm  = tm;  program[d - 1][l].duration.ss  = ts;
  TIMSK1 = t;

  save_line(d - 1, l);  // extra: saved in the EEPROM

  char buf[24];
  line_text(buf, l, &program[d - 1][l]);
  Serial.print("Saved D"); Serial.print(d); Serial.print(" -> "); Serial.println(buf);
}
