// lcd.cpp - Milford 4x20 LCD
//
// DD RAM address of each row (they do not follow each other):
//   Row 1: 128..147 (0..19)    Row 2: 192..211 (64..83)
//   Row 3: 148..167 (20..39)   Row 4: 212..231 (84..103)
// Characters are sent as they are (e.g. '1' = 0x31); commands go after a 0xFE.

#include <Arduino.h>
#include "lcd.h"

static const byte row_start[4] = {0, 64, 20, 84};

void lcd_init() {
  Serial3.begin(9600);  // 9600 baud, 8 bits, no parity, 1 stop
  delay(100);           // give the LCD time to start
  lcd_command(LCD_CURSOR_OFF);
  lcd_clear();
}

void lcd_command(byte cmd) {
  Serial3.write(LCD_PREFIX);
  Serial3.write(cmd);
}

void lcd_clear() {
  lcd_command(LCD_CLEAR);
  delay(10);  // clearing takes 10 ms
}

void lcd_cursor(int line, int column) {
  lcd_command(LCD_DDRAM + row_start[line - 1] + column);
}

void lcd_print(const char *text) {
  Serial3.print(text);
}

// Writes 20 characters in the row (filled with spaces), so the old text
// disappears without clearing the whole screen
void lcd_row(int line, const char *text) {
  char buf[21];
  int i = 0;
  while (i < 20 && text[i] != '\0') { buf[i] = text[i]; i++; }
  while (i < 20) { buf[i] = ' '; i++; }
  buf[20] = '\0';
  lcd_cursor(line, 0);
  lcd_print(buf);
}
