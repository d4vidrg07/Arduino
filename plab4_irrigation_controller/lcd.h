// lcd.h - Milford 4x20 serial LCD on Serial3 (TX3 = pin 14), 9600 8N1

#ifndef LCD_H
#define LCD_H

#include <Arduino.h>

// Commands (always after the prefix 0xFE = 254)
#define LCD_PREFIX            0xFE
#define LCD_HOME              0    // cursor to the start (10 ms)
#define LCD_CLEAR             1    // clear the screen (10 ms)
#define LCD_CURSOR_OFF        12   // hide the cursor
#define LCD_CURSOR_BLINK      13   // blinking cursor
#define LCD_CURSOR_UNDERLINE  14   // underlined cursor
#define LCD_DDRAM             128  // 128 + address: move the cursor

void lcd_init();
void lcd_command(byte cmd);
void lcd_clear();                       // only from loop() (waits 10 ms)
void lcd_cursor(int line, int column);  // row 1..4, column 0..19
void lcd_print(const char *text);
void lcd_row(int line, const char *text);  // writes the whole row (20 characters)

#endif
