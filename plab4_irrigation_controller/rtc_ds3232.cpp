// rtc_ds3232.cpp - DS3232 real time clock
//
// Time and date registers (all in BCD):
//   00h seconds | 01h minutes | 02h hours (bit 6 = 1 -> 12 h format)
//   03h day of the week (1-7) | 04h day (1-31) | 05h month (bit 7 = century) | 06h year
// The internal pointer moves on its own: several can be read/written in a row.

#include <Arduino.h>
#include "i2c.h"
#include "i2c_functions.h"
#include "rtc_ds3232.h"

// The clock stores each digit in 4 bits (BCD): 0x45 means 45
byte bcd_to_decimal(byte bcd) {
  return (bcd >> 4) * 10 + (bcd & 0x0F);
}

byte decimal_to_bcd(byte dec) {
  return ((dec / 10) << 4) | (dec % 10);
}

// Reads n registers in a row from "reg"
// Frame: S 0xD0 register Sr 0xD1 data1 (ACK) ... dataN (NO-ACK) P
bool rtc_read_registers(byte reg, byte *bytes, int n) {
  i2c_start();
  if (!i2c_send_byte(ADDR_DS3232) || !i2c_send_byte(reg)) {
    i2c_stop();
    return false;
  }
  i2c_start();                            // repeated START
  if (!i2c_send_byte(ADDR_DS3232 | 1)) {  // 0xD1: read
    i2c_stop();
    return false;
  }
  for (int i = 0; i < n; i++) {
    bytes[i] = i2c_read_byte(i < n - 1);  // NO-ACK for the last one
  }
  i2c_stop();
  return true;
}

// Writes n registers in a row from "reg"
// Frame: S 0xD0 register data1 ... dataN P
bool rtc_write_registers(byte reg, byte *bytes, int n) {
  i2c_start();
  bool ok = i2c_send_byte(ADDR_DS3232) && i2c_send_byte(reg);
  for (int i = 0; i < n && ok; i++) {
    ok = i2c_send_byte(bytes[i]);
  }
  i2c_stop();
  return ok;
}

// Reads the time, the day of the week and the date
bool rtc_read(date_time *f) {
  byte r[7];
  if (!rtc_read_registers(0x00, r, 7)) return false;

  f->ss = bcd_to_decimal(r[0] & 0x7F);
  f->mm = bcd_to_decimal(r[1] & 0x7F);
  if (r[2] & 0x40) {  // 12 h format (bit 6 = 1)
    int h = bcd_to_decimal(r[2] & 0x1F);
    bool pm = r[2] & 0x20;  // bit 5: 1 = PM
    if (h == 12) h = 0;     // 12 AM = 00 h
    if (pm) h += 12;        // 12 PM = 12 h, 1 PM = 13 h ...
    f->hh = h;
  } else {  // 24 h format
    f->hh = bcd_to_decimal(r[2] & 0x3F);
  }
  f->weekday = r[3] & 0x07;
  if (f->weekday < 1) f->weekday = 1;  // in case the chip has a 0
  f->day  = bcd_to_decimal(r[4] & 0x3F);
  f->month  = bcd_to_decimal(r[5] & 0x1F);
  f->year = bcd_to_decimal(r[6]);
  return true;
}

// Sets the time (24 h format: bit 6 of the hours at 0) and the day of the week
bool rtc_set_time(int hh, int mm, int ss, int weekday_value) {
  byte r[4];
  r[0] = decimal_to_bcd(ss);  // bit 7 = 0
  r[1] = decimal_to_bcd(mm);
  r[2] = decimal_to_bcd(hh);  // bit 6 = 0 -> 24 h
  r[3] = weekday_value;       // 1..7
  return rtc_write_registers(0x00, r, 4);
}

// Sets the date (day-month-year)
bool rtc_set_date(int day, int month, int year) {
  byte r[3];
  r[0] = decimal_to_bcd(day);
  r[1] = decimal_to_bcd(month);  // century = 0
  r[2] = decimal_to_bcd(year);
  return rtc_write_registers(0x04, r, 3);
}

// Temperature in hundredths of a degree (e.g. 2525 = 25.25 C)
// 11h: whole part with sign | 12h: bits 7-6 = quarters of a degree
bool rtc_read_temperature(int *hundredths) {
  byte t[2];
  if (!rtc_read_registers(0x11, t, 2)) return false;
  int whole = (signed char)t[0];
  int quarters = t[1] >> 6;
  *hundredths = whole * 100 + quarters * 25;  // the quarters always add (two's complement)
  return true;
}
