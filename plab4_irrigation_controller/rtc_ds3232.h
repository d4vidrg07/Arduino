// rtc_ds3232.h - DS3232 real time clock (I2C, 0xD0 / 0xD1)

#ifndef RTC_DS3232_H
#define RTC_DS3232_H

#include <Arduino.h>

// Date and time already in decimal (the chip stores them in BCD)
struct date_time {
  int ss, mm, hh;        // time (24 h format)
  int weekday;           // 1 (Monday) .. 7 (Sunday)
  int day, month, year;  // date (year 00..99)
};

byte bcd_to_decimal(byte bcd);
byte decimal_to_bcd(byte dec);

bool rtc_read_registers(byte reg, byte *bytes, int n);
bool rtc_write_registers(byte reg, byte *bytes, int n);

bool rtc_read(date_time *f);                                   // registers 00h..06h
bool rtc_set_time(int hh, int mm, int ss, int weekday_value);  // registers 00h..03h
bool rtc_set_date(int day, int month, int year);               // registers 04h..06h
bool rtc_read_temperature(int *hundredths);                    // registers 11h..12h

#endif
