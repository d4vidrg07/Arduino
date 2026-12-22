// eeprom_24lc64.h - 24LC64 I2C memory (8 KB, 0xA0 / 0xA1) (from lab 3)

#ifndef EEPROM_24LC64_H
#define EEPROM_24LC64_H

#include <Arduino.h>

#define MEM_SIZE      8192  // addresses 0 .. 8191
#define PAGE          32    // page size
#define MAX_ATTEMPTS  2000  // ACK polling attempts

bool eeprom_present();                                      // true if the memory answers
bool eeprom_write(int addr, byte value);                    // BYTE WRITE (waits until it is written)
bool eeprom_read(int addr, byte *value);                    // RANDOM READ
bool eeprom_read_sequential(int addr, byte *bytes, int n);  // SEQUENTIAL READ

#endif
