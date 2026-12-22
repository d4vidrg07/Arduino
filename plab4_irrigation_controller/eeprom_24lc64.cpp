// eeprom_24lc64.cpp - 24LC64 memory (same frames as in lab 3)

#include <Arduino.h>
#include "i2c.h"
#include "i2c_functions.h"
#include "eeprom_24lc64.h"

// START + 0xA0 + high address + low address. If the memory is busy writing
// (no ACK) it tries again (ACK polling). The frame is left open if it goes well.
static bool eeprom_select(int addr) {
  for (int attempt = 0; attempt < MAX_ATTEMPTS; attempt++) {
    i2c_start();
    if (i2c_send_byte(ADDR_EEPROM0)) {
      if (i2c_send_byte((addr >> 8) & 0x1F) && i2c_send_byte(addr & 0xFF)) {
        return true;
      }
      i2c_stop();
      return false;
    }
    i2c_stop();  // no ACK: busy, try again
  }
  return false;
}

// Waits for the internal write cycle (about 5 ms) with ACK polling
static bool eeprom_wait_write() {
  for (int attempt = 0; attempt < MAX_ATTEMPTS; attempt++) {
    i2c_start();
    bool ack = i2c_send_byte(ADDR_EEPROM0);
    i2c_stop();
    if (ack) return true;
  }
  return false;
}

// A single test frame: if nobody answers ACK, there is no memory
bool eeprom_present() {
  i2c_start();
  bool ack = i2c_send_byte(ADDR_EEPROM0);
  i2c_stop();
  return ack;
}

// BYTE WRITE: S 0xA0 addrH addrL data P (and wait until it is written)
bool eeprom_write(int addr, byte value) {
  if (!eeprom_select(addr)) return false;
  bool ok = i2c_send_byte(value);
  i2c_stop();  // the STOP starts the write cycle
  return ok && eeprom_wait_write();
}

// RANDOM READ: S 0xA0 addrH addrL Sr 0xA1 data(NO-ACK) P
bool eeprom_read(int addr, byte *value) {
  return eeprom_read_sequential(addr, value, 1);
}

// SEQUENTIAL READ: S 0xA0 addrH addrL Sr 0xA1 data1(ACK) ... dataN(NO-ACK) P
bool eeprom_read_sequential(int addr, byte *bytes, int n) {
  if (!eeprom_select(addr)) return false;
  i2c_start();  // repeated START
  if (!i2c_send_byte(ADDR_EEPROM0 | 1)) {
    i2c_stop();
    return false;
  }
  for (int i = 0; i < n; i++) {
    bytes[i] = i2c_read_byte(i < n - 1);
  }
  i2c_stop();
  return true;
}
