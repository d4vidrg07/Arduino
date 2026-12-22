// pca9555.cpp - PCA9555 port expander
//   Port 0: IO0_0..IO0_3 inputs (buttons L, OFF, ON, R)
//   Port 1: IO1_0 = valve 0, IO1_1 = valve 1
//   INT' (active low) -> pin 20 (INT1) of the Arduino: goes low when an input
//   changes and back to 1 when the input register is read.

#include <Arduino.h>
#include "i2c.h"
#include "i2c_functions.h"
#include "pca9555.h"

// Writes one register.   Frame: S 0x40 register data P
bool pca_write(byte reg, byte data) {
  i2c_start();
  bool ok = i2c_send_byte(ADDR_PCA9555) &&
            i2c_send_byte(reg) &&
            i2c_send_byte(data);
  i2c_stop();
  return ok;
}

// Writes a pair of registers (port 0 and port 1)
// Frame: S 0x40 register data0 data1 P
bool pca_write2(byte reg, byte data0, byte data1) {
  i2c_start();
  bool ok = i2c_send_byte(ADDR_PCA9555) &&
            i2c_send_byte(reg) &&
            i2c_send_byte(data0) &&
            i2c_send_byte(data1);
  i2c_stop();
  return ok;
}

// Reads one register.   Frame: S 0x40 register Sr 0x41 data(NO-ACK) P
bool pca_read(byte reg, byte *data) {
  i2c_start();
  if (!i2c_send_byte(ADDR_PCA9555) || !i2c_send_byte(reg)) {
    i2c_stop();
    return false;
  }
  i2c_start();                             // repeated START
  if (!i2c_send_byte(ADDR_PCA9555 | 1)) {  // 0x41: read
    i2c_stop();
    return false;
  }
  *data = i2c_read_byte(false);
  i2c_stop();
  return true;
}

// Set-up:
//   S 0x40 0x06 0x0F 0x00 P  -> IO0_0..3 inputs, IO0_4..7 and port 1 outputs
//   S 0x40 0x02 0x00 0x00 P  -> all outputs at 0 (valves closed)
bool pca_init() {
  bool ok = pca_write2(PCA_CONFIG0, 0x0F, 0x00);
  pca_write2(PCA_OUTPUT0, 0x00, 0x00);
  byte unused;
  pca_read(PCA_INPUT0, &unused);  // first read: leaves INT' at 1
  return ok;
}

// Opens/closes the valves: writes register 3 (output port 1)
bool pca_valves(byte valves) {
  return pca_write(PCA_OUTPUT1, valves & 0x03);
}

// Reads port 0 and returns the pressed buttons as 1 (their pins are at 0)
byte pca_read_buttons() {
  byte p0;
  if (!pca_read(PCA_INPUT0, &p0)) return 0;  // if it fails, no button
  return (~p0) & 0x0F;                       // invert and keep the 4 low bits
}
