// i2c_functions.cpp - I2C protocol written bit by bit (the one of lab 3)
// Only change: the wires are handled through port G (macros of i2c.h) instead of
// digitalWrite/digitalRead. Each frame is much shorter and does not hold up the
// refresh of the display (see the comment in i2c.h).

#include <Arduino.h>
#include "i2c.h"
#include "i2c_functions.h"

// The bus is written through SCL_OUT / SDA_OUT (outputs, PG5 and PG2) and its
// real state is read through SCL_IN / SDA_IN (inputs, PG1 and PG0).
//
// Golden rule of I2C: SDA only changes while SCL = 0, and it is read while
// SCL = 1. The only exceptions are START and STOP.
//
// cli() in the START and sei() in the STOP: no interrupt (such as INT1 of the
// buttons, which also uses the bus) can cut a frame in half.
// IMPORTANT: every frame that begins with a START must end with a STOP.

void i2c_init() {
  pinMode(SDA_IN, INPUT);  // inputs: they read the real state of the bus
  pinMode(SCL_IN, INPUT);
  pinMode(SDA_OUT, OUTPUT);  // outputs: they write on the bus
  pinMode(SCL_OUT, OUTPUT);
  digitalWrite(SCL_OUT, HIGH);  // SDA and SCL high: free bus
  digitalWrite(SDA_OUT, HIGH);
}

void i2c_start() {           // START: SDA goes from 1 to 0 with SCL = 1
  cli();                     // do not interrupt the frame
  SCL_1;  SDA_1;  I2C_WAIT;  // SCL and SDA high

  // Check that the bus is free (SDA = 1 and SCL = 1). The limit avoids getting
  // stuck if there is a wiring error.
  unsigned int wait_count = 0;
  while ((SDA_READ == 0 || SCL_READ == 0) && wait_count < 1000) {
    wait_count++;
  }

  SDA_0;  I2C_WAIT;  // falling edge of SDA with SCL = 1 => START
  SCL_0;             // SCL low, ready to send bits
}

void i2c_stop() {  // STOP: SDA goes from 0 to 1 with SCL = 1
  SCL_0;  SDA_0;  I2C_WAIT;
  SCL_1;  I2C_WAIT;
  SDA_1;  I2C_WAIT;  // rising edge of SDA with SCL = 1 => STOP
  sei();             // end of the frame
}

void i2c_send_1() {  // send a 1 (also used as NO-ACK)
  SCL_0;  SDA_1;  I2C_WAIT;
  SCL_1;  I2C_WAIT;  // the slave reads the bit with SCL = 1
  SCL_0;
}

void i2c_send_0() {  // send a 0 (also used as ACK)
  SCL_0;  SDA_0;  I2C_WAIT;
  SCL_1;  I2C_WAIT;
  SCL_0;
}

void i2c_send_bit(bool val) {  // send a bit (0 or 1)
  SCL_0;
  if (val) SDA_1; else SDA_0;
  I2C_WAIT;
  SCL_1;  I2C_WAIT;
  SCL_0;
}

int i2c_read_bit() {         // read a bit (also used to read the ACK)
  SCL_0;  SDA_1;  I2C_WAIT;  // release SDA so that the slave can drive it
  SCL_1;  I2C_WAIT;
  int val = SDA_READ;  // the bit is read with SCL = 1
  SCL_0;
  return val;
}

// Sends a byte (from bit 7 to 0) and reads the ACK. Returns true if there was an ACK (SDA = 0).
bool i2c_send_byte(byte data) {
  for (int i = 7; i >= 0; i--) {
    i2c_send_bit((data >> i) & 1);
  }
  return (i2c_read_bit() == 0);
}

// Reads a byte (from bit 7 to 0). ack = true  -> sends ACK ("I want another byte")
//                                 ack = false -> sends NO-ACK ("this is the last one")
byte i2c_read_byte(bool ack) {
  byte data = 0;
  for (int i = 0; i < 8; i++) {
    data = (data << 1) | i2c_read_bit();
  }
  if (ack) i2c_send_0();
  else     i2c_send_1();
  return data;
}
