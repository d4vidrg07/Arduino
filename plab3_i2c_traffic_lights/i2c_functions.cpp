#include <Arduino.h>
#include <i2c.h>

// ===========================================================================
// BASIC FUNCTIONS OF THE I2C BUS (direct handling of SDA and SCL)
// ===========================================================================
//
// The bus is written through SCL_OUT / SDA_OUT (outputs) and its real state is
// read through SCL_IN / SDA_IN (inputs).
//
// Golden rule of I2C: SDA only changes while SCL = 0, and it is read while
// SCL = 1. The only exceptions are START and STOP.
//
// cli() in the START and sei() in the STOP: no interrupt (such as the Timer 1
// one of the lights) can cut a frame in half.
// IMPORTANT: every frame that begins with a START must end with a STOP.

void i2c_start() {                                            // START: SDA goes from 1 to 0 with SCL = 1
  cli();                                                      // do not interrupt the frame
  digitalWrite(SCL_OUT, HIGH);  digitalWrite(SDA_OUT, HIGH);  // SCL and SDA high

  // Check that the bus is free (SDA = 1 and SCL = 1) before taking it.
  // With a single master it should never wait; the limit avoids getting stuck
  // if there is a wiring error.
  unsigned int wait_count = 0;
  while ((digitalRead(SDA_IN) == 0 || digitalRead(SCL_IN) == 0) && wait_count < 1000) {
    wait_count++;
  }

  digitalWrite(SCL_OUT, HIGH);  digitalWrite(SDA_OUT, LOW);  // falling edge of SDA => START
  digitalWrite(SCL_OUT, LOW );  digitalWrite(SDA_OUT, LOW);  // SCL low, ready to send bits
}

void i2c_stop() {  // STOP: SDA goes from 0 to 1 with SCL = 1
  digitalWrite(SCL_OUT, LOW);   digitalWrite(SDA_OUT, LOW);
  digitalWrite(SCL_OUT, HIGH);  digitalWrite(SDA_OUT, HIGH);  // rising edge of SDA => STOP
  sei();                                                      // end of the frame: interrupts allowed
}

void i2c_send_1() {  // send a 1 (also used as NO-ACK)
  digitalWrite(SCL_OUT, LOW);   digitalWrite(SDA_OUT, HIGH);
  digitalWrite(SCL_OUT, HIGH);
  digitalWrite(SCL_OUT, LOW);  // clock low to close the cycle
}

void i2c_send_0() {  // send a 0 (also used as ACK)
  digitalWrite(SCL_OUT, LOW);   digitalWrite(SDA_OUT, LOW);
  digitalWrite(SCL_OUT, HIGH);
  digitalWrite(SCL_OUT, LOW);  // clock low to close the cycle
}

void i2c_send_bit(bool val) {  // send a bit (0 or 1)
  digitalWrite(SCL_OUT, LOW);   digitalWrite(SDA_OUT, val);
  digitalWrite(SCL_OUT, HIGH);
  digitalWrite(SCL_OUT, LOW);  // clock low to close the cycle
}

int i2c_read_bit() {                                            // read a bit (also used to read the ACK)
  digitalWrite(SCL_OUT, LOW);   digitalWrite(SDA_OUT, HIGH);    // release SDA (1) so that the slave can pull it low
  digitalWrite(SCL_OUT, HIGH);  int val = digitalRead(SDA_IN);  // the bit is read with SCL = 1
  digitalWrite(SCL_OUT, LOW);                                   // clock low to close the cycle
  return val;
}


// ===========================================================================
// ONE BYTE FUNCTIONS (built with the basic ones)
// ===========================================================================

// Sends a byte (from bit 7 to bit 0) and reads the ACK of the slave.
// Returns true if the slave answered ACK (SDA = 0).
bool i2c_send_byte(byte data) {
  for (int i = 7; i >= 0; i--) {
    i2c_send_bit((data >> i) & 1);  // bit i of the byte
  }
  return (i2c_read_bit() == 0);  // ACK = 0  /  NO-ACK = 1
}

// Reads a byte of the slave (from bit 7 to bit 0) and then:
//  - ack = true  -> sends ACK (0): "I want another byte"
//  - ack = false -> sends NO-ACK (1): "this is the last byte"
byte i2c_read_byte(bool ack) {
  byte data = 0;
  for (int i = 0; i < 8; i++) {
    data = (data << 1) | i2c_read_bit();
  }
  if (ack) i2c_send_0();  // send ACK
  else     i2c_send_1();  // send NO-ACK
  return data;
}
