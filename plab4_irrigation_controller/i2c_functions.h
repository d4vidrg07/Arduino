// i2c_functions.h - software I2C protocol (from lab 3)

#ifndef I2C_FUNCTIONS_H
#define I2C_FUNCTIONS_H

#include <Arduino.h>

void i2c_init();  // sets up the pins of the bus and leaves it free

// basic functions that handle the wires of the bus, SDA and SCL
void i2c_start();
void i2c_stop();
void i2c_send_1();
void i2c_send_0();
void i2c_send_bit(bool val);
int  i2c_read_bit();

// one byte functions (send byte + read ACK / read byte + send ACK or NO-ACK)
bool i2c_send_byte(byte data);
byte i2c_read_byte(bool ack);

#endif
