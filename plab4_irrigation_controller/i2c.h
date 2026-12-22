// i2c.h - Lines of the I2C bus and addresses of the I2C chips

#ifndef I2C_H
#define I2C_H

// Lines of the bus (for pinMode(), digitalWrite() and digitalRead())
#define SCL_OUT  4   // output, writes the SCL line  => IO4  => PG5
#define SDA_OUT  39  // output, writes the SDA line  => IO39 => PG2
#define SCL_IN   40  // input, reads the state of SCL => IO40 => PG1
#define SDA_IN   41  // input, reads the state of SDA => IO41 => PG0

// Direct access to port G (much faster than digitalWrite/digitalRead).
// Reason: the interrupts are disabled during an I2C frame (cli in the START).
// With digitalWrite (and the compiler without optimisation of Proteus) reading
// the clock took ~7 ms, and the scan of the display (Timer 3, every 5 ms) lost
// interrupts -> flicker. This way it takes ~1.5 ms.
#define SCL_1     (PORTG |=  (1 << PG5))  // SCL_OUT = 1
#define SCL_0     (PORTG &= ~(1 << PG5))  // SCL_OUT = 0
#define SDA_1     (PORTG |=  (1 << PG2))  // SDA_OUT = 1
#define SDA_0     (PORTG &= ~(1 << PG2))  // SDA_OUT = 0
#define SDA_READ  ((PING >> PG0) & 1)     // real state of SDA
#define SCL_READ  ((PING >> PG1) & 1)     // real state of SCL

// Wait between changes of SCL: ~5 us per half period -> clock of about 100 kHz
// (standard I2C mode, supported by the DS3232, the PCA9555 and the 24LC64)
#define I2C_WAIT delayMicroseconds(5)

// Addresses of the chips (address byte with R/W = 0)
#define ADDR_EEPROM0  0xA0  // 24LC64 memory (chip 0)  w:0xA0  r:0xA1
#define ADDR_EEPROM1  0xA8  // 24LC64 memory (chip 1)  w:0xA8  r:0xA9
#define ADDR_DS3232   0xD0  // DS3232 clock       w:0xD0  r:0xD1
#define ADDR_PCA9555  0x40  // PCA9555 expander   w:0x40  r:0x41

#endif
