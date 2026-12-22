// i2c.h - Pins of the software I2C bus and addresses of the chips

#ifndef I2C_H
#define I2C_H

// SDA and SCL use separate pins to write and to read the bus
#define SCL_OUT  4   // PG5, writes the SCL line
#define SDA_OUT  39  // PG2, writes the SDA line
#define SCL_IN   40  // PG1, reads the real level of SCL
#define SDA_IN   41  // PG0, reads the real level of SDA

// Address byte of each chip (R/W bit = 0)
#define ADDR_EEPROM0  0xA0  // 24LC64 memory
#define ADDR_DS3232   0xD0  // DS3232 clock
#define ADDR_PCA9555  0x40  // PCA9555 port expander

#endif
