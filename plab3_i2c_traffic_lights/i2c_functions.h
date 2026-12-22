
// Basic functions that handle the wires of the bus, SDA and SCL
void i2c_start();
void i2c_stop();
void i2c_send_1();
void i2c_send_0();
void i2c_send_bit(bool val);
int  i2c_read_bit();

// One byte functions (send byte + read ACK / read byte + send ACK or NO-ACK)
bool i2c_send_byte(unsigned char data);
unsigned char i2c_read_byte(bool ack);
