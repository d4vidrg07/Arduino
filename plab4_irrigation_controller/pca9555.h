// pca9555.h - PCA9555 I2C port expander (0x40 / 0x41): buttons and valves

#ifndef PCA9555_H
#define PCA9555_H

#include <Arduino.h>

// Registers (command byte)
#define PCA_INPUT0     0  // input port 0 (buttons)
#define PCA_INPUT1     1  // input port 1
#define PCA_OUTPUT0    2  // output port 0
#define PCA_OUTPUT1    3  // output port 1 (valves)
#define PCA_POLARITY0  4  // polarity inversion port 0
#define PCA_POLARITY1  5  // polarity inversion port 1
#define PCA_CONFIG0    6  // configuration port 0 (1 = input, 0 = output)
#define PCA_CONFIG1    7  // configuration port 1

// Buttons on IO0_0..IO0_3 (a 0 on the pin = pressed)
#define BUTTON_L    0x01  // IO0_0  LEFT
#define BUTTON_OFF  0x02  // IO0_1  OFF (-)
#define BUTTON_ON   0x04  // IO0_2  ON (+)
#define BUTTON_R    0x08  // IO0_3  RIGHT

bool pca_write(byte reg, byte data);
bool pca_write2(byte reg, byte data0, byte data1);
bool pca_read(byte reg, byte *data);
bool pca_init();
bool pca_valves(byte valves);  // bit 0 = valve 0, bit 1 = valve 1 (1 = open)
byte pca_read_buttons();       // returns the PRESSED buttons (1 = pressed)

#endif
