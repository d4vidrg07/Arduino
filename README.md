# Arduino

My labs for the Peripherals and Interfaces course at ULPGC, on an Arduino Mega (ATmega2560). Most of the code uses the ports, timers and interrupts directly through the registers.

## Labs

| Sketch | What it does |
|---|---|
| [`plab2_frequency_meter`](plab2_frequency_meter) | Lab 2: timers on the ATmega2560. A 0-999 counter on a 4-digit 7-segment display, a frequency meter based on input capture and PWM outputs. |
| [`plab3_i2c_traffic_lights`](plab3_i2c_traffic_lights) | Lab 3: an I2C master written bit by bit, used to talk to an EEPROM, a port expander with the traffic lights of two streets and a real time clock. |
| [`plab4_irrigation_controller`](plab4_irrigation_controller) | Lab 4: a weekly irrigation controller with an LCD, a clock, push buttons, two valves and a program that survives a power cut. |

## Lab 2 in detail

- **Display and keypad multiplexing:** the Timer 3 compare interrupt (CTC mode, every 5 ms) lights one digit and reads one keypad column on each pass, so the four digits look lit at once.
- **Counter (modes 1-3):** shown in three display layouts (3 digits, lower 2 digits, upper 2 digits). It is changed with push buttons (step of 1 or 2) or by typing a number on the keypad (`#` accepts, `*` cancels). A buzzer beeps each time the value changes.
- **Frequency meter (mode 4):** measures the period between two rising edges on `ICP3` with the Timer 3 input capture, counting timer overflows to reach about 1 Hz. The result (up to 9999 Hz) is shown on the display and printed in the terminal.
- **PWM with Timer 4 (modes 5 and 6):** three outputs (OC4A, OC4B, OC4C) at 50 %, 10 % and 25 %, with the duty cycle of OC4B and OC4C adjustable from the push buttons, and the direction of a motor controlled with a push button.
- **Serial menu:** the mode (1-6) is selected by typing its number in the serial terminal.

## Lab 3 in detail

- **I2C by hand:** START, STOP, bits and ACK are made with four ordinary pins, without the I2C hardware or a library. Interrupts are disabled during each frame, so none can cut it in half.
- **24LC64 memory:** single bytes and blocks of 128 bytes, with ACK polling to know when a write has finished. The menu shows the access time: in the simulator, page write is more than 10 times faster than byte by byte.
- **Traffic lights:** a state machine on the 16 outputs of the PCA9555, in two versions: one with `delay()` and one with a Timer 1 interrupt, which leaves the menu free while the lights run.
- **Clock:** time, date and temperature of the DS3232, in 12 or 24 h format.

## Lab 4 in detail

- **Four modes** with a rotary switch: manual, programming (serial menu), view and automatic. Leaving manual or automatic closes the valves.
- **Several interrupts, one bus:** the LCD refresh (Timer 1), the display scan (Timer 3), the buttons (INT1) and the rotary switch (pin change) work together. The I2C driver of lab 3 now writes the port directly, because the slow frames made the display flicker.
- **Program in EEPROM:** it is checked when it is loaded, and it is still there after a power cut.
- **Midnight:** a watering session that starts before 00:00 ends when it should on the next day.

One module per chip: `rtc_ds3232`, `pca9555`, `eeprom_24lc64`, `lcd`, plus `i2c_functions` and `timers`.

### Connections of lab 4

```mermaid
flowchart LR
    MCU["Arduino Mega<br>ATmega2560"]
    MCU <-->|"I2C by hand<br>pins 4, 39, 40, 41"| BUS((I2C bus))
    BUS --- RTC["DS3232<br>clock"]
    BUS --- EE["24LC64<br>EEPROM"]
    BUS --- PCA["PCA9555<br>port expander"]
    PCA --- BTN["L, R, ON and OFF<br>buttons"]
    PCA --> VAL["2 valves"]
    PCA -->|"INT, pin 20"| MCU
    MCU -->|"Serial3, pin 14"| LCD["4x20 LCD"]
    MCU -->|"ports A and L"| SEG["7-segment display"]
    KEY["4x3 keypad"] -->|"port L"| MCU
    ROT["Rotary switch"] -->|"pins 50 to 53"| MCU
```

## Hardware and tools

- ATmega2560 (Arduino Mega 2560)
- 4-digit 7-segment display, 4x3 keypad, push buttons and a speaker
- Labs 3 and 4, on the I2C bus (SCL out 4, SDA out 39, SCL in 40, SDA in 41): 24LC64 EEPROM, PCA9555 port expander and DS3232 clock
- Lab 4: Milford 4x20 serial LCD on Serial3 and a rotary switch on pins 50 to 53
- Arduino IDE; the circuit can also be simulated in Proteus
- Serial terminal at 9600 baud

## Run

1. Open the `.ino` file of a lab in the Arduino IDE.
2. Select the board *Arduino Mega or Mega 2560* and upload.
3. Open a serial terminal at 9600 baud that sends Enter as CR, and choose an option from the menu.

## Tests

The sketches run in [simavr](https://github.com/buserror/simavr), a simulator of the ATmega2560, with simulated buttons, keypad, display, LCD and I2C chips (`tests/sim.h`). On Linux, with `gcc gcc-avr avr-libc libsimavr-dev libelf-dev git`:

    tests/run.sh plab2_frequency_meter
    tests/run.sh plab3_i2c_traffic_lights
    tests/run.sh plab4_irrigation_controller

The first run downloads the Arduino core. GitHub Actions runs the same tests.

## Notes

- I wrote the sketches for the labs of the course, starting from its base project (pins and hardware), which I completed.
- The translation into English of labs 3 and 4, the tests, the simulated board and the CI were prepared with the help of AI.
