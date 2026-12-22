// Lab 3: implementation and use of the I2C protocol
//
//  - I2C written bit by bit with digitalWrite/digitalRead (i2c_functions.cpp)
//  - 24LC64 memory (8 KB, addresses 0..8191, 32-byte pages), I2C address 0xA0
//  - PCA9555 port expander (two 8-bit ports) for the traffic lights, I2C address 0x40
//  - DS3232 real time clock (time and temperature, extra), I2C address 0xD0
//  - Menu on the serial terminal: input with echo, ends with Enter (CR), can be
//    corrected with backspace, and every value is checked.
//
// Created:   15 November 2026
// Author:    David Ramos García

// I2C files
#include <i2c.h>
#include <i2c_functions.h>


// Push buttons
// PORTC: PC[7:0] --> PINS 30-31-32-33-34-35-36-37
#define PRIGHT   30  // PC[7] right button
#define PDOWN    31  // PC[6] down
#define PLEFT    32  // PC[5] left
#define PENTER   33  // PC[4] enter
#define PUP      34  // PC[3] up
#define SPEAKER  37  // PC[0] speaker

// Keypad / display cathodes
// PORTL: PL[7:0] --> PINS 42-43-44-45-46-47-48-49
#define D4          0xFE  // 1111 1110 shows the units
#define D3          0xFD  // 1111 1101 shows the tens
#define D2          0xFB  // 1111 1011 shows the hundreds
#define D1          0xF7  // 1111 0111 shows the thousands
#define DIGITS_OFF  0xFF  // 1111 1111 all off
#define DIGITS_ON   0xF0  // 1111 0000 all on
int table_7seg[] = {63,06,91,79,102,109,125,39,127,103,0x77,0x7C, 0x39, 0x5E, 0x79,0x71,0xFF};

char keypad_map[][3] = { {'1','2','3'},
                          {'4','5','6'},
                          {'7','8','9'},
                          {'*','0','#'}};


// ===========================================================================
// CONSTANTS OF THE 24LC64 MEMORY
// ===========================================================================
#define MEM_SIZE      8192  // 8 KB: addresses 0 .. 8191
#define PAGE          32    // page size for the page write
#define BLOCK         128   // block size of options 3, 4, 5 and 6
#define MAX_ATTEMPTS  2000  // ACK polling attempts before giving an error


// ===========================================================================
// TRAFFIC LIGHTS WITH THE PCA9555
// ===========================================================================
// Wiring (S1, S2 = streets; R, Y, G = red, yellow, green; P = pedestrians):
//   Port 0: bit0 S1 out R   bit1 S1 out Y   bit2 S1 out G   bit3 S1 back R
//           bit4 S1 back Y  bit5 S1 back G  bit6 S1 P red   bit7 S1 P green
//   Port 1: the same bits for street 2
// A "1" turns the light on.
//
// Values of each port (same layout for streets 1 and 2):
//   cars GREEN  + pedestrians red   = 0010 0100 | 0100 0000 = 0x64
//   cars YELLOW + pedestrians red   = 0001 0010 | 0100 0000 = 0x52
//   cars RED    + pedestrians red   = 0000 1001 | 0100 0000 = 0x49
//   cars RED    + pedestrians green = 0000 1001 | 1000 0000 = 0x89
#define GREEN_PED_RED   0x64
#define YELLOW_PED_RED  0x52
#define RED_PED_RED     0x49
#define RED_PED_GREEN   0x89

// Registers (commands) of the PCA9555
#define PCA_OUTPUT0  2  // output register of port 0 (3 is the one of port 1)
#define PCA_CONFIG0  6  // configuration register of port 0 (7 is the one of port 1)

// Tables of the 5 states (position 0 is not used: the states go from 1 to 5)
const byte port0_state[6]   = {0, GREEN_PED_RED,   YELLOW_PED_RED, RED_PED_RED,  RED_PED_RED,    RED_PED_GREEN};
const byte port1_state[6]   = {0, RED_PED_RED,    RED_PED_RED,    GREEN_PED_RED, YELLOW_PED_RED, RED_PED_GREEN};
const int  duration_tenths[6] = {0, 50,         10,         50,       10,         60};  // 5s 1s 5s 1s 6s

// Variables shared with the Timer 1 interrupt (that is why they are volatile)
volatile int  time_left = 0;      // tenths of a second left in the current state
volatile byte state_change = 0;   // the ISR sets it to 1 when the time is over
volatile byte current_state = 1;  // current state of the lights (1..5)
bool lights_active = false;       // true while the interrupt version is running

// Timer 3 overflow counter (used as a stopwatch)
volatile unsigned long t3_overflows = 0;


// Declarations of the functions defined below
void print_menu();
void read_line(char *buf, int max);
long read_number(const char *text, long min_value, long max_value);
unsigned long stopwatch_us();
void print_time(unsigned long t_us);
void show_block(int first_addr, byte *bytes);
bool eeprom_select(int addr);
bool eeprom_write(int addr, byte value);
bool eeprom_read(int addr, byte *value);
bool eeprom_write_page(int addr, byte value, int n);
bool eeprom_read_sequential(int addr, byte *bytes, int n);
bool eeprom_wait_write();
bool pca_write(byte reg, byte data0, byte data1);
bool rtc_read(byte reg, byte *bytes, int n);
void set_lights(byte state);
void serve_lights();
void option_1(); void option_2(); void option_3(); void option_4();
void option_5(); void option_6(); void option_7(); void option_8();


void setup() {
  Serial.begin(9600);  // serial terminal
  Serial.write(12);    // clear the terminal screen

  // I2C lines
  pinMode(SDA_IN, INPUT);  // inputs: they read the real state of the bus
  pinMode(SCL_IN, INPUT);
  pinMode(SDA_OUT, OUTPUT);  // outputs: they write on the bus
  pinMode(SCL_OUT, OUTPUT);
  digitalWrite(SCL_OUT, HIGH);  // SDA and SCL high: the bus is not blocked
  digitalWrite(SDA_OUT, HIGH);

  // Display, keypad and push buttons
  DDRA = 0xFF;  PORTA = 0xFF;
  DDRL = 0x0F;  PORTL = 0xFF;
  DDRC = B00000001;  PORTC = B11111110;
  pinMode(13, OUTPUT);

  cli();
  // ----- TIMER 1: time base of the lights (interrupt every 0.1 s) -----
  // Mode 4 (CTC, TOP = OCR1A), prescaler N = 256 -> 16 MHz / 256 = 62500 Hz
  // 0.1 s = 6250 steps -> OCR1A = 6249. The interrupt is COMPB (OCR1B <= TOP).
  // Output OC1B (pin 12) toggles every 0.1 s -> 5 Hz signal to check the timing.
  TCCR1A = (1 << COM1B0);               // OC1B toggle
  TCCR1B = (1 << WGM12) | (1 << CS12);  // mode 4 CTC, N = 256
  TCNT1  = 0;
  OCR1A  = 6249;        // TOP -> period of 0.1 s
  OCR1B  = 6249;        // match B once per period
  TIMSK1 = 0;           // OCIE1B is enabled from menu 7
  pinMode(12, OUTPUT);  // OC1B = pin 12

  // ----- TIMER 3: stopwatch to measure memory access times -----
  // Normal mode, prescaler 64 -> 1 step = 4 us. It counts even when cli() stops the
  // interrupts during a frame (millis() would fall behind).
  TCCR3A = 0;
  TCCR3B = (1 << CS31) | (1 << CS30);  // N = 64
  TCNT3  = 0;
  TIMSK3 = (1 << TOIE3);  // count overflows (every 262 ms)
  sei();

  // ----- PCA9555 (state 0 of the lights): both ports as outputs -----
  if (!pca_write(PCA_CONFIG0, 0x00, 0x00)) {  // registers 6 and 7 = 0: all outputs
    Serial.println("WARNING: the PCA9555 does not answer (no ACK)");
  }
  pca_write(PCA_OUTPUT0, 0x00, 0x00);  // all lights off

  print_menu();
}


void loop() {
  char line[8];
  read_line(line, sizeof(line));  // wait for the option (the lights are served meanwhile)

  if (line[0] >= '1' && line[0] <= '8' && line[1] == '\0') {
    switch (line[0]) {
      case '1': option_1(); break;
      case '2': option_2(); break;
      case '3': option_3(); break;
      case '4': option_4(); break;
      case '5': option_5(); break;
      case '6': option_6(); break;
      case '7': option_7(); break;
      case '8': option_8(); break;
    }
  } else if (line[0] != '\0') {
    Serial.println("Invalid option. Type a number from 1 to 8.");
  }
  print_menu();
}


// ===========================================================================
// MENU AND DATA INPUT ON THE TERMINAL
// ===========================================================================
void print_menu() {
  Serial.println();
  Serial.println("============ LAB 3 MENU: I2C BUS ============");
  Serial.println("1.- Write a value (0-255) at an address (0-8191) of the 24LC64");
  Serial.println("2.- Read and show an address (0-8191) of the 24LC64");
  Serial.println("3.- Fill a block of 128 bytes with a value (byte by byte) + time");
  Serial.println("4.- Read and show a block of 128 bytes (byte by byte) + time");
  Serial.println("5.- Fill a block of 128 bytes with page write + time");
  Serial.println("6.- Read and show a block of 128 bytes with sequential read + time");
  Serial.println("7.- Traffic lights on the external I2C ports");
  Serial.println("8.- Extra: read and show the time and temperature of the clock (DS3232)");
  Serial.print("Option: ");
}

// Reads a line from the terminal:
//  - each character is shown at once (echo)
//  - ends with Enter (CR)
//  - backspace deletes the last character
// The interrupt version of the lights is served while it waits for keys.
void read_line(char *buf, int max) {
  int n = 0;
  while (true) {
    while (Serial.available() == 0) {
      serve_lights();
    }
    char c = Serial.read();

    if (c == '\r') {  // Enter: end of the line
      buf[n] = '\0';
      Serial.println();
      return;
    } else if (c == '\n') {  // an LF is ignored
      continue;
    } else if (c == 8 || c == 127) {  // backspace: delete the last character
      if (n > 0) {
        n--;
        Serial.write(8); Serial.write(' '); Serial.write(8);  // delete it on the screen too
      }
    } else if (c >= 32 && c < 127 && n < max - 1) {  // normal character
      buf[n++] = c;
      Serial.write(c);  // echo
    }
  }
}

// Asks for an integer between min_value and max_value. If it is not valid, it
// shows the error and asks again. Accepts decimal (200) or hexadecimal (0xC8).
long read_number(const char *text, long min_value, long max_value) {
  char line[12];
  while (true) {
    Serial.print(text);
    read_line(line, sizeof(line));

    char *p = line;
    int base = 10;
    if (p[0] == '0' && (p[1] == 'x' || p[1] == 'X')) {  // hexadecimal
      base = 16;
      p += 2;
    }

    bool valid = (p[0] != '\0');  // empty = error
    long value = 0;
    for (int i = 0; p[i] != '\0' && valid; i++) {
      char c = p[i];
      int digit;
      if (c >= '0' && c <= '9')                    digit = c - '0';
      else if (base == 16 && c >= 'a' && c <= 'f') digit = c - 'a' + 10;
      else if (base == 16 && c >= 'A' && c <= 'F') digit = c - 'A' + 10;
      else { valid = false; break; }
      value = value * base + digit;
      if (value > max_value) valid = false;  // avoids an overflow with huge numbers
    }

    if (!valid) {
      Serial.print("  Error: invalid value. It must be a number between ");
    } else if (value < min_value || value > max_value) {
      Serial.print("  Error: out of range. It must be between ");
      valid = false;
    }
    if (valid) return value;
    Serial.print(min_value); Serial.print(" and "); Serial.println(max_value);
  }
}


// ===========================================================================
// STOPWATCH WITH TIMER 3 (1 step = 4 us)
// ===========================================================================
ISR(TIMER3_OVF_vect) {
  t3_overflows++;  // a full turn of Timer 3 (65536 steps)
}

// Returns the time in microseconds since Timer 3 started
unsigned long stopwatch_us() {
  byte sreg = SREG;  // remember if the interrupts were enabled
  cli();
  unsigned int  t = TCNT3;
  unsigned long d = t3_overflows;
  if ((TIFR3 & (1 << TOV3)) && t < 32768) d++;  // it has just overflowed and it is not counted yet
  SREG = sreg;
  return ((d << 16) + t) * 4UL;  // steps * 4 us
}

void print_time(unsigned long t_us) {
  Serial.print("Memory access time: ");
  Serial.print(t_us);
  Serial.print(" us (");
  Serial.print(t_us / 1000);
  Serial.print(".");
  unsigned long dec = (t_us % 1000) / 10;
  if (dec < 10) Serial.print("0");
  Serial.print(dec);
  Serial.println(" ms)");
}


// ===========================================================================
// FUNCTIONS OF THE 24LC64 MEMORY
// ===========================================================================

// START + device address (W) + high address + low address.
// If the memory is busy writing (no ACK), it repeats from the START
// ("ACK polling"). The frame is left open (no STOP) if everything is right.
bool eeprom_select(int addr) {
  for (int attempt = 0; attempt < MAX_ATTEMPTS; attempt++) {
    i2c_start();
    if (i2c_send_byte(ADDR_EEPROM0)) {          // 1010 000 + W
      if (i2c_send_byte((addr >> 8) & 0x1F) &&  // high address (13 bits in total)
          i2c_send_byte(addr & 0xFF)) {         // low address
        return true;
      }
      i2c_stop();
      return false;  // the address failed
    }
    i2c_stop();  // no ACK: busy, try again
  }
  return false;
}

// Waits until the internal write cycle ends (ACK polling without data)
bool eeprom_wait_write() {
  for (int attempt = 0; attempt < MAX_ATTEMPTS; attempt++) {
    i2c_start();
    bool ack = i2c_send_byte(ADDR_EEPROM0);
    i2c_stop();
    if (ack) return true;
  }
  return false;
}

// BYTE WRITE: writes "value" at "addr"
bool eeprom_write(int addr, byte value) {
  if (!eeprom_select(addr)) return false;
  bool ok = i2c_send_byte(value);
  i2c_stop();  // the STOP starts the write cycle (about 5 ms)
  return ok;
}

// RANDOM READ: dummy write of the address, repeated START and 1 byte read
bool eeprom_read(int addr, byte *value) {
  if (!eeprom_select(addr)) return false;
  i2c_start();                             // repeated START
  if (!i2c_send_byte(ADDR_EEPROM0 | 1)) {  // 1010 000 + R
    i2c_stop();
    return false;
  }
  *value = i2c_read_byte(false);  // last byte: NO-ACK
  i2c_stop();
  return true;
}

// PAGE WRITE: writes "n" equal bytes from "addr" in one frame.
// The n bytes must fit in the same 32-byte page.
bool eeprom_write_page(int addr, byte value, int n) {
  if (!eeprom_select(addr)) return false;
  bool ok = true;
  for (int i = 0; i < n && ok; i++) {
    ok = i2c_send_byte(value);
  }
  i2c_stop();  // the whole page is written
  return ok;
}

// SEQUENTIAL READ: reads "n" bytes in a row from "addr" in one frame
bool eeprom_read_sequential(int addr, byte *bytes, int n) {
  if (!eeprom_select(addr)) return false;
  i2c_start();  // repeated START
  if (!i2c_send_byte(ADDR_EEPROM0 | 1)) {
    i2c_stop();
    return false;
  }
  for (int i = 0; i < n; i++) {
    bytes[i] = i2c_read_byte(i < n - 1);  // ACK for all of them but the last
  }
  i2c_stop();
  return true;
}

// Shows 128 bytes in 8 columns, in hexadecimal, with headers
void show_block(int first_addr, byte *bytes) {
  char text[12];
  Serial.print("  Addr");
  for (int c = 0; c < 8; c++) {
    sprintf(text, "  +%d", c);  // header of each column
    Serial.print(text);
  }
  Serial.println();
  for (int f = 0; f < BLOCK / 8; f++) {
    sprintf(text, "%6d", first_addr + f * 8);  // address of the first byte of the row
    Serial.print(text);
    for (int c = 0; c < 8; c++) {
      sprintf(text, "  %02X", bytes[f * 8 + c]);  // aligned value, 2 spaces between columns
      Serial.print(text);
    }
    Serial.println();
  }
}


// ===========================================================================
// OPTIONS 1 TO 6: MEMORY
// ===========================================================================
void option_1() {
  Serial.println("--- 1. Write a value ---");
  int  addr   = read_number("Address (0-8191): ", 0, MEM_SIZE - 1);
  byte value = read_number("Value (0-255): ", 0, 255);
  if (eeprom_write(addr, value) && eeprom_wait_write()) {
    Serial.print("Written the value "); Serial.print(value);
    Serial.print(" at the address "); Serial.println(addr);
  } else {
    Serial.println("Error: the memory does not answer (no ACK)");
  }
}

void option_2() {
  Serial.println("--- 2. Read an address ---");
  int addr = read_number("Address (0-8191): ", 0, MEM_SIZE - 1);
  byte value;
  if (eeprom_read(addr, &value)) {
    char text[48];
    sprintf(text, "Address %d: %d (0x%02X)", addr, value, value);
    Serial.println(text);
  } else {
    Serial.println("Error: the memory does not answer (no ACK)");
  }
}

void option_3() {
  Serial.println("--- 3. Fill a block of 128 bytes (byte by byte) ---");
  int  addr   = read_number("First address (0-8064): ", 0, MEM_SIZE - BLOCK);
  byte value = read_number("Value (0-255): ", 0, 255);

  unsigned long t0 = stopwatch_us();
  bool ok = true;
  for (int i = 0; i < BLOCK && ok; i++) {
    ok = eeprom_write(addr + i, value);  // waits for the previous one with ACK polling
  }
  if (ok) ok = eeprom_wait_write();  // include the write cycle of the last byte
  unsigned long t1 = stopwatch_us();

  if (ok) {
    Serial.print("Block written: addresses "); Serial.print(addr);
    Serial.print(" to "); Serial.println(addr + BLOCK - 1);
    print_time(t1 - t0);
  } else {
    Serial.println("Error: the memory does not answer (no ACK)");
  }
}

void option_4() {
  Serial.println("--- 4. Read a block of 128 bytes (byte by byte) ---");
  int addr = read_number("First address (0-8064): ", 0, MEM_SIZE - BLOCK);
  byte bytes[BLOCK];

  unsigned long t0 = stopwatch_us();
  bool ok = true;
  for (int i = 0; i < BLOCK && ok; i++) {
    ok = eeprom_read(addr + i, &bytes[i]);  // one random read per byte
  }
  unsigned long t1 = stopwatch_us();

  if (ok) {
    show_block(addr, bytes);
    print_time(t1 - t0);
  } else {
    Serial.println("Error: the memory does not answer (no ACK)");
  }
}

void option_5() {
  Serial.println("--- 5. Fill a block of 128 bytes with page write ---");
  int  addr   = read_number("First address (0-8064): ", 0, MEM_SIZE - BLOCK);
  byte value = read_number("Value (0-255): ", 0, 255);

  unsigned long t0 = stopwatch_us();
  bool ok = true;
  int written = 0;
  while (written < BLOCK && ok) {
    int d = addr + written;
    int room = PAGE - (d % PAGE);  // what is left until the end of the page
    int n = BLOCK - written;
    if (n > room) n = room;  // never go from one page to another
    ok = eeprom_write_page(d, value, n);
    written += n;
  }
  if (ok) ok = eeprom_wait_write();  // include the write cycle of the last page
  unsigned long t1 = stopwatch_us();

  if (ok) {
    Serial.print("Block written with page write: addresses "); Serial.print(addr);
    Serial.print(" to "); Serial.println(addr + BLOCK - 1);
    print_time(t1 - t0);
  } else {
    Serial.println("Error: the memory does not answer (no ACK)");
  }
}

void option_6() {
  Serial.println("--- 6. Read a block of 128 bytes with sequential read ---");
  int addr = read_number("First address (0-8064): ", 0, MEM_SIZE - BLOCK);
  byte bytes[BLOCK];

  unsigned long t0 = stopwatch_us();
  bool ok = eeprom_read_sequential(addr, bytes, BLOCK);  // a single frame
  unsigned long t1 = stopwatch_us();

  if (ok) {
    show_block(addr, bytes);
    print_time(t1 - t0);
  } else {
    Serial.println("Error: the memory does not answer (no ACK)");
  }
}


// ===========================================================================
// OPTION 7: TRAFFIC LIGHTS WITH THE PCA9555
// ===========================================================================

// Writes two registers in a row of the PCA9555 (2 and 3, or 6 and 7)
// Frame: START, 0x40 (W), register, port 0 data, port 1 data, STOP
bool pca_write(byte reg, byte data0, byte data1) {
  i2c_start();
  bool ok = i2c_send_byte(ADDR_PCA9555) &&
            i2c_send_byte(reg) &&
            i2c_send_byte(data0) &&
            i2c_send_byte(data1);
  i2c_stop();
  return ok;
}

// Turns on the lights of a state (1..5)
void set_lights(byte state) {
  pca_write(PCA_OUTPUT0, port0_state[state], port1_state[state]);
}

// Timer 1 interrupt every 0.1 s: it only counts the time down.
// The state is changed in the loop (serve_lights).
ISR(TIMER1_COMPB_vect) {
  if (time_left > 0) time_left--;
  if (time_left <= 0) state_change = 1;
}

// Called all the time from the loop (also while it waits for a key).
// If the ISR says that the time is over, it goes to the next state.
void serve_lights() {
  if (!lights_active || state_change == 0) return;

  byte next_state = current_state + 1;
  if (next_state > 5) next_state = 1;  // after state 5 comes state 1

  noInterrupts();
  current_state = next_state;
  time_left = duration_tenths[next_state];
  state_change = 0;
  interrupts();

  set_lights(next_state);  // I2C frame to the PCA9555
}

void option_7() {
  Serial.println("--- 7. Traffic lights (PCA9555 over I2C) ---");
  Serial.println("1.- Part 1: run the lights with delay() (switch-case)");
  Serial.println("2.- Part 2: start the interrupt version (Timer 1)");
  Serial.println("3.- Part 2: stop the interrupt version");
  Serial.println("0.- Back to the main menu");
  int op = read_number("Choice: ", 0, 3);

  if (op == 1) {
    // Part 1: state machine with switch-case and a cycle counter
    if (lights_active) {  // do not mix both versions
      TIMSK1 &= ~(1 << OCIE1B);
      lights_active = false;
      Serial.println("(The interrupt version has been stopped)");
    }
    int cycles = read_number("Number of full cycles (1-10): ", 1, 10);
    for (int v = 1; v <= cycles; v++) {
      for (int state = 1; state <= 5; state++) {
        Serial.print("Cycle "); Serial.print(v);
        Serial.print(" - State "); Serial.println(state);
        switch (state) {
          case 1:  // S1 green, S2 red, pedestrians red
            pca_write(PCA_OUTPUT0, GREEN_PED_RED, RED_PED_RED);   delay(5000); break;
          case 2:  // S1 yellow, S2 red, pedestrians red
            pca_write(PCA_OUTPUT0, YELLOW_PED_RED, RED_PED_RED); delay(1000); break;
          case 3:  // S1 red, S2 green, pedestrians red
            pca_write(PCA_OUTPUT0, RED_PED_RED, GREEN_PED_RED);   delay(5000); break;
          case 4:  // S1 red, S2 yellow, pedestrians red
            pca_write(PCA_OUTPUT0, RED_PED_RED, YELLOW_PED_RED); delay(1000); break;
          case 5:  // S1 and S2 red, pedestrians green
            pca_write(PCA_OUTPUT0, RED_PED_GREEN, RED_PED_GREEN);    delay(6000); break;
        }
      }
    }
    pca_write(PCA_OUTPUT0, 0x00, 0x00);  // all off at the end
    Serial.println("Traffic lights (part 1) finished.");

  } else if (op == 2) {
    // Part 2: start in state 1 and let Timer 1 mark the time
    noInterrupts();
    current_state = 1;
    time_left = duration_tenths[1];
    state_change = 0;
    TCNT1 = 0;
    TIFR1 = (1 << OCF1B);  // clear an old flag
    interrupts();
    set_lights(1);
    lights_active = true;
    TIMSK1 |= (1 << OCIE1B);  // enable the OCIE1B mask
    Serial.println("Traffic lights ON (they work together with the menu).");

  } else if (op == 3) {
    TIMSK1 &= ~(1 << OCIE1B);  // disable the OCIE1B mask
    lights_active = false;
    pca_write(PCA_OUTPUT0, 0x00, 0x00);  // lights off
    Serial.println("Traffic lights OFF.");
  }
}


// ===========================================================================
// OPTION 8 (EXTRA): TIME AND TEMPERATURE OF THE DS3232 CLOCK
// ===========================================================================

// Reads "n" registers in a row of the DS3232 from "reg"
// Frame: START, 0xD0 (W), register, repeated START, 0xD1 (R), n bytes, STOP
bool rtc_read(byte reg, byte *bytes, int n) {
  i2c_start();
  if (!i2c_send_byte(ADDR_DS3232) || !i2c_send_byte(reg)) {
    i2c_stop();
    return false;
  }
  i2c_start();  // repeated START
  if (!i2c_send_byte(ADDR_DS3232 | 1)) {
    i2c_stop();
    return false;
  }
  for (int i = 0; i < n; i++) {
    bytes[i] = i2c_read_byte(i < n - 1);  // NO-ACK for the last one
  }
  i2c_stop();
  return true;
}

// The clock stores each digit in 4 bits (BCD): 0x45 means 45
byte bcd_to_decimal(byte bcd) {
  return (bcd >> 4) * 10 + (bcd & 0x0F);
}

void option_8() {
  Serial.println("--- 8. Time and temperature of the DS3232 ---");
  byte r[7];
  if (!rtc_read(0x00, r, 7)) {  // registers 0x00..0x06
    Serial.println("Error: the clock does not answer (no ACK)");
    return;
  }
  byte sec = bcd_to_decimal(r[0] & 0x7F);
  byte min = bcd_to_decimal(r[1] & 0x7F);
  byte hour;
  if (r[2] & 0x40) {  // 12 h mode (bit 6 = 1)
    hour = bcd_to_decimal(r[2] & 0x1F);
    if ((r[2] & 0x20) && hour != 12) hour += 12;
    if (!(r[2] & 0x20) && hour == 12) hour = 0;
  } else {
    hour = bcd_to_decimal(r[2] & 0x3F);
  }
  byte day = bcd_to_decimal(r[4] & 0x3F);
  byte month = bcd_to_decimal(r[5] & 0x1F);
  byte year = bcd_to_decimal(r[6]);

  char text[40];
  sprintf(text, "Time: %02d:%02d:%02d", hour, min, sec);
  Serial.println(text);
  sprintf(text, "Date: %02d/%02d/20%02d", day, month, year);
  Serial.println(text);

  byte t[2];
  if (!rtc_read(0x11, t, 2)) {
    Serial.println("Error: the clock does not answer (no ACK)");
    return;
  }
  int whole = (signed char)t[0];
  int quarters = t[1] >> 6;
  int temp_hundredths = whole * 100 + quarters * 25;
  Serial.print("Temperature: ");
  if (temp_hundredths < 0) { Serial.print("-"); temp_hundredths = -temp_hundredths; }
  Serial.print(temp_hundredths / 100);
  Serial.print(".");
  int cent = temp_hundredths % 100;
  if (cent < 10) Serial.print("0");
  Serial.print(cent);
  Serial.println(" C");
}
