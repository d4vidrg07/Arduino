/* Lab 4: irrigation controller (DS3232, PCA9555, 24LC64, Milford LCD, rotary switch) */
#include "sim.h"

enum { AUTO, VIEW, PROG, MAN };                        /* rotary switch on PB0..PB3, active low */
static void mode(int m) {
	for (int b = 0; b < 4; b++) drive('B', b, 1);
	run_ms(2); drive('B', m, 0); run_ms(1200);
}
enum { K_L = 1, K_OFF = 2, K_ON = 4, K_R = 8 };       /* push buttons on the PCA9555 */
static void key(int k) { pca_in0 &= ~k; run_ms(80); pca_in0 |= k; run_ms(80); }
static int valves(void) { return pca[3] & 3; }
static int row(int r, const char *s) { return !strncmp(lcd[r - 1], s, strlen(s)); }
static void prog(const char *keys, const char *until) {
	term_clear(); term_send(keys); run_until(until, 6000); run_ms(700);
}
/* hour as it is on the LCD in seconds */
static int lcd_s(void) { int h = 0, m = 0, s = 0; sscanf(lcd[0] + 3, "%d:%d:%d", &h, &m, &s); return h * 3600 + m * 60 + s; }

int main(int argc, char **argv) {
	uint8_t saved[8192];
	sim_start(argv[1]);
	i2c.on = 1; memset(ee, 0xFF, sizeof ee);
	rtc_set(7, 18, 58, 49, 13, 12, 26);
	for (int b = 0; b < 4; b++) drive('B', b, 1);
	drive('B', PROG, 0);

	puts("- start in PROG");
	CHECK(run_until("Option: ", 4000) && term_has("*** Irrigation controller set-up ***"), "menu shown");
	run_ms(1200);
	CHECK(row(1, "D7 18:58:5") && strstr(lcd[0], "PROG"), "LCD 1: '%s'", lcd[0]);
	CHECK(row(3, "L0: 17:18:19  20:21") && row(4, "L1: 18:19:20  21:22"), "default program of day 7: '%s' '%s'", lcd[2], lcd[3]);
	CHECK(!strcmp(show(300), "1858") && disp_gap_ms() < 25, "7-segment display '%s', a digit is dark %.1f ms at most", disp_text(), disp_gap_ms());
	CHECK(ee[0] == 0xA5 && ee[1] == 2 && ee[2] == 11, "default program saved in the EEPROM");
	CHECK(pca[6] == 0x0F && pca[7] == 0 && valves() == 0, "PCA9555 set up, valves closed");

	puts("- PROG: clock, date and program");
	prog("1\r10\r59\r50\r3\r", "Time set"); CHECK(term_has("Time set: D3 10:59:50") && row(1, "D3 10:59:5"), "set clock: '%s'", lcd[0]);
	prog("2\r31\r2\r26\r", "days."); CHECK(term_has("Error: that month only has 28") && rtc[4] == 0x13, "31 Feb rejected");
	prog("2\r29\r2\r28\r", "Date set"); CHECK(term_has("Date set: 29/02/28"), "leap day accepted");
	prog("2\r13\r12\r26\r", "Date set"); CHECK(rtc[4] == 0x13 && rtc[5] == 0x12 && rtc[6] == 0x26, "date in the clock chip (BCD)");
	prog("x\r9\r", "zzz"); CHECK(term_has("Error: it must be a number between 1 and 3"), "bad menu options rejected");
	prog("1\r10\r59\r40\r3\r", "Time set");
	prog("3\r3\r0\r2\r11\r0\r0\r0\r4\r", "Saved"); CHECK(term_has("Saved D3 -> L0: 11:00:00  00:04") && row(3, "L0: 11:00:00  00:04"), "line 0 programmed: '%s'", lcd[2]);
	prog("3\r3\r1\r1\r", "Saved"); CHECK(row(4, "L1: ON"), "line 1 always on: '%s'", lcd[3]);
	CHECK(valves() == 0, "PROG does not open valves");

	puts("- AUTO");
	prog("1\r10\r59\r55\r3\r", "Time set");
	mode(AUTO); CHECK(strstr(lcd[0], "AUTO") && valves() == 2, "line 1 opens at once: '%s'", lcd[0]);
	uint64_t t0 = 0, t1 = 0, end = avr->cycle + MS(12000); int open_at = 0;
	while (avr->cycle < end) { sim_step();
		if (!t0 && (valves() & 1)) { t0 = avr->cycle; open_at = unbcd(rtc[2]) * 100 + unbcd(rtc[1]); }
		if (t0 && !t1 && !(valves() & 1)) t1 = avr->cycle; }
	CHECK(t0 && open_at == 1100, "line 0 opens at 11:00");
	CHECK(t1 && (t1 - t0) / 16e6 > 3.8 && (t1 - t0) / 16e6 < 4.2, "and closes after %.2f s", (t1 - t0) / 16e6);
	CHECK(valves() == 2, "line 1 still open");

	puts("- VIEW");
	mode(VIEW); CHECK(valves() == 0, "valves closed when leaving AUTO");
	CHECK(row(1, "D3") && strstr(lcd[0], "VIEW") && row(4, "L1: ON"), "starts at today: '%s'", lcd[0]);
	key(K_R); CHECK(row(1, "D4") && row(3, "L0: 14:15:16  17:18"), "R: '%s' '%s'", lcd[0], lcd[2]);
	key(K_R); key(K_R); key(K_R); CHECK(row(1, "D7") && row(3, "L0: 17:18:19  20:21"), "R x3: '%s'", lcd[0]);
	key(K_R); CHECK(row(1, "D1") && row(4, "L1: 12:13:14  15:16"), "R wraps D7 -> D1: '%s'", lcd[0]);
	key(K_L); CHECK(row(1, "D7"), "L wraps D1 -> D7: '%s'", lcd[0]);

	puts("- MAN");
	mode(MAN); CHECK(row(3, "L0: OFF") && row(4, "L1: OFF") && lcd_blink && lcd_pos == 24, "both off, cursor blinks on row 3 column 4");
	key(K_ON); CHECK(valves() == 1 && row(3, "L0: ON "), "ON opens line 0");
	key(K_R); CHECK(lcd_pos == 88, "R moves the cursor to row 4");
	key(K_ON); CHECK(valves() == 3 && row(4, "L1: ON "), "ON opens line 1");
	key(K_OFF); CHECK(valves() == 1 && row(4, "L1: OFF"), "OFF closes only line 1");
	int s = lcd_s(); run_ms(3000); int e = lcd_s() - s; CHECK(e >= 2 && e <= 4, "clock keeps running (%d s in 3 s)", e);
	mode(VIEW); CHECK(valves() == 0 && !lcd_blink, "leaving MAN closes the valves and stops the cursor");

	puts("- limits");
	mode(PROG); term_clear(); term_send("3\r2\r"); run_ms(300); mode(VIEW);
	CHECK(term_has("(End of PROG mode)") && row(1, "D3"), "leaving PROG in the middle of a question");
	mode(PROG);
	prog("3\r1\r0\r2\r23\r59\r58\r0\r5\r", "Saved"); prog("3\r2\r0\r0\r", "Saved");
	prog("1\r23\r59\r55\r1\r", "Time set");
	mode(AUTO); t0 = t1 = 0; end = avr->cycle + MS(9000);
	while (avr->cycle < end) { sim_step();
		if (!t0 && (valves() & 1)) t0 = avr->cycle;
		if (t0 && !t1 && !(valves() & 1)) t1 = avr->cycle; }
	CHECK(t0 && t1 && (t1 - t0) / 16e6 > 4.8 && (t1 - t0) / 16e6 < 5.2 && row(1, "D2 00:00:0"), "watering crosses midnight: %.2f s, now '%s'", (t1 - t0) / 16e6, lcd[0]);
	CHECK(i2c.nacks == 0, "I2C bus: %d starts, %d errors", i2c.starts, i2c.nacks);

	puts("- power cycle");
	memcpy(saved, ee, sizeof ee);
	mode(VIEW); sim_restart(argv[1]); run_ms(3000);
	CHECK(!memcmp(saved, ee, sizeof ee) && term_has("loaded from the 24LC64 EEPROM"), "program loaded from the EEPROM");
	key(K_R); CHECK(row(1, "D3") && row(3, "L0: 11:00:00  00:04") && row(4, "L1: ON"), "day 3 is still there: '%s'", lcd[2]);
	return report();
}
