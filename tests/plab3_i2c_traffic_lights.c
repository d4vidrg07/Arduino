/* Lab 3: bit-banged I2C with 24LC64 (EEPROM), PCA9555 (traffic lights) and DS3232 (clock) */
#include "sim.h"

/* send lines to the menu and wait until the main menu is printed again */
static int ask(const char *keys, double ms) {
	term_clear(); term_send(keys);
	int ok = run_until("Option: ", ms); run_ms(20); return ok;
}
static long access_us(void) {
	char *p = strstr(term, "time: "); return p ? atol(p + 6) : -1;
}
static int block_is(int from, int v) {
	for (int i = 0; i < 128; i++) if (ee[from + i] != v) return 0;
	return 1;
}
static unsigned lights(void) { return pca[2] << 8 | pca[3]; }
/* run until the lights change; returns the elapsed time in ms */
static double next_lights(double max) {
	unsigned l = lights(); uint64_t t = avr->cycle, stable = 0;
	while (avr->cycle - t < MS(max)) {
		sim_step();
		if (lights() != l) { stable = avr->cycle; break; }
	}
	run_ms(3);                              /* both registers written */
	return stable ? (stable - t) / 16000.0 + 0 : -1;
}

int main(int argc, char **argv) {
	static const unsigned seq[5] = { 0x6449, 0x5249, 0x4964, 0x4952, 0x8989 };
	static const int secs[5] = { 5, 1, 5, 1, 6 };
	sim_start(argv[1]);
	i2c.on = 1; memset(ee, 0xFF, sizeof ee);
	rtc_set(2, 21, 7, 45, 15, 11, 26); rtc[0x11] = 25; rtc[0x12] = 0x40;

	CHECK(run_until("Option: ", 3000), "menu shown at start");
	CHECK(!term_has("WARNING") && pca[6] == 0 && pca[7] == 0 && lights() == 0, "PCA9555: 16 outputs, lights off");
	run_ms(20);

	puts("- options 1 and 2: one byte");
	CHECK(ask("1\r100\r200\r", 3000) && ee[100] == 200, "write 200 at 100: memory has %d", ee[100]);
	CHECK(ask("2\r100\r", 3000) && term_has("Address 100: 200 (0xC8)"), "read it back");
	ask("1\r0x1FFF\r0xA5\r", 3000); CHECK(ee[8191] == 0xA5, "last address, hexadecimal input: 0x%02X", ee[8191]);
	ask("1\r0\r0\r", 3000); CHECK(ee[0] == 0, "address 0, value 0");
	ask("1\r8192\r-1\rabc\r\r300\r256\r7\r", 6000);
	CHECK(ee[300] == 7 && term_has("Error"), "bad address and data are asked again");
	ask("1\r12\x08\x08" "45\r9\r", 3000); CHECK(ee[45] == 9, "backspace corrects the number");
	CHECK(ask("9\r", 2000) && term_has("Invalid option"), "option 9 rejected");

	puts("- options 3 to 6: blocks of 128 bytes");
	int w = ee_writes; long t3, t4, t5, t6;
	CHECK(ask("3\r1000\r85\r", 8000) && block_is(1000, 85), "byte by byte write"); t3 = access_us();
	CHECK(ee_writes - w == 128 && ee[999] == 0xFF && ee[1128] == 0xFF, "128 write cycles, neighbours untouched");
	CHECK(ask("4\r1000\r", 8000) && term_has("  1000  55  55  55  55  55  55  55  55") && term_has("  1120  55"), "byte by byte read"); t4 = access_us();
	w = ee_writes;
	CHECK(ask("5\r2048\r170\r", 8000) && block_is(2048, 170) && ee_writes - w == 4, "page write, aligned: %d cycles", ee_writes - w); t5 = access_us();
	w = ee_writes;
	CHECK(ask("5\r3010\r51\r", 8000) && block_is(3010, 51) && ee_writes - w == 5 && ee[3009] == 0xFF && ee[3138] == 0xFF,
		"page write, not aligned: %d cycles, neighbours untouched", ee_writes - w);
	for (int i = 0; i < 128; i++) ee[8064 + i] = i;
	CHECK(ask("6\r8064\r", 8000) && term_has("  8064  00  01  02  03  04  05  06  07") && term_has("  8184  78  79  7A  7B  7C  7D  7E  7F"), "sequential read of the last block"); t6 = access_us();
	ask("6\r8065\r0\r", 8000); CHECK(term_has("must be a number between 0 and 8064"), "a block past the end is rejected");
	printf("     write %ld / %ld us, read %ld / %ld us\n", t3, t5, t4, t6);
	CHECK(t3 >= 640000 && t5 >= 20000 && t5 < t3 / 4, "page write is much faster");
	CHECK(t6 > 0 && t6 < t4 / 2, "sequential read is much faster");

	puts("- option 7: traffic lights");
	term_clear(); term_send("7\r1\r1\r");
	next_lights(3000);
	for (int i = 0; i < 5; i++) {
		unsigned l = lights(); double ms = next_lights(8000) + 3;
		CHECK(l == seq[i] && ms > secs[i] * 1000 - 20 && ms < secs[i] * 1000 + 60, "delay version, state %d: %04X for %.0f ms", i + 1, l, ms);
	}
	run_until("Option: ", 1000); run_ms(20);
	CHECK(lights() == 0, "lights off at the end");
	term_clear(); term_send("7\r2\r"); next_lights(3000);
	for (int i = 0; i < 6; i++) {
		if (i == 2) { term_send("2\r100\r"); }          /* the menu keeps working meanwhile */
		unsigned l = lights(); double ms = next_lights(8000) + 3; int k = i % 5;
		CHECK(l == seq[k] && ms > secs[k] * 1000 - 110 && ms < secs[k] * 1000 + 110, "Timer 1 version, state %d: %04X for %.0f ms", k + 1, l, ms);
	}
	CHECK(term_has("Address 100: 200"), "memory read while the lights run");
	ask("7\r3\r", 3000); CHECK(lights() == 0 && next_lights(6000) < 0, "stopped, lights stay off");

	puts("- option 8: clock and temperature");
	rtc_set(1, 9, 5, 7, 1, 2, 27);
	ask("8\r", 3000); CHECK(term_has("Time: 09:05:07") && term_has("Date: 01/02/2027") && term_has("Temperature: 25.25 C"), "24 h time, date, 25.25 C");
	rtc_set(1, 9, 5, 7, 1, 2, 27); rtc[2] = 0x40 | 0x20 | 0x11; rtc[0x11] = 0xF5; rtc[0x12] = 0xC0;
	ask("8\r", 3000); CHECK(term_has("Time: 23:05:07") && term_has("Temperature: -10.25 C"), "12 h mode 11 PM, -10.25 C");
	rtc_set(1, 9, 5, 7, 1, 2, 27); rtc[2] = 0x40 | 0x12; rtc[0x11] = 0xFF; rtc[0x12] = 0x80;
	ask("8\r", 3000); CHECK(term_has("Time: 00:05:07") && term_has("Temperature: -0.50 C"), "12 h mode 12 AM, -0.50 C");

	puts("- chips that do not answer");
	CHECK(i2c.starts > 0 && ee[100] == 200, "bus used: %d starts, %d stops", i2c.starts, i2c.stops);
	rtc_ok = 0; ask("8\r", 3000); CHECK(term_has("the clock does not answer"), "no clock: error message");
	ee_ok = 0; ask("2\r100\r", 9000); CHECK(term_has("the memory does not answer"), "no memory: error message");
	return report();
}
