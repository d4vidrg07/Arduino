/* Lab 2: counter, frequency meter and Timer 4 PWM (modes 5 and 6, DC motor) */
#include "sim.h"

static pwm_t *t4;
static double d(int ch) { pwm_window(t4); run_ms(50); return pwm_duty(t4, ch); }
#define NEAR(x, y) ((x) > (y) - 0.6 && (x) < (y) + 0.6)

int main(int argc, char **argv) {
	sim_start(argv[1]);
	t4 = pwm_model(4);                    /* OC4A pin 6, OC4B pin 7, OC4C pin 8 */
	int p13 = mon_add('B', 7);
	CHECK(run_until("Entrar opcion: ", 2000) && term_has("5.- ") && term_has("6.- "), "menu with options 5 and 6");
	run_ms(50);
	CHECK(d(0) == 0 && mon[p13].rise == 0, "Timer 4 stopped at start");

	puts("- mode 5: Timer 4, mode 8, N = 8, TOP = ICR4");
	term_send("5"); run_ms(100);
	CHECK(t4->slope == 2 && t4->top == 2000 && t4->pre == 8, "dual slope, TOP %u, N %u -> %.0f Hz (T = 2 ms)", t4->top, t4->pre, pwm_hz(t4));
	double a = d(0), b = pwm_duty(t4, 1), c = pwm_duty(t4, 2);
	CHECK(NEAR(a, 50) && NEAR(b, 10) && NEAR(c, 25), "OC4A %.1f%%  OC4B %.1f%%  OC4C %.1f%%", a, b, c);
	CHECK(t4->rise[0] >= 24 && t4->rise[0] <= 26, "OC4A: %u pulses in 50 ms", t4->rise[0]);
	uint32_t r = mon[p13].rise; uint64_t h = mon[p13].high; run_ms(100); r = mon[p13].rise - r; h = mon[p13].high - h;
	CHECK(r >= 98 && r <= 102, "pin 13: %u pulses in 100 ms (two compare matches per period), %.1f us wide", r, h / 16.0 / r);
	for (int i = 2; i <= 10; i++) press(B_LEFT, 60);
	b = d(1); CHECK(NEAR(b, 100), "PLEFT x9: OC4B %.1f%%", b);
	press(B_LEFT, 60); b = d(1); CHECK(NEAR(b, 100), "PLEFT again stays at the top: %.1f%%", b);
	press(B_RIGHT, 60); b = d(1); CHECK(NEAR(b, 90), "PRIGHT: %.1f%%", b);
	for (int i = 0; i < 10; i++) press(B_RIGHT, 60);
	b = d(1); CHECK(b == 0, "PRIGHT x10 stops at %.1f%%", b);
	CHECK(!strcmp(show(100), "0000"), "display keeps the counter: '%s'", disp_text());

	puts("- mode 6: DC motor (OC4C = speed, pin 10 = direction)");
	term_send("6"); run_ms(100);
	c = d(2); CHECK(NEAR(c, 20), "starts at %.1f%%", c);
	press(B_UP, 60); c = d(2); CHECK(NEAR(c, 30), "PUP: %.1f%%", c);
	for (int i = 0; i < 8; i++) press(B_UP, 60);
	c = d(2); CHECK(NEAR(c, 100), "PUP x8 stops at %.1f%%", c);
	for (int i = 0; i < 11; i++) press(B_DOWN, 60);
	c = d(2); CHECK(c == 0, "PDOWN x11 stops at %.1f%%", c);
	int dir = PORT_('B') >> 4 & 1; press(B_ENTER, 60); int dir2 = PORT_('B') >> 4 & 1; press(B_ENTER, 60);
	CHECK(dir != dir2 && dir == (PORT_('B') >> 4 & 1), "PENTER toggles pin 10: %d -> %d -> %d", dir, dir2, PORT_('B') >> 4 & 1);

	puts("- leaving the exam modes");
	term_send("1"); run_ms(100); r = mon[p13].rise;
	a = d(0); CHECK(a == 0 && mon[p13].rise == r, "Timer 4 stopped, no more pulses");
	CHECK(!strcmp(show(100), " 000"), "the counter did not move: '%s'", disp_text());
	press(B_RIGHT, 60); press(B_UP, 60); CHECK(!strcmp(show(100), " 002"), "buttons work as before: '%s'", disp_text());
	type_keys("45#"); CHECK(!strcmp(show(100), " 045"), "keypad works: '%s'", disp_text());
	int g = gen_add('E', 7); gen_freq(g, 500); term_send("4"); run_ms(1500);
	CHECK(!strcmp(show(20), "0500") || !strcmp(disp_text(), "0499"), "frequency meter works: '%s'", disp_text());
	return report();
}
