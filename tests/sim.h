/* sim.h - small bench for ATmega2560 sketches, on top of simavr.
 *
 * It replaces the Proteus board: push buttons, 4x3 keypad, 4-digit 7-segment
 * display, serial terminal, signal generators, PWM timers and the I2C chips
 * (24LC64, PCA9555, DS3232) plus the Milford 4x20 serial LCD.
 * Single header: include it from exactly one .c file.
 */
#ifndef SIM_H
#define SIM_H

#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <simavr/sim_avr.h>
#include <simavr/sim_elf.h>
#include <simavr/sim_io.h>
#include <simavr/sim_interrupts.h>
#include <simavr/avr_ioport.h>
#include <simavr/avr_uart.h>
#include <simavr/avr_timer.h>

#define F_CPU_HZ 16000000ULL
#define MS(x) ((uint64_t)((x) * 16000.0))

static avr_t *avr;

/* ---- pass / fail ---------------------------------------------------- */
static int checks, failures;
#define CHECK(cond, ...) do { checks++; int ok_ = (cond); if (!ok_) failures++; \
	printf("  %s  ", ok_ ? "ok  " : "FAIL"); printf(__VA_ARGS__); printf("\n"); } while (0)
static int report(void) {
	printf("%d checks, %d failed\n", checks, failures);
	return failures ? 1 : 0;
}

/* ---- ports ---------------------------------------------------------- */
static uint16_t pin_reg(char p) {           /* data address of PINx */
	static const uint16_t r[] = { ['A']=0x20, ['B']=0x23, ['C']=0x26, ['D']=0x29, ['E']=0x2C,
		['F']=0x2F, ['G']=0x32, ['H']=0x100, ['J']=0x103, ['K']=0x106, ['L']=0x109 };
	return r[(int)p];
}
#define PIN_(p)  (avr->data[pin_reg(p)])
#define DDR_(p)  (avr->data[pin_reg(p) + 1])
#define PORT_(p) (avr->data[pin_reg(p) + 2])

static struct { uint8_t mask, val; avr_irq_t *irq[8]; } drv[128];
static const char DRIVEN[] = "BCDEGL";

/* An external circuit holds a pin at a level (kept until undrive) */
static void drive(char port, int bit, int level) {
	drv[(int)port].mask |= 1 << bit;
	if (level) drv[(int)port].val |= 1 << bit; else drv[(int)port].val &= ~(1 << bit);
}
static void apply_drives(void) {
	for (const char *p = DRIVEN; *p; p++) {
		int c = *p;
		uint8_t m = drv[c].mask & ~DDR_(c);
		uint8_t d = (PIN_(c) ^ drv[c].val) & m;
		for (int b = 0; d; b++, d >>= 1)
			if (d & 1) avr_raise_irq(drv[c].irq[b], (drv[c].val >> b) & 1);
	}
}

/* ---- terminals (UART0 = Virtual Terminal, UART3 = LCD) --------------- */
static char term[1 << 18]; static int term_n;
static char tx_q[4096]; static int tx_r, tx_w; static uint64_t tx_next;
static avr_irq_t *uart0_in;
static void term_out(struct avr_irq_t *i, uint32_t v, void *p) {
	(void)i; (void)p;
	if (term_n < (int)sizeof(term) - 1) { term[term_n++] = v; term[term_n] = 0; }
}
static void term_clear(void) { term_n = 0; term[0] = 0; }
static void term_send(const char *s) { while (*s) tx_q[tx_w++ % sizeof(tx_q)] = *s++; }
static int  term_has(const char *s) { return strstr(term, s) != NULL; }

static char lcd[4][21]; static int lcd_pos, lcd_cmd, lcd_blink;
static void lcd_out(struct avr_irq_t *i, uint32_t v, void *p) {
	(void)i; (void)p;
	static const int base[4] = { 0, 64, 20, 84 };
	if (lcd_cmd) {
		lcd_cmd = 0;
		if (v >= 128) lcd_pos = v - 128;
		else if (v == 1) { for (int r = 0; r < 4; r++) { memset(lcd[r], ' ', 20); lcd[r][20] = 0; } lcd_pos = 0; }
		else if (v == 0) lcd_pos = 0;
		else if (v == 13) lcd_blink = 1;
		else if (v == 12) lcd_blink = 0;
		return;
	}
	if (v == 0xFE) { lcd_cmd = 1; return; }
	for (int r = 0; r < 4; r++)
		if (lcd_pos >= base[r] && lcd_pos < base[r] + 20) lcd[r][lcd_pos - base[r]] = v;
	lcd_pos++;
}

/* ---- square wave generators ------------------------------------------ */
static struct { char port; int bit; double half; } gen[4]; static int gen_n;
static int gen_add(char port, int bit) {
	gen[gen_n].port = port; gen[gen_n].bit = bit; gen[gen_n].half = 0; return gen_n++;
}
static void gen_freq(int g, double hz) { gen[g].half = hz > 0 ? F_CPU_HZ / (2 * hz) : 0; }

/* ---- 4x3 keypad: rows R1..R4 = PL7..PL4, columns share D4, D3, D2 ----- */
static int key_row = -1, key_col = -1;
static void key_down(char k) {
	const char *map = "123456789*0#", *p = strchr(map, k);
	key_row = (p - map) / 3; key_col = (p - map) % 3;
}
static void key_up(void) { key_row = key_col = -1; }

/* ---- 7-segment display: PORTA segments, PL0..PL3 cathodes D4..D1 ------- */
static uint32_t seg_time[4][256];           /* cycles each pattern was lit */
static uint64_t dig_last[4], dig_gap[4];    /* last time lit / longest dark gap */
static void disp_reset(void) {
	memset(seg_time, 0, sizeof seg_time);
	for (int d = 0; d < 4; d++) { dig_last[d] = avr->cycle; dig_gap[d] = 0; }
}
static char seg_char(int s) {
	switch (s & 0x7F) {
	case 0x00: return ' '; case 0x40: return '-';
	case 0x3F: return '0'; case 0x06: return '1'; case 0x5B: return '2'; case 0x4F: return '3';
	case 0x66: return '4'; case 0x6D: return '5'; case 0x7D: return '6';
	case 0x27: case 0x07: return '7'; case 0x7F: return '8'; case 0x67: return '9';
	}
	return '?';
}
static const char *disp_text(void) {        /* D1 D2 D3 D4 as seen by the eye */
	static char out[5];
	for (int d = 0; d < 4; d++) {
		uint32_t best = 0; int s = 0;
		for (int i = 0; i < 256; i++) if (seg_time[d][i] > best) { best = seg_time[d][i]; s = i; }
		out[3 - d] = best ? seg_char(s) : ' ';
	}
	return out;
}
static double disp_gap_ms(void) {           /* worst time a digit was dark */
	uint64_t g = 0;
	for (int d = 0; d < 4; d++) if (dig_gap[d] > g) g = dig_gap[d];
	return g / 16000.0;
}

/* ---- PWM timers (simavr has no dual-slope mode, so modelled here) ------ */
typedef struct {
	avr_timer_t *t; int n; char pin_port[3]; int pin_bit[3];
	uint16_t a, b, icr, ocr[3]; int wide, dirty;
	int slope, com[3]; uint32_t top, pre, lat[3];
	uint64_t t0, last, high[3], win0; uint32_t rise[3]; int lvl[3];
} pwm_t;
static pwm_t pwm[2]; static int pwm_n;
static void pwm_write(struct avr_t *a, avr_io_addr_t addr, uint8_t v, void *p) {
	a->data[addr] = v; ((pwm_t *)p)->dirty = 1;
}
static uint32_t pwm_rd(pwm_t *w, uint16_t r) { return avr->data[r] | (w->wide ? avr->data[r + 1] << 8 : 0); }
static void pwm_hook(pwm_t *w, uint16_t r) {
	avr->io[AVR_DATA_TO_IO(r)].w.c = pwm_write; avr->io[AVR_DATA_TO_IO(r)].w.param = w;
}
static pwm_t *pwm_model(int n) {            /* take timer n (2, 3 or 4) over */
	pwm_t *w = &pwm[pwm_n++]; w->n = n; w->wide = n != 2;
	for (avr_io_t *io = avr->io_port; io; io = io->next)
		if (io->kind && !strcmp(io->kind, "timer") && ((avr_timer_t *)io)->name == '0' + n) w->t = (avr_timer_t *)io;
	uint16_t base = n == 2 ? 0xB0 : n == 3 ? 0x90 : 0xA0;
	w->a = base; w->b = base + 1;
	if (w->wide) { w->icr = base + 6; for (int i = 0; i < 3; i++) w->ocr[i] = base + 8 + 2 * i; }
	else { w->ocr[0] = 0xB3; w->ocr[1] = 0xB4; }
	int regs = w->wide ? 14 : 5;
	for (int i = 0; i < regs; i++) if (i != 3 || !w->wide) pwm_hook(w, base + i);
	return w;
}
static void pwm_config(pwm_t *w) {
	uint8_t A = avr->data[w->a], B = avr->data[w->b];
	static const int div[2][8] = { {0,1,8,64,256,1024,0,0}, {0,1,8,32,64,128,256,1024} };
	uint32_t pre = div[!w->wide][B & 7], top = 0; int slope = 0;
	if (w->wide) {
		int m = (A & 3) | ((B >> 1) & 0x0C);
		static const int fixed[4] = { 0, 255, 511, 1023 };
		if (m == 8 || m == 10) { slope = 2; top = pwm_rd(w, w->icr); }
		else if (m == 9 || m == 11) { slope = 2; top = pwm_rd(w, w->ocr[0]); }
		else if (m >= 1 && m <= 3) { slope = 2; top = fixed[m]; }
		else if (m == 14) { slope = 1; top = pwm_rd(w, w->icr); }
		else if (m == 15) { slope = 1; top = pwm_rd(w, w->ocr[0]); }
		else if (m >= 5 && m <= 7) { slope = 1; top = fixed[m - 4]; }
	} else {
		int m = (A & 3) | ((B >> 1) & 4);
		slope = (m & 3) == 1 ? 2 : (m & 3) == 3 ? 1 : 0;
		top = m & 4 ? pwm_rd(w, w->ocr[0]) : 255;
	}
	for (int i = 0; i < 3; i++) w->com[i] = (A >> (6 - 2 * i)) & 3;
	if (pre != w->pre || slope != w->slope) { w->t0 = w->last = avr->cycle; for (int i = 0; i < 3; i++) if (w->ocr[i]) w->lat[i] = pwm_rd(w, w->ocr[i]); }
	/* ICRn is TOP: the capture unit must be off (ICP4 is PL0, a display cathode) */
	if (w->wide) w->t->mode.top = avr_timer_wgm_reg_icr;
	w->pre = pre; w->slope = slope; w->top = top; w->dirty = 0;
}
static uint32_t pwm_period(pwm_t *w) { return w->slope == 2 ? 2 * w->top : w->top + 1; }
static void pwm_step(pwm_t *w, uint64_t dt) {
	if (w->dirty) pwm_config(w);
	int run = w->pre && w->slope && w->top;
	uint32_t ph = 0, per = 1;
	if (run) {
		per = pwm_period(w);
		uint64_t c0 = (w->last - w->t0) / w->pre, c1 = (avr->cycle - w->t0) / w->pre;
		uint32_t p0 = c0 % per; ph = c1 % per;
		if (c1 != c0) {
			if (ph < p0) for (int i = 0; i < 3; i++) if (w->ocr[i]) w->lat[i] = pwm_rd(w, w->ocr[i]); /* OCR is double buffered */
			uint32_t up = w->lat[0], dn = per - up;
			for (uint64_t c = c0 + 1; c <= c1; c++) {
				uint32_t q = c % per;
				if (q == up || (w->slope == 2 && q == dn % per)) avr_raise_interrupt(avr, &w->t->comp[0].interrupt);
			}
		}
		w->last = avr->cycle;
	}
	for (int i = 0; i < 3; i++) {
		int l = 0;
		if (run && w->ocr[i] && (w->com[i] & 2)) {
			l = w->slope == 2 ? (w->lat[i] >= w->top || ph < w->lat[i] || ph > per - w->lat[i] - (w->lat[i] == 0)) : ph <= w->lat[i];
			if (w->lat[i] == 0 && w->slope == 2) l = 0;
			if (w->com[i] == 3) l = !l;
		}
		if (l) w->high[i] += dt;
		if (l && !w->lvl[i]) w->rise[i]++;
		w->lvl[i] = l;
	}
}
static void pwm_window(pwm_t *w) { memset(w->high, 0, sizeof w->high); memset(w->rise, 0, sizeof w->rise); w->win0 = avr->cycle; }
static double pwm_duty(pwm_t *w, int ch) { return 100.0 * w->high[ch] / (avr->cycle - w->win0); }
static double pwm_hz(pwm_t *w) { return w->pre && w->slope && w->top ? (double)F_CPU_HZ / w->pre / pwm_period(w) : 0; }

/* ---- I2C chips on the bit-banged bus ----------------------------------- */
/* SCL-out PG5, SDA-out PG2, SCL-in PG1, SDA-in PG0 (open collector bus)    */
static struct {
	int on, scl, sda, low;                  /* bus state, slave pulls SDA low */
	int active, dev, tx, bit, acking, first; uint8_t sh;
	int starts, stops, nacks;
} i2c;
static uint8_t ee[8192], ee_page[32]; static int ee_ptr, ee_cnt, ee_n, ee_ok = 1; static uint64_t ee_busy; static uint8_t ee_mask[4];
static int ee_page_base, ee_writes;
static uint8_t pca[8] = {0xFF,0xFF,0xFF,0xFF,0,0,0xFF,0xFF}, pca_in0 = 0xFF, pca_seen = 0xFF; static int pca_cmd, pca_cnt, pca_ok = 1;
static uint8_t rtc[0x14]; static int rtc_ptr, rtc_cnt, rtc_ok = 1; static uint64_t rtc_t0;
static int bcd(int v) { return v / 10 * 16 + v % 10; }
static int unbcd(int v) { return (v >> 4) * 10 + (v & 15); }
static void rtc_set(int dow, int hh, int mm, int ss, int d, int m, int y) {
	rtc[0] = bcd(ss); rtc[1] = bcd(mm); rtc[2] = bcd(hh); rtc[3] = dow; rtc[4] = bcd(d); rtc[5] = bcd(m); rtc[6] = bcd(y);
	rtc_t0 = avr->cycle;
}
static void rtc_tick(void) {
	while (avr->cycle - rtc_t0 >= F_CPU_HZ) {
		rtc_t0 += F_CPU_HZ;
		int s = unbcd(rtc[0]) + 1, m = unbcd(rtc[1]), h = unbcd(rtc[2] & 0x3F);
		if (s == 60) { s = 0; if (++m == 60) { m = 0; if (++h == 24) { h = 0; rtc[3] = rtc[3] % 7 + 1; rtc[4] = bcd(unbcd(rtc[4]) + 1); } } }
		rtc[0] = bcd(s); rtc[1] = bcd(m); if (!(rtc[2] & 0x40)) rtc[2] = bcd(h);
	}
}
static uint8_t pca_get(int r) {
	if (r == 0) { uint8_t v = (pca_in0 & pca[6]) | (pca[2] & ~pca[6]); pca_seen = pca_in0; return v; }
	return pca[r];
}
static int dev_addr(int a) {                /* ACK the address byte? */
	i2c.dev = a & 0xFE; i2c.tx = a & 1; i2c.first = 1;
	if (i2c.dev == 0xA0) { if (!ee_ok || avr->cycle < ee_busy) return 0; if (!i2c.tx) { ee_cnt = 0; ee_n = 0; memset(ee_mask, 0, 4); } return 1; }
	if (i2c.dev == 0x40) { if (!i2c.tx) pca_cnt = 0; return pca_ok; }
	if (i2c.dev == 0xD0) { if (!i2c.tx) rtc_cnt = 0; return rtc_ok; }
	return 0;
}
static int dev_put(uint8_t v) {
	if (i2c.dev == 0xA0) {
		if (ee_cnt == 0) ee_ptr = (v & 0x1F) << 8;
		else if (ee_cnt == 1) { ee_ptr |= v; ee_page_base = ee_ptr & ~31; }
		else { int o = ee_ptr & 31; ee_page[o] = v; ee_mask[o >> 3] |= 1 << (o & 7); ee_ptr = ee_page_base | ((o + 1) & 31); ee_n++; }
		ee_cnt++;
	} else if (i2c.dev == 0x40) {
		if (pca_cnt++ == 0) pca_cmd = v & 7;
		else { if (pca_cmd >= 2) pca[pca_cmd] = v; pca_cmd ^= 1; }
	} else {
		if (rtc_cnt++ == 0) { rtc_ptr = v; rtc_tick(); }
		else { rtc[rtc_ptr % 0x14] = v; if (rtc_ptr == 0) rtc_t0 = avr->cycle; rtc_ptr++; }
	}
	return 1;
}
static uint8_t dev_get(void) {
	if (i2c.dev == 0xA0) { uint8_t v = ee[ee_ptr]; ee_ptr = (ee_ptr + 1) & 8191; return v; }
	if (i2c.dev == 0x40) { uint8_t v = pca_get(pca_cmd); pca_cmd ^= 1; return v; }
	return rtc[rtc_ptr++ % 0x14];
}
static void dev_stop(void) {
	if (i2c.dev == 0xA0 && !i2c.tx && ee_n) {
		for (int o = 0; o < 32; o++) if (ee_mask[o >> 3] >> (o & 7) & 1) ee[ee_page_base | o] = ee_page[o];
		ee_busy = avr->cycle + MS(5); ee_writes++; ee_n = 0;
	}
}
static void i2c_step(void) {
	int scl = !(DDR_('G') & 0x20) || (PORT_('G') & 0x20), m = !(DDR_('G') & 0x04) || (PORT_('G') & 0x04);
	int sda = m && !i2c.low;
	if (scl && i2c.scl && sda != i2c.sda) {
		if (!sda) { i2c.active = 1; i2c.starts++; i2c.bit = 0; i2c.acking = 0; i2c.tx = 0; i2c.first = -1; i2c.sh = 0; ee_n = 0; }
		else { if (i2c.active >= 0) i2c.stops++; dev_stop(); i2c.active = 0; }
	} else if (scl && !i2c.scl && i2c.active == 1) {            /* rising edge: sample */
		if (!i2c.tx || i2c.first == -1) { if (!i2c.acking) { i2c.sh = i2c.sh << 1 | sda; i2c.bit++; } }
		else if (i2c.first == 3) { if (sda) i2c.active = 2; }   /* master NACK: last byte */
	} else if (!scl && i2c.scl && i2c.active) {                 /* falling edge: drive */
		if (i2c.active == 2) i2c.low = 0;
		else if (i2c.first == -1 || !i2c.tx || i2c.acking) {
			if (i2c.acking) {
				i2c.acking = 0; i2c.low = 0; i2c.bit = 0;
				if (i2c.tx) { i2c.sh = dev_get(); i2c.low = !(i2c.sh & 0x80); i2c.bit = 1; }
			} else if (i2c.bit == 8) {
				int ack = i2c.first == -1 ? dev_addr(i2c.sh) : dev_put(i2c.sh);
				if (ack) { i2c.acking = 1; i2c.low = 1; } else { if (i2c.dev != 0xA0 || !ee_ok || avr->cycle >= ee_busy) i2c.nacks++; i2c.active = 2; } /* a busy EEPROM is not an error */
			}
		} else if (i2c.bit < 8) { i2c.low = !(i2c.sh >> (7 - i2c.bit) & 1); i2c.bit++; if (i2c.bit == 8) i2c.first = 2; }
		else if (i2c.first == 2) { i2c.low = 0; i2c.first = 3; }   /* release for the master ACK */
		else { i2c.first = 1; i2c.sh = dev_get(); i2c.low = !(i2c.sh & 0x80); i2c.bit = 1; }
	}
	i2c.scl = scl; i2c.sda = m && !i2c.low;
	drive('G', 1, scl); drive('G', 0, i2c.sda);
	drive('D', 1, !((pca_in0 ^ pca_seen) & pca[6]));            /* INT' -> pin 20 */
}

/* ---- pulse counters on two output pins ---------------------------------- */
static struct { char port; int bit, lvl; uint32_t rise; uint64_t high; } mon[3]; static int mon_n;
static int mon_add(char port, int bit) { mon[mon_n].port = port; mon[mon_n].bit = bit; return mon_n++; }

/* ---- main loop ----------------------------------------------------------- */
static void sim_step(void) {
	uint64_t t = avr->cycle;
	int st = avr_run(avr);
	if (st == cpu_Done || st == cpu_Crashed) { printf("CPU stopped (state %d)\n", st); exit(2); }
	uint64_t dt = avr->cycle - t;
	for (int g = 0; g < gen_n; g++)
		drive(gen[g].port, gen[g].bit, gen[g].half ? (int)((uint64_t)(avr->cycle / gen[g].half) & 1) : 0);
	uint8_t l = PORT_('L');
	for (int r = 0; r < 4; r++) drive('L', 7 - r, !(r == key_row && !(l >> key_col & 1)));
	if (i2c.on) i2c_step();
	apply_drives();
	for (int i = 0; i < pwm_n; i++) pwm_step(&pwm[i], dt);
	for (int d = 0; d < 4; d++) if ((DDR_('L') >> d & 1) && !(l >> d & 1)) {
		if (avr->cycle - dig_last[d] > dig_gap[d]) dig_gap[d] = avr->cycle - dig_last[d];
		dig_last[d] = avr->cycle; seg_time[d][PORT_('A')] += dt;
	}
	for (int i = 0; i < mon_n; i++) {
		int v = PORT_(mon[i].port) >> mon[i].bit & 1;
		if (v) mon[i].high += dt;
		if (v && !mon[i].lvl) mon[i].rise++;
		mon[i].lvl = v;
	}
	if (tx_r != tx_w && avr->cycle >= tx_next) {                /* 9600 baud */
		avr_raise_irq(uart0_in, tx_q[tx_r++ % sizeof(tx_q)]); tx_next = avr->cycle + MS(1.1);
	}
}
static void run_ms(double ms) { uint64_t end = avr->cycle + MS(ms); while (avr->cycle < end) sim_step(); }
static int run_until(const char *text, double max_ms) {         /* wait for terminal text */
	uint64_t end = avr->cycle + MS(max_ms); int seen = -1;
	while (avr->cycle < end) { sim_step(); if (term_n != seen) { seen = term_n; if (term_has(text)) return 1; } }
	return 0;
}
static const char *show(double ms) { disp_reset(); run_ms(ms); return disp_text(); }
static void press(char port, int bit, double ms) { drive(port, bit, 0); run_ms(ms); drive(port, bit, 1); run_ms(30); }
static void type_keys(const char *k) { for (; *k; k++) { key_down(*k); run_ms(60); key_up(); run_ms(60); } }

static void sim_logger(struct avr_t *a, const int level, const char *f, va_list ap) { (void)a; if (level <= LOG_ERROR) vfprintf(stderr, f, ap); }
static void sim_start(const char *elf) {
	elf_firmware_t fw; memset(&fw, 0, sizeof fw);
	avr_global_logger_set(sim_logger);
	if (elf_read_firmware(elf, &fw)) { printf("cannot read %s\n", elf); exit(2); }
	avr = avr_make_mcu_by_name("atmega2560");
	avr_init(avr); avr->frequency = F_CPU_HZ; avr->log = LOG_ERROR;
	fw.frequency = F_CPU_HZ; avr_load_firmware(avr, &fw);
	for (const char *p = DRIVEN; *p; p++)
		for (int b = 0; b < 8; b++) drv[(int)*p].irq[b] = avr_io_getirq(avr, AVR_IOCTL_IOPORT_GETIRQ(*p), b);
	uint32_t fl = 0;
	avr_ioctl(avr, AVR_IOCTL_UART_SET_FLAGS('0'), &fl); avr_ioctl(avr, AVR_IOCTL_UART_SET_FLAGS('3'), &fl);
	uart0_in = avr_io_getirq(avr, AVR_IOCTL_UART_GETIRQ('0'), UART_IRQ_INPUT);
	avr_irq_register_notify(avr_io_getirq(avr, AVR_IOCTL_UART_GETIRQ('0'), UART_IRQ_OUTPUT), term_out, NULL);
	avr_irq_register_notify(avr_io_getirq(avr, AVR_IOCTL_UART_GETIRQ('3'), UART_IRQ_OUTPUT), lcd_out, NULL);
	for (int b = 3; b < 8; b++) drive('C', b, 1);               /* buttons released */
	i2c.scl = i2c.sda = 1;
	for (int r = 0; r < 4; r++) { memset(lcd[r], ' ', 20); lcd[r][20] = 0; }
	disp_reset();
}

/* Switch the board off and on: the I2C chips keep their data */
static void sim_restart(const char *elf) {
	uint8_t ob = drv['B'].mask, ov = drv['B'].val;
	ee_busy = rtc_t0 = tx_next = 0; term_clear();
	memset(&i2c, 0, sizeof i2c); i2c.on = 1;
	sim_start(elf);
	drv['B'].mask = ob; drv['B'].val = ov;
}

/* Buttons of the board (PORTC): pins 30, 31, 32, 33, 34 */
#define B_RIGHT 'C', 7
#define B_DOWN  'C', 6
#define B_LEFT  'C', 5
#define B_ENTER 'C', 4
#define B_UP    'C', 3

#endif
