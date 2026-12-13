// SPDX-License-Identifier: GPL-3.0-or-later
/*
 * Interrupts, time, the wakeup timer, the log ring and a small libc subset.
 */
#include <stdarg.h>

#include "chip.h"

#define WAKE_TIMER_N		0

volatile uint32_t wake_flags;

void *memset(void *s, int c, size_t n)
{
	uint8_t *p = s;

	while (n--)
		*p++ = (uint8_t)c;
	return s;
}

void *memcpy(void *d, const void *s, size_t n)
{
	uint8_t *dp = d;
	const uint8_t *sp = s;

	while (n--)
		*dp++ = *sp++;
	return d;
}

/* the compiler may call the EABI names for struct copies */
void __aeabi_memcpy(void *d, const void *s, size_t n)
{
	memcpy(d, s, n);
}
void __aeabi_memcpy4(void *d, const void *s, size_t n) __attribute__((alias("__aeabi_memcpy")));
void __aeabi_memcpy8(void *d, const void *s, size_t n) __attribute__((alias("__aeabi_memcpy")));

void __aeabi_memset(void *s, size_t n, int c)
{
	memset(s, c, n);
}

void __aeabi_memclr(void *s, size_t n)
{
	memset(s, 0, n);
}
void __aeabi_memclr4(void *s, size_t n) __attribute__((alias("__aeabi_memclr")));
void __aeabi_memclr8(void *s, size_t n) __attribute__((alias("__aeabi_memclr")));

int memcmp(const void *a, const void *b, size_t n)
{
	const uint8_t *pa = a, *pb = b;

	for (; n; n--, pa++, pb++)
		if (*pa != *pb)
			return *pa - *pb;
	return 0;
}

size_t strlen(const char *s)
{
	size_t n = 0;

	while (s[n])
		n++;
	return n;
}

/* ---- interrupts: NVIC line = SCP interrupt number ---- */

void irq_enable(unsigned int irq)
{
	/* the line may end a sleep of the SCP */
	if (irq < 32)
		REG32(SCP_INTC_WAKEUP) |= BIT(irq);
	else
		REG32(SCP_INTC_WAKEUP_MSB) |= BIT(irq - 32);
	REG8(NVIC_IPR(irq)) = 0x80;
	REG32(NVIC_ISER(irq / 32)) = BIT(irq % 32);
}

void irq_disable(unsigned int irq)
{
	REG32(NVIC_ICER(irq / 32)) = BIT(irq % 32);
}

/* ---- time ---- */

/* 64 by 32 bit division without the runtime library */
uint64_t udiv64(uint64_t n, uint32_t d)
{
	uint64_t q = 0, r = 0;
	int i;

	if (!(n >> 32))
		return (uint32_t)n / d;
	for (i = 63; i >= 0; i--) {
		r = (r << 1) | ((n >> i) & 1);
		if (r >= d) {
			r -= d;
			q |= 1ull << i;
		}
	}
	return q;
}

uint64_t ticks_now(void)
{
	uint32_t hi, lo, hi2;

	do {
		hi = REG32(SCP_OSTIMER_VAL_H);
		lo = REG32(SCP_OSTIMER_VAL_L);
		hi2 = REG32(SCP_OSTIMER_VAL_H);
	} while (hi != hi2);
	return ((uint64_t)hi << 32) | lo;
}

/* 13 MHz: ns = ticks * 1000 / 13 */
uint64_t ticks_to_ns(uint64_t ticks)
{
	return udiv64(ticks * 1000, 13);
}

uint64_t ns_to_ticks(uint64_t ns)
{
	return udiv64(ns * 13, 1000);
}

uint32_t cycles(void)
{
	return REG32(DWT_CYCCNT);
}

void udelay(uint32_t us)
{
	uint64_t end = ticks_now() + (uint64_t)us * (OSTIMER_HZ / 1000000);

	while (ticks_now() < end)
		;
}

void mdelay(uint32_t ms)
{
	udelay(ms * 1000);
}

/*
 * Wakeup timer: a down counter on the 32 kHz clock, so it also runs while the
 * system clock is off. The main loop checks its deadlines against the OS timer
 * itself; the timer only has to end the WFI.
 */
void timer_arm(uint64_t deadline)
{
	uint64_t now = ticks_now(), d;
	uint32_t n = WAKE_TIMER_N;
	uint32_t count;

	REG32(SCP_TIMER_EN(n)) &= ~TIMER_ENABLE;
	REG32(SCP_TIMER_IRQ_CTRL(n)) |= TIMER_IRQ_CLEAR;
	if (deadline == TICKS_NEVER)
		return;
	d = deadline > now ? deadline - now : 0;
	if (d > (uint64_t)OSTIMER_HZ * 3600)
		d = (uint64_t)OSTIMER_HZ * 3600;
	/* round up: wake after the deadline, not before */
	count = (uint32_t)udiv64(d * TIMER_32K_HZ + OSTIMER_HZ - 1, OSTIMER_HZ);
	if (!count)
		count = 1;
	REG32(SCP_TIMER_EN(n)) = (REG32(SCP_TIMER_EN(n)) & ~TIMER_CLK_MASK) | TIMER_CLK_32K;
	REG32(SCP_TIMER_RESET_VAL(n)) = count;
	REG32(SCP_TIMER_IRQ_CTRL(n)) |= TIMER_IRQ_ENABLE;
	REG32(SCP_TIMER_EN(n)) |= TIMER_ENABLE;
}

void timer_irq(void)
{
	uint32_t n = WAKE_TIMER_N;

	REG32(SCP_TIMER_EN(n)) &= ~TIMER_ENABLE;
	REG32(SCP_TIMER_IRQ_CTRL(n)) |= TIMER_IRQ_CLEAR;
	wake_flags |= WAKE_TIMER;
}

static void timer_init(void)
{
	unsigned int n;

	REG32(SCP_CLK_GATE) |= CG_TIMER_M | CG_TIMER_B;
	REG32(SCP_OSTIMER_CON) |= OSTIMER_EN;
	for (n = 0; n < 6; n++) {
		REG32(SCP_TIMER_EN(n)) &= ~TIMER_ENABLE;
		REG32(SCP_TIMER_IRQ_CTRL(n)) = TIMER_IRQ_CLEAR;
	}
	irq_enable(SCP_IRQ_TIMER0 + WAKE_TIMER_N);
}

/* ---- remap windows ---- */

uint32_t ap_to_scp(uint32_t ap)
{
	static const struct {
		uint32_t reg;
		uint8_t shift;
		uint8_t window;
	} win[] = {
		{ SCP_REMAP_CFG1, 0, 0x8 }, { SCP_REMAP_CFG1, 8, 0x9 },
		{ SCP_REMAP_CFG1, 16, 0xa }, { SCP_REMAP_CFG1, 24, 0xb },
		{ SCP_REMAP_CFG0, 0, 0x2 }, { SCP_REMAP_CFG0, 8, 0x3 },
		{ SCP_REMAP_CFG0, 16, 0x6 }, { SCP_REMAP_CFG0, 24, 0x7 },
	};
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(win); i++)
		if (((REG32(win[i].reg) >> win[i].shift) & 0x3f) == ap >> SCP_REMAP_SHIFT)
			return ((uint32_t)win[i].window << SCP_REMAP_SHIFT) |
			       (ap & SCP_REMAP_OFFSET_MASK);
	return 0;
}

/* ---- log ring in SRAM, read by the AP (start, end, buf as told with LOGGER_INIT) ---- */

struct log_ring log_ring;

static void log_putc(char c)
{
	uint32_t e = log_ring.end;

	log_ring.buf[e] = c;
	e = (e + 1) % sizeof(log_ring.buf);
	if (e == log_ring.start)
		log_ring.start = (log_ring.start + 1) % sizeof(log_ring.buf);
	log_ring.end = e;
}

static void log_puts(const char *s)
{
	while (*s)
		log_putc(*s++);
}

static void log_num(uint32_t v, unsigned int base, int width, bool neg)
{
	char tmp[12];
	int n = 0;

	do {
		uint32_t d = v % base;

		tmp[n++] = (char)(d < 10 ? '0' + d : 'a' + d - 10);
		v /= base;
	} while (v);
	if (neg)
		tmp[n++] = '-';
	while (width-- > n)
		log_putc(base == 16 ? '0' : ' ');
	while (n)
		log_putc(tmp[--n]);
}

void log_init(void)
{
	log_ring.start = 0;
	log_ring.end = 0;
}

void hlog(const char *fmt, ...)
{
	uint64_t ms = udiv64(ticks_now(), OSTIMER_HZ / 1000);
	uint32_t flags = irq_save();
	va_list ap;

	log_putc('[');
	log_num((uint32_t)ms, 10, 8, false);
	log_puts("] ");
	va_start(ap, fmt);
	for (; *fmt; fmt++) {
		int width = 0;

		if (*fmt != '%') {
			log_putc(*fmt);
			continue;
		}
		fmt++;
		while (*fmt >= '0' && *fmt <= '9')
			width = width * 10 + *fmt++ - '0';
		while (*fmt == 'l')
			fmt++;
		switch (*fmt) {
		case 'd': {
			int v = va_arg(ap, int);

			log_num(v < 0 ? -(uint32_t)v : (uint32_t)v, 10, width, v < 0);
			break;
		}
		case 'u':
			log_num(va_arg(ap, unsigned int), 10, width, false);
			break;
		case 'x':
			log_num(va_arg(ap, unsigned int), 16, width, false);
			break;
		case 's':
			log_puts(va_arg(ap, const char *));
			break;
		case 'c':
			log_putc((char)va_arg(ap, int));
			break;
		default:
			log_putc(*fmt);
			break;
		}
	}
	va_end(ap);
	irq_restore(flags);
}

/* (re)start the watchdog with a timeout in seconds; stops one left by an earlier firmware */
void wdt_start(uint32_t seconds)
{
	uint32_t timeout = MIN(seconds * WDT_HZ, WDT_TIMEOUT);

	REG32(SCP_WDT_CFG) = timeout;
	REG32(SCP_WDT_CFG) = timeout | WDT_EN;
	REG32(SCP_WDT_KICK) = WDT_KICK;
}

void wdt_kick(void)
{
	REG32(SCP_WDT_KICK) = WDT_KICK;
}

/* the windows the firmware uses: DRAM of the AP at 0x8xxxxxxx, AP registers at 0xaxxxxxxx */
static void remap_init(void)
{
	static const uint8_t win[][2] = { { 0x8, 0x8 }, { 0xa, 0x1 } };
	uint32_t v = REG32(SCP_REMAP_CFG1);
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(win); i++)
		v = (v & ~(REMAP_FIELD_MASK << REMAP_CFG1_SHIFT(win[i][0]))) |
		    (uint32_t)win[i][1] << REMAP_CFG1_SHIFT(win[i][0]);
	REG32(SCP_REMAP_CFG1) = v;
}

void sys_init(void)
{
	remap_init();
	timer_init();
	clock_init();
}

static void irq_regs_log(const char *what)
{
	hlog("%s: intc st %x en %x out %x wk %x / %x %x %x %x nvic en %x %x pend %x %x sleep %x\n",
	     what, REG32(SCP_INTC_STATUS), REG32(SCP_INTC_ENABLE), REG32(SCP_INTC_OUTPUT),
	     REG32(SCP_INTC_WAKEUP), REG32(SCP_INTC_STATUS_MSB), REG32(SCP_INTC_ENABLE_MSB),
	     REG32(SCP_INTC_OUTPUT_MSB), REG32(SCP_INTC_WAKEUP_MSB), REG32(NVIC_ISER(0)),
	     REG32(NVIC_ISER(1)), REG32(NVIC_ISPR(0)), REG32(NVIC_ISPR(1)),
	     REG32(SCP_CLK_SLEEP_CTRL));
}

/* fire the wake timer with interrupts masked and see where its request arrives */
static bool timer_reaches_nvic(const char *what)
{
	uint32_t flags = irq_save();
	uint32_t ctrl;
	bool ok;

	timer_arm(ticks_now() + OSTIMER_HZ / 1000);
	mdelay(3);
	ctrl = REG32(SCP_TIMER_IRQ_CTRL(WAKE_TIMER_N));
	ok = REG32(NVIC_ISPR(0)) & BIT(SCP_IRQ_TIMER0 + WAKE_TIMER_N);
	hlog("%s: timer ctrl %x val %x nvic %d\n", what, ctrl,
	     REG32(SCP_TIMER_VAL(WAKE_TIMER_N)), ok);
	irq_regs_log(what);
	timer_irq();
	REG32(NVIC_ICPR(0)) = BIT(SCP_IRQ_TIMER0 + WAKE_TIMER_N);
	irq_restore(flags);
	return ok;
}

bool wfi_usable;

/*
 * The interrupt path of this SCP is checked at the start: without a timer
 * request at the NVIC the main loop polls instead of waiting in WFI.
 */
void irq_check(void)
{
	irq_regs_log("irq start");
	wfi_usable = timer_reaches_nvic("timer");
	if (!wfi_usable) {
		REG32(SCP_INTC_ENABLE) |= BIT(SCP_IRQ_TIMER0 + WAKE_TIMER_N) | BIT(SCP_IRQ_IPC0);
		REG32(SCP_INTC_ENABLE_MSB) |= BIT(SCP_IRQ_INFRA - 32);
		wfi_usable = timer_reaches_nvic("timer intc-en");
	}
	/* plain core sleep in WFI until the sleep handshake is in place */
	REG32(SCP_CLK_SLEEP_CTRL) &= ~(EN_SLEEP_CTRL | SPM_SLEEP_MODE);
	hlog("irq: wfi %d\n", wfi_usable);
}
