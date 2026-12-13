/* SPDX-License-Identifier: GPL-3.0-or-later */
/*
 * MT6785 SCP: services of the chip part for the board firmware (start, IPI,
 * time and timers, watchdog, sleep, log ring, SCP I2C/SPI, libc subset).
 *
 * The chip part owns reset_entry, the vector table and the interrupt
 * handlers; the board part provides main() and board_eint().
 */
#ifndef CHIP_H
#define CHIP_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "regs.h"

#define ARRAY_SIZE(a)		(sizeof(a) / sizeof((a)[0]))
#define MIN(a, b)		((a) < (b) ? (a) : (b))
#define MAX(a, b)		((a) > (b) ? (a) : (b))

#define TICKS_NEVER		UINT64_MAX

#define ERR_TIMEOUT		1
#define ERR_NACK		2
#define ERR_ARG			3
#define ERR_IO			4
#define ERR_NODEV		5
#define ERR_AGAIN		6

/* ---- libc subset (sys.c) ---- */
void *memset(void *s, int c, size_t n);
void *memcpy(void *d, const void *s, size_t n);
int memcmp(const void *a, const void *b, size_t n);
size_t strlen(const char *s);

/* ---- system (sys.c) ---- */
static inline void dsb(void)
{
	__asm volatile("dsb sy" ::: "memory");
}

static inline uint32_t irq_save(void)
{
	uint32_t primask;

	__asm volatile("mrs %0, primask\n cpsid i" : "=r"(primask) :: "memory");
	return primask;
}

static inline void irq_restore(uint32_t primask)
{
	__asm volatile("msr primask, %0" :: "r"(primask) : "memory");
}

void irq_enable(unsigned int irq);
void irq_disable(unsigned int irq);

uint64_t udiv64(uint64_t n, uint32_t d);
uint64_t ticks_now(void);		/* 13 MHz OS timer */
uint64_t ticks_to_ns(uint64_t ticks);
uint64_t ns_to_ticks(uint64_t ns);
uint32_t cycles(void);
void udelay(uint32_t us);
void mdelay(uint32_t ms);
void timer_arm(uint64_t deadline);	/* wake the main loop at this tick */
void wdt_start(uint32_t seconds);
void wdt_kick(void);
void timer_irq(void);
void sys_init(void);
void clock_init(void);			/* oscillators, core and bus clocks (clock.c) */
extern uint32_t clock_mhz;		/* core clock */
extern volatile uint32_t wake_flags;
#define WAKE_TIMER		BIT(0)
#define WAKE_IPI		BIT(1)
#define WAKE_EINT		BIT(2)

/* AP physical address to an SCP address through the remap windows, 0 if not mapped */
uint32_t ap_to_scp(uint32_t ap);

void log_init(void);
void hlog(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
extern struct log_ring {
	uint32_t dram_addr;	/* AP writes the DRAM log address here (unused) */
	uint32_t start;
	uint32_t end;
	char buf[4096];
} log_ring;

/* ---- IPI (ipi.c) ---- */
#define IPI_LOGGER_INIT		4
#define IPI_SENSOR		8
#define IPI_READY		12
#define IPI_CHRE		24
#define IPI_CHREX		25
#define IPI_ERROR_INFO		31
#define IPI_PAYLOAD		272

void ipi_init(void);
int ipi_send(uint32_t id, const void *data, uint32_t len, uint32_t wait_us);
bool ipi_poll(uint32_t *id, uint8_t *buf, uint32_t *len);
void ipi_irq(void);
void infra_irq(void);
extern uint32_t ipi_stats[4];	/* sent, busy, received, dropped */
extern uint32_t ipi_irqs, awake_requests, polled_ipis, polled_awake, ipi_rx_max;
void ipi_check(void);
uint32_t stack_used(void);
void irq_check(void);
extern bool wfi_usable;

/* ---- buses (i2c.c, spi.c) ---- */
int i2c_init(unsigned int bus);
int i2c_xfer(unsigned int bus, uint8_t addr, const uint8_t *w, unsigned int wlen,
	     uint8_t *r, unsigned int rlen);
int i2c_read_reg(unsigned int bus, uint8_t addr, uint8_t reg, uint8_t *buf, unsigned int len);
int i2c_write_reg(unsigned int bus, uint8_t addr, uint8_t reg, uint8_t val);
int spi_init(unsigned int bus);
int spi_xfer(unsigned int bus, const uint8_t *tx, uint8_t *rx, unsigned int len);
extern uint32_t i2c_errors, spi_errors, spi_retries;

/* ---- provided by the board part, besides main() ---- */
void board_eint(void);			/* SCP_IRQ_EINT */

/* ---- start and idle of the main loop of the board part ---- */

/* where the AP finds the log ring (SRAM offsets), sent with LOGGER_INIT */
struct logger_info {
	uint32_t dram_addr;
	uint32_t buf_addr;
	uint32_t start_addr;
	uint32_t end_addr;
	uint32_t buf_maxlen;
};

/*
 * Bring the chip up for the main loop: log, watchdog (restarted here: it may
 * still run from an earlier firmware), resources, timers, IPI, interrupts.
 */
static inline __attribute__((always_inline)) void chip_start(unsigned int version,
							     uint32_t wdt_seconds)
{
	log_init();
	hlog("resources: ap %x bus %x sys %x secure %x clk en %x spi bck %x bclk %x\n",
	     REG32(SCP_CFG_BASE + 0x04), REG32(SCP_CFG_BASE + 0x08), REG32(SCP_CFG_BASE + 0xe4),
	     REG32(SCP_CFG_BASE + 0xe0), REG32(SCP_CLK_EN), REG32(SCP_CLK_SPI_BCK),
	     REG32(SCP_CLK_BASE + 0x48));
	hlog("scp hub firmware %u, clk sel %x div %x gate %x\n", version,
	     (unsigned int)REG32(SCP_CLK_SEL), (unsigned int)REG32(SCP_CLK_DIV_SEL),
	     (unsigned int)REG32(SCP_CLK_GATE));
	wdt_start(wdt_seconds);
	REG32(SCP_AP_RESOURCE) = AP_RESOURCE_ACTIVE;
	sys_init();
	ipi_init();
	irq_check();
	__asm volatile("cpsie i");
}

/* log ring for LOGGER_INIT, sent after READY (which carries the SRAM size) */
#define LOGGER_INFO { \
	.dram_addr = (uint32_t)(uintptr_t)&log_ring.dram_addr, \
	.buf_addr = (uint32_t)(uintptr_t)log_ring.buf, \
	.start_addr = (uint32_t)(uintptr_t)&log_ring.start, \
	.end_addr = (uint32_t)(uintptr_t)&log_ring.end, \
	.buf_maxlen = sizeof(log_ring.buf), \
}

/* pauses at least this long run in the sleep mode of the SCP */
#define SLEEP_MIN_TICKS		(OSTIMER_HZ / 200)	/* 5 ms */

/*
 * Wait for an interrupt or the deadline (OS timer ticks, still ahead), unless an
 * interrupt came since the last call. Longer pauses run in the sleep mode of
 * the SCP with the resources of the AP side released; each of them counts in
 * *deep_sleeps.
 */
static inline __attribute__((always_inline)) void chip_idle(uint64_t deadline,
							    uint32_t *deep_sleeps)
{
	uint32_t flags = irq_save();

	if (!wake_flags && wfi_usable) {
		bool deep = deadline - ticks_now() > SLEEP_MIN_TICKS;

		timer_arm(deadline);
		if (deep) {
			REG32(SCP_AP_RESOURCE) = 0;
			REG32(SCP_CLK_SLEEP_CTRL) |= EN_SLEEP_CTRL;
			(*deep_sleeps)++;
		}
		__asm volatile("dsb\n wfi");
		if (deep) {
			REG32(SCP_CLK_SLEEP_CTRL) &= ~EN_SLEEP_CTRL;
			REG32(SCP_AP_RESOURCE) = AP_RESOURCE_ACTIVE;
		}
	}
	wake_flags = 0;
	irq_restore(flags);
}

#endif
