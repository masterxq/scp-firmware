// SPDX-License-Identifier: GPL-3.0-or-later
/*
 * Main loop of the SCP sensor hub firmware: messages of the AP, sensor
 * sampling, gesture detection and the event FIFO, then WFI until the next
 * deadline or interrupt.
 */
#include "hub.h"
#include "regs.h"

void sys_init(void);

/* where the AP finds the log ring (SRAM offsets), sent with LOGGER_INIT */
struct logger_info {
	uint32_t dram_addr;
	uint32_t buf_addr;
	uint32_t start_addr;
	uint32_t end_addr;
	uint32_t buf_maxlen;
};

static uint8_t msg[IPI_PAYLOAD];
static uint64_t next_stat;
static uint32_t deep_sleeps;

#define POLL_TICKS		(OSTIMER_HZ / 50)
#define SLEEP_MIN_TICKS		(OSTIMER_HZ / 200)	/* 5 ms */
#define STAT_TICKS		((uint64_t)OSTIMER_HZ * 10)
/* the loop runs at least every POLL_TICKS; far longer means it hangs */
#define WDT_SECONDS		10

void main(void)
{
	uint32_t ready = SCP_SRAM_SIZE, id, len;
	struct logger_info li = {
		.dram_addr = (uint32_t)(uintptr_t)&log_ring.dram_addr,
		.buf_addr = (uint32_t)(uintptr_t)log_ring.buf,
		.start_addr = (uint32_t)(uintptr_t)&log_ring.start,
		.end_addr = (uint32_t)(uintptr_t)&log_ring.end,
		.buf_maxlen = sizeof(log_ring.buf),
	};

#ifdef WDT_TEST_STOP_S
	uint64_t started = ticks_now();
#endif

	log_init();
	hlog("resources: ap %x bus %x sys %x secure %x clk en %x spi bck %x bclk %x\n",
	     REG32(SCP_CFG_BASE + 0x04), REG32(SCP_CFG_BASE + 0x08), REG32(SCP_CFG_BASE + 0xe4),
	     REG32(SCP_CFG_BASE + 0xe0), REG32(SCP_CLK_EN), REG32(SCP_CLK_SPI_BCK),
	     REG32(SCP_CLK_BASE + 0x48));
	hlog("scp hub firmware %u, clk sel %x div %x gate %x\n", FW_VERSION,
	     (unsigned int)REG32(SCP_CLK_SEL), (unsigned int)REG32(SCP_CLK_DIV_SEL),
	     (unsigned int)REG32(SCP_CLK_GATE));
	/* restarted here: it may still run from an earlier firmware */
	wdt_start(WDT_SECONDS);
	REG32(SCP_AP_RESOURCE) = AP_RESOURCE_ACTIVE;
	sys_init();
	ipi_init();
	irq_check();
	__asm volatile("cpsie i");
	ipi_send(IPI_READY, &ready, sizeof(ready), 100000);
	ipi_send(IPI_LOGGER_INIT, &li, sizeof(li), 100000);

	host_init();
	sensors_init();
	gestures_init();

	for (;;) {
		uint64_t now, deadline;
		uint32_t flags;

#ifdef WDT_TEST_STOP_S
		/* test build: let the watchdog expire this long after the start */
		if (ticks_now() - started < (uint64_t)OSTIMER_HZ * WDT_TEST_STOP_S)
			wdt_kick();
#else
		wdt_kick();
#endif
		ipi_check();
		while (ipi_poll(&id, msg, &len))
			host_ipi(id, msg, len);
		now = ticks_now();
		sensors_poll(now);
		gestures_poll(now);
		host_poll(now);

		deadline = MIN(MIN(sensors_deadline(), gestures_deadline()), host_deadline());
		/* fallback polling of the request registers */
		deadline = MIN(deadline, ticks_now() + POLL_TICKS);
		if (ticks_now() >= next_stat) {
			next_stat = ticks_now() + STAT_TICKS;
			hlog("stat: ipi tx %u busy %u rx %u drop %u irq %u polled %u awake %u/%u i2c %u spi %u/%u stack %u rxq %u tmd %u deep %u\n",
			     ipi_stats[0], ipi_stats[1], ipi_stats[2], ipi_stats[3], ipi_irqs,
			     polled_ipis, awake_requests, polled_awake, i2c_errors, spi_errors, spi_retries, stack_used(), ipi_rx_max, tmd_resets, deep_sleeps);
		}
		if (deadline <= ticks_now())
			continue;
		flags = irq_save();
		if (!wake_flags && wfi_usable) {
			bool deep = deadline - ticks_now() > SLEEP_MIN_TICKS;

			timer_arm(deadline);
			/* longer pauses: sleep mode of the SCP, resources of the AP side released */
			if (deep) {
				REG32(SCP_AP_RESOURCE) = 0;
				REG32(SCP_CLK_SLEEP_CTRL) |= EN_SLEEP_CTRL;
				deep_sleeps++;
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
}
