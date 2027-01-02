// SPDX-License-Identifier: GPL-3.0-or-later
/*
 * Main loop of the SCP sensor hub firmware: messages of the AP, sensor
 * sampling, gesture detection and the event FIFO, then WFI until the next
 * deadline or interrupt.
 */
#include "hub.h"

static uint8_t msg[IPI_PAYLOAD];
static uint64_t next_stat;
static uint32_t deep_sleeps;

#define POLL_TICKS		(OSTIMER_HZ / 50)
#define STAT_TICKS		((uint64_t)OSTIMER_HZ * 10)
/* the loop runs at least every POLL_TICKS; far longer means it hangs */
#define WDT_SECONDS		10

void main(void)
{
	uint32_t ready = SCP_SRAM_SIZE, id, len;
	struct logger_info li = LOGGER_INFO;

#ifdef WDT_TEST_STOP_S
	uint64_t started = ticks_now();
#endif

	chip_start(FW_VERSION, WDT_SECONDS);
	ipi_send(IPI_READY, &ready, sizeof(ready), 100000);
	ipi_send(IPI_LOGGER_INIT, &li, sizeof(li), 100000);

	host_init();
	sensors_init();
	gestures_init();

	for (;;) {
		uint64_t deadline;
		uint64_t now;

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
			hlog("stat: ipi tx %u busy %u rx %u drop %u irq %u polled %u awake %u i2c %u spi %u/%u stack %u rxq %u tmd %u deep %u imu %u retry %u\n",
			     ipi_stats[0], ipi_stats[1], ipi_stats[2], ipi_stats[3], ipi_irqs,
			     polled_ipis, awake_requests, i2c_errors, spi_errors, spi_retries, stack_used(), ipi_rx_max, tmd_resets, deep_sleeps,
			     imu_resets, sensor_retries);
		}
		if (deadline <= ticks_now())
			continue;
		chip_idle(deadline, &deep_sleeps);
	}
}
