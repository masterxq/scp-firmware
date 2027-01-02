// SPDX-License-Identifier: GPL-3.0-or-later
/*
 * PC test bench of the sensor drivers: sensors.c, icm.c and tmd2755.c of
 * board/lisbon compiled unchanged for the host against register models of the
 * ICM-4N607 and the TMD2755, with injected bus errors and chip resets.
 *
 *   sensor-bench          run all cases, exit 1 if one fails
 *   sensor-bench trace    bus writes of a run without errors, to compare versions
 *
 * Each case runs in its own process with fresh drivers. A case "every
 * transfer" repeats its run with the 1st, 2nd, ... transfer of the phase under
 * test failing once, both before and after the chip took the data, and compares
 * the registers with those of a run without errors.
 */
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/wait.h>
#include <unistd.h>

#include "hub.h"

#define RATE(hz)		((hz) * 1024u)
#define RATE_ONCHANGE		0xffffff01u
#define STEP			(OSTIMER_HZ / 200)	/* main loop: 5 ms */

static uint64_t now_ticks = OSTIMER_HZ;
static uint8_t icm[128], tmd[256];
static bool trace;
static bool dead_imu;

/* light on the sensor: counts at gain 16x */
static unsigned int light = 20;
#define XTALK			372	/* proximity count without the offset */
#define XTALK_OFFSET		12
#define PDATA_CALIBRATED	36

/* ---- fault injection ---- */
static int fail_at = -1;	/* transfer that fails, counted from arm() */
static bool fail_after;		/* the chip takes the data, the error comes afterwards */
static int transfers;
static bool armed, fired;

static void arm(void)
{
	armed = true;
	transfers = 0;
}

static bool faulty(void)
{
	if (!armed || transfers++ != fail_at)
		return false;
	fired = true;
	return true;
}

/* ---- events ---- */
static unsigned int accel_events, gyro_events, prox_near, prox_events;
static int lux_min, lux_max;

void host_event(uint8_t handle, uint8_t action, uint64_t ticks, const int32_t *data,
		unsigned int n, uint64_t latency_ns, bool wake)
{
	(void)ticks;
	(void)n;
	(void)latency_ns;
	(void)wake;
	if (action != ACTION_DATA)
		return;
	switch (handle + 1) {
	case TYPE_ACCEL:
		accel_events++;
		break;
	case TYPE_GYRO:
		gyro_events++;
		break;
	case TYPE_PROX:
		prox_events++;
		prox_near += data[1] == 0;
		break;
	case TYPE_LIGHT:
		lux_min = MIN(lux_min, data[0]);
		lux_max = MAX(lux_max, data[0]);
		break;
	}
}

void gestures_sample(enum sensor_id id, const struct sample *s)
{
	(void)s;
	if (id == SENSOR_ACCEL)
		accel_events++;
	else
		gyro_events++;
}

/* ---- services of the chip part ---- */
uint32_t i2c_errors, spi_errors, spi_retries;

void hlog(const char *fmt, ...)
{
	(void)fmt;
}

uint64_t ticks_now(void)
{
	return now_ticks;
}

uint64_t udiv64(uint64_t n, uint32_t d)
{
	return n / d;
}

void udelay(uint32_t us)
{
	now_ticks += (uint64_t)us * (OSTIMER_HZ / 1000000);
}

void mdelay(uint32_t ms)
{
	udelay(ms * 1000);
}

void irq_disable(unsigned int irq)
{
	(void)irq;
}

int mmc_init(void)
{
	return 0;
}

int mmc_start(void)
{
	return 0;
}

int mmc_read(int32_t *raw)
{
	raw[0] = raw[1] = raw[2] = 0;
	return 0;
}

int mmc_set(void)
{
	return 0;
}

/* ---- ICM-4N607 ---- */
static void icm_reset(void)
{
	memset(icm, 0, sizeof(icm));
	icm[0x01] = 0x04;
	icm[0x20] = icm[0x21] = 0x06;
	icm[0x23] = 0x31;
	icm[0x24] = 0x41;
	icm[0x2b] = 0x10;
	icm[0x36] = 0x91;
	icm[0x75] = 0x60;
}

static uint8_t icm_reg(uint8_t reg)
{
	/* data registers of a sensor that is off: 0x8000 */
	if (reg >= 0x0b && reg < 0x11)
		return (icm[0x1f] & 3) == 3 ? 0x01 : reg & 1 ? 0x80 : 0;
	if (reg >= 0x11 && reg < 0x17)
		return (icm[0x1f] >> 2 & 3) == 3 ? 0x01 : reg & 1 ? 0x80 : 0;
	return icm[reg];
}

int spi_init(unsigned int bus)
{
	(void)bus;
	return 0;
}

int spi_xfer(unsigned int bus, const uint8_t *tx, uint8_t *rx, unsigned int len)
{
	bool fail = faulty() || dead_imu;
	unsigned int i;

	(void)bus;
	if (fail && (!fail_after || dead_imu))
		return -ERR_TIMEOUT;
	if (tx[0] & 0x80) {
		for (i = 1; rx && i < len; i++)
			rx[i] = icm_reg((tx[0] & 0x7f) + i - 1);
	} else {
		if (trace)
			printf("%llu spi %02x %02x\n", (unsigned long long)now_ticks, tx[0], tx[1]);
		if (tx[0] == 0x02 && tx[1] & 0x10)
			icm_reset();
		else
			icm[tx[0]] = tx[1];
	}
	return fail ? -ERR_TIMEOUT : 0;
}

/* ---- TMD2755 ---- */
static void tmd_reset(void)
{
	memset(tmd, 0, sizeof(tmd));
	tmd[0x82] = 0x1f;
	tmd[0x8d] = 0x50;
	tmd[0x8e] = 0x8f;
	tmd[0x8f] = 0x32;
	tmd[0x90] = 0x20;
	tmd[0x91] = 0x68;
	tmd[0x93] = 0x50;
	tmd[0xaa] = 0x2a;
	tmd[0xab] = 0x01;
	tmd[0xae] = 0x3f;
	tmd[0xd9] = 0x50;
}

static void tmd_results(void)
{
	unsigned int gain = tmd[0x91] & 0x1f, ch0, pdata;

	ch0 = tmd[0x80] & 2 ? light << (gain - 5) : 0;
	ch0 = MIN(ch0, 55 * 1024u - 1);
	pdata = !(tmd[0x80] & 4) ? 0 : tmd[0xc0] == XTALK_OFFSET ? PDATA_CALIBRATED : XTALK;
	tmd[0x95] = (uint8_t)ch0;
	tmd[0x96] = (uint8_t)(ch0 >> 8);
	tmd[0x99] = (uint8_t)(pdata >> 2);
	tmd[0x9a] = pdata & 3;
}

int i2c_init(unsigned int bus)
{
	(void)bus;
	return 0;
}

int i2c_read_reg(unsigned int bus, uint8_t addr, uint8_t reg, uint8_t *buf, unsigned int len)
{
	(void)bus;
	(void)addr;
	if (faulty())
		return -ERR_TIMEOUT;
	tmd_results();
	memcpy(buf, tmd + reg, len);
	return 0;
}

int i2c_write_reg(unsigned int bus, uint8_t addr, uint8_t reg, uint8_t val)
{
	bool fail = faulty();

	(void)bus;
	(void)addr;
	if (fail && !fail_after)
		return -ERR_TIMEOUT;
	if (trace)
		printf("%llu i2c %02x %02x\n", (unsigned long long)now_ticks, reg, val);
	if (reg == 0x94) {
		tmd[reg] &= ~val;
	} else if (reg == 0xd7) {
		tmd[0xc0] = XTALK_OFFSET;
		tmd[0xc1] = 0;
		tmd[0x94] |= 0x08;
	} else {
		tmd[reg] = val;
	}
	return fail ? -ERR_TIMEOUT : 0;
}

/* ---- runs ---- */
static void run_ms(unsigned int ms)
{
	uint64_t end = now_ticks + (uint64_t)ms * (OSTIMER_HZ / 1000);

	while (now_ticks < end) {
		sensors_poll(now_ticks);
		now_ticks += STEP;
	}
}

static void start(void)
{
	int16_t offset;
	bool faults = armed;

	icm_reset();
	tmd_reset();
	sensors_init();
	/* a failed calibration is the matter of the AP */
	armed = false;
	tmd_calibrate_offset(&offset);
	armed = faults;
}

static void imu_on(void)
{
	sensor_request(SENSOR_ACCEL, USER_GESTURE, RATE(100), 0);
	sensor_request(SENSOR_GYRO, USER_GESTURE, RATE(25), 0);
}

/* every phase leaves the chips in the state under test, after the time a repair may take */
static void phase_init(void)
{
	arm();
	start();
	armed = false;
	imu_on();
	sensor_request(SENSOR_PROX, USER_HOST, RATE_ONCHANGE, 0);
	run_ms(8000);
}

static void phase_imu_on(void)
{
	start();
	arm();
	imu_on();
	armed = false;
	run_ms(1200);
}

static void phase_imu_off(void)
{
	start();
	imu_on();
	run_ms(100);
	arm();
	sensor_request(SENSOR_ACCEL, USER_GESTURE, 0, 0);
	sensor_request(SENSOR_GYRO, USER_GESTURE, 0, 0);
	armed = false;
	run_ms(1200);
}

static void phase_imu_reset(void)
{
	start();
	imu_on();
	run_ms(1000);
	icm_reset();
	arm();
	run_ms(6000);
}

static void phase_gyro_on(void)
{
	start();
	sensor_request(SENSOR_GYRO, USER_GESTURE, RATE(12), 0);
	run_ms(1000);
}

static void phase_gyro_reset(void)
{
	start();
	sensor_request(SENSOR_GYRO, USER_GESTURE, RATE(12), 0);
	run_ms(1000);
	icm_reset();
	arm();
	run_ms(6000);
}

static void phase_tmd_on(void)
{
	start();
	arm();
	sensor_request(SENSOR_PROX, USER_HOST, RATE_ONCHANGE, 0);
	sensor_request(SENSOR_LIGHT, USER_HOST, RATE_ONCHANGE, 0);
	armed = false;
	run_ms(1200);
}

static void phase_light_on(void)
{
	start();
	sensor_request(SENSOR_LIGHT, USER_HOST, RATE_ONCHANGE, 0);
	run_ms(1200);
}

static void phase_tmd_off(void)
{
	start();
	sensor_request(SENSOR_PROX, USER_HOST, RATE_ONCHANGE, 0);
	run_ms(1000);
	arm();
	sensor_request(SENSOR_PROX, USER_HOST, 0, 0);
	armed = false;
	run_ms(1200);
}

static void phase_tmd_reset(void)
{
	start();
	sensor_request(SENSOR_PROX, USER_HOST, RATE_ONCHANGE, 0);
	run_ms(1000);
	tmd_reset();
	arm();
	run_ms(10000);
}

static void phase_tmd_reset_off(void)
{
	start();
	tmd_reset();
	arm();
	sensor_request(SENSOR_PROX, USER_HOST, RATE_ONCHANGE, 0);
	run_ms(10000);
}

static void phase_tmd_reset_off_light(void)
{
	start();
	tmd_reset();
	arm();
	sensor_request(SENSOR_LIGHT, USER_HOST, RATE_ONCHANGE, 0);
	run_ms(12000);
}

static void phase_calibrate(void)
{
	int16_t offset;

	start();
	sensor_request(SENSOR_PROX, USER_HOST, RATE_ONCHANGE, 0);
	run_ms(1000);
	arm();
	tmd_calibrate_offset(&offset);
	armed = false;
	/* a failed calibration is reported to the AP, the sensor has to run on */
	run_ms(4000);
}

/* ---- cases ---- */
struct result {
	bool fired;
	int transfers;
	uint8_t icm[128], tmd[256];
	unsigned int accel, gyro;
};

static void in_child(void (*phase)(void), int k, bool after, struct result *r)
{
	int fd[2], st;
	pid_t pid;

	memset(r, 0, sizeof(*r));
	fflush(stdout);
	if (pipe(fd))
		exit(2);
	pid = fork();
	if (!pid) {
		fail_at = k;
		fail_after = after;
		phase();
		r->fired = fired;
		r->transfers = transfers;
		/* samples of the last half second */
		armed = false;
		accel_events = gyro_events = 0;
		run_ms(500);
		r->accel = accel_events;
		r->gyro = gyro_events;
		tmd[0x94] = 0;
		memset(tmd + 0x95, 0, 6);
		memcpy(r->icm, icm, sizeof(icm));
		memcpy(r->tmd, tmd, sizeof(tmd));
		if (write(fd[1], r, sizeof(*r)) != sizeof(*r))
			_exit(2);
		_exit(0);
	}
	close(fd[1]);
	if (read(fd[0], r, sizeof(*r)) != sizeof(*r))
		exit(2);
	close(fd[0]);
	waitpid(pid, &st, 0);
}

static int failures;

static void verdict(const char *name, int bad, int runs, const char *first)
{
	printf("%-4s %-34s %d of %d runs wrong%s%s\n", bad ? "FAIL" : "ok", name, bad, runs,
	       bad ? ", first: " : "", bad ? first : "");
	failures += !!bad;
}

/* reference: the phase "want" without errors (the same phase if NULL) */
static void every_transfer(const char *name, void (*phase)(void), void (*want)(void))
{
	struct result ref, r;
	char first[128] = "";
	int k, n, after, bad = 0, runs = 0;

	in_child(want ? want : phase, -1, false, &ref);
	in_child(phase, -1, false, &r);
	n = MIN(r.transfers, 400);
	for (after = 0; after < 2; after++)
		for (k = -1; k < n; k++) {
			unsigned int i;
			char what[96] = "";

			if (k < 0 && after)
				continue;
			in_child(phase, k, after, &r);
			runs++;
			for (i = 0; i < 128 && !what[0]; i++)
				if (r.icm[i] != ref.icm[i])
					snprintf(what, sizeof(what), "ICM %02x is %02x, not %02x", i,
						 r.icm[i], ref.icm[i]);
			for (i = 0; i < 256 && !what[0]; i++)
				if (r.tmd[i] != ref.tmd[i])
					snprintf(what, sizeof(what), "TMD %02x is %02x, not %02x", i,
						 r.tmd[i], ref.tmd[i]);
			if (!what[0] && (!r.accel != !ref.accel || !r.gyro != !ref.gyro))
				snprintf(what, sizeof(what), "no samples");
			if (!what[0])
				continue;
			if (!bad++)
				snprintf(first, sizeof(first), "transfer %d%s: %s", k,
					 after ? " (taken)" : "", what);
		}
	verdict(name, bad, runs, first);
}

static void check(const char *name, int (*test)(void))
{
	int st = 0;
	pid_t pid;

	fflush(stdout);
	pid = fork();
	if (!pid)
		_exit(test());
	waitpid(pid, &st, 0);
	verdict(name, st ? 1 : 0, 1, "see the source");
}

/* a reset while the sensor is off must not report an object when it is switched on */
static int test_no_false_near(void)
{
	start();
	tmd_reset();
	sensor_request(SENSOR_PROX, USER_HOST, RATE_ONCHANGE, 0);
	run_ms(5000);
	return prox_near || !prox_events;
}

/* each failing transfer while the gain follows a change of the light */
static int test_gain(void)
{
	int k;

	for (k = 0; k < 40; k++) {
		int st;

		if (!fork()) {
			int soll;

			light = 3000;
			start();
			sensor_request(SENSOR_LIGHT, USER_HOST, RATE_ONCHANGE, 0);
			run_ms(3000);
			light = 20;
			lux_min = 1 << 30;
			lux_max = 0;
			fail_at = k;
			arm();
			run_ms(6000);
			/* counts * 1.093 / (16 * 150.12 ms) per count at 16x */
			soll = (int)(20 * 10930.0 / (16 * 150.12) + 0.5);
			_exit(lux_max && (lux_min < soll / 2 || lux_max > soll * 2));
		}
		wait(&st);
		if (st)
			return 1;
	}
	return 0;
}

/* an IMU that does not answer: a bounded number of attempts, and back when it answers again */
static int test_dead_imu(void)
{
	start();
	imu_on();
	run_ms(1000);
	dead_imu = true;
	run_ms(100000);
	dead_imu = false;
	icm_reset();
	run_ms(70000);
	accel_events = gyro_events = 0;
	run_ms(1000);
	return !accel_events || !gyro_events;
}

static void run_trace(void)
{
	trace = true;
	start();
	imu_on();
	run_ms(2000);
	sensor_request(SENSOR_ACCEL, USER_HOST, RATE(50), 0);
	sensor_request(SENSOR_PROX, USER_HOST, RATE_ONCHANGE, 0);
	run_ms(8000);
	sensor_request(SENSOR_LIGHT, USER_HOST, RATE_ONCHANGE, 0);
	run_ms(3000);
	light = 3000;
	run_ms(3000);
	light = 20;
	run_ms(3000);
	sensor_request(SENSOR_PROX, USER_HOST, 0, 0);
	sensor_request(SENSOR_LIGHT, USER_HOST, 0, 0);
	sensor_request(SENSOR_ACCEL, USER_HOST, 0, 0);
	run_ms(1000);
	sensor_request(SENSOR_LIGHT, USER_HOST, RATE_ONCHANGE, 0);
	sensor_request(SENSOR_ACCEL, USER_GESTURE, 0, 0);
	sensor_request(SENSOR_GYRO, USER_GESTURE, 0, 0);
	run_ms(6000);
}

int main(int argc, char **argv)
{
	if (argc > 1 && !strcmp(argv[1], "trace")) {
		run_trace();
		return 0;
	}
	every_transfer("start, every transfer", phase_init, NULL);
	every_transfer("imu on, every transfer", phase_imu_on, NULL);
	every_transfer("imu off, every transfer", phase_imu_off, NULL);
	every_transfer("imu reset, every transfer", phase_imu_reset, phase_imu_on);
	every_transfer("imu reset, gyro alone", phase_gyro_reset, phase_gyro_on);
	check("imu silent for 100 s", test_dead_imu);
	every_transfer("light/prox on, every transfer", phase_tmd_on, NULL);
	every_transfer("prox off, every transfer", phase_tmd_off, NULL);
	every_transfer("prox reset, every transfer", phase_tmd_reset, phase_calibrate);
	every_transfer("prox reset while off", phase_tmd_reset_off, phase_calibrate);
	every_transfer("light reset while off", phase_tmd_reset_off_light, phase_light_on);
	check("no false near after a reset", test_no_false_near);
	every_transfer("calibration, every transfer", phase_calibrate, NULL);
	check("light gain, every transfer", test_gain);
	return failures ? 1 : 0;
}
