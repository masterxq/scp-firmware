// SPDX-License-Identifier: GPL-3.0-or-later
/*
 * Sensors of the hub: requests of the AP and of the gesture engines, sampling
 * on the OS timer, conversion into the units of the host protocol and the
 * axes of the device (Android convention), calibration, events.
 *
 * Units of the events: acceleration m/s^2 * 1000, rotation deg/s * 131000
 * (rad/s * 7505747), magnetic field uT * 100, light lux, proximity: raw count
 * and distance in cm (0 near, 5 far).
 */
#include "hub.h"

#define RATE_ONCHANGE		0xffffff01u
#define RATE_UNIT		1024u		/* rates are Hz * 1024 */
#define MAG_MEAS_TICKS		(OSTIMER_HZ / 1000 * 8)	/* measurement of 6.6 ms */
#define MAG_MAX_RATE		(100 * RATE_UNIT)
#define IMU_MAX_RATE		(400 * RATE_UNIT)
#define ONCHANGE_RATE		(5 * RATE_UNIT)
#define PROX_PERIOD_MS		100
#define PROX_FAR_CM		5
#define PROX_NEAR_CM		0

/* conversion of the raw values */
#define ACCEL_LSB_PER_G		4096.0f		/* +-8 g */
#define STANDARD_GRAVITY	9.80665f
#define GYRO_LSB_PER_DPS	16.4f		/* +-2000 deg/s */
#define GYRO_UNIT_PER_DPS	131000.0f
#define MAG_LSB_PER_GAUSS	16384.0f
#define MAG_UNIT_PER_GAUSS	10000.0f	/* uT * 100 */

/* config data of the light and proximity sensors (first word: type) */
#define PS_CFG_FACTORY		0	/* high, low, cover, uncover */
#define PS_CFG_CALI_TYPE	3
#define PS_CFG_MODE		6
#define ALS_CFG_SCALE		0	/* scale * 1000 */
#define ALS_CFG_COEF		100	/* IR coefficient * 1000, lux at 1x/1 ms per count */
#define ALS_IR_COEF_X1000	1000
#define ALS_DGF			10930	/* fitted to the vendor firmware between 20 and 40 lux */
#define PS_DEFAULT_HIGH		198
#define PS_DEFAULT_LOW		143

/* axis remapping of a mounting direction: sign and source axis per output axis */
static const struct {
	int8_t sign[3];
	uint8_t map[3];
} directions[8] = {
	{ { 1, 1, 1 }, { 0, 1, 2 } },
	{ { -1, 1, 1 }, { 1, 0, 2 } },
	{ { -1, -1, 1 }, { 0, 1, 2 } },
	{ { 1, -1, 1 }, { 1, 0, 2 } },
	{ { -1, 1, -1 }, { 0, 1, 2 } },
	{ { 1, 1, -1 }, { 1, 0, 2 } },
	{ { 1, -1, -1 }, { 0, 1, 2 } },
	{ { -1, -1, -1 }, { 1, 0, 2 } },
};

struct sensor {
	uint8_t type;
	bool present;
	uint32_t req_rate[USER_NUM];	/* 0: off */
	uint64_t req_latency[USER_NUM];
	uint32_t rate;
	uint64_t latency;
	uint64_t period;		/* ticks */
	uint64_t next;			/* ticks of the next sample, TICKS_NEVER: off */
	uint8_t phase;
	bool valid;
	bool reported;			/* on-change sensors: first value sent */
	uint32_t misses;		/* samples missed in a row */
	uint64_t good;			/* ticks of the last sample, or of the start */
	struct sample last;
	int32_t cfg[6];			/* calibration data from the AP */
};

static struct sensor sensors[SENSOR_NUM] = {
	[SENSOR_ACCEL] = { .type = TYPE_ACCEL },
	[SENSOR_GYRO] = { .type = TYPE_GYRO },
	[SENSOR_MAG] = { .type = TYPE_MAG },
	[SENSOR_LIGHT] = { .type = TYPE_LIGHT },
	[SENSOR_PROX] = { .type = TYPE_PROX },
};

static struct {
	int32_t high, low, cover, uncover;
	int32_t cali_type;
	int32_t mode;
	int16_t offset;
	bool near;
	uint16_t pdata;
} ps = { .high = PS_DEFAULT_HIGH, .low = PS_DEFAULT_LOW, .mode = 1 };

static struct {
	int32_t scale_x1000;
	int32_t ir_coef_x1000;
	int32_t dgf;		/* lux at gain 1x and 1 ms integration per count */
	struct tmd_state st;
} als = { .scale_x1000 = 1000, .ir_coef_x1000 = ALS_IR_COEF_X1000, .dgf = ALS_DGF };

/*
 * Calibration of the motion sensors, in the units of the samples:
 * accel: offset added to the samples (factory calibration);
 * gyro: bias subtracted, seeded by the AP and followed while the device rests;
 * mag: hard iron offset subtracted.
 */
static struct {
	int32_t accel_offset[3];
	float gyro_bias[3];
	int32_t mag_offset[3];
	/* rest detection for the gyro bias */
	float gsum[3], gmin[3], gmax[3];
	float amin[3], amax[3];
	uint32_t count;
	uint64_t start;
} cal;

#define GYRO_REST_TICKS		((uint64_t)OSTIMER_HZ * 2)	/* rest needed for a new bias */
#define GYRO_REST_MIN_SAMPLES	20
#define GYRO_REST_SPAN		(0.6f * GYRO_UNIT_PER_DPS)	/* peak to peak while resting */
#define ACCEL_REST_SPAN		150	/* m/s^2 * 1000, peak to peak while resting */
#define GYRO_BIAS_MAX		(10.0f * GYRO_UNIT_PER_DPS)

static void gyro_rest_reset(uint64_t now)
{
	cal.count = 0;
	cal.start = now;
}

/* a new gyro bias after a rest of the device: sent to the AP as bias event */
static void gyro_rest_sample(const struct sample *smp, const float *raw)
{
	struct sample acc;
	unsigned int i;
	bool rest;

	if (!cal.count) {
		for (i = 0; i < 3; i++) {
			cal.gsum[i] = 0.0f;
			cal.gmin[i] = cal.gmax[i] = raw[i];
		}
		if (sensor_last(SENSOR_ACCEL, &acc))
			for (i = 0; i < 3; i++)
				cal.amin[i] = cal.amax[i] = (float)acc.v[i];
	}
	rest = true;
	for (i = 0; i < 3; i++) {
		cal.gsum[i] += raw[i];
		cal.gmin[i] = MIN(cal.gmin[i], raw[i]);
		cal.gmax[i] = MAX(cal.gmax[i], raw[i]);
		rest &= cal.gmax[i] - cal.gmin[i] < GYRO_REST_SPAN;
	}
	if (sensor_last(SENSOR_ACCEL, &acc))
		for (i = 0; i < 3; i++) {
			cal.amin[i] = MIN(cal.amin[i], (float)acc.v[i]);
			cal.amax[i] = MAX(cal.amax[i], (float)acc.v[i]);
			rest &= cal.amax[i] - cal.amin[i] < ACCEL_REST_SPAN;
		}
	cal.count++;
	if (!rest) {
		gyro_rest_reset(smp->ticks);
		return;
	}
	if (smp->ticks - cal.start < GYRO_REST_TICKS || cal.count < GYRO_REST_MIN_SAMPLES)
		return;
	for (i = 0; i < 3; i++) {
		float b = cal.gsum[i] / (float)cal.count;

		if (b > GYRO_BIAS_MAX || b < -GYRO_BIAS_MAX)
			break;
		cal.gyro_bias[i] = b;
	}
	if (i == 3) {
		int32_t v[3];

		for (i = 0; i < 3; i++)
			v[i] = (int32_t)cal.gyro_bias[i];
		if (sensors[SENSOR_GYRO].req_rate[USER_HOST])
			host_event(TYPE_GYRO - 1, ACTION_BIAS, smp->ticks, v, 3, 0, false);
	}
	gyro_rest_reset(smp->ticks);
}

const char *sensor_chip(enum sensor_id id)
{
	static const char * const names[SENSOR_NUM] = {
		[SENSOR_ACCEL] = "icm4n607_acc",
		[SENSOR_GYRO] = "icm4n607_gyro",
		[SENSOR_MAG] = "mmc5603",
		[SENSOR_LIGHT] = "tmd2755_l",
		[SENSOR_PROX] = "tmd2755_p",
	};

	return names[id];
}

int sensor_by_type(uint8_t type)
{
	unsigned int i;

	for (i = 0; i < SENSOR_NUM; i++)
		if (sensors[i].type == type)
			return sensors[i].present ? (int)i : -1;
	return -1;
}

/* a single failed transfer must not cost the sensors of a chip until the next start */
#define INIT_ATTEMPTS		3

static int chip_init(int (*init)(void))
{
	unsigned int i;
	int ret = -ERR_NODEV;

	for (i = 0; i < INIT_ATTEMPTS && ret; i++)
		ret = init();
	return ret;
}

static uint64_t rate_period(uint32_t rate)
{
	return udiv64((uint64_t)OSTIMER_HZ * RATE_UNIT, rate);
}

static uint32_t rate_mhz(uint32_t rate)
{
	return (uint32_t)udiv64((uint64_t)rate * 1000, RATE_UNIT);
}

/*
 * A failed switch of the chips is repeated until it succeeds. An IMU that lost
 * its setup (reset by a discharge) is off and returns no valid samples: it is
 * set up again after a time without one. Both times double with each attempt
 * in vain, up to 2^BACKOFF_MAX times.
 */
#define APPLY_RETRY_TICKS	((uint64_t)OSTIMER_HZ)
#define IMU_DEAD_TICKS		((uint64_t)OSTIMER_HZ)
#define IMU_DEAD_SAMPLES	4
#define BACKOFF_MAX		6

uint32_t sensor_retries, imu_resets;
static uint64_t apply_retry = TICKS_NEVER;
static bool imu_lost;
static unsigned int apply_backoff, imu_backoff;

/* switch the chips to what the users of all sensors want */
static int sensors_apply(void)
{
	struct sensor *a = &sensors[SENSOR_ACCEL], *g = &sensors[SENSOR_GYRO];
	int ret = 0;

	if (imu_lost) {
		ret = icm_init();
		imu_lost = ret;
	}
	if (!ret && (a->present || g->present))
		ret = icm_power(a->rate, rate_mhz(a->rate), g->rate, rate_mhz(g->rate));
	if (sensors[SENSOR_LIGHT].present || sensors[SENSOR_PROX].present) {
		int r = tmd_power(sensors[SENSOR_LIGHT].rate, sensors[SENSOR_PROX].rate);

		ret = ret ? ret : r;
	}
	if (ret) {
		apply_retry = ticks_now() + (APPLY_RETRY_TICKS << apply_backoff);
		apply_backoff = MIN(apply_backoff + 1, BACKOFF_MAX);
	} else {
		apply_retry = TICKS_NEVER;
		apply_backoff = 0;
	}
	return ret;
}

/* follow the samples of the accelerometer and the gyroscope, see IMU_DEAD_TICKS */
static void imu_watch(struct sensor *s, uint64_t now, bool ok)
{
	if (ok) {
		s->misses = 0;
		s->good = now;
		imu_backoff = 0;
		return;
	}
	if (++s->misses < IMU_DEAD_SAMPLES || now - s->good < IMU_DEAD_TICKS << imu_backoff)
		return;
	imu_resets++;
	hlog("%s: no samples, set up again\n", sensor_chip(s - sensors));
	imu_backoff = MIN(imu_backoff + 1, BACKOFF_MAX);
	sensors[SENSOR_ACCEL].misses = sensors[SENSOR_GYRO].misses = 0;
	sensors[SENSOR_ACCEL].good = sensors[SENSOR_GYRO].good = now;
	imu_lost = true;
	sensors_apply();
}

int sensor_request(enum sensor_id id, enum sensor_user user, uint32_t rate, uint64_t latency)
{
	struct sensor *s = &sensors[id];
	uint32_t old = s->rate;
	unsigned int u;

	if (!s->present)
		return -ERR_NODEV;
	if (rate == RATE_ONCHANGE || (rate && (id == SENSOR_LIGHT || id == SENSOR_PROX)))
		rate = ONCHANGE_RATE;
	if (id == SENSOR_MAG && rate > MAG_MAX_RATE)
		rate = MAG_MAX_RATE;
	if ((id == SENSOR_ACCEL || id == SENSOR_GYRO) && rate > IMU_MAX_RATE)
		rate = IMU_MAX_RATE;
	s->req_rate[user] = rate;
	s->req_latency[user] = rate ? latency : 0;

	s->rate = 0;
	s->latency = UINT64_MAX;
	for (u = 0; u < USER_NUM; u++) {
		if (!s->req_rate[u])
			continue;
		s->rate = MAX(s->rate, s->req_rate[u]);
		s->latency = MIN(s->latency, s->req_latency[u]);
	}
	if (!s->rate) {
		s->latency = 0;
		s->next = TICKS_NEVER;
		s->valid = false;
	} else {
		s->period = rate_period(s->rate);
		if (id == SENSOR_PROX)
			s->period = (uint64_t)OSTIMER_HZ / 1000 * PROX_PERIOD_MS;
		if (id == SENSOR_LIGHT)
			s->period = (uint64_t)OSTIMER_HZ / 1000 * tmd_als_period_ms();
		if (!old) {
			s->next = ticks_now() + (id == SENSOR_LIGHT ? s->period : 0);
			s->phase = 0;
			s->reported = false;
			s->misses = 0;
			s->good = ticks_now();
			if (id == SENSOR_MAG)
				mmc_set();
		}
	}
	hlog("%s: rate %u latency %u ms\n", sensor_chip(id), (unsigned int)s->rate,
	     (unsigned int)udiv64(s->latency, 1000000));
	return sensors_apply();
}

static void remap(int32_t *v, unsigned int dir)
{
	int32_t in[3] = { v[0], v[1], v[2] };
	unsigned int i;

	for (i = 0; i < 3; i++)
		v[i] = directions[dir].sign[i] * in[directions[dir].map[i]];
}

static void emit(enum sensor_id id, struct sample *smp, unsigned int n, bool to_host)
{
	struct sensor *s = &sensors[id];

	s->last = *smp;
	s->valid = true;
	if (s->req_rate[USER_HOST] && to_host)
		host_event(s->type - 1, ACTION_DATA, smp->ticks, smp->v, n, s->req_latency[USER_HOST],
			   false);
	if (s->req_rate[USER_GESTURE])
		gestures_sample(id, smp);
}

static void sample_imu(enum sensor_id id, uint64_t now)
{
	struct imu_data d;
	struct sample smp = { .ticks = now };
	unsigned int i;
	float k;
	int ret;

	ret = icm_read(&d, id == SENSOR_ACCEL, id == SENSOR_GYRO);
	imu_watch(&sensors[id], now, !ret);
	if (ret)
		return;
	for (i = 0; i < 3; i++) {
		if (id == SENSOR_ACCEL) {
			k = STANDARD_GRAVITY * 1000.0f / ACCEL_LSB_PER_G;
			smp.v[i] = (int32_t)((float)d.accel[i] * k);
		} else {
			k = GYRO_UNIT_PER_DPS / GYRO_LSB_PER_DPS;
			smp.v[i] = (int32_t)((float)d.gyro[i] * k);
		}
	}
	remap(smp.v, IMU_DIRECTION);
	if (id == SENSOR_ACCEL) {
		for (i = 0; i < 3; i++)
			smp.v[i] += cal.accel_offset[i];
		emit(id, &smp, 3, true);
		return;
	}
	/* gyro: calibrated values, then the bias in use */
	{
		float raw[3];

		for (i = 0; i < 3; i++) {
			raw[i] = (float)smp.v[i];
			smp.v[i] = (int32_t)(raw[i] - cal.gyro_bias[i]);
			smp.v[3 + i] = (int32_t)cal.gyro_bias[i];
		}
		gyro_rest_sample(&smp, raw);
	}
	emit(id, &smp, 6, true);
}

static void sample_mag(struct sensor *s, uint64_t now)
{
	struct sample smp = { .ticks = now };
	int32_t raw[3];
	unsigned int i;

	if (s->phase == 0) {
		if (!mmc_start()) {
			s->phase = 1;
			s->next = now + MAG_MEAS_TICKS;
		} else {
			s->next = now + s->period;
		}
		return;
	}
	s->phase = 0;
	s->next = now - MAG_MEAS_TICKS + s->period;
	if (mmc_read(raw))
		return;
	for (i = 0; i < 3; i++)
		smp.v[i] = (int32_t)((float)raw[i] * (MAG_UNIT_PER_GAUSS / MAG_LSB_PER_GAUSS));
	remap(smp.v, MAG_DIRECTION);
	for (i = 0; i < 3; i++)
		smp.v[i] -= cal.mag_offset[i];
	emit(SENSOR_MAG, &smp, 3, true);
}

static int32_t als_lux(const struct tmd_state *st)
{
	float counts = (float)st->ch0 - (float)st->ir * (float)als.ir_coef_x1000 / 1000.0f;
	float gain_ms = (float)st->gain_x10 / 10.0f * (float)tmd_als_atime_us() / 1000.0f;
	float lux;

	if (counts < 0.0f || gain_ms <= 0.0f)
		return 0;
	lux = counts * (float)als.dgf / gain_ms * (float)als.scale_x1000 / 1000.0f;
	return (int32_t)(lux + 0.5f);
}

static void sample_tmd(enum sensor_id id, uint64_t now)
{
	struct sensor *s = &sensors[id];
	struct sample smp = { .ticks = now };
	struct tmd_state st;

	if (tmd_read(&st, id == SENSOR_LIGHT, id == SENSOR_PROX))
		return;
	if (id == SENSOR_LIGHT) {
		als.st = st;
		smp.v[0] = als_lux(&st);
		smp.v[1] = st.ch0;
		smp.v[2] = st.ir;
		smp.v[3] = (int32_t)st.gain_x10;
		emit(id, &smp, 4, !s->reported || smp.v[0] != s->last.v[0]);
		s->reported = true;
		return;
	}
	ps.pdata = st.pdata;
	if (!ps.near && st.pdata >= ps.high)
		ps.near = true;
	else if (ps.near && st.pdata <= ps.low)
		ps.near = false;
	smp.v[0] = st.pdata;
	smp.v[1] = ps.near ? PROX_NEAR_CM : PROX_FAR_CM;
	emit(id, &smp, 2, !s->reported || smp.v[1] != s->last.v[1]);
	s->reported = true;
}

void sensors_poll(uint64_t now)
{
	unsigned int i;

	if (now >= apply_retry) {
		sensor_retries++;
		sensors_apply();
	}
	for (i = 0; i < SENSOR_NUM; i++) {
		struct sensor *s = &sensors[i];

		if (!s->rate || s->next > now)
			continue;
		if (i == SENSOR_MAG) {
			sample_mag(s, now);
			continue;
		}
		if (i == SENSOR_ACCEL || i == SENSOR_GYRO)
			sample_imu(i, now);
		else
			sample_tmd(i, now);
		s->next += s->period;
		if (s->next <= now)
			s->next = now + s->period;
	}
}

uint64_t sensors_deadline(void)
{
	uint64_t d = TICKS_NEVER;
	unsigned int i;

	for (i = 0; i < SENSOR_NUM; i++)
		if (sensors[i].rate)
			d = MIN(d, sensors[i].next);
	return d;
}

bool sensor_last(enum sensor_id id, struct sample *s)
{
	if (!sensors[id].valid)
		return false;
	*s = sensors[id].last;
	return true;
}

int sensor_get_data(enum sensor_id id, int32_t *out, unsigned int n)
{
	if (id == SENSOR_PROX && n >= 3) {
		/* data type 0: raw count, offset in the chip */
		out[0] = 0;
		out[1] = ps.offset;
		out[2] = ps.pdata;
		return 0;
	}
	if (!sensors[id].valid)
		return -ERR_IO;
	memcpy(out, sensors[id].last.v, MIN(n, 6u) * 4);
	return 0;
}

static int prox_calibrate(void)
{
	int32_t v[3];
	int ret;

	ret = tmd_calibrate_offset(&ps.offset);
	hlog("prox: crosstalk offset %d (%d)\n", ps.offset, ret);
	/* the chip may still be off */
	if (ret)
		apply_retry = MIN(apply_retry, ticks_now() + APPLY_RETRY_TICKS);
	v[0] = ret ? -1 : 0;
	v[1] = ps.offset;
	v[2] = ps.pdata;
	host_event(TYPE_PROX - 1, ACTION_CALI, ticks_now(), v, 3, 0, false);
	return ret;
}

static int config_data(enum sensor_id id, const int32_t *d, unsigned int n)
{
	unsigned int i;
	struct sensor *s = &sensors[id];

	switch (id) {
	case SENSOR_PROX:
		if (n >= 5 && d[0] == PS_CFG_FACTORY) {
			ps.high = d[1];
			ps.low = d[2];
			ps.cover = d[3];
			ps.uncover = d[4];
		} else if (n >= 2 && d[0] == PS_CFG_CALI_TYPE) {
			ps.cali_type = d[1];
		} else if (n >= 2 && d[0] == PS_CFG_MODE) {
			ps.mode = d[1];
		}
		return 0;
	case SENSOR_LIGHT:
		if (n >= 2 && d[0] == ALS_CFG_SCALE && d[1] > 0)
			als.scale_x1000 = d[1];
		else if (n >= 3 && d[0] == ALS_CFG_COEF && d[2] > 0) {
			als.ir_coef_x1000 = d[1];
			als.dgf = d[2];
		}
		return 0;
	case SENSOR_ACCEL:
		/* bias (kept), then the factory offset */
		memcpy(s->cfg, d, MIN(n, (unsigned int)ARRAY_SIZE(s->cfg)) * 4);
		if (n >= 6)
			memcpy(cal.accel_offset, d + 3, sizeof(cal.accel_offset));
		return 0;
	case SENSOR_GYRO:
		if (n >= 3)
			for (i = 0; i < 3; i++)
				cal.gyro_bias[i] = (float)d[i];
		gyro_rest_reset(ticks_now());
		return 0;
	case SENSOR_MAG:
		if (n >= 3)
			memcpy(cal.mag_offset, d, sizeof(cal.mag_offset));
		return 0;
	default:
		return 0;
	}
}

#define CMD_DISABLE		0
#define CMD_ENABLE		1
#define CMD_FLUSH		2
#define CMD_CFG_DATA		3
#define CMD_CALIBRATE		4

int sensor_config_cmd(uint8_t type, uint8_t cmd, uint32_t rate, uint64_t latency,
		      const int32_t *data, unsigned int n)
{
	int id = sensor_by_type(type);

	if (id < 0)
		return -ERR_NODEV;
	switch (cmd) {
	case CMD_DISABLE:
		return sensor_request(id, USER_HOST, 0, 0);
	case CMD_ENABLE:
		return sensor_request(id, USER_HOST, rate ? rate : ONCHANGE_RATE, latency);
	case CMD_FLUSH:
		host_event(type - 1, ACTION_FLUSH, ticks_now(), NULL, 0, 0, true);
		return 0;
	case CMD_CFG_DATA:
		return config_data(id, data, n);
	case CMD_CALIBRATE:
		if (id == SENSOR_PROX)
			return prox_calibrate();
		return 0;
	default:
		return -ERR_ARG;
	}
}

void board_eint(void)
{
	irq_disable(SCP_IRQ_EINT);
}

void sensors_init(void)
{
	unsigned int i;
	int ret;

	for (i = 0; i < SENSOR_NUM; i++)
		sensors[i].next = TICKS_NEVER;

	ret = chip_init(icm_init);
	sensors[SENSOR_ACCEL].present = !ret;
	sensors[SENSOR_GYRO].present = !ret;
	ret = i2c_init(MMC_BUS);
	if (!ret)
		ret = mmc_init();
	sensors[SENSOR_MAG].present = !ret;
	ret = chip_init(tmd_init);
	sensors[SENSOR_LIGHT].present = !ret;
	sensors[SENSOR_PROX].present = !ret;
	hlog("sensors: accel %d gyro %d mag %d light %d prox %d\n",
	     sensors[SENSOR_ACCEL].present, sensors[SENSOR_GYRO].present,
	     sensors[SENSOR_MAG].present, sensors[SENSOR_LIGHT].present,
	     sensors[SENSOR_PROX].present);
}
