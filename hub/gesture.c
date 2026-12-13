// SPDX-License-Identifier: GPL-3.0-or-later
/*
 * Gesture sensors (Android sensor types 27 and 73..82). Both detectors work on
 * the mean of the samples over fixed periods, so they see the same input at
 * every rate the sensors run at.
 *
 * camgest (76): two twists of the wrist, i.e. three half turns about the
 * long axis (y) in alternating directions. A half turn counts once the
 * rotation of its samples at or above TWIST_COUNT_DPS adds up to
 * TWIST_HALF_DEG, one sample reached TWIST_PEAK_DPS and it lasted at least
 * TWIST_MIN_PERIODS; each half turn has to follow the previous one within
 * TWIST_MAX_PERIODS. The event carries the duration and the position of the
 * device before the last half turn (gravity along y, thresholds from the
 * parameter block).
 *
 * chopchop (77): a chopping movement across the screen (x): three peaks of
 * the acceleration along x with alternating signs, each within max_gap of
 * the previous one; the first and the third reach the first threshold, the
 * middle one the second threshold, a share of the first peak and more than
 * a share of the acceleration along y. While such a movement is followed,
 * the gyroscope runs and the turn about the long axis may not exceed
 * max_turn (twisting is not chopping). After an event, max_gap passes before
 * the next movement is followed.
 *
 * The other types are accepted and stay silent. Parameter blocks (config
 * data command) are 32-bit words, floats as IEEE 754 single precision.
 */
#include "hub.h"
#include "regs.h"

#define TYPE_ORIENT		27
#define TYPE_FIRST		73
#define TYPE_LAST		82
#define TYPE_CAMGEST		76
#define TYPE_CHOPCHOP		77

#define CMD_DISABLE		0
#define CMD_ENABLE		1
#define CMD_FLUSH		2
#define CMD_CFG_DATA		3

/* units of the samples */
#define ACCEL_PER_MS2		1000.0f		/* m/s^2 * 1000 */
#define GYRO_PER_DPS		131000.0f	/* deg/s * 131000 */

#define RATE_UNIT		1024u		/* sensor rates are Hz * 1024 */

/* a gap of this many periods in the samples starts the averaging again */
#define AVG_MAX_GAP		8

/* chopchop: periods of 10 ms */
#define CHOP_HZ			100
#define CHOP_MS			(1000 / CHOP_HZ)

/* camgest: periods of 40 ms */
#define TWIST_HZ		25
#define TWIST_MS		(1000 / TWIST_HZ)
#define TWIST_COUNT_DPS		244.0f	/* slower samples do not add to a half turn */
#define TWIST_PEAK_DPS		610.0f
#define TWIST_HALF_DEG		55.0f
#define TWIST_MIN_PERIODS	2
#define TWIST_MAX_PERIODS	15
#define TWIST_HALVES		3
/* position of the device: gravity along y over this window before the last half turn */
#define POS_FROM_MS		425
#define POS_TO_MS		175
#define POS_MAX_SPAN		14.7f	/* m/s^2, steadier than this */
#define POS_SAMPLES		32
#define POS_UNKNOWN		0
#define POS_DOWN		1
#define POS_LEVEL		2
#define POS_UP			3

#define MS_TICKS(ms)		((uint64_t)(ms) * (OSTIMER_HZ / 1000))

/* mean of the samples over periods of a fixed length */
struct avg {
	uint64_t period;	/* ticks */
	uint64_t end;		/* end of the current period, 0: not started */
	float sum[3];
	uint32_t n;
};

static struct {
	float down, up;		/* gravity along y (m/s^2) below/above which the device is down/up */
	struct avg gyro, accel;
	int dir;		/* direction of the current half turn: 1, -1, 0 none yet */
	unsigned int halves;
	float angle;		/* deg, of the current half turn */
	bool peak;
	unsigned int periods;	/* in the current half turn */
	unsigned int since;	/* since the last half turn ended */
	unsigned int duration;	/* periods since the first half turn started */
	uint64_t half_start;	/* ticks */
	struct {
		float y;
		uint32_t ticks;	/* low word of the tick counter */
	} pos[POS_SAMPLES];
	unsigned int pos_next;
} twist = {
	.down = -4.0f, .up = 3.0f,
	.gyro.period = OSTIMER_HZ / TWIST_HZ, .accel.period = OSTIMER_HZ / TWIST_HZ,
};

enum chop_state {
	CHOP_IDLE,		/* wait for the first peak */
	CHOP_FIRST,		/* first peak seen, wait for the opposite one */
	CHOP_SECOND,		/* wait for the third peak */
	CHOP_DONE,		/* event sent, wait for max_gap */
};

static struct {
	float max_turn;		/* deg */
	uint32_t max_gap;	/* ms */
	float first, second;	/* m/s^2 */
	float min_share;	/* middle peak against the first one */
	float min_ratio;	/* middle peak against the acceleration along y */
	bool gyroless;
	struct avg accel, gyro;
	enum chop_state state;
	uint32_t elapsed;	/* ms in the current state */
	float prev, rise;	/* last value along x, change of its magnitude before */
	float ref;		/* value of the last peak */
	bool follow;		/* gyroscope on, turn summed up */
	float turn;		/* deg */
} chop = {
	.max_turn = 108.0f, .max_gap = 350, .first = 36.0f, .second = 24.0f,
	.min_share = 0.1f, .min_ratio = 0.2f,
	.accel.period = OSTIMER_HZ / CHOP_HZ, .gyro.period = OSTIMER_HZ / CHOP_HZ,
};

static uint32_t enabled;	/* bit per type - TYPE_FIRST */

static float word_float(int32_t w)
{
	union {
		int32_t i;
		float f;
	} u = { .i = w };

	return u.f;
}

static float absf(float x)
{
	return x < 0.0f ? -x : x;
}

bool gesture_type(uint8_t type)
{
	return type == TYPE_ORIENT || (type >= TYPE_FIRST && type <= TYPE_LAST);
}

static bool is_on(uint8_t type)
{
	return type >= TYPE_FIRST && (enabled & BIT(type - TYPE_FIRST));
}

static void avg_reset(struct avg *a)
{
	a->end = 0;
	a->n = 0;
	a->sum[0] = a->sum[1] = a->sum[2] = 0.0f;
}

/*
 * Add a sample; true with the mean of the previous period in out when the
 * sample is the first one past the end of that period.
 */
static bool avg_add(struct avg *a, uint64_t t, const float *v, float *out)
{
	bool done = false;
	unsigned int i;

	if (a->end && t >= a->end + AVG_MAX_GAP * a->period)
		avg_reset(a);
	if (!a->end)
		a->end = t + a->period;
	if (t >= a->end) {
		if (a->n) {
			for (i = 0; i < 3; i++) {
				out[i] = a->sum[i] / (float)a->n;
				a->sum[i] = 0.0f;
			}
			a->n = 0;
			done = true;
		}
		while (a->end <= t)
			a->end += a->period;
	}
	for (i = 0; i < 3; i++)
		a->sum[i] += v[i];
	a->n++;
	return done;
}

static void report(uint8_t type, uint64_t ticks, const int32_t *v, unsigned int n)
{
	hlog("gesture %u\n", type);
	host_event(type - 1, ACTION_DATA, ticks, v, n, 0, true);
}

static void update_requests(void)
{
	bool twist_on = is_on(TYPE_CAMGEST), chop_on = is_on(TYPE_CHOPCHOP);
	uint32_t accel = 0, gyro = 0;

	if (twist_on) {
		accel = TWIST_HZ * RATE_UNIT;
		gyro = TWIST_HZ * RATE_UNIT;
	}
	if (chop_on)
		accel = CHOP_HZ * RATE_UNIT;
	if (chop_on && chop.follow)
		gyro = CHOP_HZ * RATE_UNIT;
	sensor_request(SENSOR_ACCEL, USER_GESTURE, accel, 0);
	sensor_request(SENSOR_GYRO, USER_GESTURE, gyro, 0);
}

/* ---- camgest ---- */

static void twist_reset(void)
{
	twist.dir = 0;
	twist.halves = 0;
	twist.angle = 0.0f;
	twist.peak = false;
	twist.periods = 0;
	twist.since = 0;
	twist.duration = 0;
}

static int twist_position(void)
{
	uint32_t from = (uint32_t)(twist.half_start - MS_TICKS(POS_FROM_MS));
	uint32_t len = (uint32_t)MS_TICKS(POS_FROM_MS - POS_TO_MS);
	float sum = 0.0f, lo = 0.0f, hi = 0.0f, mean;
	unsigned int i, n = 0;

	for (i = 0; i < POS_SAMPLES; i++) {
		float y = twist.pos[i].y;

		if (!twist.pos[i].ticks || twist.pos[i].ticks - from > len)
			continue;
		lo = n ? MIN(lo, y) : y;
		hi = n ? MAX(hi, y) : y;
		sum += y;
		n++;
	}
	if (n <= 2 || hi - lo >= POS_MAX_SPAN)
		return POS_UNKNOWN;
	mean = sum / (float)n;
	if (mean > twist.up)
		return POS_UP;
	return mean < twist.down ? POS_DOWN : POS_LEVEL;
}

static void twist_accel(uint64_t t, const float *a)
{
	twist.pos[twist.pos_next].y = a[1];
	twist.pos[twist.pos_next].ticks = (uint32_t)t | 1;
	twist.pos_next = (twist.pos_next + 1) % POS_SAMPLES;
}

static void twist_gyro(uint64_t t, const float *w)
{
	float rate = w[1];
	int sign = rate > 0.0f ? 1 : -1;
	bool fast = absf(rate) >= TWIST_COUNT_DPS;

	if (twist.duration)
		twist.duration++;
	twist.since++;
	if (twist.angle > 0.0f)
		twist.periods++;
	if (twist.since > TWIST_MAX_PERIODS)
		twist_reset();

	if (!fast) {
		/* a slow sample in the direction of the half turn may still end it */
		if (!twist.dir || sign != twist.dir || rate == 0.0f)
			return;
	} else {
		if (twist.dir && sign != twist.dir) {
			/* the other way: a new movement, unless the half turn just began */
			if (twist.angle <= 0.0f || twist.periods <= TWIST_MIN_PERIODS)
				return;
			twist_reset();
		}
		if (twist.angle <= 0.0f) {
			twist.periods = 1;
			if (!twist.dir) {
				twist.since = 1;
				twist.duration = 1;
				twist.dir = sign;
			}
			twist.half_start = t;
		}
		if (absf(rate) > TWIST_PEAK_DPS)
			twist.peak = true;
		twist.angle += absf(rate) * (float)TWIST_MS / 1000.0f;
	}

	if (twist.angle <= TWIST_HALF_DEG || twist.periods < TWIST_MIN_PERIODS || !twist.peak)
		return;
	/* half turn done, the next one goes the other way */
	twist.dir = -twist.dir;
	twist.angle = 0.0f;
	twist.peak = false;
	twist.periods = 0;
	twist.since = 0;
	if (++twist.halves == TWIST_HALVES) {
		int32_t v[3] = { 1, (int32_t)(twist.duration * TWIST_MS), twist_position() };

		twist_reset();
		report(TYPE_CAMGEST, t, v, 3);
	}
}

/* ---- chopchop ---- */

static void chop_follow(bool on)
{
	bool was = chop.follow;

	chop.follow = on && !chop.gyroless;
	if (chop.follow == was)
		return;
	chop.turn = 0.0f;
	avg_reset(&chop.gyro);
	update_requests();
}

static void chop_reset(void)
{
	chop.state = CHOP_IDLE;
	chop.elapsed = 0;
	chop.prev = chop.rise = chop.ref = 0.0f;
	chop_follow(false);
}

static void chop_gyro(const float *w)
{
	if (chop.follow)
		chop.turn += absf(w[1]) * (float)CHOP_MS / 1000.0f;
}

static void chop_accel(uint64_t t, const float *a)
{
	float x = a[0], mag = absf(x);
	/* the previous value was a peak of the magnitude */
	bool peak = chop.rise > 0.0f && mag - absf(chop.prev) <= 0.0f;
	bool opposite = (chop.ref < 0.0f && x > 0.0f) || (chop.ref > 0.0f && x < 0.0f);

	chop.elapsed += CHOP_MS;
	if (chop.elapsed > chop.max_gap || (chop.follow && chop.turn > chop.max_turn)) {
		chop.state = CHOP_IDLE;
		chop.elapsed = 0;
		chop.ref = 0.0f;
		chop_follow(false);
	}

	switch (chop.state) {
	case CHOP_IDLE:
		if (mag >= chop.first && peak) {
			chop.state = CHOP_FIRST;
			chop.elapsed = 0;
			chop.ref = chop.prev;
			chop_follow(true);
		}
		break;
	case CHOP_FIRST:
		if (mag >= chop.second && opposite && peak &&
		    mag >= chop.min_share * absf(chop.ref) && mag > chop.min_ratio * absf(a[1])) {
			chop.state = CHOP_SECOND;
			chop.elapsed = 0;
			chop.ref = chop.prev;
		}
		break;
	case CHOP_SECOND:
		if (mag >= chop.first && opposite && peak) {
			int32_t v[1] = { 1 };

			chop.state = CHOP_DONE;
			chop.elapsed = 0;
			chop.ref = 0.0f;
			chop_follow(false);
			report(TYPE_CHOPCHOP, t, v, 1);
		}
		break;
	case CHOP_DONE:
		break;
	}
	chop.rise = mag - absf(chop.prev);
	chop.prev = x;
}

/* ---- configuration and samples ---- */

static void config(uint8_t type, const int32_t *d, unsigned int n)
{
	if (type == TYPE_CAMGEST && n >= 2) {
		twist.down = word_float(d[0]);
		twist.up = word_float(d[1]);
	} else if (type == TYPE_CHOPCHOP && n >= 7) {
		chop.max_turn = word_float(d[0]);
		chop.max_gap = (uint32_t)d[1];
		chop.first = word_float(d[2]);
		chop.second = word_float(d[3]);
		chop.min_share = word_float(d[4]);
		chop.min_ratio = word_float(d[5]);
		chop.gyroless = d[6] & 0xff;
		chop_reset();
	}
}

int gesture_config_cmd(uint8_t type, uint8_t cmd, const int32_t *data, unsigned int n)
{
	if (type < TYPE_FIRST || type > TYPE_LAST)
		return 0;
	switch (cmd) {
	case CMD_ENABLE:
		enabled |= BIT(type - TYPE_FIRST);
		break;
	case CMD_DISABLE:
		enabled &= ~BIT(type - TYPE_FIRST);
		break;
	case CMD_CFG_DATA:
		config(type, data, n);
		return 0;
	default:
		return 0;
	}
	if (type == TYPE_CAMGEST) {
		twist_reset();
		avg_reset(&twist.gyro);
		avg_reset(&twist.accel);
		memset(twist.pos, 0, sizeof(twist.pos));
	} else if (type == TYPE_CHOPCHOP) {
		chop_reset();
		avg_reset(&chop.accel);
	}
	update_requests();
	return 0;
}

void gestures_sample(enum sensor_id id, const struct sample *s)
{
	float v[3], m[3];
	unsigned int i;

	if (id == SENSOR_ACCEL) {
		for (i = 0; i < 3; i++)
			v[i] = (float)s->v[i] / ACCEL_PER_MS2;
		if (is_on(TYPE_CHOPCHOP) && avg_add(&chop.accel, s->ticks, v, m))
			chop_accel(s->ticks, m);
		if (is_on(TYPE_CAMGEST) && avg_add(&twist.accel, s->ticks, v, m))
			twist_accel(s->ticks, m);
	} else if (id == SENSOR_GYRO) {
		for (i = 0; i < 3; i++)
			v[i] = (float)s->v[i] / GYRO_PER_DPS;
		if (chop.follow && avg_add(&chop.gyro, s->ticks, v, m))
			chop_gyro(m);
		if (is_on(TYPE_CAMGEST) && avg_add(&twist.gyro, s->ticks, v, m))
			twist_gyro(s->ticks, m);
	}
}

void gestures_poll(uint64_t now)
{
	(void)now;
}

uint64_t gestures_deadline(void)
{
	return TICKS_NEVER;
}

void gestures_init(void)
{
	enabled = 0;
}
