// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * Gesture sensors (Android sensor types 27 and 73..82). Detected here:
 *
 * camgest (76): two quick twists of the wrist, i.e. the angular rate about
 * the long axis (y) changes its sign at least three times with a peak above
 * the twist rate, all within the twist window, while gravity lies mostly
 * along the long axis (the device is held up or down, not flat).
 *
 * chopchop (77): two chopping strokes: two peaks of the acceleration
 * magnitude, the first above the first threshold, the second above the
 * second one, at most max_gap apart; at each peak the acceleration points
 * mostly across the screen (share of x/y at most max_xy) and the device
 * does not turn faster than max_rotation.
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

/* rates of the sensors used by the detectors, Hz * 1024 */
#define GESTURE_ACCEL_RATE	(100 * 1024)
#define GESTURE_GYRO_RATE	(100 * 1024)

#define MS_TICKS(ms)		((uint64_t)(ms) * (OSTIMER_HZ / 1000))

/* units of the samples */
#define ACCEL_PER_MS2		1000.0f		/* m/s^2 * 1000 */
#define GYRO_PER_DPS		131000.0f	/* deg/s * 131000 */

static struct {
	float down, up;		/* gravity along y (m/s^2) at or beyond which a twist counts */
	float rate;		/* deg/s */
	uint64_t window;
	uint64_t pause;		/* no new detection right after one */
	int last_sign;
	unsigned int peaks;
	uint64_t first, last_event;
	float gravity_y;
} twist = {
	.down = -4.0f, .up = 4.0f, .rate = 200.0f,
	.window = MS_TICKS(1200), .pause = MS_TICKS(1500),
};

static struct {
	float max_rotation;	/* deg/s */
	uint64_t max_gap;
	float first, second;	/* m/s^2 */
	float min_share;	/* second peak at least this share of the first */
	float max_xy;
	bool gyroless;
	uint64_t min_gap, pause;
	/* state: 0 wait for the first stroke, 1 in the first peak, 2 wait for the second */
	unsigned int state;
	float peak;
	uint64_t t1, last_event;
	float rotation;		/* last angular rate magnitude, deg/s */
} chop = {
	.max_rotation = 400.0f, .max_gap = MS_TICKS(400), .first = 35.0f, .second = 28.0f,
	.min_share = 0.3f, .max_xy = 0.5f, .min_gap = MS_TICKS(80), .pause = MS_TICKS(1500),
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

static float sqrtf_(float x)
{
	float r;

	__asm("vsqrt.f32 %0, %1" : "=t"(r) : "t"(x));
	return r;
}

bool gesture_type(uint8_t type)
{
	return type == TYPE_ORIENT || (type >= TYPE_FIRST && type <= TYPE_LAST);
}

static bool is_on(uint8_t type)
{
	return type >= TYPE_FIRST && (enabled & BIT(type - TYPE_FIRST));
}

static void report(uint8_t type, uint64_t ticks)
{
	int32_t v[1] = { 1 };

	hlog("gesture %u\n", type);
	host_event(type - 1, ACTION_DATA, ticks, v, 1, 0, true);
}

static void update_requests(void)
{
	bool need = is_on(TYPE_CAMGEST) || is_on(TYPE_CHOPCHOP);
	bool gyro = is_on(TYPE_CAMGEST) || (is_on(TYPE_CHOPCHOP) && !chop.gyroless);

	sensor_request(SENSOR_ACCEL, USER_GESTURE, need ? GESTURE_ACCEL_RATE : 0, 0);
	sensor_request(SENSOR_GYRO, USER_GESTURE, gyro ? GESTURE_GYRO_RATE : 0, 0);
}

static void config(uint8_t type, const int32_t *d, unsigned int n)
{
	if (type == TYPE_CAMGEST && n >= 2) {
		twist.down = word_float(d[0]);
		twist.up = word_float(d[1]);
	} else if (type == TYPE_CHOPCHOP && n >= 7) {
		chop.max_rotation = word_float(d[0]);
		chop.max_gap = MS_TICKS((uint32_t)d[1]);
		chop.first = word_float(d[2]);
		chop.second = word_float(d[3]);
		chop.min_share = word_float(d[4]);
		chop.max_xy = word_float(d[5]);
		chop.gyroless = d[6] & 0xff;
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
	twist.peaks = 0;
	chop.state = 0;
	update_requests();
	return 0;
}

static void twist_gyro(const struct sample *s)
{
	float wy = (float)s->v[1] / GYRO_PER_DPS;
	int sign = wy > twist.rate ? 1 : wy < -twist.rate ? -1 : 0;

	if (!sign || sign == twist.last_sign)
		return;
	if (twist.gravity_y < twist.up && twist.gravity_y > twist.down) {
		twist.peaks = 0;
		twist.last_sign = 0;
		return;
	}
	if (!twist.peaks || s->ticks - twist.first > twist.window) {
		twist.peaks = 0;
		twist.first = s->ticks;
	}
	twist.last_sign = sign;
	if (++twist.peaks >= 3) {
		twist.peaks = 0;
		twist.last_sign = 0;
		if (s->ticks - twist.last_event > twist.pause) {
			twist.last_event = s->ticks;
			report(TYPE_CAMGEST, s->ticks);
		}
	}
}

static void chop_accel(const struct sample *s)
{
	float x = (float)s->v[0] / ACCEL_PER_MS2, y = (float)s->v[1] / ACCEL_PER_MS2;
	float z = (float)s->v[2] / ACCEL_PER_MS2;
	float mag = sqrtf_(x * x + y * y + z * z);
	float xy = sqrtf_(x * x + y * y);
	bool stroke = mag > 0.0f && xy <= chop.max_xy * mag &&
		      (chop.gyroless || chop.rotation <= chop.max_rotation);

	if (chop.state == 2 && s->ticks - chop.t1 > chop.max_gap)
		chop.state = 0;
	switch (chop.state) {
	case 0:
		if (stroke && mag >= chop.first) {
			chop.state = 1;
			chop.peak = mag;
			chop.t1 = s->ticks;
		}
		break;
	case 1:
		/* follow the first peak until it falls below half its height */
		if (mag > chop.peak) {
			chop.peak = mag;
			chop.t1 = s->ticks;
		} else if (mag < chop.peak / 2.0f) {
			chop.state = 2;
		}
		break;
	case 2:
		if (stroke && mag >= chop.second && mag >= chop.min_share * chop.peak &&
		    s->ticks - chop.t1 >= chop.min_gap) {
			chop.state = 0;
			if (s->ticks - chop.last_event > chop.pause) {
				chop.last_event = s->ticks;
				report(TYPE_CHOPCHOP, s->ticks);
			}
		}
		break;
	}
}

void gestures_sample(enum sensor_id id, const struct sample *s)
{
	if (id == SENSOR_ACCEL) {
		/* slow gravity estimate along y for the twist */
		twist.gravity_y += ((float)s->v[1] / ACCEL_PER_MS2 - twist.gravity_y) * 0.1f;
		if (is_on(TYPE_CHOPCHOP))
			chop_accel(s);
	} else if (id == SENSOR_GYRO) {
		float x = (float)s->v[0] / GYRO_PER_DPS, y = (float)s->v[1] / GYRO_PER_DPS;
		float z = (float)s->v[2] / GYRO_PER_DPS;

		chop.rotation = sqrtf_(x * x + y * y + z * z);
		if (is_on(TYPE_CAMGEST))
			twist_gyro(s);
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
