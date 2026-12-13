// SPDX-License-Identifier: GPL-3.0-or-later
/*
 * PC test bench of the gesture detection: board/lisbon/gesture.c compiled
 * unchanged for the host, fed with a recording of the accelerometer and the
 * gyroscope the way the sensor code of the hub feeds it (a sensor only while
 * the detection requests it, thinned out to the requested rate, or every
 * sample with "all").
 *
 *   gesture-bench <recording.csv> [camgest|chopchop|both] [all]
 *
 * Recording: one line per record, comma separated:
 *   a,<time ns>,<x>,<y>,<z>   acceleration (m/s^2 * 1000, Android axes)
 *   g,<time ns>,<x>,<y>,<z>   rotation (deg/s * 131000, Android axes)
 *   sync,<boot time ns>,<realtime ns>
 *   gesture,<realtime ns>,<handle>,<action>,<value>  event of the firmware
 *                             that ran during the recording
 * Times above 1e17 are realtime and are moved to the boot time with the
 * sync line. Output: "fw <s> <value>" for each chopchop of the firmware
 * (action 2), "own <s> <type> <data...>" for each detection of gesture.c.
 */
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "hub.h"

static uint32_t req_rate[SENSOR_NUM];

void hlog(const char *fmt, ...)
{
	(void)fmt;
}

void host_event(uint8_t handle, uint8_t action, uint64_t ticks, const int32_t *data,
		unsigned int n, uint64_t latency_ns, bool wake)
{
	unsigned int i;

	(void)action;
	(void)latency_ns;
	(void)wake;
	printf("own %.3f %u", (double)ticks / OSTIMER_HZ, handle + 1);
	for (i = 0; i < n; i++)
		printf(" %d", data[i]);
	printf("\n");
}

int sensor_request(enum sensor_id id, enum sensor_user user, uint32_t rate, uint64_t latency)
{
	(void)user;
	(void)latency;
	req_rate[id] = rate;
	return 0;
}

#include "gesture.c"

#define MAX_RECORDS		200000
#define REALTIME_MIN		100000000000000000LL

struct record {
	char kind;
	int64_t t;
	int32_t v[3];
};

static struct record records[MAX_RECORDS];

static int by_time(const void *a, const void *b)
{
	const struct record *x = a, *y = b;

	return x->t < y->t ? -1 : x->t > y->t;
}

int main(int argc, char **argv)
{
	const char *which = argc > 2 ? argv[2] : "both";
	int all = argc > 3 && !strcmp(argv[3], "all");
	double next[SENSOR_NUM] = { 0 };
	int64_t offset = 0;
	char line[256];
	int i, n = 0;
	FILE *f;

	if (argc < 2) {
		fprintf(stderr, "usage: %s <recording.csv> [camgest|chopchop|both] [all]\n", argv[0]);
		return 2;
	}
	f = fopen(argv[1], "r");
	if (!f) {
		perror(argv[1]);
		return 1;
	}
	while (fgets(line, sizeof(line), f)) {
		long long a, b, c, d;
		char kind[16];

		if (sscanf(line, "%15[^,],%lld,%lld,%lld,%lld", kind, &a, &b, &c, &d) < 2)
			continue;
		if (!strcmp(kind, "sync")) {
			offset = b - a;
			continue;
		}
		if (!strcmp(kind, "gesture")) {
			if (c == 2)
				printf("fw %.3f %lld\n", (double)(a - offset) / 1e9, d);
			continue;
		}
		if ((kind[0] != 'a' && kind[0] != 'g') || kind[1] || n == MAX_RECORDS)
			continue;
		if (a > REALTIME_MIN)
			a -= offset;
		records[n].kind = kind[0];
		records[n].t = a;
		records[n].v[0] = (int32_t)b;
		records[n].v[1] = (int32_t)c;
		records[n].v[2] = (int32_t)d;
		n++;
	}
	fclose(f);
	qsort(records, n, sizeof(records[0]), by_time);

	gestures_init();
	if (strcmp(which, "chopchop"))
		gesture_config_cmd(TYPE_CAMGEST, CMD_ENABLE, NULL, 0);
	if (strcmp(which, "camgest"))
		gesture_config_cmd(TYPE_CHOPCHOP, CMD_ENABLE, NULL, 0);
	for (i = 0; i < n; i++) {
		enum sensor_id id = records[i].kind == 'a' ? SENSOR_ACCEL : SENSOR_GYRO;
		struct sample s = { .ticks = (uint64_t)((double)records[i].t * 0.013) };
		double now = (double)records[i].t / 1e9;

		if (!req_rate[id]) {
			next[id] = 0;
			continue;
		}
		if (!all) {
			double period = (double)RATE_UNIT / req_rate[id];

			if (now + 0.0005 < next[id])
				continue;
			next[id] = next[id] && now - next[id] < period ? next[id] + period : now + period;
		}
		memcpy(s.v, records[i].v, sizeof(records[i].v));
		gestures_sample(id, &s);
	}
	return 0;
}
