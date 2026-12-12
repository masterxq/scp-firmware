// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * Gesture and state sensors (Android types 27 and 73..82): configuration
 * accepted, detection not implemented yet.
 */
#include "hub.h"

bool gesture_type(uint8_t type)
{
	return type == 27 || (type >= 73 && type <= 82);
}

int gesture_config_cmd(uint8_t type, uint8_t cmd, const int32_t *data, unsigned int n)
{
	(void)type;
	(void)cmd;
	(void)data;
	(void)n;
	return 0;
}

void gestures_sample(enum sensor_id id, const struct sample *s)
{
	(void)id;
	(void)s;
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
}
