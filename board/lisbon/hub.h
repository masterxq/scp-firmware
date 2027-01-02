/* SPDX-License-Identifier: GPL-3.0-or-later */
/*
 * Sensor hub firmware of lisbon on the MT6785 SCP: declarations of the board part.
 */
#ifndef BOARD_HUB_H
#define BOARD_HUB_H

#include "chip.h"
#include "board.h"

#define FW_VERSION		1

/* ---- host protocol (host.c) ---- */
void host_init(void);
void host_ipi(uint32_t id, const uint8_t *data, uint32_t len);
void host_poll(uint64_t now);
uint64_t host_deadline(void);
/* push one event (data_unit_t) into the FIFO of the AP */
void host_event(uint8_t handle, uint8_t action, uint64_t ticks, const int32_t *data,
		unsigned int n, uint64_t latency_ns, bool wake);
uint64_t scp_time_ns(uint64_t ticks);

/* ---- sensors (sensors.c) ---- */
/* Android sensor types */
enum {
	TYPE_ACCEL = 1,
	TYPE_MAG = 2,
	TYPE_GYRO = 4,
	TYPE_LIGHT = 5,
	TYPE_PROX = 8,
};

/* action of an event in the FIFO */
#define ACTION_DATA		0
#define ACTION_FLUSH		1
#define ACTION_BIAS		2
#define ACTION_CALI		3
#define ACTION_TEST		5

enum sensor_id {
	SENSOR_ACCEL,
	SENSOR_GYRO,
	SENSOR_MAG,
	SENSOR_LIGHT,
	SENSOR_PROX,
	SENSOR_NUM,
};

/* users of a sensor: the AP and the gesture engines in the hub */
enum sensor_user {
	USER_HOST,
	USER_GESTURE,
	USER_NUM,
};

struct sample {
	uint64_t ticks;
	int32_t v[6];
};

void sensors_init(void);
void sensors_poll(uint64_t now);
uint64_t sensors_deadline(void);
extern uint32_t sensor_retries, imu_resets;
const char *sensor_chip(enum sensor_id id);
int sensor_by_type(uint8_t type);
int sensor_request(enum sensor_id id, enum sensor_user user, uint32_t rate, uint64_t latency);
int sensor_config_cmd(uint8_t type, uint8_t cmd, uint32_t rate, uint64_t latency,
		      const int32_t *data, unsigned int n);
int sensor_get_data(enum sensor_id id, int32_t *out, unsigned int n);
bool sensor_last(enum sensor_id id, struct sample *s);

/* sensor drivers */
struct imu_data {
	int16_t accel[3];
	int16_t gyro[3];
};
int icm_init(void);
int icm_power(bool accel, uint32_t accel_mhz, bool gyro, uint32_t gyro_mhz);
int icm_read(struct imu_data *d, bool accel, bool gyro);
extern uint8_t icm_whoami;

int mmc_init(void);
int mmc_start(void);
int mmc_read(int32_t *raw);	/* 20 bit, offset removed */
int mmc_set(void);

struct tmd_state {
	uint16_t ch0, ir;
	uint16_t pdata;
	uint32_t gain_x10;
	int16_t offset;
	uint8_t status;
};
int tmd_init(void);
int tmd_power(bool als, bool prox);
int tmd_read(struct tmd_state *st, bool als, bool prox);
int tmd_calibrate_offset(int16_t *offset);
uint32_t tmd_als_period_ms(void);
uint32_t tmd_als_atime_us(void);
extern uint32_t tmd_resets;

/* ---- gestures (gesture.c) ---- */
void gestures_init(void);
int gesture_config_cmd(uint8_t type, uint8_t cmd, const int32_t *data, unsigned int n);
void gestures_sample(enum sensor_id id, const struct sample *s);
void gestures_poll(uint64_t now);
uint64_t gestures_deadline(void);
bool gesture_type(uint8_t type);

#endif
