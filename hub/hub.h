/* SPDX-License-Identifier: GPL-3.0-or-later */
/*
 * Sensor hub firmware for the MT6785 SCP: shared declarations.
 */
#ifndef HUB_HUB_H
#define HUB_HUB_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define ARRAY_SIZE(a)		(sizeof(a) / sizeof((a)[0]))
#define MIN(a, b)		((a) < (b) ? (a) : (b))
#define MAX(a, b)		((a) > (b) ? (a) : (b))

#define FW_VERSION		1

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
extern uint32_t ipi_stats[4];
extern uint32_t ipi_irqs, awake_requests, polled_ipis, polled_awake, ipi_rx_max;
void ipi_check(void);
uint32_t stack_used(void);
void irq_check(void);
extern bool wfi_usable;	/* sent, busy, received, dropped */

/* ---- host protocol (host.c) ---- */
void host_init(void);
void host_ipi(uint32_t id, const uint8_t *data, uint32_t len);
void host_poll(uint64_t now);
uint64_t host_deadline(void);
/* push one event (data_unit_t) into the FIFO of the AP */
void host_event(uint8_t handle, uint8_t action, uint64_t ticks, const int32_t *data,
		unsigned int n, uint64_t latency_ns, bool wake);
uint64_t scp_time_ns(uint64_t ticks);

/* ---- buses ---- */
int i2c_init(unsigned int bus);
int i2c_xfer(unsigned int bus, uint8_t addr, const uint8_t *w, unsigned int wlen,
	     uint8_t *r, unsigned int rlen);
int i2c_read_reg(unsigned int bus, uint8_t addr, uint8_t reg, uint8_t *buf, unsigned int len);
int i2c_write_reg(unsigned int bus, uint8_t addr, uint8_t reg, uint8_t val);
int spi_init(unsigned int bus);
int spi_xfer(unsigned int bus, const uint8_t *tx, uint8_t *rx, unsigned int len);
extern uint32_t i2c_errors, spi_errors, spi_retries;

#define ERR_TIMEOUT		1
#define ERR_NACK		2
#define ERR_ARG			3
#define ERR_IO			4
#define ERR_NODEV		5
#define ERR_AGAIN		6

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
const char *sensor_chip(enum sensor_id id);
int sensor_by_type(uint8_t type);
int sensor_request(enum sensor_id id, enum sensor_user user, uint32_t rate, uint64_t latency);
int sensor_config_cmd(uint8_t type, uint8_t cmd, uint32_t rate, uint64_t latency,
		      const int32_t *data, unsigned int n);
int sensor_get_data(enum sensor_id id, int32_t *out, unsigned int n);
bool sensor_last(enum sensor_id id, struct sample *s);
void sensors_eint(void);

/* chip drivers */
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

#define BIT(n)			(1u << (n))
#define TICKS_NEVER		UINT64_MAX

#endif
