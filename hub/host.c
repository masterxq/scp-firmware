// SPDX-License-Identifier: GPL-3.0-or-later
/*
 * Host protocol of the sensor hub, as the MediaTek SCP sensor hub driver of
 * Linux speaks it:
 *  - sensor IPI: 48 byte packets (sensor handle, action, error, reserved,
 *    11 data words); the AP sends requests, the hub answers with the same
 *    handle and action, and sends notifications (action NOTIFY) by itself:
 *    "init done" once, and after new events in the FIFO the write pointer with
 *    the SCP time and the arch counter of the moment it sends them,
 *  - event FIFO in DRAM of the AP (header rp, wp, size, reserved, then 44 byte
 *    events: handle, action, 2 reserved, 64 bit time in ns, 8 data words),
 *  - nanohub comms packets over the CHRE IPI (sync 0x31, sequence, reason,
 *    length, data, CRC-32 over the little endian words) carrying the config
 *    command (event type, latency, rate in Hz * 1024, Android sensor type,
 *    command, flags, config data); the hub answers with one packet of the same
 *    sequence holding a single result byte.
 */
#include "hub.h"
#include "regs.h"

#define PKT_SIZE		48

/* actions of the sensor IPI */
#define ACT_ACTIVATE		0
#define ACT_SET_DELAY		1
#define ACT_GET_DATA		2
#define ACT_BATCH		3
#define ACT_SET_CONFIG		4
#define ACT_SET_CUST		5
#define ACT_NOTIFY		6
#define ACT_SET_TIMESTAMP	8

/* notification events */
#define NOTIFY_INIT_DONE	0
#define NOTIFY_FIFO_FULL	1
#define NOTIFY_DIRECT_PUSH	4

/* SET_CUST actions */
#define CUST_SET_CALI		2
#define CUST_GET_SENSOR_INFO	12

/* fields of the packets */
#define CFG_BUF_BASE		4
#define CFG_BUF_SIZE		8
#define CFG_AP_TIME		16
#define CFG_ARCH_COUNTER	24
#define NOTIFY_WP		8
#define NOTIFY_SCP_TIME		16
#define NOTIFY_ARCH		24
#define INFO_NAME		8
#define INFO_LIB		24
#define INFO_LAYOUT		40
#define INFO_DEVID		41
#define INFO_LEN		16
#define GET_EVENT		4	/* event (data_unit_t) in the GET_DATA answer */

/* FIFO */
#define FIFO_HDR		16
#define EVT_SIZE		44
#define EVT_TIME		4
#define EVT_DATA		12
#define EVT_WORDS		8

/* nanohub comms */
#define COMMS_SYNC		0x31
#define COMMS_HDR		10
#define COMMS_CRC		4
#define COMMS_WRITE		0x1091
#define CONFIG_SIZE		20

static struct {
	uint32_t base;		/* SCP address of the FIFO header, 0: none */
	uint32_t size;		/* bytes of event space */
	uint32_t wp;
	uint64_t deadline;	/* send the write pointer by then */
	bool full;
	uint32_t events, dropped, notifies, notify_fail;
} fifo;

/* arch counter of the AP minus the OS timer, measured at each time sync */
static int64_t arch_offset;
static bool init_sent;

uint64_t scp_time_ns(uint64_t ticks)
{
	return ticks_to_ns(ticks);
}

static void put32(uint8_t *p, uint32_t v)
{
	memcpy(p, &v, 4);
}

static void put64(uint8_t *p, uint64_t v)
{
	memcpy(p, &v, 8);
}

static uint32_t get32(const uint8_t *p)
{
	uint32_t v;

	memcpy(&v, p, 4);
	return v;
}

static uint64_t get64(const uint8_t *p)
{
	uint64_t v;

	memcpy(&v, p, 8);
	return v;
}

static void time_sync(const uint8_t *p)
{
	uint64_t arch = get64(p + CFG_ARCH_COUNTER);
	uint64_t now = ticks_now();

	arch_offset = (int64_t)(arch - now);
	hlog("time sync: arch %x%08x ostimer %x%08x\n", (unsigned int)(arch >> 32),
	     (unsigned int)arch, (unsigned int)(now >> 32), (unsigned int)now);
}

static void notify(uint8_t event)
{
	uint8_t p[PKT_SIZE] = { 0, ACT_NOTIFY, event };
	uint64_t now = ticks_now();

	put32(p + NOTIFY_WP, fifo.wp);
	put64(p + NOTIFY_SCP_TIME, scp_time_ns(now));
	put64(p + NOTIFY_ARCH, now + (uint64_t)arch_offset);
	if (ipi_send(IPI_SENSOR, p, sizeof(p), 2000)) {
		fifo.notify_fail++;
		return;
	}
	fifo.notifies++;
	fifo.deadline = TICKS_NEVER;
	fifo.full = false;
}

static uint32_t fifo_rp(void)
{
	return REG32(fifo.base);
}

void host_event(uint8_t handle, uint8_t action, uint64_t ticks, const int32_t *data,
		unsigned int n, uint64_t latency_ns, bool wake)
{
	uint32_t w[EVT_SIZE / 4] = { 0 };
	uint32_t next, used, rp, i;
	uint64_t due;

	if (!fifo.base)
		return;
	w[0] = handle | (uint32_t)action << 8;
	{
		uint64_t t = scp_time_ns(ticks);

		w[1] = (uint32_t)t;
		w[2] = (uint32_t)(t >> 32);
	}
	for (i = 0; i < n && i < EVT_WORDS; i++)
		w[3 + i] = (uint32_t)data[i];

	rp = fifo_rp();
	next = fifo.wp + EVT_SIZE;
	if (next >= fifo.size)
		next = 0;
	if (next == rp) {
		fifo.dropped++;
		fifo.full = true;
		return;
	}
	for (i = 0; i < EVT_SIZE / 4; i++)
		REG32(fifo.base + FIFO_HDR + fifo.wp + 4 * i) = w[i];
	dsb();
	fifo.wp = next;
	REG32(fifo.base + 4) = next;
	fifo.events++;

	used = next >= rp ? next - rp : fifo.size - rp + next;
	due = wake ? ticks_now() : ticks_now() + ns_to_ticks(latency_ns);
	if (used > fifo.size / 2) {
		fifo.full = true;
		due = ticks_now();
	}
	if (due < fifo.deadline)
		fifo.deadline = due;
}

/* ---- sensor IPI ---- */

static void reply(uint8_t *p, int8_t err)
{
	p[2] = (uint8_t)err;
	if (ipi_send(IPI_SENSOR, p, PKT_SIZE, 20000))
		hlog("reply %u/%u lost\n", p[0], p[1]);
}

static int sensor_by_handle(uint8_t handle)
{
	return sensor_by_type(handle + 1);
}

static void sensor_info(uint8_t *p)
{
	int id = sensor_by_handle(p[0]);
	const char *name;

	if (id < 0) {
		reply(p, -1);
		return;
	}
	name = sensor_chip(id);
	memset(p + 8, 0, PKT_SIZE - 8);
	memcpy(p + INFO_NAME, name, MIN(strlen(name), (size_t)INFO_LEN));
	memcpy(p + INFO_LIB, name, MIN(strlen(name), (size_t)INFO_LEN));
	p[INFO_LAYOUT] = 0;
	p[INFO_DEVID] = 0;
	reply(p, 0);
}

static void get_data(uint8_t *p)
{
	int id = sensor_by_handle(p[0]);
	int32_t v[EVT_WORDS] = { 0 };
	struct sample s;

	memset(p + 4, 0, PKT_SIZE - 4);
	if (id < 0 || sensor_get_data(id, v, EVT_WORDS) < 0) {
		reply(p, -1);
		return;
	}
	p[GET_EVENT] = p[0];
	if (sensor_last(id, &s))
		put64(p + GET_EVENT + EVT_TIME, scp_time_ns(s.ticks));
	memcpy(p + GET_EVENT + EVT_DATA, v, sizeof(v));
	reply(p, 0);
}

static void sensor_ipi(const uint8_t *data, uint32_t len)
{
	uint8_t p[PKT_SIZE] = { 0 };

	memcpy(p, data, MIN(len, (uint32_t)PKT_SIZE));
	switch (p[1]) {
	case ACT_SET_CONFIG: {
		uint32_t base = get32(p + CFG_BUF_BASE);
		uint32_t size = get32(p + CFG_BUF_SIZE);

		time_sync(p);
		fifo.base = ap_to_scp(base);
		fifo.size = size > FIFO_HDR ? size - FIFO_HDR : 0;
		fifo.size -= fifo.size % EVT_SIZE;
		fifo.wp = REG32(fifo.base + 4);
		if (fifo.wp >= fifo.size || fifo.wp % EVT_SIZE)
			fifo.wp = 0;
		fifo.deadline = TICKS_NEVER;
		hlog("fifo ap %x scp %x size %u\n", (unsigned int)base, (unsigned int)fifo.base,
		     (unsigned int)fifo.size);
		reply(p, fifo.base && fifo.size ? 0 : -1);
		break;
	}
	case ACT_SET_TIMESTAMP:
		time_sync(p);
		reply(p, 0);
		break;
	case ACT_SET_CUST:
		if (get32(p + 4) == CUST_GET_SENSOR_INFO)
			sensor_info(p);
		else
			reply(p, 0);
		break;
	case ACT_GET_DATA:
		get_data(p);
		break;
	default:
		reply(p, 0);
		break;
	}
}

/* ---- CHRE comms ---- */

/* CRC-32 (polynomial 0x04c11db7, MSB first, start ~0) over little endian words */
static uint32_t comms_crc(const uint8_t *buf, uint32_t len)
{
	uint32_t crc = ~0u, i, k;

	for (i = 0; i < len; i += 4) {
		uint32_t word = 0;

		for (k = 0; k < 4 && i + k < len; k++)
			word |= (uint32_t)buf[i + k] << (8 * k);
		crc ^= word;
		for (k = 0; k < 32; k++)
			crc = crc & 0x80000000u ? (crc << 1) ^ 0x04c11db7u : crc << 1;
	}
	return crc;
}

static void chre_ipi(const uint8_t *buf, uint32_t len)
{
	uint8_t rsp[COMMS_HDR + 1 + COMMS_CRC];
	const uint8_t *d = buf + COMMS_HDR;
	uint32_t n, seq, reason;
	int ret = -ERR_ARG;
	int32_t cfg[16];
	unsigned int ncfg = 0;

	if (len < COMMS_HDR + COMMS_CRC || buf[0] != COMMS_SYNC)
		return;
	n = buf[COMMS_HDR - 1];
	if (len < COMMS_HDR + n + COMMS_CRC ||
	    comms_crc(buf, COMMS_HDR + n) != get32(buf + COMMS_HDR + n)) {
		hlog("chre: bad packet (len %u)\n", (unsigned int)len);
		return;
	}
	seq = get32(buf + 1);
	reason = get32(buf + 5);

	if (reason == COMMS_WRITE && n >= CONFIG_SIZE) {
		uint64_t latency = get64(d + 4);
		uint32_t rate = get32(d + 12);
		uint8_t type = d[16], cmd = d[17];

		ncfg = MIN((n - CONFIG_SIZE) / 4, (uint32_t)ARRAY_SIZE(cfg));
		memcpy(cfg, d + CONFIG_SIZE, ncfg * 4);
		if (gesture_type(type))
			ret = gesture_config_cmd(type, cmd, cfg, ncfg);
		else
			ret = sensor_config_cmd(type, cmd, rate, latency, cfg, ncfg);
		hlog("config type %u cmd %u rate %u lat %u ms: %d\n", type, cmd,
		     (unsigned int)rate, (unsigned int)udiv64(latency, 1000000), ret);
	}

	rsp[0] = COMMS_SYNC;
	put32(rsp + 1, seq);
	put32(rsp + 5, reason);
	rsp[9] = 1;
	rsp[10] = ret >= 0 ? 1 : 0;
	put32(rsp + 11, comms_crc(rsp, COMMS_HDR + 1));
	if (ipi_send(IPI_CHRE, rsp, sizeof(rsp), 20000))
		hlog("chre answer lost\n");
}

void host_ipi(uint32_t id, const uint8_t *data, uint32_t len)
{
	switch (id) {
	case IPI_SENSOR:
		sensor_ipi(data, len);
		break;
	case IPI_CHRE:
		chre_ipi(data, len);
		break;
	default:
		/* CHREX ("bytes taken"), logger answers: nothing to do */
		break;
	}
}

void host_poll(uint64_t now)
{
	if (!init_sent) {
		uint8_t p[PKT_SIZE] = { 0, ACT_NOTIFY, NOTIFY_INIT_DONE };

		if (!ipi_send(IPI_SENSOR, p, sizeof(p), 1000))
			init_sent = true;
	}
	if (fifo.base && fifo.deadline <= now)
		notify(fifo.full ? NOTIFY_FIFO_FULL : NOTIFY_DIRECT_PUSH);
}

uint64_t host_deadline(void)
{
	return init_sent ? fifo.deadline : 0;
}

void host_init(void)
{
	memset(&fifo, 0, sizeof(fifo));
	fifo.deadline = TICKS_NEVER;
	init_sent = false;
}
