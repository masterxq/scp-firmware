// SPDX-License-Identifier: GPL-3.0-or-later
/*
 * I2C master of the SCP: MediaTek I2C controller, register layout v2,
 * transfers through the 8 byte FIFO, completion polled.
 */
#include "chip.h"

#define I2C_DATA_PORT		0x00
#define I2C_SLAVE_ADDR		0x04
#define I2C_INTR_MASK		0x08
#define I2C_INTR_STAT		0x0c
#define   I2C_TRANSAC_COMP	BIT(0)
#define   I2C_ACKERR		BIT(1)
#define   I2C_HS_NACKERR	BIT(2)
#define   I2C_ARB_LOST		BIT(3)
#define   I2C_TIMEOUT		BIT(5)
#define   I2C_INTR_ALL		(I2C_TRANSAC_COMP | I2C_ACKERR | I2C_HS_NACKERR | \
				 I2C_ARB_LOST | I2C_TIMEOUT)
#define I2C_CONTROL		0x10
#define   I2C_CONTROL_RS	BIT(1)
#define   I2C_CONTROL_CLK_EXT	BIT(3)
#define   I2C_CONTROL_DIR_CHANGE BIT(4)
#define   I2C_CONTROL_ACKERR_DET BIT(5)
#define I2C_TRANSFER_LEN	0x14
#define I2C_TRANSAC_LEN		0x18
#define I2C_DELAY_LEN		0x1c
#define   I2C_DELAY_LEN_DEFAULT	0x0a	/* SCL periods between transactions */
#define I2C_TIMING		0x20	/* high phase: sample count - 1 [10:8], step count - 1 [5:0] */
#define   I2C_TIMING_SAMPLE	GENMASK(10, 8)
#define   I2C_TIMING_STEP	GENMASK(5, 0)
#define I2C_START		0x24
#define   I2C_TRANSAC_START	BIT(0)
#define I2C_EXT_CONF		0x28
#define   I2C_FS_START_CON	0x1800	/* start/stop hold for fast mode */
#define I2C_LTIMING		0x2c	/* low phase: sample count - 1 [8:6], step count - 1 [5:0] */
#define   I2C_LTIMING_SAMPLE	GENMASK(8, 6)
#define I2C_HS			0x30
#define I2C_IO_CONFIG		0x34
#define   I2C_IO_OPEN_DRAIN	0x0003
#define I2C_FIFO_ADDR_CLR	0x38
#define I2C_MCU_INTR		0x40
#define   I2C_MCU_INTR_EN	BIT(0)
#define I2C_TRANSFER_LEN_AUX	0x44
#define I2C_CLOCK_DIV		0x48
#define I2C_SOFTRESET		0x50

#define I2C_FIFO_SIZE		8
#define I2C_TIMEOUT_US		5000

/*
 * Source clock of the SCP I2C controllers and its divider (CLOCK_DIV + 1); the
 * SCL high and low phases are set separately (45 % / 55 % of the period) as
 * the step and sample counts of that clock.
 */
#define I2C_SRC_KHZ		62500
#define I2C_CLK_DIV		7
#define I2C_SPEED_KHZ		400
#define I2C_HIGH_PERCENT	45
#define I2C_MAX_STEP		64
#define I2C_MAX_SAMPLE		8

uint32_t i2c_errors;

static uint16_t rd(unsigned int bus, uint32_t reg)
{
	return REG16(SCP_I2C_BASE(bus) + reg);
}

static void wr(unsigned int bus, uint32_t reg, uint16_t v)
{
	REG16(SCP_I2C_BASE(bus) + reg) = v;
}

/* step and sample count (each minus one) for one SCL phase at the given speed */
static void i2c_counts(uint32_t src_khz, uint32_t khz, uint32_t *step, uint32_t *sample)
{
	uint32_t opt = (src_khz / 2 + khz - 1) / khz;
	uint32_t best = I2C_MAX_STEP * I2C_MAX_SAMPLE, s, st;

	*step = I2C_MAX_STEP;
	*sample = I2C_MAX_SAMPLE;
	for (s = 1; s <= I2C_MAX_SAMPLE; s++) {
		st = (opt + s - 1) / s;
		if (st > I2C_MAX_STEP)
			continue;
		if (st * s < best) {
			best = st * s;
			*step = st;
			*sample = s;
			if (best == opt)
				break;
		}
	}
	(*step)--;
	(*sample)--;
}

/*
 * Timing of each bus: what the controller holds when the firmware starts (set
 * up for these buses before), else the values computed for 400 kHz.
 */
static struct {
	bool valid;
	uint16_t timing, ltiming, clock_div, ext_conf, hs;
} i2c_cfg[CG_I2C_BUSES];

int i2c_init(unsigned int bus)
{
	uint32_t src = I2C_SRC_KHZ / I2C_CLK_DIV;
	uint32_t period = I2C_SPEED_KHZ * 50;	/* half period, scaled per phase */
	uint32_t hstep, hsample, lstep, lsample;

	if (bus >= CG_I2C_BUSES)
		return -ERR_ARG;
	REG32(SCP_CLK_GATE) |= CG_I2C_M | CG_I2C_B | CG_I2C(bus);
	/* computed, not taken over: reads of these registers are not reliable */
	if (!i2c_cfg[bus].valid) {
		i2c_counts(src, period / I2C_HIGH_PERCENT, &hstep, &hsample);
		i2c_counts(src, period / (100 - I2C_HIGH_PERCENT), &lstep, &lsample);
		i2c_cfg[bus].timing = (hsample << 8) | hstep;
		i2c_cfg[bus].ltiming = (lsample << 6) | lstep;
		i2c_cfg[bus].clock_div = I2C_CLK_DIV - 1;
		i2c_cfg[bus].ext_conf = I2C_FS_START_CON;
		i2c_cfg[bus].hs = 0;
		i2c_cfg[bus].valid = true;
		hlog("i2c%u: timing %x ltiming %x div %x ext %x\n", bus, i2c_cfg[bus].timing,
		     i2c_cfg[bus].ltiming, i2c_cfg[bus].clock_div, i2c_cfg[bus].ext_conf);
	}

	wr(bus, I2C_SOFTRESET, 1);
	wr(bus, I2C_INTR_MASK, 0);
	wr(bus, I2C_INTR_STAT, I2C_INTR_ALL);
	wr(bus, I2C_IO_CONFIG, I2C_IO_OPEN_DRAIN);
	wr(bus, I2C_CLOCK_DIV, i2c_cfg[bus].clock_div);
	wr(bus, I2C_TIMING, i2c_cfg[bus].timing);
	wr(bus, I2C_LTIMING, i2c_cfg[bus].ltiming);
	wr(bus, I2C_HS, i2c_cfg[bus].hs);
	wr(bus, I2C_EXT_CONF, i2c_cfg[bus].ext_conf);
	wr(bus, I2C_DELAY_LEN, I2C_DELAY_LEN_DEFAULT);
	return 0;
}

/* write wlen bytes, then (repeated start) read rlen bytes; each at most 8 */
int i2c_xfer(unsigned int bus, uint8_t addr, const uint8_t *w, unsigned int wlen,
	     uint8_t *r, unsigned int rlen)
{
	uint16_t ctrl = I2C_CONTROL_ACKERR_DET | I2C_CONTROL_CLK_EXT;
	uint64_t end;
	uint16_t st;
	unsigned int i;

	if (bus >= CG_I2C_BUSES || wlen > I2C_FIFO_SIZE || rlen > I2C_FIFO_SIZE || !(wlen || rlen))
		return -ERR_ARG;

	wr(bus, I2C_FIFO_ADDR_CLR, 1);
	wr(bus, I2C_INTR_STAT, I2C_INTR_ALL);
	wr(bus, I2C_INTR_MASK, I2C_INTR_ALL);
	if (wlen && rlen) {
		ctrl |= I2C_CONTROL_DIR_CHANGE | I2C_CONTROL_RS;
		wr(bus, I2C_SLAVE_ADDR, addr << 1);
		wr(bus, I2C_TRANSFER_LEN, wlen);
		wr(bus, I2C_TRANSFER_LEN_AUX, rlen);
		wr(bus, I2C_TRANSAC_LEN, 2);
	} else {
		wr(bus, I2C_SLAVE_ADDR, (addr << 1) | (rlen ? 1 : 0));
		wr(bus, I2C_TRANSFER_LEN, wlen ? wlen : rlen);
		wr(bus, I2C_TRANSAC_LEN, 1);
	}
	wr(bus, I2C_CONTROL, ctrl);
	for (i = 0; i < wlen; i++)
		REG8(SCP_I2C_BASE(bus) + I2C_DATA_PORT) = w[i];
	wr(bus, I2C_MCU_INTR, I2C_MCU_INTR_EN);
	dsb();
	wr(bus, I2C_START, I2C_TRANSAC_START);

	end = ticks_now() + (uint64_t)I2C_TIMEOUT_US * 13;
	do {
		st = rd(bus, I2C_INTR_STAT);
		if (st & I2C_INTR_ALL)
			break;
	} while (ticks_now() < end);
	wr(bus, I2C_INTR_STAT, st);

	if (!(st & I2C_INTR_ALL) || (st & ~I2C_TRANSAC_COMP & I2C_INTR_ALL)) {
		i2c_errors++;
		wr(bus, I2C_SOFTRESET, 1);
		i2c_init(bus);
		return st & (I2C_ACKERR | I2C_HS_NACKERR) ? -ERR_NACK : -ERR_TIMEOUT;
	}
	for (i = 0; i < rlen; i++)
		r[i] = REG8(SCP_I2C_BASE(bus) + I2C_DATA_PORT);
	return 0;
}

int i2c_read_reg(unsigned int bus, uint8_t addr, uint8_t reg, uint8_t *buf, unsigned int len)
{
	int ret = 0;

	while (len && !ret) {
		unsigned int n = MIN(len, (unsigned int)I2C_FIFO_SIZE);

		ret = i2c_xfer(bus, addr, &reg, 1, buf, n);
		reg += n;
		buf += n;
		len -= n;
	}
	return ret;
}

int i2c_write_reg(unsigned int bus, uint8_t addr, uint8_t reg, uint8_t val)
{
	uint8_t b[2] = { reg, val };

	return i2c_xfer(bus, addr, b, 2, NULL, 0);
}
