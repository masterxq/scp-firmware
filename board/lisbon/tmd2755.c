// SPDX-License-Identifier: GPL-3.0-or-later
/*
 * ams TMD2755 ambient light and proximity sensor on SCP I2C0.
 *
 * Proximity runs without automatic pulse control (10 bit result, fixed pulse
 * count); the hardware offset calibration removes the crosstalk of the cover
 * glass. The light channel switches its gain between 16x, 128x and 1024x.
 */
#include "hub.h"

#define TMD_ENABLE		0x80
#define   TMD_PON		BIT(0)
#define   TMD_AEN		BIT(1)
#define   TMD_PEN		BIT(2)
#define   TMD_AWEN		BIT(3)
#define   TMD_PWEN		BIT(4)	/* must be set while AEN is */
#define TMD_ATIME		0x81	/* (ATIME + 1) * 2.78 ms */
#define TMD_PRATE		0x82	/* (PRATE + 1) * 88 us per proximity sample */
#define TMD_AWTIME		0x83
#define TMD_PERS		0x8c
#define TMD_CFG0		0x8d
#define   TMD_CFG0_DEFAULT	0x50
#define TMD_PCFG0		0x8e	/* PGAIN1 [7:6], PPULSE - 1 [5:0] */
#define TMD_PCFG1		0x8f	/* PPULSE_LENH [7:6], 0b11 [5:4], PLDRIVE [3:0] */
#define TMD_PCFG2		0x90	/* PPULSE_LENL: pulse length - 2 us */
#define TMD_CFG1		0x91	/* PGAIN2 [6:5], AGAIN [4:0] */
#define   TMD_PGAIN2_SHIFT	5
#define   TMD_AGAIN_16X		5
#define   TMD_AGAIN_128X	8
#define   TMD_AGAIN_1024X	11
#define TMD_ID			0x93
#define   TMD_ID_MASK		GENMASK(7, 2)
#define   TMD_ID_TMD2755	0x50
#define TMD_STATUS		0x94	/* write 1 to clear */
#define   TMD_ASAT		BIT(7)
#define   TMD_PSAT		BIT(6)
#define   TMD_CINT		BIT(3)
#define TMD_ALSL		0x95	/* CH0, then IR (CH1), then PDATA */
#define TMD_PDATAL		0x99	/* 10 bit result: PDATAL [9:2], PDATAH [1:0] */
#define TMD_PWTIME		0xa9
#define TMD_CFG8		0xaa
#define   TMD_CFG8_VALUE	0x29	/* required setting */
#define TMD_CFG3		0xab
#define   TMD_CFG3_DEFAULT	0x01
#define TMD_CFG6		0xae
#define   TMD_APC_DISABLE	BIT(6)
#define   TMD_CFG6_DEFAULT	0x3f
#define TMD_POFFSETL		0xc0	/* magnitude */
#define TMD_POFFSETH		0xc1	/* bit 0: negative */
#define TMD_CALIB		0xd7
#define   TMD_START_OFFSET_CAL	BIT(0)
#define TMD_CALIBCFG		0xd9
#define   TMD_BINSRCH_SHIFT	5	/* target 2^(n + 2) - 1 */
#define   TMD_CALIBCFG_RSVD	BIT(4)
#define   TMD_AUTO_OFFSET_ADJ	BIT(3)
#define   TMD_PROX_AVG_2	1
#define TMD_INTENAB		0xdd
#define TMD_TEST9		0xf9
#define   TMD_TEST9_VALUE	0x02	/* required setting */

/* operating point */
#define TMD_ATIME_VAL		0x35	/* 54 cycles, 150 ms */
#define TMD_PRATE_VAL		0x1f
#define TMD_PWTIME_VAL		0x11	/* 50 ms between proximity cycles */
#define TMD_PPULSES		48
#define TMD_PGAIN1		0	/* 1x */
#define TMD_PGAIN2		3	/* 10x */
#define TMD_PLDRIVE		5	/* about 7 mA */
#define TMD_PULSE_US		32
#define TMD_BINSRCH		4	/* calibration target 63 */
#define TMD_PERS_VAL		0x10
#define TMD_ATIME_STEP_US	2780	/* integration time per ATIME step */
#define TMD_ALS_MAX		(55 * 1024 - 1)
#define TMD_CAL_TIMEOUT_MS	200

static uint8_t enable, again = TMD_AGAIN_1024X;
static uint8_t offset_mag, offset_neg;
static bool offset_valid;
static uint32_t reads;
uint32_t tmd_resets;

#define TMD_CHECK_READS		32	/* enable register checked every this many reads */

static int wr(uint8_t reg, uint8_t val)
{
	return i2c_write_reg(TMD_BUS, TMD_ADDR, reg, val);
}

static int rd(uint8_t reg, uint8_t *buf, unsigned int len)
{
	return i2c_read_reg(TMD_BUS, TMD_ADDR, reg, buf, len);
}

/* light gain (AGAIN code: 16x, 128x, 1024x) times 10 */
static uint32_t tmd_gain_x10(uint8_t code)
{
	return code == TMD_AGAIN_16X ? 160 : code == TMD_AGAIN_128X ? 1280 : 10240;
}

static int tmd_cfg1(void)
{
	return wr(TMD_CFG1, (TMD_PGAIN2 << TMD_PGAIN2_SHIFT) | again);
}

int tmd_init(void)
{
	static const uint8_t init[][2] = {
		{ TMD_ENABLE, 0 },
		{ TMD_ATIME, TMD_ATIME_VAL },
		{ TMD_PRATE, TMD_PRATE_VAL },
		{ TMD_PERS, TMD_PERS_VAL },
		{ TMD_CFG0, TMD_CFG0_DEFAULT },
		{ TMD_PCFG0, (TMD_PGAIN1 << 6) | (TMD_PPULSES - 1) },
		{ TMD_PCFG1, 0x30 | TMD_PLDRIVE },
		{ TMD_PCFG2, TMD_PULSE_US - 2 },
		{ TMD_PWTIME, TMD_PWTIME_VAL },
		{ TMD_CFG8, TMD_CFG8_VALUE },
		{ TMD_CFG3, TMD_CFG3_DEFAULT },
		{ TMD_CFG6, TMD_CFG6_DEFAULT | TMD_APC_DISABLE },
		{ TMD_CALIBCFG, (TMD_BINSRCH << TMD_BINSRCH_SHIFT) | TMD_CALIBCFG_RSVD |
				TMD_AUTO_OFFSET_ADJ | TMD_PROX_AVG_2 },
		{ TMD_INTENAB, 0 },
		{ TMD_TEST9, TMD_TEST9_VALUE },
		/* the chip keeps its offset over a restart of the SCP and of Linux */
		{ TMD_POFFSETL, 0 },
		{ TMD_POFFSETH, 0 },
	};
	uint8_t id = 0;
	unsigned int i;
	int ret;

	ret = rd(TMD_ID, &id, 1);
	hlog("tmd2755: id %x (%d)\n", id, ret);
	if (ret)
		return ret;
	if ((id & TMD_ID_MASK) != TMD_ID_TMD2755)
		return -ERR_NODEV;
	for (i = 0; i < ARRAY_SIZE(init) && !ret; i++)
		ret = wr(init[i][0], init[i][1]);
	if (!ret)
		ret = tmd_cfg1();
	enable = 0;
	return ret;
}

int tmd_power(bool als, bool prox)
{
	uint8_t en = 0;
	int ret = 0;

	if (als)
		en |= TMD_PON | TMD_AEN | TMD_PWEN;
	if (prox)
		en |= TMD_PON | TMD_PEN | TMD_PWEN;
	if (en != enable) {
		ret = wr(TMD_ENABLE, en);
		if (!ret)
			enable = en;
	}
	return ret;
}

/*
 * A discharge into the sensor can reset the chip: its enable register then
 * reads 0. Set it up again with the offset it had.
 */
static void tmd_check(void)
{
	uint8_t en = 0, b[2] = { 0 };
	uint8_t want = enable;

	if (!want || rd(TMD_ENABLE, &en, 1) || en == want)
		return;
	tmd_resets++;
	hlog("tmd2755: enable %x instead of %x, set up again\n", en, want);
	if (tmd_init())
		return;
	if (offset_valid) {
		b[0] = offset_mag;
		b[1] = offset_neg;
		wr(TMD_POFFSETL, b[0]);
		wr(TMD_POFFSETH, b[1]);
	}
	tmd_power(want & TMD_AEN, want & TMD_PEN);
}

int tmd_read(struct tmd_state *st, bool als, bool prox)
{
	uint8_t b[7];
	int ret;

	if (++reads % TMD_CHECK_READS == 0)
		tmd_check();

	ret = rd(TMD_STATUS, b, sizeof(b));
	if (ret)
		return ret;
	st->status = b[0];
	if (b[0])
		wr(TMD_STATUS, b[0]);
	if (als) {
		uint8_t next = again;

		st->ch0 = b[1] | b[2] << 8;
		st->ir = b[3] | b[4] << 8;
		st->gain_x10 = tmd_gain_x10(again);
		/* next integration with a gain that keeps the result in range */
		if ((st->ch0 > TMD_ALS_MAX * 9 / 10 || (b[0] & TMD_ASAT)) && again > TMD_AGAIN_16X)
			next = again - 3;
		else if (st->ch0 < TMD_ALS_MAX / 20 && again < TMD_AGAIN_1024X)
			next = again + 3;
		if (next != again) {
			again = next;
			tmd_cfg1();
		}
	}
	if (prox)
		st->pdata = (uint16_t)(b[5] << 2 | (b[6] & 3));
	return 0;
}

uint32_t tmd_als_atime_us(void)
{
	return (TMD_ATIME_VAL + 1) * TMD_ATIME_STEP_US;
}

/* one light result per integration, read a little after its end */
uint32_t tmd_als_period_ms(void)
{
	return tmd_als_atime_us() / 1000 + 3;
}

/* crosstalk calibration: the chip searches the offset that brings PDATA to the target */
int tmd_calibrate_offset(int16_t *offset)
{
	uint8_t en = enable, st = 0, b[2];
	unsigned int t;
	int ret;

	ret = wr(TMD_ENABLE, TMD_PON);
	if (!ret)
		ret = wr(TMD_STATUS, 0xff);
	if (!ret)
		ret = wr(TMD_CALIB, TMD_START_OFFSET_CAL);
	for (t = 0; !ret && t < TMD_CAL_TIMEOUT_MS; t += 5) {
		mdelay(5);
		ret = rd(TMD_STATUS, &st, 1);
		if (st & TMD_CINT)
			break;
	}
	if (!ret && !(st & TMD_CINT))
		ret = -ERR_TIMEOUT;
	if (!ret)
		ret = rd(TMD_POFFSETL, b, 2);
	wr(TMD_STATUS, 0xff);
	wr(TMD_ENABLE, en);
	if (!ret) {
		*offset = (int16_t)(b[1] & 1 ? -b[0] : b[0]);
		offset_mag = b[0];
		offset_neg = b[1] & 1;
		offset_valid = true;
	}
	return ret;
}
