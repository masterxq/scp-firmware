// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * MEMSIC MMC5603 magnetometer on SCP I2C0: single measurements started by the
 * hub, with the automatic set/reset of the sensor before each one.
 */
#include "hub.h"
#include "regs.h"

#define MMC_BUS			0
#define MMC_ADDR		0x30

#define MMC_XOUT0		0x00	/* x, y, z bits 19:12 and 11:4, then 0x06..0x08 bits 3:0 */
#define MMC_STATUS1		0x18
#define   MMC_MEAS_M_DONE	BIT(6)
#define MMC_CTRL0		0x1b
#define   MMC_TM_M		BIT(0)
#define   MMC_DO_SET		BIT(3)
#define   MMC_DO_RESET		BIT(4)
#define   MMC_AUTO_SR		BIT(5)
#define MMC_CTRL1		0x1c
#define   MMC_BW_6_6MS		0
#define   MMC_SW_RESET		BIT(7)
#define MMC_PRODUCT_ID		0x39
#define   MMC_ID		0x10

#define MMC_RESET_MS		20
#define MMC_ZERO		(1 << 19)	/* output of zero field */

int mmc_init(void)
{
	uint8_t id = 0;
	int ret;

	ret = i2c_read_reg(MMC_BUS, MMC_ADDR, MMC_PRODUCT_ID, &id, 1);
	hlog("mmc5603: id %x (%d)\n", id, ret);
	if (ret)
		return ret;
	if (id != MMC_ID)
		return -ERR_NODEV;
	i2c_write_reg(MMC_BUS, MMC_ADDR, MMC_CTRL1, MMC_SW_RESET);
	mdelay(MMC_RESET_MS);
	ret = i2c_write_reg(MMC_BUS, MMC_ADDR, MMC_CTRL1, MMC_BW_6_6MS);
	if (!ret)
		ret = mmc_set();
	return ret;
}

int mmc_set(void)
{
	return i2c_write_reg(MMC_BUS, MMC_ADDR, MMC_CTRL0, MMC_DO_SET);
}

int mmc_start(void)
{
	return i2c_write_reg(MMC_BUS, MMC_ADDR, MMC_CTRL0, MMC_TM_M | MMC_AUTO_SR);
}

/* raw field (20 bit, 16384 per gauss) with the zero offset removed */
int mmc_read(int32_t *raw)
{
	uint8_t st = 0, b[9];
	unsigned int i;
	int ret;

	ret = i2c_read_reg(MMC_BUS, MMC_ADDR, MMC_STATUS1, &st, 1);
	if (ret)
		return ret;
	if (!(st & MMC_MEAS_M_DONE))
		return -ERR_TIMEOUT;
	ret = i2c_read_reg(MMC_BUS, MMC_ADDR, MMC_XOUT0, b, sizeof(b));
	if (ret)
		return ret;
	for (i = 0; i < 3; i++)
		raw[i] = (int32_t)(((uint32_t)b[2 * i] << 12) | ((uint32_t)b[2 * i + 1] << 4) |
				   (b[6 + i] >> 4)) - MMC_ZERO;
	return 0;
}
