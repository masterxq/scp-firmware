// SPDX-License-Identifier: GPL-3.0-or-later
/*
 * TDK InvenSense ICM-4N607 accelerometer and gyroscope on SCP SPI2 (register
 * map of the ICM-42607 family).
 */
#include "hub.h"

#define ICM_READ		BIT(7)

#define ICM_DEVICE_CONFIG	0x01
#define   ICM_SPI_AP_4WIRE	BIT(2)
#define ICM_SIGNAL_PATH_RESET	0x02
#define   ICM_SOFT_RESET	BIT(4)
#define ICM_TEMP_DATA1		0x09
#define ICM_ACCEL_DATA_X1	0x0b	/* accel x, y, z then gyro x, y, z: big endian */
#define ICM_PWR_MGMT0		0x1f
#define   ICM_GYRO_MODE_SHIFT	2
#define   ICM_ACCEL_MODE_SHIFT	0
#define   ICM_MODE_OFF		0
#define   ICM_MODE_LN		3
#define ICM_GYRO_CONFIG0	0x20
#define ICM_ACCEL_CONFIG0	0x21
#define   ICM_FS_SHIFT		5
#define   ICM_ACCEL_FS_8G	1
#define   ICM_GYRO_FS_2000DPS	0
#define   ICM_ODR		GENMASK(3, 0)
#define ICM_GYRO_CONFIG1	0x23
#define ICM_ACCEL_CONFIG1	0x24
#define   ICM_UI_AVG_SHIFT	4
#define   ICM_UI_FILT_BW	GENMASK(2, 0)
#define ICM_INT_SOURCE0		0x2b
#define ICM_INTF_CONFIG1	0x36
#define   ICM_I3C_EN		GENMASK(3, 2)
#define   ICM_CLKSEL		GENMASK(1, 0)
#define   ICM_CLKSEL_PLL	1
#define ICM_WHO_AM_I		0x75
#define ICM_DATA_INVALID	(-32768)	/* output of a sensor that has no sample yet */

/* output data rate: code 5 = 1600 Hz, each code above halves it, 15 = 1.5625 Hz */
#define ICM_ODR_1600_MHZ	1600000u
#define ICM_ODR_CODE_MIN	5
#define ICM_ODR_CODE_MAX	15
#define ICM_GYRO_ODR_CODE_MAX	12	/* 12.5 Hz */
#define ICM_START_US		200	/* no register write for this long after a mode change */

uint8_t icm_whoami;
/* PWR_MGMT0 as last written; unknown after a failed write, which may have reached the chip */
#define ICM_PWR_UNKNOWN		0xff
static uint8_t pwr_mgmt = ICM_PWR_UNKNOWN;

static int icm_read_regs(uint8_t reg, uint8_t *buf, unsigned int len)
{
	uint8_t tx[16] = { reg | ICM_READ }, rx[16];
	int ret;

	if (len > sizeof(tx) - 1)
		return -ERR_ARG;
	ret = spi_xfer(ICM_SPI_BUS, tx, rx, len + 1);
	if (!ret)
		memcpy(buf, rx + 1, len);
	return ret;
}

static int icm_write(uint8_t reg, uint8_t val)
{
	uint8_t tx[2] = { reg, val };

	return spi_xfer(ICM_SPI_BUS, tx, NULL, 2);
}

static uint8_t icm_odr_code(uint32_t mhz, uint8_t max)
{
	uint8_t code = ICM_ODR_CODE_MIN;

	/* slowest rate that is still at least the requested one */
	while (code < max && (ICM_ODR_1600_MHZ >> (code + 1 - ICM_ODR_CODE_MIN)) >= mhz)
		code++;
	return code;
}

/*
 * Bandwidth of the low pass filter of the low noise mode (UI_FILT_BW: 1 180 Hz,
 * 3 73 Hz, 5 34 Hz, 7 16 Hz): about a third of the data rate, below the
 * Nyquist frequency down to 50 Hz.
 */
#define ICM_BW_180HZ		1
#define ICM_BW_73HZ		3
#define ICM_BW_34HZ		5
#define ICM_BW_16HZ		7

static uint8_t icm_filt_bw(uint8_t code)
{
	if (code <= 7)		/* 400 Hz and faster */
		return ICM_BW_180HZ;
	if (code == 8)		/* 200 Hz */
		return ICM_BW_73HZ;
	return code == 9 ? ICM_BW_34HZ : ICM_BW_16HZ;
}

int icm_init(void)
{
	uint8_t v;
	int ret;

	pwr_mgmt = ICM_PWR_UNKNOWN;
	ret = spi_init(ICM_SPI_BUS);
	if (ret)
		return ret;
	/* 4 wire SPI, then a soft reset (which also resets the interface setting) */
	icm_write(ICM_DEVICE_CONFIG, ICM_SPI_AP_4WIRE);
	ret = icm_read_regs(ICM_WHO_AM_I, &icm_whoami, 1);
	hlog("icm: who am i %x (%d)\n", icm_whoami, ret);
	if (ret)
		return ret;
	icm_write(ICM_SIGNAL_PATH_RESET, ICM_SOFT_RESET);
	mdelay(2);
	icm_write(ICM_DEVICE_CONFIG, ICM_SPI_AP_4WIRE);
	ret = icm_read_regs(ICM_WHO_AM_I, &v, 1);
	if (ret || v != icm_whoami || !v || v == 0xff) {
		hlog("icm: no answer after reset (%x, %d)\n", v, ret);
		return ret ? ret : -ERR_NODEV;
	}
	/* PLL clock, no I3C, no interrupts */
	ret = icm_read_regs(ICM_INTF_CONFIG1, &v, 1);
	if (!ret)
		ret = icm_write(ICM_INTF_CONFIG1, (v & ~(ICM_I3C_EN | ICM_CLKSEL)) | ICM_CLKSEL_PLL);
	if (!ret)
		ret = icm_write(ICM_INT_SOURCE0, 0);
	if (!ret)
		ret = icm_write(ICM_PWR_MGMT0, 0);
	if (ret)
		hlog("icm: setup failed (%d)\n", ret);
	else
		pwr_mgmt = 0;
	return ret;
}

int icm_power(bool accel, uint32_t accel_mhz, bool gyro, uint32_t gyro_mhz)
{
	uint8_t pwr = 0, code;
	int ret = 0;

	if (accel) {
		code = icm_odr_code(accel_mhz, ICM_ODR_CODE_MAX);
		ret = icm_write(ICM_ACCEL_CONFIG0, (ICM_ACCEL_FS_8G << ICM_FS_SHIFT) | code);
		if (!ret)
			ret = icm_write(ICM_ACCEL_CONFIG1, icm_filt_bw(code));
		pwr |= ICM_MODE_LN << ICM_ACCEL_MODE_SHIFT;
	}
	if (gyro && !ret) {
		code = icm_odr_code(gyro_mhz, ICM_GYRO_ODR_CODE_MAX);
		ret = icm_write(ICM_GYRO_CONFIG0, (ICM_GYRO_FS_2000DPS << ICM_FS_SHIFT) | code);
		if (!ret)
			ret = icm_write(ICM_GYRO_CONFIG1, icm_filt_bw(code));
		pwr |= ICM_MODE_LN << ICM_GYRO_MODE_SHIFT;
	}
	if (ret)
		return ret;
	if (pwr != pwr_mgmt) {
		ret = icm_write(ICM_PWR_MGMT0, pwr);
		udelay(ICM_START_US);
		pwr_mgmt = ret ? ICM_PWR_UNKNOWN : pwr;
	}
	return ret;
}

int icm_read(struct imu_data *d, bool accel, bool gyro)
{
	uint8_t b[12];
	unsigned int i;
	int ret;

	ret = icm_read_regs(accel ? ICM_ACCEL_DATA_X1 : ICM_ACCEL_DATA_X1 + 6, accel ? b : b + 6,
			    accel && gyro ? 12 : 6);
	if (ret)
		return ret;
	for (i = 0; i < 3; i++) {
		if (accel)
			d->accel[i] = (int16_t)(b[2 * i] << 8 | b[2 * i + 1]);
		if (gyro)
			d->gyro[i] = (int16_t)(b[6 + 2 * i] << 8 | b[7 + 2 * i]);
		if ((accel && d->accel[i] == ICM_DATA_INVALID) ||
		    (gyro && d->gyro[i] == ICM_DATA_INVALID))
			return -ERR_AGAIN;
	}
	return 0;
}
