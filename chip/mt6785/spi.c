// SPDX-License-Identifier: GPL-3.0-or-later
/*
 * SPI master of the SCP: MediaTek SPI controller (the AP's spi-mt65xx IP with
 * the split timing registers), FIFO mode, chip select by the controller,
 * completion polled.
 *
 * The end of a transfer is polled in STATUS1, not in STATUS0: a read of STATUS0
 * clears it, and a read in the same moment as the end of the transfer clears
 * the finish bit without returning it. STATUS0 is read once the controller is
 * idle, when the bit is set.
 */
#include "chip.h"

#define SPI_CFG0		0x00	/* CS hold - 1 [15:0], CS setup - 1 [31:16] */
#define SPI_CFG1		0x04
#define   SPI_CFG1_CS_IDLE	GENMASK(7, 0)
#define   SPI_CFG1_LOOP_SHIFT	8
#define   SPI_CFG1_LOOP		GENMASK(15, 8)
#define   SPI_CFG1_LEN_SHIFT	16
#define   SPI_CFG1_LEN		GENMASK(25, 16)
#define SPI_TX_DATA		0x10
#define SPI_RX_DATA		0x14
#define SPI_CMD			0x18
#define   SPI_CMD_ACT		BIT(0)
#define   SPI_CMD_RESUME	BIT(1)
#define   SPI_CMD_RST		BIT(2)
#define   SPI_CMD_PAUSE_EN	BIT(4)
#define   SPI_CMD_DEASSERT	BIT(5)
#define   SPI_CMD_CPHA		BIT(8)
#define   SPI_CMD_CPOL		BIT(9)
#define   SPI_CMD_RX_DMA	BIT(10)
#define   SPI_CMD_TX_DMA	BIT(11)
#define   SPI_CMD_TXMSBF	BIT(12)
#define   SPI_CMD_RXMSBF	BIT(13)
#define   SPI_CMD_RX_ENDIAN	BIT(14)
#define   SPI_CMD_TX_ENDIAN	BIT(15)
#define   SPI_CMD_FINISH_IE	BIT(16)
#define   SPI_CMD_PAUSE_IE	BIT(17)
#define SPI_STATUS0		0x1c	/* read clears, also a bit that gets set during the read */
#define   SPI_STATUS_FINISH	BIT(0)
#define   SPI_STATUS_PAUSE	BIT(1)
#define SPI_STATUS1		0x20
#define   SPI_STATUS1_IDLE	BIT(0)
#define SPI_CFG2		0x28	/* SCK high - 1 [15:0], SCK low - 1 [31:16] */

#define SPI_FIFO_SIZE		32
/* 32 bytes take about 60 us; a transfer without an end is repeated after a reset of the controller */
#define SPI_TIMEOUT_US		200
#define SPI_ATTEMPTS		3
#define SPI_RESET_US		5
#define SPI_ERRORS_LOGGED	8
/* timing: chip select setup and hold 10 cycles, idle 10 cycles, clock 1/14 of the source */
#define SPI_CFG0_VAL		0x00090009
#define SPI_CS_IDLE		9
#define SPI_CFG2_VAL		0x00060006

uint32_t spi_errors, spi_retries;

/* command and chip select idle time as set up, written without reading back */
static uint32_t spi_cmd, spi_cfg1;

static uint32_t rd(unsigned int bus, uint32_t reg)
{
	return REG32(SCP_SPI_BASE(bus) + reg);
}

static void wr(unsigned int bus, uint32_t reg, uint32_t v)
{
	REG32(SCP_SPI_BASE(bus) + reg) = v;
}

/* the reset runs in the clock domain of the controller: give it time before the next access */
static void spi_reset(unsigned int bus, uint32_t cmd)
{
	wr(bus, SPI_CMD, cmd | SPI_CMD_RST);
	udelay(SPI_RESET_US);
	wr(bus, SPI_CMD, cmd);
	udelay(SPI_RESET_US);
}

int spi_init(unsigned int bus)
{
	if (bus != 2)
		return -ERR_ARG;
	REG32(SCP_CLK_GATE) |= CG_SPI2;
	/* mode 0, MSB first, FIFO (no DMA), no pause, completion polled (no interrupt) */
	spi_cmd = SPI_CMD_TXMSBF | SPI_CMD_RXMSBF;
	spi_cfg1 = SPI_CS_IDLE;
	spi_reset(bus, spi_cmd);
	wr(bus, SPI_CFG0, SPI_CFG0_VAL);
	wr(bus, SPI_CFG2, SPI_CFG2_VAL);
	wr(bus, SPI_CFG1, spi_cfg1);
	(void)rd(bus, SPI_STATUS0);
	return 0;
}

static int spi_xfer_once(unsigned int bus, const uint8_t *tx, uint8_t *rx, unsigned int len)
{
	uint32_t cmd, w, st = 0, i;
	uint64_t end;

	if (!len || len > SPI_FIFO_SIZE)
		return -ERR_ARG;

	cmd = spi_cmd;
	(void)rd(bus, SPI_STATUS0);
	wr(bus, SPI_CFG1, spi_cfg1 | ((len - 1) << SPI_CFG1_LEN_SHIFT));
	for (i = 0; i < len; i += 4) {
		w = 0;
		memcpy(&w, tx + i, MIN(4u, len - i));
		wr(bus, SPI_TX_DATA, w);
	}
	dsb();
	wr(bus, SPI_CMD, cmd | SPI_CMD_ACT);

	end = ticks_now() + (uint64_t)SPI_TIMEOUT_US * 13;
	do {
		if (!(rd(bus, SPI_STATUS1) & SPI_STATUS1_IDLE))
			continue;
		st = rd(bus, SPI_STATUS0);
		if (st & (SPI_STATUS_FINISH | SPI_STATUS_PAUSE))
			break;
	} while (ticks_now() < end);
	if (!(st & SPI_STATUS_FINISH)) {
		spi_retries++;
		spi_reset(bus, cmd);
		return -ERR_TIMEOUT;
	}
	for (i = 0; i < len; i += 4) {
		w = rd(bus, SPI_RX_DATA);
		if (rx)
			memcpy(rx + i, &w, MIN(4u, len - i));
	}
	return 0;
}

/* full duplex transfer of len bytes (at most 32) with chip select asserted */
int spi_xfer(unsigned int bus, const uint8_t *tx, uint8_t *rx, unsigned int len)
{
	unsigned int i;
	int ret = -ERR_TIMEOUT;

	for (i = 0; i < SPI_ATTEMPTS && ret == -ERR_TIMEOUT; i++)
		ret = spi_xfer_once(bus, tx, rx, len);
	if (ret && spi_errors++ < SPI_ERRORS_LOGGED)
		hlog("spi%u: transfer failed (len %u, first byte %x)\n", bus, len, tx[0]);
	return ret;
}
