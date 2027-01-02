// SPDX-License-Identifier: GPL-3.0-or-later
/*
 * PC test bench of the SPI driver: chip/mt6785/spi.c compiled unchanged
 * against a model of the controller. The accesses of the driver go through the
 * class Reg, which stands in for a register.
 *
 * Model of the controller: STATUS1 bit 0 is set while it is idle; the end of a
 * transfer sets STATUS0 bit 0; a read of STATUS0 clears it, and a read within
 * RACE_CYCLES before the bit becomes visible clears it unseen (measured: up to
 * 13 core cycles). The transfer time and the time of an access vary from run to
 * run like the ratio of the two free running oscillators does from phone to phone.
 */
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>

#include "regs.h"
#undef REG32

static uint32_t reg_read(uint32_t a);
static void reg_write(uint32_t a, uint32_t v);

struct Reg {
	uint32_t a;

	operator uint32_t() const { return reg_read(a); }
	void operator=(uint32_t v) const { reg_write(a, v); }
	void operator|=(uint32_t v) const { reg_write(a, reg_read(a) | v); }
	void operator&=(uint32_t v) const { reg_write(a, reg_read(a) & v); }
};
#define REG32(x)	(Reg{ (uint32_t)(x) })

extern "C" {
/* no barrier instruction of the SCP on the host */
#define dsb scp_dsb
#include "chip.h"
#undef dsb
static void dsb(void)
{
}
#include "spi.c"
}

#define CORE_MHZ	110
#define RACE_CYCLES	13

static uint64_t core;			/* core cycles */
static uint64_t transfer_end;
static bool busy, finish;
static unsigned int access_cycles, bit_cycles_x16, starts;
static bool stuck;			/* the controller does not finish at all */
static uint32_t cfg1, sent[8], got;
static unsigned int fifo;

static void advance(unsigned int n)
{
	core += n;
	if (busy && !stuck && core >= transfer_end) {
		busy = false;
		finish = true;
		got = 0;
	}
}

static uint32_t reg_read(uint32_t a)
{
	uint32_t v = 0;

	advance(access_cycles);
	switch (a - SCP_SPI_BASE(2)) {
	case 0x1c:
		if (busy && !stuck && transfer_end - core <= RACE_CYCLES) {
			/* the bit gets set and cleared within this read */
			busy = false;
			got = 0;
			break;
		}
		v = finish;
		finish = false;
		break;
	case 0x20:
		v = !busy;
		break;
	case 0x14:
		v = busy ? 0xdeadbeef : ~sent[got++ & 7];
		break;
	}
	return v;
}

static void reg_write(uint32_t a, uint32_t v)
{
	advance(access_cycles);
	switch (a - SCP_SPI_BASE(2)) {
	case 0x04:
		cfg1 = v;
		break;
	case 0x10:
		sent[fifo++ & 7] = v;
		break;
	case 0x18:
		if (v & BIT(2)) {
			busy = finish = false;
			fifo = 0;
		}
		if (v & BIT(0)) {
			unsigned int bytes = (cfg1 >> 16 & 0x3ff) + 1;

			starts++;
			busy = true;
			fifo = 0;
			transfer_end = core + bytes * 8 * bit_cycles_x16 / 16 + 30;
		}
		break;
	}
}

extern "C" uint64_t ticks_now(void)
{
	advance(3 * access_cycles);
	return core * 13 / CORE_MHZ;
}

extern "C" void udelay(uint32_t us)
{
	advance(us * CORE_MHZ);
}

extern "C" void hlog(const char *, ...)
{
}

int main()
{
	unsigned int len, n = 0, wrong = 0;
	int ret;

	spi_init(2);
	for (access_cycles = 4; access_cycles <= 12; access_cycles++)
		for (bit_cycles_x16 = 380; bit_cycles_x16 < 410; bit_cycles_x16++)
			for (len = 1; len <= 32; len++) {
				uint8_t tx[32], rx[32] = {};
				unsigned int i;
				bool bad;

				for (i = 0; i < len; i++)
					tx[i] = (uint8_t)(i * 7 + len);
				ret = spi_xfer(2, tx, rx, len);
				bad = ret != 0;
				for (i = 0; i < len && !bad; i++)
					bad = rx[i] != (uint8_t)~tx[i];
				wrong += bad;
				n++;
			}
	printf("%-4s spi: %u of %u transfers failed, %u repeated\n",
	       wrong || spi_retries ? "FAIL" : "ok", wrong, n, spi_retries);
	wrong += spi_retries;

	/* a controller that never finishes: three attempts, then an error, then it works again */
	uint8_t tx[2] = { 1, 2 }, rx[2];

	stuck = true;
	starts = 0;
	ret = spi_xfer(2, tx, rx, 2);
	stuck = false;
	if (ret != -ERR_TIMEOUT || starts != 3 || spi_xfer(2, tx, rx, 2)) {
		printf("FAIL spi: controller without an end: %d after %u starts\n", ret, starts);
		wrong++;
	} else {
		printf("ok   spi: controller without an end\n");
	}
	return wrong ? 1 : 0;
}
