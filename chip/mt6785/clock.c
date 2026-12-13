// SPDX-License-Identifier: GPL-3.0-or-later
/*
 * Clocks of the SCP: the core and the I2C/SPI controllers move from the 26 MHz
 * system clock to the internal oscillators, ULPOSC1 at 260 MHz and ULPOSC2 at
 * 330 MHz. The core runs from ULPOSC2 divided by 3 (110 MHz).
 *
 * Nothing of this survives a reset of the SCP subsystem, and the bootloader
 * does not set it up: the firmware does it at every start. The oscillators are
 * calibrated against the 26 MHz clock with the frequency meter of the AP.
 */
#include "chip.h"

#define ULPOSC1_MHZ		260
#define ULPOSC2_MHZ		330
/* a running ULPOSC1 within this of its frequency is kept as it is */
#define KEEP_PERMILLE		70
/* a calibration further off than this is an error */
#define CALI_PERMILLE		100
#define CALI_DEFAULT		32
#define OSC_ON_US		150
#define OSC_CG_US		50
#define CALI_SETTLE_US		50
#define METER_TIMEOUT_US	1000
#define BCK_TIMEOUT_US		1000

uint32_t clock_mhz;
uint32_t ulposc_cali[2], ulposc_count[2];

/* meter count of an oscillator at the given frequency */
static uint32_t meter_target(uint32_t mhz)
{
	return mhz * METER_REF_CYCLES / METER_REF_MHZ;
}

/* count of oscillator n (0: ULPOSC1, 1: ULPOSC2) in 1024 cycles of 26 MHz, 0 on timeout */
static uint32_t meter_count(unsigned int n)
{
	uint32_t dbg = REG32(AP_CLK_DBG_CFG), misc = REG32(AP_CLK_MISC_CFG_0);
	uint32_t cali0 = REG32(AP_CLK26CALI_0), cali1 = REG32(AP_CLK26CALI_1);
	uint32_t src = n ? DBG_BIST_SOURCE_ULPOSC2 : DBG_BIST_SOURCE_ULPOSC1;
	uint32_t count = 0;
	uint64_t end;

	REG32(AP_CLK_DBG_CFG) = (dbg & ~(DBG_MODE_MASK | DBG_BIST_SOURCE_MASK)) |
				DBG_MODE_SET_CLOCK | src << DBG_BIST_SOURCE_SHIFT;
	REG32(AP_CLK_MISC_CFG_0) = misc & ~MISC_METER_DIVISOR_MASK;
	REG32(AP_CLK26CALI_0) = cali0 | CALI_METER_ENABLE;
	REG32(AP_CLK26CALI_0) = cali0 | CALI_METER_ENABLE | CALI_METER_RUN;
	end = ticks_now() + (uint64_t)METER_TIMEOUT_US * (OSTIMER_HZ / 1000000);
	while (REG32(AP_CLK26CALI_0) & CALI_METER_RUN)
		if (ticks_now() > end)
			goto out;
	count = REG32(AP_CLK26CALI_1) & CALI_METER_COUNT;
out:
	REG32(AP_CLK26CALI_0) = cali0 & ~CALI_METER_ENABLE;
	REG32(AP_CLK_MISC_CFG_0) = misc;
	REG32(AP_CLK_DBG_CFG) = dbg;
	REG32(AP_CLK26CALI_0) = cali0;
	REG32(AP_CLK26CALI_1) = cali1;
	return count;
}

static bool near(uint32_t count, uint32_t target, uint32_t permille)
{
	uint32_t d = count > target ? count - target : target - count;

	return d * 1000 < target * permille;
}

static void ulposc_set_cali(unsigned int n, uint32_t cali)
{
	REG32(AP_ULPOSC_CON0(n)) = (REG32(AP_ULPOSC_CON0(n)) & ~ULPOSC_CALI_MASK) | cali;
	udelay(CALI_SETTLE_US);
}

static void ulposc_setup(unsigned int n)
{
	uint32_t v = REG32(AP_ULPOSC_CON0(n));

	v &= ~(ULPOSC_RSV_MASK | ULPOSC_DIV_MASK | ULPOSC_FBAND_MASK | ULPOSC_IBAND_MASK |
	       ULPOSC_CALI_MASK);
	v |= ULPOSC_CP_EN | (n ? ULPOSC2_DIV : ULPOSC1_DIV) << ULPOSC_DIV_SHIFT |
	     ULPOSC_IBAND << ULPOSC_IBAND_SHIFT | CALI_DEFAULT;
	REG32(AP_ULPOSC_CON0(n)) = v;
	REG32(AP_ULPOSC_CON1(n)) = (REG32(AP_ULPOSC_CON1(n)) | ULPOSC_CON1_BIT2) &
				   ~ULPOSC_CON1_MOD_MASK;
}

/* oscillator on and to the clock switch */
static void ulposc_on(unsigned int n)
{
	REG32(SCP_CLK_EN) |= CLK_EN_HIGH;
	if (n)
		REG32(SCP_CLK_ON_CTRL) &= ~HIGH_CORE_DIS_SUB;
	udelay(OSC_ON_US);
	if (n)
		REG32(SCP_CLK_HIGH_CORE) |= HIGH_CORE_CG;
	else
		REG32(SCP_CLK_EN) |= CLK_EN_HIGH_CG;
	udelay(OSC_CG_US);
}

/*
 * Lowest calibration value whose frequency reaches the target, or the one
 * below it if that is closer. Returns false if neither is near the target.
 */
static bool ulposc_calibrate(unsigned int n, uint32_t mhz)
{
	uint32_t target = meter_target(mhz), lo = 0, hi = ULPOSC_CALI_MAX, best, count;

	while (lo < hi) {
		uint32_t mid = (lo + hi) / 2;

		ulposc_set_cali(n, mid);
		if (meter_count(n) < target)
			lo = mid + 1;
		else
			hi = mid;
	}
	best = lo;
	ulposc_set_cali(n, best);
	count = meter_count(n);
	if (best && count > target) {
		uint32_t below;

		ulposc_set_cali(n, best - 1);
		below = meter_count(n);
		if (target - below < count - target) {
			best--;
			count = below;
		} else {
			ulposc_set_cali(n, best);
		}
	}
	ulposc_cali[n] = best;
	ulposc_count[n] = count;
	return near(count, target, CALI_PERMILLE);
}

static void bck_select(uint32_t reg, uint32_t mask, uint32_t sel, const char *what)
{
	uint64_t end = ticks_now() + (uint64_t)BCK_TIMEOUT_US * (OSTIMER_HZ / 1000000);

	REG32(reg) = (REG32(reg) & ~mask) | sel;
	while ((REG32(reg) & BCK_STATUS_MASK) != BCK_STATUS_ULPOSC) {
		if (ticks_now() > end) {
			hlog("clock: %s source not switched (%x)\n", what, REG32(reg));
			return;
		}
	}
}

void clock_init(void)
{
	bool ok;

	/* 26 MHz while the oscillators are set up; a restart may come from ULPOSC2 */
	REG32(SCP_CLK_SEL) = CLK_SEL_26M;
	REG32(SCP_CLK_DIV_SEL) = CLK_DIV_1;
	clock_mhz = METER_REF_MHZ;

	REG32(SCP_CORE_CTRL) &= ~CORE_CTRL_BIT3;
	REG32(SCP_CPU_VREQ) = CPU_VREQ_HW_MODE;
	REG32(SCP_SECURE_CTRL) &= ~ENABLE_SPM_MASK_VREQ;
	REG32(SCP_CLK_HIGH_CORE) &= ~HIGH_CORE_CG;
	REG32(SCP_PMICW_CTRL) &= ~PMICW_CTRL_EN;
	REG32(SCP_SYS_CTRL) |= AUTO_DDREN;
	REG32(SCP_CLK_SYS_VAL) = (REG32(SCP_CLK_SYS_VAL) & ~CLK_SETTLE_MASK) | CLK_SETTLE_MIN;
	REG32(SCP_CLK_HIGH_VAL) = (REG32(SCP_CLK_HIGH_VAL) & ~CLK_SETTLE_MASK) | CLK_SETTLE_MIN;
	REG32(SCP_CLK_SLEEP_CTRL) = (REG32(SCP_CLK_SLEEP_CTRL) & ~(VREQ_COUNTER_MASK |
				     EN_SLEEP_CTRL | SPM_SLEEP_MODE)) |
				    VREQ_COUNTER_MIN << VREQ_COUNTER_SHIFT;
	REG32(SCP_CLK_WAKE_CKSW) &= ~WAKE_CKSW_MASK;
	REG32(SCP_CLK_CTRL_A0) = CLK_CTRL_A0_EN;

	/* ULPOSC1 may still run calibrated from an earlier start */
	REG32(SCP_CLK_ON_CTRL) |= HIGH_CORE_DIS_SUB;
	ulposc_count[0] = meter_count(0);
	if (near(ulposc_count[0], meter_target(ULPOSC1_MHZ), KEEP_PERMILLE)) {
		ulposc_cali[0] = REG32(AP_ULPOSC_CON0(0)) & ULPOSC_CALI_MASK;
		ulposc_on(0);
		ok = true;
	} else {
		ulposc_setup(0);
		ulposc_on(0);
		ok = ulposc_calibrate(0, ULPOSC1_MHZ);
	}
	ulposc_setup(1);
	ulposc_on(1);
	ok = ulposc_calibrate(1, ULPOSC2_MHZ) && ok;
	hlog("clock: ulposc1 cali %u count %u, ulposc2 cali %u count %u (target %u %u)\n",
	     ulposc_cali[0], ulposc_count[0], ulposc_cali[1], ulposc_count[1],
	     meter_target(ULPOSC1_MHZ), meter_target(ULPOSC2_MHZ));
	if (!ok) {
		hlog("clock: oscillators off target, core stays at 26 MHz\n");
		return;
	}

	REG32(SCP_CLK_DIV_SEL) = CLK_DIV_3;
	REG32(SCP_CLK_SEL) = CLK_SEL_ULPOSC2;
	clock_mhz = ULPOSC2_MHZ / 3;

	bck_select(SCP_CLK_SPI_BCK, SPI_BCK_SEL_MASK, SPI_BCK_SEL_ULPOSC, "spi");
	bck_select(SCP_CLK_I2C_BCK, 0, I2C_BCK_SEL_ULPOSC, "i2c");
}
