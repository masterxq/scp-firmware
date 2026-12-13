/* SPDX-License-Identifier: GPL-3.0-or-later */
/*
 * MT6785 SCP (Cortex-M4F) registers as seen from the SCP.
 *
 * The SCP sees its SRAM at 0 and its configuration block at 0x405c0000; the
 * AP sees the same blocks at 0x10500000 and 0x105c0000. The layout of the
 * configuration block matches the MT8183 SCP. Addresses with the top nibble
 * 0x2/0x3/0x6..0xf reach AP physical memory through the remap windows; the
 * window for the top nibble 0xa maps the AP register space 0x1xxxxxxx.
 */
#ifndef CHIP_REGS_H
#define CHIP_REGS_H

#include <stdint.h>

#define REG32(a)		(*(volatile uint32_t *)(uintptr_t)(a))
#define REG16(a)		(*(volatile uint16_t *)(uintptr_t)(a))
#define REG8(a)			(*(volatile uint8_t *)(uintptr_t)(a))
#define BIT(n)			(1u << (n))
#define GENMASK(h, l)		(((~0u) << (l)) & (~0u >> (31 - (h))))

#define SCP_SRAM_SIZE		0xc0000u

/* ---- configuration block ---- */
#define SCP_CFG_BASE		0x405c0000u
#define SCP_AP_RESOURCE		(SCP_CFG_BASE + 0x04)	/* resources the SCP requests from the SPM */
#define   AP_RESOURCE_ACTIVE	0x101	/* held by a running SCP */
#define SCP_BUS_RESOURCE	(SCP_CFG_BASE + 0x08)
#define SCP_HOST_INT		(SCP_CFG_BASE + 0x1c)	/* SCP -> AP interrupt */
#define   HOST_INT_IPC		BIT(0)
#define   HOST_INT_WDT		BIT(8)
#define SCP_SPM_INT		(SCP_CFG_BASE + 0x20)	/* SCP -> SPM wakeup request */
#define   SPM_INT_A2SPM		BIT(0)
#define SCP_GIPC_IN		(SCP_CFG_BASE + 0x28)	/* AP -> SCP, write 1 to clear */
#define   GIPC_IPC0		BIT(0)
#define   GIPC_AWAKE		BIT(2)	/* AP has taken the last SCP message */
#define SCP_GPR(n)		(SCP_CFG_BASE + 0x50 + 4 * (n))
/*
 * Watchdog: counts the timeout (ticks of its clock, at most 0xfffff) down
 * while enabled, a write of WDT_KICK starts it again. On expiry the AP gets
 * HOST_INT_WDT. A write of the configuration with WDT_EN clear stops it.
 */
#define SCP_WDT_CFG		(SCP_CFG_BASE + 0x84)
#define   WDT_EN		BIT(31)
#define   WDT_TIMEOUT		GENMASK(19, 0)
#define   WDT_HZ		32768u	/* clock of the timeout */
#define SCP_WDT_KICK		(SCP_CFG_BASE + 0x88)
#define   WDT_KICK		BIT(0)
/*
 * Core control: the bootloader sets bits 2..5 (only 2, 3 and 6 hold); bit 3 is
 * cleared before the clock setup (meaning not documented).
 */
#define SCP_CORE_CTRL		(SCP_CFG_BASE + 0xa0)
#define   CORE_CTRL_BIT3	BIT(3)
#define SCP_SECURE_CTRL		(SCP_CFG_BASE + 0xe0)
#define   ENABLE_SPM_MASK_VREQ	BIT(28)	/* SPM ignores the voltage request */
#define SCP_SYS_CTRL		(SCP_CFG_BASE + 0xe4)
#define   AUTO_DDREN		BIT(18)	/* DRAM requested by DRAM accesses */
#define SCP_SLEEP_STATUS	(SCP_CFG_BASE + 0x114)
#define   SLEEP_STATUS_A_SLEEP	BIT(0)
/*
 * Remap windows, one 6 bit field per 256 MiB window: the field holds the top
 * bits of the AP address the window shows.
 * CFG0: windows 0x2, 0x3, 0x6, 0x7; CFG1: 0x8..0xb; CFG2: 0xc, 0xe, 0xf.
 */
#define SCP_REMAP_CFG0		(SCP_CFG_BASE + 0x120)
#define SCP_REMAP_CFG1		(SCP_CFG_BASE + 0x124)
#define SCP_REMAP_CFG2		(SCP_CFG_BASE + 0x128)
#define SCP_REMAP_SHIFT		28
#define SCP_REMAP_OFFSET_MASK	GENMASK(27, 0)
#define   REMAP_FIELD_MASK	GENMASK(5, 0)
#define   REMAP_CFG1_SHIFT(w)	(8 * ((w) - 0x8))	/* window 0x8..0xb */

/* ---- interrupt controller ---- */
#define SCP_INTC_BASE		(SCP_CFG_BASE + 0x2000)
#define SCP_INTC_STATUS		(SCP_INTC_BASE + 0x00)
#define SCP_INTC_ENABLE		(SCP_INTC_BASE + 0x04)
#define SCP_INTC_OUTPUT		(SCP_INTC_BASE + 0x08)
#define SCP_INTC_WAKEUP		(SCP_INTC_BASE + 0x0c)
#define SCP_INTC_STATUS_MSB	(SCP_INTC_BASE + 0x80)
#define SCP_INTC_ENABLE_MSB	(SCP_INTC_BASE + 0x84)
#define SCP_INTC_OUTPUT_MSB	(SCP_INTC_BASE + 0x88)
#define SCP_INTC_WAKEUP_MSB	(SCP_INTC_BASE + 0x8c)

/* interrupt numbers (also the NVIC line) */
#define SCP_IRQ_IPC0		0
#define SCP_IRQ_EINT		6
#define SCP_IRQ_I2C0		10
#define SCP_IRQ_TIMER0		15
#define SCP_IRQ_SPI2		31
#define SCP_IRQ_INFRA		41
#define SCP_IRQ_COUNT		64

/* ---- timers: six down counters and the 64 bit OS timer ---- */
#define SCP_TIMER_BASE(n)	(SCP_CFG_BASE + 0x3000 + 0x10 * (n))
#define SCP_TIMER_EN(n)		(SCP_TIMER_BASE(n) + 0x00)
#define   TIMER_ENABLE		BIT(0)
#define   TIMER_CLK_MASK	GENMASK(5, 4)
#define   TIMER_CLK_32K		(0u << 4)
#define   TIMER_CLK_26M		(1u << 4)
#define SCP_TIMER_RESET_VAL(n)	(SCP_TIMER_BASE(n) + 0x04)
#define SCP_TIMER_VAL(n)	(SCP_TIMER_BASE(n) + 0x08)
#define SCP_TIMER_IRQ_CTRL(n)	(SCP_TIMER_BASE(n) + 0x0c)
#define   TIMER_IRQ_ENABLE	BIT(0)
#define   TIMER_IRQ_STATUS	BIT(4)
#define   TIMER_IRQ_CLEAR	BIT(5)
#define TIMER_32K_HZ		32768u
#define SCP_OSTIMER_CON		(SCP_CFG_BASE + 0x3080)
#define   OSTIMER_EN		BIT(0)
#define SCP_OSTIMER_VAL_L	(SCP_CFG_BASE + 0x308c)
#define SCP_OSTIMER_VAL_H	(SCP_CFG_BASE + 0x3090)
/* the OS timer counts the 13 MHz system counter of the AP (arch counter) */
#define OSTIMER_HZ		13000000u

/* ---- clock control ---- */
/*
 * The core runs from the 26 MHz system clock (topckgen scp_sel) after a reset.
 * Two internal oscillators (ULPOSC1, ULPOSC2) give the higher clocks; their
 * frequency is set by a calibration field in the AP's apmixedsys (AP_ULPOSC_*)
 * and measured with the frequency meter of topckgen (AP_CLK26CALI_*). The
 * sources of the I2C and SPI controllers are selected here as well; their
 * status field reads ACK once the switch is done.
 */
#define SCP_CLK_BASE		(SCP_CFG_BASE + 0x4000)
#define SCP_CLK_SEL		(SCP_CLK_BASE + 0x00)
#define   CLK_SEL_MASK		GENMASK(1, 0)
#define   CLK_SEL_26M		0
#define   CLK_SEL_32K		1
#define   CLK_SEL_ULPOSC2	2
#define   CLK_SEL_ULPOSC1	3
#define SCP_CLK_EN		(SCP_CLK_BASE + 0x04)
#define   CLK_EN_SYS		BIT(0)	/* 26 MHz request */
#define   CLK_EN_HIGH		BIT(1)	/* oscillators on */
#define   CLK_EN_HIGH_CG	BIT(2)	/* ULPOSC1 to the clock switch */
#define SCP_CLK_SYS_VAL		(SCP_CLK_BASE + 0x14)	/* settle time of the 26 MHz clock */
#define SCP_CLK_HIGH_VAL	(SCP_CLK_BASE + 0x18)	/* settle time of the oscillators */
#define   CLK_SETTLE_MASK	GENMASK(9, 0)
#define   CLK_SETTLE_MIN	1
#define SCP_CLK_SLEEP_CTRL	(SCP_CLK_BASE + 0x20)
#define   EN_SLEEP_CTRL		BIT(0)
#define   VREQ_COUNTER_MASK	GENMASK(7, 1)
#define   VREQ_COUNTER_SHIFT	1
#define   VREQ_COUNTER_MIN	1
#define   SPM_SLEEP_MODE	BIT(8)
#define SCP_CLK_DIV_SEL		(SCP_CLK_BASE + 0x24)
#define   CLK_DIV_1		0
#define   CLK_DIV_2		1
#define   CLK_DIV_4		2
#define   CLK_DIV_3		3
#define SCP_CLK_GATE		(SCP_CLK_BASE + 0x30)
#define   CG_TIMER_M		BIT(0)
#define   CG_TIMER_B		BIT(1)
#define   CG_I2C_M		BIT(3)
#define   CG_I2C_B		BIT(4)
#define   CG_GPIO_M		BIT(5)
#define   CG_SPI0		BIT(13)
#define   CG_SPI1		BIT(14)
#define   CG_SPI2		BIT(15)
#define   CG_I2C(n)		BIT(21 + (n))	/* bus clock of I2C0, I2C1 */
#define   CG_I2C_BUSES		2
#define SCP_PMICW_CTRL		(SCP_CLK_BASE + 0x34)
#define   PMICW_CTRL_EN		BIT(0)
#define SCP_CLK_WAKE_CKSW	(SCP_CLK_BASE + 0x40)
#define   WAKE_CKSW_MASK	GENMASK(1, 0)
#define SCP_CLK_SPI_BCK		(SCP_CLK_BASE + 0x4c)
#define   SPI_BCK_SEL_MASK	GENMASK(1, 0)
#define   SPI_BCK_SEL_ULPOSC	2
#define SCP_CLK_I2C_BCK		(SCP_CLK_BASE + 0x50)
#define   I2C_BCK_SEL_ULPOSC	BIT(1)
#define   BCK_STATUS_MASK	GENMASK(11, 8)
#define   BCK_STATUS_ULPOSC	(4u << 8)
#define SCP_CPU_VREQ		(SCP_CLK_BASE + 0x54)
#define   CPU_VREQ_HW_MODE	0x10001	/* voltage request follows the core state */
#define SCP_CLK_HIGH_CORE	(SCP_CLK_BASE + 0x5c)
#define   HIGH_CORE_CG		BIT(1)	/* ULPOSC2 to the clock switch */
#define SCP_CLK_ON_CTRL		(SCP_CLK_BASE + 0x6c)
#define   HIGH_CORE_DIS_SUB	BIT(5)	/* ULPOSC2 off */
#define SCP_CLK_CTRL_A0		(SCP_CLK_BASE + 0xa0)
#define   CLK_CTRL_A0_EN	BIT(0)	/* set with the clock setup (meaning not documented) */

/* ---- external interrupts (EINT) of the SCP ---- */
#define SCP_EINT_BASE		(SCP_CFG_BASE + 0xa000)
#define SCP_EINT_STATUS		(SCP_EINT_BASE + 0x000)
#define SCP_EINT_ACK		(SCP_EINT_BASE + 0x040)
#define SCP_EINT_MASK		(SCP_EINT_BASE + 0x080)
#define SCP_EINT_MASK_SET	(SCP_EINT_BASE + 0x0c0)
#define SCP_EINT_MASK_CLR	(SCP_EINT_BASE + 0x100)
#define SCP_EINT_SENS_SET	(SCP_EINT_BASE + 0x180)	/* 1: level */
#define SCP_EINT_SENS_CLR	(SCP_EINT_BASE + 0x1c0)	/* 0: edge */
#define SCP_EINT_POL_SET	(SCP_EINT_BASE + 0x340)	/* 1: high/rising */
#define SCP_EINT_POL_CLR	(SCP_EINT_BASE + 0x380)	/* 0: low/falling */
#define SCP_EINT_D0_EN		(SCP_EINT_BASE + 0x400)	/* domain 0 (SCP) enable */

/* ---- I2C (MediaTek I2C controller, FIFO mode) ---- */
#define SCP_I2C_BASE(n)		(SCP_CFG_BASE + 0x5000 + 0x1000 * (n))

/* ---- SPI (MediaTek SPI controller) ---- */
#define SCP_SPI_BASE(n)		(SCP_CFG_BASE + 0xf000 + 0x1000 * (n))

/* ---- AP registers through the remap window 0xa ---- */
#define AP_REG(a)		(0xa0000000u + ((a) & 0x0fffffffu))
/* awake requests of the AP (infracfg), raised as SCP_IRQ_INFRA */
#define AP_INFRA_IRQ_SET	AP_REG(0x10001b14)
#define AP_INFRA_IRQ_CLR	AP_REG(0x10001b18)
#define   INFRA_IRQ_REQ_MASK	GENMASK(3, 0)
#define   INFRA_AWAKE_LOCK	BIT(0)
#define   INFRA_AWAKE_UNLOCK	BIT(1)

/* frequency meter of topckgen: counts a clock during 1024 cycles of 26 MHz */
#define AP_CLK_DBG_CFG		AP_REG(0x1000010c)
#define   DBG_MODE_MASK		GENMASK(1, 0)
#define   DBG_MODE_SET_CLOCK	0
#define   DBG_BIST_SOURCE_MASK	GENMASK(21, 16)
#define   DBG_BIST_SOURCE_SHIFT	16
#define   DBG_BIST_SOURCE_ULPOSC2 0x25
#define   DBG_BIST_SOURCE_ULPOSC1 0x26
#define AP_CLK_MISC_CFG_0	AP_REG(0x10000110)
#define   MISC_METER_DIVISOR_MASK GENMASK(31, 24)	/* 0: divide by 1 */
#define AP_CLK26CALI_0		AP_REG(0x10000220)
#define   CALI_METER_ENABLE	BIT(12)
#define   CALI_METER_RUN	BIT(4)	/* cleared by the meter when done */
#define AP_CLK26CALI_1		AP_REG(0x10000224)
#define   CALI_METER_COUNT	GENMASK(15, 0)
#define METER_REF_CYCLES	1024
#define METER_REF_MHZ		26

/*
 * Oscillator setup (apmixedsys), CON0 and CON1 per oscillator. CON0: CALI
 * sets the frequency (higher value, higher frequency), the other fields
 * select its range.
 */
#define AP_ULPOSC_CON0(n)	AP_REG(0x1000c700 + 8 * (n))	/* 0: ULPOSC1, 1: ULPOSC2 */
#define AP_ULPOSC_CON1(n)	(AP_ULPOSC_CON0(n) + 4)
#define   ULPOSC_CALI_MASK	GENMASK(5, 0)
#define   ULPOSC_CALI_MAX	63
#define   ULPOSC_IBAND_MASK	GENMASK(12, 6)
#define   ULPOSC_IBAND_SHIFT	6
#define   ULPOSC_IBAND		4
#define   ULPOSC_FBAND_MASK	GENMASK(16, 13)
#define   ULPOSC_DIV_MASK	GENMASK(22, 17)
#define   ULPOSC_DIV_SHIFT	17
#define   ULPOSC1_DIV		12
#define   ULPOSC2_DIV		16
#define   ULPOSC_CP_EN		BIT(23)
#define   ULPOSC_RSV_MASK	GENMASK(31, 24)
#define   ULPOSC_CON1_MOD_MASK	GENMASK(1, 0)
#define   ULPOSC_CON1_BIT2	BIT(2)	/* set with the setup (meaning not documented) */

/* ---- Cortex-M4 system registers ---- */
#define SCB_ACTLR		0xe000e008u
#define   ACTLR_DISDEFWBUF	BIT(1)
#define NVIC_ISER(n)		(0xe000e100u + 4 * (n))
#define NVIC_ICER(n)		(0xe000e180u + 4 * (n))
#define NVIC_ISPR(n)		(0xe000e200u + 4 * (n))
#define NVIC_ICPR(n)		(0xe000e280u + 4 * (n))
#define NVIC_IPR(n)		(0xe000e400u + (n))
#define SCB_ICSR		0xe000ed04u
#define SCB_VTOR		0xe000ed08u
#define SCB_SCR			0xe000ed10u
#define   SCR_SLEEPDEEP		BIT(2)
#define SCB_SHCSR		0xe000ed24u
#define SCB_CFSR		0xe000ed28u
#define SCB_HFSR		0xe000ed2cu
#define SCB_BFAR		0xe000ed38u
#define SCB_CPACR		0xe000ed88u
#define   CPACR_CP10_CP11	(0xfu << 20)
#define FPU_FPCCR		0xe000ef34u
#define   FPCCR_ASPEN		BIT(31)
#define   FPCCR_LSPEN		BIT(30)
#define SYST_CSR		0xe000e010u
#define DEMCR			0xe000edfcu
#define   DEMCR_TRCENA		BIT(24)
#define DWT_CTRL		0xe0001000u
#define DWT_CYCCNT		0xe0001004u

#endif
