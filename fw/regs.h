/* SPDX-License-Identifier: GPL-3.0-or-later */
/*
 * MT6785 SCP (Cortex-M4) register map as seen from the SCP.
 *
 * The AP sees the same blocks at 0x10500000 (SRAM) and 0x105c0000 (CFG and
 * peripherals); the SCP sees its SRAM at 0 and the CFG block at 0x405c0000.
 * The layout matches the MT8183 SCP.
 */
#ifndef SCP_REGS_H
#define SCP_REGS_H

#include <stdint.h>

#define REG32(a)		(*(volatile uint32_t *)(uintptr_t)(a))
#define REG16(a)		(*(volatile uint16_t *)(uintptr_t)(a))
#define REG8(a)			(*(volatile uint8_t *)(uintptr_t)(a))
#define BIT(n)			(1u << (n))

#define SCP_SRAM_SIZE		0xc0000

#define SCP_CFG_BASE		0x405c0000u
#define SCP_HOST_INT		(SCP_CFG_BASE + 0x1c)	/* SCP -> AP interrupt */
#define   HOST_INT_IPC		BIT(0)
#define SCP_SPM_INT		(SCP_CFG_BASE + 0x20)
#define SCP_GIPC_IN		(SCP_CFG_BASE + 0x28)	/* AP -> SCP, write 1 to clear */
#define   GIPC_IPC0		BIT(0)
#define   GIPC_AWAKE		BIT(2)
#define SCP_GPR(n)		(SCP_CFG_BASE + 0x50 + 4 * (n))
#define SCP_WDT_CFG		(SCP_CFG_BASE + 0x84)
#define   WDT_ENABLE		BIT(31)
#define SCP_WDT_RELOAD		(SCP_CFG_BASE + 0x88)
#define SCP_SECURE_CTRL		(SCP_CFG_BASE + 0xe0)
#define SCP_SYS_CTRL		(SCP_CFG_BASE + 0xe4)
#define SCP_SLEEP_STATUS	(SCP_CFG_BASE + 0x114)

#define SCP_CLK_BASE		(SCP_CFG_BASE + 0x4000)
#define SCP_CLK_SEL		(SCP_CLK_BASE + 0x00)
#define SCP_CLK_EN		(SCP_CLK_BASE + 0x04)
#define SCP_CLK_HIGH_VAL	(SCP_CLK_BASE + 0x18)
#define SCP_CLK_DIV_SEL		(SCP_CLK_BASE + 0x24)
#define SCP_CLK_SRAM_PDN	(SCP_CLK_BASE + 0x2c)
#define SCP_CLK_GATE		(SCP_CLK_BASE + 0x30)
#define   CG_I2C_M		BIT(3)
#define   CG_I2C_B		BIT(4)
#define SCP_CLK_HIGH_CORE	(SCP_CLK_BASE + 0x5c)
#define SCP_CLK_ON_CTRL		(SCP_CLK_BASE + 0x6c)

#define SCP_I2C_BASE(n)		(SCP_CFG_BASE + 0x5000 + 0x1000 * (n))

/* MediaTek I2C controller, registers common to both layouts */
#define I2C_DATA_PORT		0x00
#define I2C_SLAVE_ADDR		0x04
#define I2C_INTR_MASK		0x08
#define I2C_INTR_STAT		0x0c
#define   I2C_TRANSAC_COMP	BIT(0)
#define   I2C_ACKERR		BIT(1)
#define   I2C_HS_NACKERR	BIT(2)
#define   I2C_ARB_LOST		BIT(3)
#define I2C_CONTROL		0x10
#define   I2C_CONTROL_RS	BIT(1)
#define   I2C_CONTROL_DMA_EN	BIT(2)
#define   I2C_CONTROL_CLK_EXT	BIT(3)
#define   I2C_CONTROL_DIR_CHG	BIT(4)
#define   I2C_CONTROL_ACKERR_DET BIT(5)
#define   I2C_CONTROL_DMAACK	BIT(8)
#define   I2C_CONTROL_ASYNC	BIT(9)
#define I2C_TRANSFER_LEN	0x14
#define I2C_TRANSAC_LEN		0x18
#define I2C_START		0x24
#define   I2C_TRANSAC_START	BIT(0)
#define I2C_FIFO_ADDR_CLR	0x38
#define I2C_SOFTRESET		0x50

/* registers that differ between the two controller layouts */
#define I2C_V1_TRANSFER_LEN_AUX	0x6c
#define I2C_V2_TRANSFER_LEN_AUX	0x44
#define I2C_V2_MCU_INTR		0x40

/* Cortex-M4 system registers */
#define SCB_ACTLR		0xe000e008u
#define   ACTLR_DISDEFWBUF	BIT(1)
#define SCB_ICSR		0xe000ed04u
#define SCB_VTOR		0xe000ed08u
#define SCB_SHCSR		0xe000ed24u
#define SCB_CFSR		0xe000ed28u
#define SCB_HFSR		0xe000ed2cu
#define SCB_BFAR		0xe000ed38u
#define SYST_CSR		0xe000e010u
#define DEMCR			0xe000edfcu
#define   DEMCR_TRCENA		BIT(24)
#define DWT_CTRL		0xe0001000u
#define DWT_CYCCNT		0xe0001004u

#endif
