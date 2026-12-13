// SPDX-License-Identifier: GPL-3.0-or-later
/*
 * Minimal test firmware for the MT6785 SCP (Cortex-M4).
 *
 * Runs from SRAM with interrupts masked and polls the AP -> SCP IPC bit.
 * Commands from the AP: register peek/poke, I2C transfers on the SCP I2C
 * controllers and a single or periodic MMC5603 magnetometer measurement.
 * Every reply goes back through the SCP -> AP IPC with the share object
 * layout of the MT6785 mtk_scp driver.
 */
#include <stddef.h>
#include <stdint.h>

#include "proto.h"
#include "regs.h"

#define MMC5603_ADDR		0x30
#define MMC5603_REG_XOUT0	0x00
#define MMC5603_REG_XOUT2	0x06
#define MMC5603_REG_TOUT	0x09
#define MMC5603_REG_STATUS1	0x18
#define   MMC5603_MEAS_T_DONE	BIT(7)
#define   MMC5603_MEAS_M_DONE	BIT(6)
#define MMC5603_REG_CTRL0	0x1b
#define   MMC5603_CTRL0_MEAS_M	BIT(0)
#define   MMC5603_CTRL0_MEAS_T	BIT(1)
#define MMC5603_REG_ID		0x39

/* polling limits in loop iterations, each with at least one bus read */
#define SEND_TIMEOUT_LOOPS	20000000u
#define I2C_TIMEOUT_LOOPS	1000000u

extern uint32_t __bss_start[], __bss_end[], __stack_top[];

struct share_obj {
	uint32_t id;
	uint32_t len;
	uint32_t reserved[2];
	uint32_t payload[SCPFW_PAYLOAD_WORDS];
};

#define RECV_OBJ ((volatile struct share_obj *)SCPFW_RECV_OBJ)
#define SEND_OBJ ((volatile struct share_obj *)SCPFW_SEND_OBJ)

__attribute__((section(".status"), used))
volatile struct scpfw_status status;

static volatile uint32_t probe_active;
static volatile uint32_t probe_faulted;

static uint32_t msg[SCPFW_PAYLOAD_WORDS];

static struct {
	uint32_t period;
	uint32_t bus;
	uint32_t layout;
	uint32_t last;
	uint32_t count;
} sampling;

void *memset(void *s, int c, size_t n)
{
	uint8_t *p = s;

	while (n--)
		*p++ = (uint8_t)c;
	return s;
}

void *memcpy(void *d, const void *s, size_t n)
{
	uint8_t *dp = d;
	const uint8_t *sp = s;

	while (n--)
		*dp++ = *sp++;
	return d;
}

static inline void dsb(void)
{
	__asm volatile("dsb sy" ::: "memory");
}

static inline uint32_t cycles(void)
{
	return REG32(DWT_CYCCNT);
}

static void send_msg(uint32_t words)
{
	uint32_t n = 0, i;

	while (REG32(SCP_HOST_INT) & HOST_INT_IPC) {
		if (++n > SEND_TIMEOUT_LOOPS) {
			status.send_timeouts++;
			return;
		}
	}

	for (i = 0; i < words; i++)
		RECV_OBJ->payload[i] = msg[i];
	RECV_OBJ->len = words * 4;
	RECV_OBJ->id = SCPFW_IPI_ID;
	dsb();
	REG32(SCP_HOST_INT) = HOST_INT_IPC;
	status.messages++;
}

/* read or write one word; a bus fault sets probe_faulted instead of halting */
static uint32_t probe_read(uint32_t addr)
{
	uint32_t v;

	probe_faulted = 0;
	probe_active = 1;
	dsb();
	v = REG32(addr);
	dsb();
	probe_active = 0;
	return v;
}

static void probe_write(uint32_t addr, uint32_t val)
{
	probe_faulted = 0;
	probe_active = 1;
	dsb();
	REG32(addr) = val;
	dsb();
	probe_active = 0;
}

static void i2c_w16(uint32_t base, uint32_t reg, uint16_t v)
{
	REG16(base + reg) = v;
}

static uint16_t i2c_r16(uint32_t base, uint32_t reg)
{
	return REG16(base + reg);
}

/*
 * One FIFO transaction: write wlen bytes or read rlen bytes (exactly one of
 * them non-zero, at most 8). The timing registers keep their current values.
 */
static int i2c_txn(uint32_t bus, uint32_t layout, uint32_t addr,
		   const uint8_t *w, uint32_t wlen, uint8_t *r, uint32_t rlen,
		   uint32_t *istat)
{
	uint32_t base = SCP_I2C_BASE(bus);
	uint32_t len = wlen ? wlen : rlen;
	uint32_t n, s, i;
	uint16_t ctrl;

	if (bus > 2 || (layout != 1 && layout != 2) || !len || len > 8 ||
	    (wlen && rlen) || addr > 0x7f)
		return SCPFW_ERR_ARG;

	ctrl = i2c_r16(base, I2C_CONTROL);
	ctrl &= ~(I2C_CONTROL_RS | I2C_CONTROL_DMA_EN | I2C_CONTROL_DIR_CHG |
		  I2C_CONTROL_DMAACK | I2C_CONTROL_ASYNC);
	ctrl |= I2C_CONTROL_ACKERR_DET | I2C_CONTROL_CLK_EXT;
	i2c_w16(base, I2C_CONTROL, ctrl);
	i2c_w16(base, I2C_SLAVE_ADDR, (addr << 1) | (rlen ? 1 : 0));
	i2c_w16(base, I2C_INTR_STAT, I2C_TRANSAC_COMP | I2C_ACKERR |
		I2C_HS_NACKERR | I2C_ARB_LOST);
	i2c_w16(base, I2C_FIFO_ADDR_CLR, 1);
	i2c_w16(base, I2C_INTR_MASK, I2C_TRANSAC_COMP | I2C_ACKERR |
		I2C_HS_NACKERR | I2C_ARB_LOST);
	i2c_w16(base, I2C_TRANSFER_LEN, len);
	i2c_w16(base, I2C_TRANSAC_LEN, 1);
	for (i = 0; i < wlen; i++)
		REG8(base + I2C_DATA_PORT) = w[i];
	if (layout == 2)
		i2c_w16(base, I2C_V2_MCU_INTR, 1);
	dsb();
	i2c_w16(base, I2C_START, I2C_TRANSAC_START);

	for (n = 0; n < I2C_TIMEOUT_LOOPS; n++) {
		s = i2c_r16(base, I2C_INTR_STAT);
		if (s & (I2C_TRANSAC_COMP | I2C_ACKERR | I2C_HS_NACKERR |
			 I2C_ARB_LOST))
			break;
	}

	*istat = s | ((uint32_t)i2c_r16(base, I2C_START) << 16);
	i2c_w16(base, I2C_INTR_STAT, s);

	if (!(s & (I2C_TRANSAC_COMP | I2C_ACKERR | I2C_HS_NACKERR |
		   I2C_ARB_LOST))) {
		i2c_w16(base, I2C_FIFO_ADDR_CLR, 1);
		return SCPFW_ERR_TIMEOUT;
	}
	if (s & (I2C_ACKERR | I2C_HS_NACKERR | I2C_ARB_LOST)) {
		i2c_w16(base, I2C_FIFO_ADDR_CLR, 1);
		return SCPFW_ERR_NACK;
	}

	for (i = 0; i < rlen; i++)
		r[i] = REG8(base + I2C_DATA_PORT);
	return 0;
}

static int reg_read(uint32_t bus, uint32_t layout, uint32_t addr, uint8_t reg,
		    uint8_t *buf, uint32_t len, uint32_t *istat)
{
	int ret;

	ret = i2c_txn(bus, layout, addr, &reg, 1, NULL, 0, istat);
	if (ret)
		return ret;
	return i2c_txn(bus, layout, addr, NULL, 0, buf, len, istat);
}

static int reg_write(uint32_t bus, uint32_t layout, uint32_t addr, uint8_t reg,
		     uint8_t val, uint32_t *istat)
{
	uint8_t b[2] = { reg, val };

	return i2c_txn(bus, layout, addr, b, 2, NULL, 0, istat);
}

static int mmc5603_wait(uint32_t bus, uint32_t layout, uint8_t bit,
			uint32_t *istat)
{
	uint8_t st;
	int i, ret;

	for (i = 0; i < 500; i++) {
		ret = reg_read(bus, layout, MMC5603_ADDR, MMC5603_REG_STATUS1,
			       &st, 1, istat);
		if (ret)
			return ret;
		if (st & bit)
			return 0;
	}
	return SCPFW_ERR_TIMEOUT;
}

/* msg[3..]: id, x, y, z (20 bit, offset 2^19), temperature code, i2c status */
static int mmc5603_measure(uint32_t bus, uint32_t layout)
{
	uint8_t id = 0, d[9], t = 0;
	uint32_t istat = 0;
	int ret;

	ret = reg_read(bus, layout, MMC5603_ADDR, MMC5603_REG_ID, &id, 1, &istat);
	if (ret)
		goto out;
	ret = reg_write(bus, layout, MMC5603_ADDR, MMC5603_REG_CTRL0,
			MMC5603_CTRL0_MEAS_M, &istat);
	if (ret)
		goto out;
	ret = mmc5603_wait(bus, layout, MMC5603_MEAS_M_DONE, &istat);
	if (ret)
		goto out;
	ret = reg_read(bus, layout, MMC5603_ADDR, MMC5603_REG_XOUT0, d, 6, &istat);
	if (ret)
		goto out;
	ret = reg_read(bus, layout, MMC5603_ADDR, MMC5603_REG_XOUT2, d + 6, 3,
		       &istat);
	if (ret)
		goto out;
	ret = reg_write(bus, layout, MMC5603_ADDR, MMC5603_REG_CTRL0,
			MMC5603_CTRL0_MEAS_T, &istat);
	if (ret)
		goto out;
	ret = mmc5603_wait(bus, layout, MMC5603_MEAS_T_DONE, &istat);
	if (ret)
		goto out;
	ret = reg_read(bus, layout, MMC5603_ADDR, MMC5603_REG_TOUT, &t, 1, &istat);
out:
	msg[3] = id;
	msg[4] = ret ? 0 : ((uint32_t)d[0] << 12) | ((uint32_t)d[1] << 4) | (d[6] >> 4);
	msg[5] = ret ? 0 : ((uint32_t)d[2] << 12) | ((uint32_t)d[3] << 4) | (d[7] >> 4);
	msg[6] = ret ? 0 : ((uint32_t)d[4] << 12) | ((uint32_t)d[5] << 4) | (d[8] >> 4);
	msg[7] = t;
	msg[8] = istat;
	return ret;
}

static void handle_command(const uint32_t *cmd)
{
	uint32_t n = 3, i;
	int ret = 0;

	msg[0] = SCPFW_MSG_REPLY;
	msg[1] = cmd[1];

	switch (cmd[0]) {
	case SCPFW_CMD_PING:
		msg[n++] = status.heartbeat;
		msg[n++] = cycles();
		msg[n++] = SCPFW_VERSION;
		break;
	case SCPFW_CMD_PEEK:
		if (cmd[3] > 64 || (cmd[2] & 3)) {
			ret = SCPFW_ERR_ARG;
			break;
		}
		for (i = 0; i < cmd[3]; i++) {
			msg[n++] = probe_read(cmd[2] + 4 * i);
			if (probe_faulted) {
				ret = SCPFW_ERR_FAULT;
				break;
			}
		}
		break;
	case SCPFW_CMD_POKE:
		if (cmd[2] & 3) {
			ret = SCPFW_ERR_ARG;
			break;
		}
		probe_write(cmd[2], cmd[3]);
		if (probe_faulted) {
			ret = SCPFW_ERR_FAULT;
			break;
		}
		msg[n++] = probe_read(cmd[2]);
		break;
	case SCPFW_CMD_I2C: {
		/* bus, layout, addr, wlen, rlen, write bytes from word 7 on */
		const uint8_t *w = (const uint8_t *)&cmd[7];
		uint8_t r[8] = { 0 };
		uint32_t istat = 0;

		if (cmd[5] > 8 || cmd[6] > 8) {
			ret = SCPFW_ERR_ARG;
			break;
		}
		if (cmd[5])
			ret = i2c_txn(cmd[2], cmd[3], cmd[4], w, cmd[5], NULL, 0,
				      &istat);
		if (!ret && cmd[6])
			ret = i2c_txn(cmd[2], cmd[3], cmd[4], NULL, 0, r, cmd[6],
				      &istat);
		msg[n++] = istat;
		msg[n++] = r[0] | r[1] << 8 | r[2] << 16 | (uint32_t)r[3] << 24;
		msg[n++] = r[4] | r[5] << 8 | r[6] << 16 | (uint32_t)r[7] << 24;
		break;
	}
	case SCPFW_CMD_MAG:
		ret = mmc5603_measure(cmd[2], cmd[3]);
		n = 9;
		break;
	case SCPFW_CMD_SAMPLE:
		sampling.period = cmd[2];
		sampling.bus = cmd[3];
		sampling.layout = cmd[4];
		sampling.last = cycles();
		sampling.count = 0;
		break;
	default:
		ret = SCPFW_ERR_UNKNOWN;
		break;
	}

	msg[2] = ret;
	send_msg(n);
}

static void sample(void)
{
	int ret;

	msg[0] = SCPFW_MSG_SAMPLE;
	msg[1] = ++sampling.count;
	ret = mmc5603_measure(sampling.bus, sampling.layout);
	msg[2] = ret;
	msg[9] = cycles();
	send_msg(10);
}

void main(void)
{
	uint32_t cmd[SCPFW_PAYLOAD_WORDS];
	uint32_t g, i;

	status.magic = SCPFW_MAGIC;
	status.version = SCPFW_VERSION;
	status.boot_regs[0] = REG32(SCP_CLK_SEL);
	status.boot_regs[1] = REG32(SCP_CLK_EN);
	status.boot_regs[2] = REG32(SCP_CLK_GATE);
	status.boot_regs[3] = REG32(SCP_CLK_DIV_SEL);
	status.boot_regs[4] = REG32(SCP_WDT_CFG);
	status.boot_regs[5] = REG32(SCP_CLK_SRAM_PDN);
	status.boot_regs[6] = REG32(SCP_CLK_HIGH_VAL);
	status.boot_regs[7] = REG32(SCP_SECURE_CTRL);

	/* the watchdog may still run from the previous firmware */
	REG32(SCP_WDT_CFG) = 0;
	REG32(SCP_CLK_GATE) |= CG_I2C_M | CG_I2C_B;

	msg[0] = SCPFW_MSG_HELLO;
	msg[1] = SCPFW_VERSION;
	msg[2] = 0;
	for (i = 0; i < 8; i++)
		msg[3 + i] = status.boot_regs[i];
	msg[11] = REG32(SCP_SYS_CTRL);
	msg[12] = REG32(SCP_CLK_ON_CTRL);
	msg[13] = REG32(SCP_CLK_HIGH_CORE);
	msg[14] = REG32(SCB_VTOR);
	send_msg(15);

	for (;;) {
		status.heartbeat++;
		status.cyccnt = cycles();

		g = REG32(SCP_GIPC_IN);
		if (g & GIPC_AWAKE)
			REG32(SCP_GIPC_IN) = GIPC_AWAKE;
		if (g & GIPC_IPC0) {
			for (i = 0; i < SCPFW_PAYLOAD_WORDS; i++)
				cmd[i] = SEND_OBJ->payload[i];
			REG32(SCP_GIPC_IN) = GIPC_IPC0;
			status.commands++;
			handle_command(cmd);
		}

		if (sampling.period &&
		    cycles() - sampling.last >= sampling.period) {
			sampling.last += sampling.period;
			sample();
		}
	}
}

/* frame: r0-r3, r12, lr, pc, xpsr as stacked on exception entry */
void hardfault_c(uint32_t *frame)
{
	uint32_t pc = frame[6];
	uint16_t insn;

	status.fault_count++;
	status.fault_pc = pc;
	status.fault_cfsr = REG32(SCB_CFSR);
	status.fault_hfsr = REG32(SCB_HFSR);
	status.fault_bfar = REG32(SCB_BFAR);
	REG32(SCB_CFSR) = status.fault_cfsr;
	REG32(SCB_HFSR) = status.fault_hfsr;

	if (probe_active) {
		/* skip the faulting load or store */
		insn = *(volatile uint16_t *)pc;
		frame[6] = pc + ((insn & 0xf800) >= 0xe800 ? 4 : 2);
		probe_faulted = 1;
		return;
	}

	msg[0] = SCPFW_MSG_FAULT;
	msg[1] = status.fault_count;
	msg[2] = pc;
	msg[3] = status.fault_cfsr;
	msg[4] = status.fault_hfsr;
	msg[5] = status.fault_bfar;
	msg[6] = frame[5];
	send_msg(7);
	for (;;)
		;
}

__attribute__((naked)) static void hardfault_entry(void)
{
	__asm volatile(
		"tst lr, #4\n"
		"ite eq\n"
		"mrseq r0, msp\n"
		"mrsne r0, psp\n"
		"b hardfault_c\n");
}

__attribute__((naked, noreturn)) void reset_entry(void)
{
	__asm volatile(
		"cpsid i\n"
		"ldr r0, =__stack_top\n"
		"msr msp, r0\n"
		"b reset_c\n");
}

__attribute__((noreturn)) void reset_c(void)
{
	uint32_t *p;

	REG32(SYST_CSR) = 0;
	REG32(SCB_VTOR) = SCPFW_LOAD_ADDR;
	/* make bus faults of stores precise */
	REG32(SCB_ACTLR) |= ACTLR_DISDEFWBUF;
	REG32(DEMCR) |= DEMCR_TRCENA;
	REG32(DWT_CYCCNT) = 0;
	REG32(DWT_CTRL) |= 1;

	for (p = __bss_start; p < __bss_end; p++)
		*p = 0;
	main();
	for (;;)
		;
}

static void default_handler(void)
{
	for (;;)
		;
}

__attribute__((section(".vectors"), used))
const uintptr_t vectors[16] = {
	(uintptr_t)__stack_top,
	(uintptr_t)reset_entry,
	(uintptr_t)default_handler,	/* NMI */
	(uintptr_t)hardfault_entry,
	(uintptr_t)hardfault_entry,	/* MemManage */
	(uintptr_t)hardfault_entry,	/* BusFault */
	(uintptr_t)hardfault_entry,	/* UsageFault */
};
