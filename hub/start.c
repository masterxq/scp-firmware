// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * Start, vector table and exceptions of the SCP sensor hub firmware.
 *
 * The AP copies the image to SRAM 0x800 and puts its first two words (initial
 * stack pointer and reset entry) at SRAM 0, where the core takes its vectors
 * from when the reset is released. The reset entry moves VTOR to the image.
 */
#include "hub.h"
#include "regs.h"

extern uint32_t __bss_start[], __bss_end[], __stack_bottom[], __stack_top[];

#define STACK_FILL		0xa5a5a5a5u
#define STACK_FILL_GAP		64	/* bytes below the stack pointer of reset_c left alone */
extern uint32_t __image_end[];

void main(void) __attribute__((noreturn));

/* state of the last fault, readable from the AP in SRAM */
struct fault_info {
	uint32_t count;
	uint32_t pc, lr, cfsr, hfsr, bfar, psr;
} fault_info;

static void halt(void) __attribute__((noreturn));
static void halt(void)
{
	for (;;)
		__asm volatile("wfi");
}

/* frame: r0-r3, r12, lr, pc, xpsr as stacked on exception entry */
void fault_c(uint32_t *frame)
{
	fault_info.count++;
	fault_info.pc = frame[6];
	fault_info.lr = frame[5];
	fault_info.psr = frame[7];
	fault_info.cfsr = REG32(SCB_CFSR);
	fault_info.hfsr = REG32(SCB_HFSR);
	fault_info.bfar = REG32(SCB_BFAR);
	hlog("FAULT pc %x lr %x cfsr %x hfsr %x bfar %x\n", fault_info.pc,
	     fault_info.lr, fault_info.cfsr, fault_info.hfsr, fault_info.bfar);
	/* report as watchdog: the AP marks the SCP as crashed */
	REG32(SCP_HOST_INT) = HOST_INT_WDT;
	halt();
}

__attribute__((naked)) static void fault_entry(void)
{
	__asm volatile(
		"tst lr, #4\n"
		"ite eq\n"
		"mrseq r0, msp\n"
		"mrsne r0, psp\n"
		"b fault_c\n");
}

static void irq_unexpected(void)
{
	uint32_t ipsr;

	__asm volatile("mrs %0, ipsr" : "=r"(ipsr));
	irq_disable(ipsr - 16);
	hlog("unexpected irq %u\n", (unsigned int)(ipsr - 16));
}

static void irq_ipc(void)
{
	ipi_irq();
}

static void irq_eint(void)
{
	sensors_eint();
}

static void irq_timer0(void)
{
	timer_irq();
}

static void irq_infra(void)
{
	infra_irq();
}

__attribute__((naked, noreturn)) void reset_entry(void)
{
	__asm volatile(
		"cpsid i\n"
		"ldr r0, =__stack_top\n"
		"msr msp, r0\n"
		"b reset_c\n");
}

extern const uintptr_t vectors[16 + SCP_IRQ_COUNT];

__attribute__((noreturn)) void reset_c(void)
{
	uint32_t *p;

	REG32(SYST_CSR) = 0;
	REG32(SCB_VTOR) = (uintptr_t)vectors;
	/* precise bus faults */
	REG32(SCB_ACTLR) |= ACTLR_DISDEFWBUF;
	/* FPU on, lazy stacking of the FP context in exceptions */
	REG32(SCB_CPACR) |= CPACR_CP10_CP11;
	REG32(FPU_FPCCR) |= FPCCR_ASPEN | FPCCR_LSPEN;
	__asm volatile("dsb\n isb");
	REG32(DEMCR) |= DEMCR_TRCENA;
	REG32(DWT_CYCCNT) = 0;
	REG32(DWT_CTRL) |= 1;
	for (p = __bss_start; p < __bss_end; p++)
		*p = 0;
	/* fill the free stack to measure its use */
	for (p = __stack_bottom; (uintptr_t)p < (uintptr_t)__builtin_frame_address(0) - STACK_FILL_GAP; p++)
		*p = STACK_FILL;
	/* usage, bus and memory faults as their own exceptions */
	REG32(SCB_SHCSR) |= BIT(16) | BIT(17) | BIT(18);
	main();
}

#define IRQ(n)		[16 + (n)]

__attribute__((section(".vectors"), used))
const uintptr_t vectors[16 + SCP_IRQ_COUNT] = {
	[0] = (uintptr_t)__stack_top,
	[1] = (uintptr_t)reset_entry,
	[2] = (uintptr_t)fault_entry,	/* NMI */
	[3] = (uintptr_t)fault_entry,	/* HardFault */
	[4] = (uintptr_t)fault_entry,	/* MemManage */
	[5] = (uintptr_t)fault_entry,	/* BusFault */
	[6] = (uintptr_t)fault_entry,	/* UsageFault */
	[11] = (uintptr_t)irq_unexpected,	/* SVC */
	[14] = (uintptr_t)irq_unexpected,	/* PendSV */
	[15] = (uintptr_t)irq_unexpected,	/* SysTick */
	IRQ(0) = (uintptr_t)irq_ipc,
	IRQ(1) = (uintptr_t)irq_ipc,
	IRQ(2) = (uintptr_t)irq_ipc,
	IRQ(3) = (uintptr_t)irq_ipc,
	IRQ(4) = (uintptr_t)irq_unexpected, IRQ(5) = (uintptr_t)irq_unexpected,
	IRQ(SCP_IRQ_EINT) = (uintptr_t)irq_eint,
	IRQ(7) = (uintptr_t)irq_unexpected, IRQ(8) = (uintptr_t)irq_unexpected,
	IRQ(9) = (uintptr_t)irq_unexpected, IRQ(10) = (uintptr_t)irq_unexpected,
	IRQ(11) = (uintptr_t)irq_unexpected, IRQ(12) = (uintptr_t)irq_unexpected,
	IRQ(13) = (uintptr_t)irq_unexpected, IRQ(14) = (uintptr_t)irq_unexpected,
	IRQ(SCP_IRQ_TIMER0) = (uintptr_t)irq_timer0,
	IRQ(16) = (uintptr_t)irq_unexpected, IRQ(17) = (uintptr_t)irq_unexpected,
	IRQ(18) = (uintptr_t)irq_unexpected, IRQ(19) = (uintptr_t)irq_unexpected,
	IRQ(20) = (uintptr_t)irq_unexpected, IRQ(21) = (uintptr_t)irq_unexpected,
	IRQ(22) = (uintptr_t)irq_unexpected, IRQ(23) = (uintptr_t)irq_unexpected,
	IRQ(24) = (uintptr_t)irq_unexpected, IRQ(25) = (uintptr_t)irq_unexpected,
	IRQ(26) = (uintptr_t)irq_unexpected, IRQ(27) = (uintptr_t)irq_unexpected,
	IRQ(28) = (uintptr_t)irq_unexpected, IRQ(29) = (uintptr_t)irq_unexpected,
	IRQ(30) = (uintptr_t)irq_unexpected, IRQ(31) = (uintptr_t)irq_unexpected,
	IRQ(32) = (uintptr_t)irq_unexpected, IRQ(33) = (uintptr_t)irq_unexpected,
	IRQ(34) = (uintptr_t)irq_unexpected, IRQ(35) = (uintptr_t)irq_unexpected,
	IRQ(36) = (uintptr_t)irq_unexpected, IRQ(37) = (uintptr_t)irq_unexpected,
	IRQ(38) = (uintptr_t)irq_unexpected, IRQ(39) = (uintptr_t)irq_unexpected,
	IRQ(40) = (uintptr_t)irq_unexpected,
	IRQ(SCP_IRQ_INFRA) = (uintptr_t)irq_infra,
	IRQ(42) = (uintptr_t)irq_unexpected, IRQ(43) = (uintptr_t)irq_unexpected,
	IRQ(44) = (uintptr_t)irq_unexpected, IRQ(45) = (uintptr_t)irq_unexpected,
	IRQ(46) = (uintptr_t)irq_unexpected, IRQ(47) = (uintptr_t)irq_unexpected,
	IRQ(48) = (uintptr_t)irq_unexpected, IRQ(49) = (uintptr_t)irq_unexpected,
	IRQ(50) = (uintptr_t)irq_unexpected, IRQ(51) = (uintptr_t)irq_unexpected,
	IRQ(52) = (uintptr_t)irq_unexpected, IRQ(53) = (uintptr_t)irq_unexpected,
	IRQ(54) = (uintptr_t)irq_unexpected, IRQ(55) = (uintptr_t)irq_unexpected,
	IRQ(56) = (uintptr_t)irq_unexpected, IRQ(57) = (uintptr_t)irq_unexpected,
	IRQ(58) = (uintptr_t)irq_unexpected, IRQ(59) = (uintptr_t)irq_unexpected,
	IRQ(60) = (uintptr_t)irq_unexpected, IRQ(61) = (uintptr_t)irq_unexpected,
	IRQ(62) = (uintptr_t)irq_unexpected, IRQ(63) = (uintptr_t)irq_unexpected,
};

/* deepest stack use since the start in bytes */
uint32_t stack_used(void)
{
	const uint32_t *p = __stack_bottom;

	while (p < __stack_top && *p == STACK_FILL)
		p++;
	return (uint32_t)((uintptr_t)__stack_top - (uintptr_t)p);
}
