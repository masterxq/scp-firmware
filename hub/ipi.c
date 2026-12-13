// SPDX-License-Identifier: GPL-3.0-or-later
/*
 * IPI with the AP: one share object per direction below the image, in the
 * layout of the MT6785 SCP driver of Linux (id, length, 8 reserved bytes,
 * 272 bytes payload). The AP writes its message to the object at 0x6e0 and
 * raises GIPC_IN bit 0; the SCP writes its message to the object at 0x5c0 and
 * raises HOST_INT (and the SPM interrupt, which wakes a sleeping AP). The AP
 * clears HOST_INT once it has taken the message.
 *
 * The AP asks the SCP to stay awake before it writes to SRAM: it sets a
 * request bit in INFRA_IRQ_SET (infracfg), which raises SCP_IRQ_INFRA, and
 * waits until the SCP has cleared it.
 */
#include "hub.h"
#include "regs.h"

#define OBJ_TO_AP		0x5c0
#define OBJ_FROM_AP		0x6e0
#define OBJ_PAYLOAD		16

struct share_obj {
	uint32_t id;
	uint32_t len;
	uint32_t reserved[2];
	uint32_t payload[IPI_PAYLOAD / 4];
};

#define TO_AP		((volatile struct share_obj *)OBJ_TO_AP)
#define FROM_AP		((volatile struct share_obj *)OBJ_FROM_AP)

#define RX_SLOTS	4	/* the AP sends one message at a time; at most 2 queued in tests */

static struct {
	uint32_t id;
	uint32_t len;
	uint32_t data[IPI_PAYLOAD / 4];
} rx[RX_SLOTS];
static volatile uint32_t rx_head, rx_tail;

uint32_t ipi_stats[4];
uint32_t ipi_irqs, awake_requests, polled_ipis, polled_awake, ipi_rx_max;

void ipi_irq(void)
{
	uint32_t g = REG32(SCP_GIPC_IN);

	ipi_irqs++;

	if (g & GIPC_IPC0) {
		uint32_t h = rx_head, i, len = FROM_AP->len;

		if (len > IPI_PAYLOAD)
			len = IPI_PAYLOAD;
		if (h - rx_tail < RX_SLOTS) {
			rx[h % RX_SLOTS].id = FROM_AP->id;
			rx[h % RX_SLOTS].len = len;
			for (i = 0; i < (len + 3) / 4; i++)
				rx[h % RX_SLOTS].data[i] = FROM_AP->payload[i];
			rx_head = h + 1;
			ipi_stats[2]++;
			if (h + 1 - rx_tail > ipi_rx_max)
				ipi_rx_max = h + 1 - rx_tail;
		} else {
			ipi_stats[3]++;
		}
	}
	/* bit 0: message taken; bit 2: the AP has taken our last message */
	REG32(SCP_GIPC_IN) = g;
	wake_flags |= WAKE_IPI;
}

bool ipi_poll(uint32_t *id, uint8_t *buf, uint32_t *len)
{
	uint32_t t = rx_tail;

	if (t == rx_head)
		return false;
	*id = rx[t % RX_SLOTS].id;
	*len = rx[t % RX_SLOTS].len;
	memcpy(buf, rx[t % RX_SLOTS].data, *len);
	rx_tail = t + 1;
	return true;
}

/* awake lock/unlock of the AP: nothing keeps the SRAM from the AP, acknowledge */
void infra_irq(void)
{
	uint32_t req = REG32(AP_INFRA_IRQ_SET) & INFRA_IRQ_REQ_MASK;

	if (!req)
		return;
	REG32(AP_INFRA_IRQ_CLR) = req;
	awake_requests++;
}

int ipi_send(uint32_t id, const void *data, uint32_t len, uint32_t wait_us)
{
	const uint8_t *p = data;
	uint64_t end = ticks_now() + (uint64_t)wait_us * 13;
	uint32_t i, w;

	if (len > IPI_PAYLOAD)
		return -ERR_ARG;
	while (REG32(SCP_HOST_INT) & HOST_INT_IPC) {
		if (ticks_now() > end) {
			ipi_stats[1]++;
			return -ERR_TIMEOUT;
		}
	}
	for (i = 0; i < len; i += 4) {
		w = 0;
		memcpy(&w, p + i, MIN(4u, len - i));
		TO_AP->payload[i / 4] = w;
	}
	TO_AP->len = len;
	TO_AP->id = id;
	dsb();
	REG32(SCP_HOST_INT) = HOST_INT_IPC;
	REG32(SCP_SPM_INT) = SPM_INT_A2SPM;
	ipi_stats[0]++;
	return 0;
}

void ipi_init(void)
{
	rx_head = rx_tail = 0;
	REG32(SCP_GIPC_IN) = REG32(SCP_GIPC_IN);
	/* a request left from before the start */
	infra_irq();
	irq_enable(SCP_IRQ_IPC0);
	irq_enable(1);
	irq_enable(2);
	irq_enable(3);
	irq_enable(SCP_IRQ_INFRA);
}

/* fallback while the interrupt lines are unproven: look at both request registers */
void ipi_check(void)
{
	uint32_t flags = irq_save();

	if (REG32(SCP_GIPC_IN) & GIPC_IPC0) {
		if (!polled_ipis)
			hlog("ipi polled: intc st %x / %x nvic pend %x %x\n", REG32(SCP_INTC_STATUS),
			     REG32(SCP_INTC_STATUS_MSB), REG32(NVIC_ISPR(0)), REG32(NVIC_ISPR(1)));
		ipi_irq();
		ipi_irqs--;
		polled_ipis++;
	}
	if (REG32(AP_INFRA_IRQ_SET) & INFRA_IRQ_REQ_MASK) {
		if (!polled_awake)
			hlog("awake polled: intc st %x / %x nvic pend %x %x\n", REG32(SCP_INTC_STATUS),
			     REG32(SCP_INTC_STATUS_MSB), REG32(NVIC_ISPR(0)), REG32(NVIC_ISPR(1)));
		infra_irq();
		polled_awake++;
	}
	irq_restore(flags);
}
