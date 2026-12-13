/* SPDX-License-Identifier: GPL-3.0-or-later */
/*
 * Message layout between the AP and the test firmware.
 *
 * Both directions use one share object each in SCP SRAM, the layout the
 * MT6785 mtk_scp driver uses: id, len, 8 reserved bytes, 272 bytes payload.
 * The SCP writes its message to the receive object (AP view) and raises
 * HOST_INT; the AP writes a command to the send object and raises GIPC_IN
 * bit 0. All payload fields are 32-bit words.
 */
#ifndef SCPFW_PROTO_H
#define SCPFW_PROTO_H

#define SCPFW_IPI_ID		0x40	/* IPI id of all firmware messages */

#define SCPFW_RECV_OBJ		0x5c0	/* SCP -> AP */
#define SCPFW_SEND_OBJ		0x6e0	/* AP -> SCP */
#define SCPFW_OBJ_PAYLOAD	16
#define SCPFW_PAYLOAD_WORDS	68	/* 272 bytes */

#define SCPFW_LOAD_ADDR		0x800	/* image start, vector table first */
#define SCPFW_STATUS_ADDR	0xa00	/* struct scpfw_status */
#define SCPFW_MAGIC		0x53435046	/* "SCPF" */
#define SCPFW_VERSION		1

/* message types SCP -> AP, payload word 0 */
#define SCPFW_MSG_HELLO		1
#define SCPFW_MSG_REPLY		2
#define SCPFW_MSG_SAMPLE	3
#define SCPFW_MSG_FAULT		4

/* commands AP -> SCP, payload word 0; word 1 is a sequence number */
#define SCPFW_CMD_PING		1	/* -> heartbeat, cycle counter */
#define SCPFW_CMD_PEEK		2	/* addr, count (<= 64) -> words */
#define SCPFW_CMD_POKE		3	/* addr, value -> read back */
#define SCPFW_CMD_I2C		4	/* bus, layout, addr, wlen, rlen, wdata... */
#define SCPFW_CMD_MAG		5	/* bus, layout -> MMC5603 measurement */
#define SCPFW_CMD_SAMPLE	6	/* period in cycles (0: stop), bus, layout */

/* reply: type, seq, status, data... */
#define SCPFW_ERR_FAULT		1	/* bus fault during PEEK/POKE */
#define SCPFW_ERR_ARG		2
#define SCPFW_ERR_TIMEOUT	3
#define SCPFW_ERR_NACK		4
#define SCPFW_ERR_UNKNOWN	5

/* at SCPFW_STATUS_ADDR, readable by the AP at any time */
struct scpfw_status {
	unsigned int magic;
	unsigned int version;
	unsigned int heartbeat;
	unsigned int cyccnt;
	unsigned int commands;
	unsigned int messages;
	unsigned int send_timeouts;
	unsigned int fault_count;
	unsigned int fault_pc;
	unsigned int fault_cfsr;
	unsigned int fault_hfsr;
	unsigned int fault_bfar;
	unsigned int boot_regs[8];
};

#endif
