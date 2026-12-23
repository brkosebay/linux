/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __ASM_ARM64_CSTAR_RESTART_H
#define __ASM_ARM64_CSTAR_RESTART_H

/* Offsets and values in the mailbox m1n1 adopts a parked CPU through */
#define CSTAR_MBOX_COMMAND		0x80
#define CSTAR_MBOX_COMMAND_GENERATION	0x88
#define CSTAR_MBOX_ENTRY		0x98
#define CSTAR_MBOX_STACK		0xa8
#define CSTAR_MBOX_STATUS		0x100

#define CSTAR_MBOX_RELEASE		0x52454c31
#define CSTAR_MBOX_PARKED		0x5041524b

#ifndef __ASSEMBLER__
#ifdef CONFIG_ARM64_CSTAR_RESTART
void cstar_restart_park_cpu(void);
#else
static inline void cstar_restart_park_cpu(void) { }
#endif
#endif

#endif
