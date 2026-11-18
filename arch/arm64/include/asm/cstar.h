/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __ASM_ARM64_CSTAR_H
#define __ASM_ARM64_CSTAR_H

#include <linux/init.h>
#include <linux/types.h>

struct cstar_regs {
	u64 ttbr1;
	u64 tcr;
	u64 sctlr;
};

extern struct cstar_regs __cstar_regs;
extern phys_addr_t cstar_root_pa;

void __init cstar_init(void);
void __init cstar_reserve_keep(void);

struct pt_regs;
void cstar_fp_trap(struct pt_regs *regs);
void cstar_secondary_check(void);

#endif
