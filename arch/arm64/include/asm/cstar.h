/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __ASM_ARM64_CSTAR_H
#define __ASM_ARM64_CSTAR_H

#include <linux/build_bug.h>
#include <linux/init.h>
#include <linux/types.h>
#include <asm/memory.h>
#include <asm/pgtable-hwdef.h>

/*
 * The VA width is the inherited T1SZ: 64 - 25 with 16K pages (A9 and
 * later), 64 - 26 with 4K pages (XNU 12.4 on the A8). Linux indexes the
 * inherited root with pgd_index() and the early mapper with va & ~PAGE_OFFSET;
 * both hit the hardware slot only when VA_BITS = 64 - T1SZ.
 */
#ifdef CONFIG_ARM64_CSTAR
#ifdef CONFIG_ARM64_4K_PAGES
#if VA_BITS != 38
#error "C* with 4K pages needs ARM64_VA_BITS_38"
#endif
/*
 * These map the linear map page by page; the monitor's walk would take
 * 512 times longer. (Not a Kconfig dependency: that would be circular.)
 */
#if defined(CONFIG_KFENCE) || defined(CONFIG_DEBUG_PAGEALLOC) || \
	defined(CONFIG_KASAN)
#error "C* with 4K pages excludes KFENCE, DEBUG_PAGEALLOC and KASAN"
#endif
/* RAM up to 2 GiB: root slots 1 and 2 (A8 boards have 1 or 2 GiB). */
#define CSTAR_LM_SLOTS		2
#else
#if VA_BITS != 39
#error "C* with 16K pages needs ARM64_VA_BITS_39"
#endif
#define CSTAR_LM_SLOTS		1
#endif

/*
 * Root slots Linux may populate. The linear map starts one slot above
 * PAGE_OFFSET (memstart_addr is one slot below the start of RAM); everything
 * else lies in [MODULES_VADDR, CSTAR_VA_END). Every other slot belongs to the
 * previous OS and is never written.
 */
#define CSTAR_SLOT(va)		(((va) >> PGDIR_SHIFT) & (PTRS_PER_PGD - 1))
#define CSTAR_LM_SLOT_FIRST	1
#define CSTAR_LM_SLOT_LAST	(CSTAR_LM_SLOT_FIRST + CSTAR_LM_SLOTS - 1)
#define CSTAR_HI_SLOT_FIRST	CSTAR_SLOT(MODULES_VADDR)
#define CSTAR_HI_SLOT_LAST	CSTAR_SLOT(CSTAR_VA_END - 1)

#ifdef CONFIG_ARM64_16K_PAGES
/* The iPad's slots: linear map 1, the rest 5 and 6 (XNU uses 0, 4, 7). */
static_assert(CSTAR_LM_SLOT_LAST == 1 && CSTAR_HI_SLOT_FIRST == 5 &&
	      CSTAR_HI_SLOT_LAST == 6);
#else
/* The iPod's: 1..2 and 129..191 (XNU 12.4 uses 0, 128, 192..207). */
static_assert(CSTAR_LM_SLOT_LAST == 2 && CSTAR_HI_SLOT_FIRST == 129 &&
	      CSTAR_HI_SLOT_LAST == 191);
#endif

static __always_inline bool cstar_linux_slot(unsigned long slot)
{
	return (slot >= CSTAR_LM_SLOT_FIRST && slot <= CSTAR_LM_SLOT_LAST) ||
	       (slot >= CSTAR_HI_SLOT_FIRST && slot <= CSTAR_HI_SLOT_LAST);
}
#endif /* CONFIG_ARM64_CSTAR */

struct cstar_regs {
	u64 ttbr1;
	u64 tcr;
	u64 sctlr;
};

extern struct cstar_regs __cstar_regs;
extern phys_addr_t cstar_root_pa;
extern u64 cstar_xnu_vbar;

void __init cstar_init(void);
void __init cstar_reserve_keep(void);

struct pt_regs;
void cstar_fp_trap(struct pt_regs *regs);
void cstar_secondary_check(void);

#endif
