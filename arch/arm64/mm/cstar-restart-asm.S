/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * The last instructions of a C* kernel that restarts through m1n1.  They run
 * from the identity map, turn the MMU and caches off, and restore the
 * registers the previous OS had.  Nothing here may take an exception.
 */
#include <linux/cfi_types.h>
#include <linux/linkage.h>
#include <asm/assembler.h>
#include <asm/cstar-restart.h>

	.section ".idmap.text", "ax"

/*
 * Clean and invalidate every data cache level by set and way.  With the MMU
 * off nothing else keeps an old dirty line from landing on new data.
 * Corrupts x9-x17.
 */
	.macro	flush_dcache_all_by_set_way
	dmb	sy
	mrs	x9, clidr_el1
	ubfx	x10, x9, #24, #3		// level of coherency
	cbz	x10, .Lflushed\@
	mov	x11, xzr			// level - 1
.Llevel\@:
	add	x12, x11, x11, lsl #1
	lsr	x12, x9, x12
	and	x12, x12, #7			// cache type of this level
	cmp	x12, #2
	b.lo	.Lnext\@			// no data cache here
	lsl	x12, x11, #1
	msr	csselr_el1, x12
	isb
	mrs	x13, ccsidr_el1
	and	x14, x13, #7
	add	x14, x14, #4			// log2(line size)
	ubfx	x15, x13, #3, #10		// ways - 1
	clz	w16, w15			// shift of the way field
	ubfx	x13, x13, #13, #15		// sets - 1
.Lset\@:
	mov	x17, x15
.Lway\@:
	lsl	x9, x17, x16
	orr	x9, x9, x12
	lsl	x10, x13, x14
	orr	x9, x9, x10
	dc	cisw, x9
	subs	x17, x17, #1
	b.ge	.Lway\@
	subs	x13, x13, #1
	b.ge	.Lset\@
	mrs	x9, clidr_el1
	ubfx	x10, x9, #24, #3
.Lnext\@:
	add	x11, x11, #1
	cmp	x10, x11
	b.gt	.Llevel\@
	dsb	sy
	msr	csselr_el1, xzr
	isb
.Lflushed\@:
	.endm

/*
 * void cstar_restart_jump(u64 sctlr, u64 tcr, u64 mair, u64 vbar, u64 root,
 *			   u64 boot_args, u64 entry)
 *
 * The boot CPU.  Its kernel mappings end where the root slots are cleared, so
 * that comes after the MMU is off.
 */
SYM_TYPED_FUNC_START(cstar_restart_jump)
	pre_disable_mmu_workaround
	msr	sctlr_el1, x0
	isb
	flush_dcache_all_by_set_way

	str	xzr, [x4, #8 * 1]		// the slots of cstar_linux_slot()
	str	xzr, [x4, #8 * 5]
	str	xzr, [x4, #8 * 6]
	dsb	sy

	msr	tcr_el1, x1
	msr	mair_el1, x2
	msr	vbar_el1, x3
	isb
	tlbi	vmalle1
	ic	iallu
	dsb	sy
	isb

	mov	x0, x5
	br	x6
SYM_FUNC_END(cstar_restart_jump)

/*
 * void cstar_restart_pen(u64 sctlr, u64 mailbox, u64 generation)
 *
 * The other CPU.  It must not lose power: it would restart in the monitor.
 * m1n1 finds it with the mailbox of the loader that leaves iOS, and releases
 * it the same way.
 */
SYM_TYPED_FUNC_START(cstar_restart_pen)
	pre_disable_mmu_workaround
	msr	sctlr_el1, x0
	isb
	flush_dcache_all_by_set_way
	tlbi	vmalle1
	ic	iallu
	dsb	sy
	isb

	mov	w3, #(CSTAR_MBOX_PARKED & 0xffff)
	movk	w3, #(CSTAR_MBOX_PARKED >> 16), lsl #16
	mvn	w4, w3
	add	x5, x1, #CSTAR_MBOX_STATUS
	stp	w3, w4, [x5]
	dsb	sy
	sev

	mov	w3, #(CSTAR_MBOX_RELEASE & 0xffff)
	movk	w3, #(CSTAR_MBOX_RELEASE >> 16), lsl #16
	mvn	w4, w3
	sevl
1:	wfe
	ldp	w5, w6, [x1, #CSTAR_MBOX_COMMAND]
	cmp	w5, w3
	ccmp	w6, w4, #0, eq
	b.ne	1b
	dmb	sy
	ldp	x5, x6, [x1, #CSTAR_MBOX_COMMAND_GENERATION]
	mvn	x6, x6
	cmp	x5, x2
	ccmp	x5, x6, #0, eq
	b.ne	1b
	ldp	x16, x5, [x1, #CSTAR_MBOX_ENTRY]
	ldp	x17, x6, [x1, #CSTAR_MBOX_STACK]
	mvn	x5, x5
	mvn	x6, x6
	cmp	x16, x5
	ccmp	x17, x6, #0, eq
	b.ne	1b

	msr	spsel, #1
	isb
	mov	sp, x17
	mov	x0, x1
	mov	x1, x17
	br	x16
SYM_FUNC_END(cstar_restart_pen)
