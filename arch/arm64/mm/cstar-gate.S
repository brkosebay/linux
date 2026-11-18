/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * cstar_cpacr_gate(x0 = inherited XNU VBAR_EL1)
 *
 * The FP-enable handshake of the original OS: `msr cpacr_el1, x0` with
 * x0 = 0x300000, in exactly that encoding, with the inherited vector base
 * installed around it.  This is the instruction sequence that was accepted
 * on an iPad 5 (A9, iOS 16.7) on 2026-11-18.  All exceptions stay masked
 * inside; there is no memory access between the two VBAR writes.
 * CPACR_EL1 must never be read or written anywhere else.
 */
#include <linux/linkage.h>
#include <asm/assembler.h>

	.section .noinstr.text, "ax"
	.balign 64
SYM_FUNC_START(cstar_cpacr_gate)
	mrs	x11, daif
	msr	daifset, #0xf
	isb
	mrs	x9, vbar_el1
	mov	x10, x0
	mov	x0, #0x300000
	msr	vbar_el1, x10
	isb
	.inst	0xd5181040		// msr cpacr_el1, x0
	isb
	msr	vbar_el1, x9
	isb
	msr	daif, x11
	ret
SYM_FUNC_END(cstar_cpacr_gate)
