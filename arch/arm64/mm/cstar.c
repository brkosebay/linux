// SPDX-License-Identifier: GPL-2.0-only
/* Keep Linux in the empty slots of the inherited XNU TTBR1 root. */
#include <linux/atomic.h>
#include <linux/bitops.h>
#include <linux/cpu.h>
#include <linux/debugfs.h>
#include <linux/init.h>
#include <linux/kernel.h>
#include <linux/libfdt.h>
#include <linux/memblock.h>
#include <linux/mm.h>
#include <linux/module.h>
#include <linux/of_fdt.h>
#include <linux/percpu.h>
#include <linux/sched.h>
#include <linux/sched/clock.h>
#include <linux/seq_file.h>
#include <linux/sizes.h>
#include <linux/u64_stats_sync.h>
#include <clocksource/arm_arch_timer.h>
#include <asm/cstar.h>
#include <asm/early_ioremap.h>
#include <asm/memory.h>
#include <asm/pgtable.h>
#include <asm/sections.h>
#include <asm/sysreg.h>
#include <asm/traps.h>
#include <asm/fpsimd.h>

struct cstar_regs __section(".mmuoff.data.write") __cstar_regs;
phys_addr_t cstar_root_pa;

enum cstar_state { CSTAR_OK, CSTAR_BROKEN };
static enum cstar_state cstar_state;
static phys_addr_t cstar_phys_base, cstar_mem_size;
static phys_addr_t cstar_keep_pa;
static size_t cstar_keep_len;
static u64 cstar_xnu_vbar;

static bool __init cstar_u64_prop(int chosen, const char *name, u64 *out)
{
	const fdt64_t *p;
	int len;

	p = fdt_getprop(initial_boot_params, chosen, name, &len);
	if (!p || len != sizeof(*p))
		return false;
	*out = fdt64_to_cpu(*p);
	return true;
}

void __init cstar_init(void)
{
	int chosen = fdt_path_offset(initial_boot_params, "/chosen");
	const fdt64_t *bitmap;
	int len;
	u64 fdt_ttbr1 = 0, fdt_tcr = 0, fdt_sctlr = 0;
	u64 live_ttbr1 = read_sysreg(ttbr1_el1);
	u64 live_tcr = read_sysreg(tcr_el1);
	u64 live_sctlr = read_sysreg(sctlr_el1);
	bool regs_ok, mem_ok, have_ttbr1, have_tcr, have_sctlr, have_vbar;

	cstar_root_pa = __cstar_regs.ttbr1 & GENMASK_ULL(47, PAGE_SHIFT);
	/* The three control registers are authoritative at Linux entry. */
	have_ttbr1 = chosen >= 0 &&
		cstar_u64_prop(chosen, "apple,cstar-ttbr1", &fdt_ttbr1);
	have_tcr = chosen >= 0 &&
		cstar_u64_prop(chosen, "apple,cstar-tcr", &fdt_tcr);
	have_sctlr = chosen >= 0 &&
		cstar_u64_prop(chosen, "apple,cstar-sctlr", &fdt_sctlr);
	have_vbar = chosen >= 0 &&
		cstar_u64_prop(chosen, "apple,cstar-vbar", &cstar_xnu_vbar);
	regs_ok = (!have_ttbr1 || fdt_ttbr1 == __cstar_regs.ttbr1) &&
		  (!have_tcr || fdt_tcr == __cstar_regs.tcr) &&
		  (!have_sctlr || fdt_sctlr == __cstar_regs.sctlr);
	mem_ok = chosen >= 0 &&
		cstar_u64_prop(chosen, "apple,cstar-phys-base", &cstar_phys_base) &&
		cstar_u64_prop(chosen, "apple,cstar-mem-size", &cstar_mem_size);
	bitmap = chosen >= 0 ? fdt_getprop(initial_boot_params, chosen,
						 "apple,cstar-keep-bitmap", &len) : NULL;
	if (!bitmap || len != 2 * sizeof(*bitmap))
		mem_ok = false;
	else {
		cstar_keep_pa = fdt64_to_cpu(bitmap[0]);
		cstar_keep_len = fdt64_to_cpu(bitmap[1]);
	}

	pr_warn("CSTAR live TTBR1=%016llx TCR=%016llx SCTLR=%016llx captured=%016llx/%016llx/%016llx FDT=%016llx/%016llx/%016llx\n",
		live_ttbr1, live_tcr, live_sctlr, __cstar_regs.ttbr1,
		__cstar_regs.tcr, __cstar_regs.sctlr,
		fdt_ttbr1, fdt_tcr, fdt_sctlr);
	if (!regs_ok || live_ttbr1 != __cstar_regs.ttbr1 ||
	    live_tcr != __cstar_regs.tcr || live_sctlr != __cstar_regs.sctlr) {
		cstar_state = CSTAR_BROKEN;
		pr_warn("CSTAR BROKEN: inherited register mismatch\n");
	}

	/* The XNU VBAR was overwritten by m1n1 before Linux entry. */
	if (!have_vbar || !IS_ALIGNED(cstar_xnu_vbar, SZ_2K)) {
		cstar_state = CSTAR_BROKEN;
		pr_warn("CSTAR BROKEN: missing or unaligned XNU VBAR\n");
	}
	if (!mem_ok || cstar_mem_size < PAGE_SIZE ||
	    cstar_mem_size > ULLONG_MAX - cstar_phys_base ||
	    cstar_keep_len < DIV_ROUND_UP(DIV_ROUND_UP(cstar_mem_size, PAGE_SIZE), 8) ||
	    cstar_keep_len > PAGE_ALIGN(DIV_ROUND_UP(DIV_ROUND_UP(cstar_mem_size, PAGE_SIZE), 8)) ||
	    cstar_keep_pa < cstar_phys_base ||
	    cstar_keep_pa > cstar_phys_base + cstar_mem_size ||
	    cstar_keep_len > cstar_phys_base + cstar_mem_size - cstar_keep_pa ||
	    cstar_root_pa < cstar_phys_base ||
	    cstar_root_pa > cstar_phys_base + cstar_mem_size - PAGE_SIZE)
		panic("CSTAR: loader memory window or keep bitmap missing/invalid");
#ifdef CONFIG_ARM64_4K_PAGES
	/*
	 * The early tables (init_pg_dir) and the fixmap tables are in the
	 * image, and 4K C* removes all memory outside the window.
	 */
	{
		phys_addr_t start = __pa_symbol(_text), end = __pa_symbol(_end);

		if (start < cstar_phys_base ||
		    end > cstar_phys_base + cstar_mem_size)
			panic("CSTAR: image %pa..%pa outside the window",
			      &start, &end);
	}
	pr_warn("CSTAR 4K: window %pa+%pa, slots %d..%d and %d..%d\n",
		&cstar_phys_base, &cstar_mem_size, CSTAR_LM_SLOT_FIRST,
		CSTAR_LM_SLOT_LAST, (int)CSTAR_HI_SLOT_FIRST,
		(int)CSTAR_HI_SLOT_LAST);
#endif
}

void __init cstar_reserve_keep(void)
{
	const u8 *bits;
	unsigned long pages = DIV_ROUND_UP(cstar_mem_size, PAGE_SIZE);
	unsigned long i, first = 0, runs = 0, count = 0;
	bool in_run = false;

	memblock_remove(cstar_phys_base + cstar_mem_size, ULLONG_MAX);
#ifdef CONFIG_ARM64_4K_PAGES
	/*
	 * Every table the monitor's walk reaches must lie in the boot-args
	 * window: nothing below it may ever be allocated either.
	 */
	memblock_remove(0, cstar_phys_base);
#endif
	bits = early_memremap(cstar_keep_pa, cstar_keep_len);
	if (!bits)
		panic("CSTAR: keep bitmap cannot be mapped");
	if (!(bits[(cstar_root_pa - cstar_phys_base) >> (PAGE_SHIFT + 3)] &
	      BIT(((cstar_root_pa - cstar_phys_base) >> PAGE_SHIFT) & 7)))
		panic("CSTAR: XNU root missing from keep bitmap");
	for (i = 0; i <= pages; i++) {
		bool keep = i < pages && (bits[i >> 3] & BIT(i & 7));

		if (keep && !in_run) {
			first = i;
			in_run = true;
		} else if (!keep && in_run) {
			if (memblock_reserve(cstar_phys_base + (first << PAGE_SHIFT),
					     (i - first) << PAGE_SHIFT))
				panic("CSTAR: cannot reserve inherited page-table run");
			runs++;
			count += i - first;
			in_run = false;
		}
	}
	early_memunmap((void *)bits, cstar_keep_len);
	memblock_reserve(cstar_keep_pa & PAGE_MASK,
			 PAGE_ALIGN(cstar_keep_pa + cstar_keep_len) -
			 (cstar_keep_pa & PAGE_MASK));
	pr_warn("CSTAR keep: %lu runs, %lu KiB reserved\n",
		runs, count << (PAGE_SHIFT - 10));
}

static bool cstar_pa_in_window(phys_addr_t pa)
{
	return pa >= cstar_phys_base &&
	       pa <= cstar_phys_base + cstar_mem_size - PAGE_SIZE;
}

static void cstar_report(struct seq_file *m, const char *what,
			 phys_addr_t pa, u64 value)
{
	if (m)
		seq_printf(m, "CSTAR %s PA=%pa entry=%016llx\n", what, &pa, value);
	else
		pr_warn("CSTAR %s PA=%pa entry=%016llx\n", what, &pa, value);
}

static unsigned long cstar_walk(struct seq_file *m, phys_addr_t pa, int level)
{
	const u64 *table;
	unsigned long errors = 0;
	unsigned int i;

	if (!cstar_pa_in_window(pa) || !pfn_valid(PHYS_PFN(pa))) {
		cstar_report(m, "table outside window", pa, 0);
		return 1;
	}
	if (!memblock_is_region_reserved(pa, PAGE_SIZE) &&
	    !PageTable(pfn_to_page(PHYS_PFN(pa)))) {
		cstar_report(m, "table page not reserved/typed", pa, 0);
		errors++;
	}
	table = __va(pa);
	for (i = 0; i < (level == 1 ? PTRS_PER_PGD : PTRS_PER_PTE); i++) {
		u64 entry = READ_ONCE(table[i]);
		phys_addr_t target = entry & GENMASK_ULL(47, PAGE_SHIFT);
		u64 type = entry & 3;

		if (!entry || !(entry & 1))
			continue;
		if (level == 3 && type == 1) {
			cstar_report(m, "L3 reserved descriptor", pa, entry);
			errors++;
			continue;
		}
		if (level < 3 && type == 3) {
			errors += cstar_walk(m, target, level + 1);
			continue;
		}
		if (level == 1 || !(entry & PTE_UXN)) {
			cstar_report(m, level == 1 ? "L1 block" : "leaf without UXN",
				     pa, entry);
			errors++;
		}
	}
	return errors;
}

static int cstar_verify_show(struct seq_file *m, void *unused)
{
	unsigned long errors = cstar_walk(m, cstar_root_pa, 1);

	if (m)
		seq_printf(m, "CSTAR verify: %lu errors\n", errors);
	else
		pr_warn("CSTAR verify: %lu errors\n", errors);
	return 0;
}

static int cstar_verify_open(struct inode *inode, struct file *file)
{
	return single_open(file, cstar_verify_show, NULL);
}

static const struct file_operations cstar_verify_fops = {
	.owner = THIS_MODULE,
	.open = cstar_verify_open,
	.read = seq_read,
	.llseek = seq_lseek,
	.release = single_release,
};

static int __init cstar_verify_late(void)
{
	cstar_verify_show(NULL, NULL);
	debugfs_create_file("cstar_verify", 0400, NULL, NULL,
			    &cstar_verify_fops);
	return 0;
}
late_initcall(cstar_verify_late);

/*
 * FP for user space.
 *
 * cstar_cpacr_gate() (cstar-gate.S) is the only CPACR_EL1 access in the
 * kernel.  It is issued lazily, from the EL0 FP/SIMD trap, and only while
 * TTBR1, TCR and the low half of SCTLR still hold the inherited values: the
 * monitor compares them on some handshakes and a mismatch cannot be recovered.
 */
asmlinkage void cstar_cpacr_gate(u64 xnu_vbar);

static atomic_long_t cstar_handshakes;
struct cstar_sync_stats {
	struct u64_stats_sync syncp;
	u64_stats_t ticks;
	u64_stats_t calls;
	u64_stats_t failures;
};
static DEFINE_PER_CPU(struct cstar_sync_stats, cstar_sync_stats);
/*
 * No-progress detector for the FP trap: the task, a digest of its user
 * register set (x0-x30, sp, pc, pstate) at the trap, when the run of
 * identical traps started, and how long it is.
 */
struct cstar_trap_track {
	struct task_struct *task;
	u64 digest;
	u64 since;
	unsigned int repeats;
};
static DEFINE_PER_CPU(struct cstar_trap_track, cstar_trap_track);

static bool cstar_handshake(void)
{
	u64 ttbr1, tcr, sctlr;
	long n;

	if (cstar_state != CSTAR_OK)
		return false;

	ttbr1 = read_sysreg(ttbr1_el1);
	tcr = read_sysreg(tcr_el1);
	sctlr = read_sysreg(sctlr_el1);
	if (ttbr1 != __cstar_regs.ttbr1 || tcr != __cstar_regs.tcr ||
	    (u32)sctlr != (u32)__cstar_regs.sctlr) {
		cstar_state = CSTAR_BROKEN;
		pr_warn("CSTAR BROKEN before handshake: TTBR1=%016llx TCR=%016llx SCTLR=%016llx\n",
			ttbr1, tcr, sctlr);
		return false;
	}

	if (!atomic_long_read(&cstar_handshakes))
		pr_warn("CSTAR first handshake: entering gate (cpu%d, %s[%d])\n",
			raw_smp_processor_id(), current->comm, task_pid_nr(current));

	cstar_cpacr_gate(cstar_xnu_vbar);

	n = atomic_long_inc_return(&cstar_handshakes);
	if (n == 1 || n == 10 || n == 100 || n == 1000 || n == 10000 ||
	    !(n % 50000))
		pr_warn("CSTAR handshake %ld accepted (cpu%d, %s[%d])\n", n,
			raw_smp_processor_id(), current->comm, task_pid_nr(current));
	return true;
}

void cstar_fp_trap(struct pt_regs *regs)
{
	struct cstar_sync_stats *stats;
	unsigned long pc = instruction_pointer(regs);
	bool stuck = false, ok;
	u64 now, start, end;

	/*
	 * The monitor uses the SIMD registers in its checks and does not
	 * preserve them (the original OS saves the user FP state on every
	 * kernel entry).  Put the live user state in memory first; it is
	 * reloaded on the way back to user space.
	 *
	 * The save, the invalidation of this CPU's register ownership and the
	 * handshake must not be separated by a task switch: a task that ran in
	 * between would stay recorded as the owner of registers the handshake
	 * then changes, and would be resumed without a reload.
	 */
	preempt_disable();
	start = arch_timer_read_counter();
	fpsimd_save_and_flush_cpu_state();
	ok = cstar_handshake();
	end = arch_timer_read_counter();
	stats = this_cpu_ptr(&cstar_sync_stats);
	u64_stats_update_begin(&stats->syncp);
	u64_stats_add(&stats->ticks, end - start);
	u64_stats_inc(&stats->calls);
	if (!ok)
		u64_stats_inc(&stats->failures);
	u64_stats_update_end(&stats->syncp);
	preempt_enable();

	if (!ok) {
		force_signal_inject(SIGILL, ILL_ILLOPC, pc, 0);
		return;
	}

	/*
	 * A handshake that does not take effect brings the task straight back
	 * here with nothing changed: same task, same PC, same registers. A
	 * task that makes progress between traps (the monitor disables EL0 FP
	 * again after interrupts, so a loop of read(), SIMD at one PC and
	 * write() traps at that PC once per iteration) changes its registers
	 * on the way, if only the syscall return values and buffer pointers.
	 * So only 64 identical traps in a row, within 2 ms, count as stuck.
	 */
	{
		struct cstar_trap_track *t;
		u64 digest = pc ^ ((u64)regs->pstate << 32);
		unsigned int i;

		for (i = 0; i < 31; i++)
			digest = rol64(digest, 7) ^ regs->regs[i];
		digest = rol64(digest, 7) ^ regs->sp;

		preempt_disable();
		t = this_cpu_ptr(&cstar_trap_track);
		now = sched_clock();
		if (t->task != current || t->digest != digest ||
		    now - t->since > 2 * NSEC_PER_MSEC) {
			t->task = current;
			t->digest = digest;
			t->since = now;
			t->repeats = 0;
		} else if (++t->repeats >= 64) {
			t->task = NULL;
			stuck = true;
		}
		preempt_enable();
	}

	if (stuck) {
		pr_warn_once("CSTAR: FP trap repeats at %016lx with unchanged registers after handshake; sending SIGILL\n", pc);
		force_signal_inject(SIGILL, ILL_ILLOPC, pc, 0);
	}
}

static u64 cstar_counter_bracket_min(void)
{
	u64 best = U64_MAX;
	unsigned int i;

	for (i = 0; i < 256; i++) {
		u64 start = arch_timer_read_counter();
		u64 end = arch_timer_read_counter();

		best = min(best, end - start);
	}
	return best;
}

static int cstar_sync_stats_show(struct seq_file *m, void *unused)
{
	u64 total_ticks = 0, total_calls = 0, total_failures = 0;
	unsigned int cpu;

	seq_printf(m, "counter_frequency_hz %u\n", arch_timer_get_rate());
	seq_printf(m, "empty_bracket_min_ticks %llu\n",
		   cstar_counter_bracket_min());
	seq_puts(m, "boundary fpsimd_save_and_flush_cpu_state+cstar_handshake\n");
	for_each_possible_cpu(cpu) {
		struct cstar_sync_stats *stats = per_cpu_ptr(&cstar_sync_stats, cpu);
		unsigned int start;
		u64 ticks, calls, failures;

		do {
			start = u64_stats_fetch_begin(&stats->syncp);
			ticks = u64_stats_read(&stats->ticks);
			calls = u64_stats_read(&stats->calls);
			failures = u64_stats_read(&stats->failures);
		} while (u64_stats_fetch_retry(&stats->syncp, start));
		seq_printf(m, "cpu %u calls %llu failures %llu ticks %llu\n",
			   cpu, calls, failures, ticks);
		total_ticks += ticks;
		total_calls += calls;
		total_failures += failures;
	}
	seq_printf(m, "total calls %llu failures %llu ticks %llu\n",
		   total_calls, total_failures, total_ticks);
	return 0;
}

static int cstar_sync_stats_open(struct inode *inode, struct file *file)
{
	return single_open(file, cstar_sync_stats_show, NULL);
}

static const struct file_operations cstar_sync_stats_fops = {
	.owner = THIS_MODULE,
	.open = cstar_sync_stats_open,
	.read = seq_read,
	.llseek = seq_lseek,
	.release = single_release,
};

static int __init cstar_sync_stats_init(void)
{
	unsigned int cpu;

	for_each_possible_cpu(cpu)
		u64_stats_init(&per_cpu(cstar_sync_stats, cpu).syncp);
	debugfs_create_file("cstar_sync_stats", 0400, NULL, NULL,
			    &cstar_sync_stats_fops);
	return 0;
}
late_initcall(cstar_sync_stats_init);

/*
 * A secondary CPU must be running on the same inherited TTBR1, TCR
 * and SCTLR as the boot CPU before it may ever issue a handshake.  Its first
 * handshake is its first EL0 FP trap, like the boot CPU.
 */
void cstar_secondary_check(void)
{
	u64 ttbr1 = read_sysreg(ttbr1_el1);
	u64 tcr = read_sysreg(tcr_el1);
	u64 sctlr = read_sysreg(sctlr_el1);

	if (ttbr1 != __cstar_regs.ttbr1 || tcr != __cstar_regs.tcr ||
	    (u32)sctlr != (u32)__cstar_regs.sctlr) {
		cstar_state = CSTAR_BROKEN;
		pr_warn("CSTAR BROKEN on cpu%d: TTBR1=%016llx TCR=%016llx SCTLR=%016llx\n",
			raw_smp_processor_id(), ttbr1, tcr, sctlr);
		return;
	}
	pr_warn("CSTAR cpu%d registers match the inherited values\n",
		raw_smp_processor_id());
}
