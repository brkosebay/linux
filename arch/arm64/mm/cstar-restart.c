// SPDX-License-Identifier: GPL-2.0-only
/*
 * Restart a C* system through m1n1.
 *
 * A chip reset ends in the previous OS, and a direct jump into another kernel
 * leaves every driver to deal with the state of the one before it.  m1n1's
 * entry from iOS already solves that problem, so go through it: put a fresh
 * m1n1 body in its place and enter it as the loader does that leaves iOS.  It
 * puts the hardware back and starts the boot entry from the disk.
 *
 * Usage: write the m1n1 body to /dev/cstar-m1n1, then restart.  Without a body
 * a restart is an ordinary one.
 *
 * Three things the monitor needs:
 *  - The registers it compares get the inherited values back before m1n1 runs.
 *  - Its table walk remembers the table it is in.  The page tables of this
 *    kernel are listed for m1n1, which empties them and keeps them out of use
 *    for ever.
 *  - The second CPU never loses power.  It waits in a pen with its MMU off.
 */
#include <linux/capability.h>
#include <linux/delay.h>
#include <linux/fs.h>
#include <linux/gfp.h>
#include <linux/io.h>
#include <linux/miscdevice.h>
#include <linux/mm.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/pgtable.h>
#include <linux/random.h>
#include <linux/reboot.h>
#include <linux/smp.h>
#include <linux/uaccess.h>
#include <linux/vmalloc.h>
#include <asm/barrier.h>
#include <asm/cacheflush.h>
#include <asm/cstar-restart.h>
#include <asm/cstar.h>
#include <asm/daifflags.h>
#include <asm/mmu_context.h>
#include <asm/sysreg.h>

#define BODY_MAX		(4 * SZ_1M)
#define SMP_CONFIG_MAGIC	0x5741524d534d5031ULL
#define LINUX_CONFIG_MAGIC	0x314358554e494c57ULL
#define LIST_MAGIC		0x3154534c42415443ULL
#define MBOX_MAGIC		0x314e455031554350ULL
#define MBOX_ARM		0x41524d31

/* m1n1: struct warm_smp_mailbox */
struct cstar_mbox {
	u64 magic, magic_inv;
	u32 version, size;
	u64 generation, generation_inv;
	u64 pen, pen_inv;
	u64 mpidr;
	u64 canvas_lo, canvas_hi;
	u32 flags, flags_inv;
	u8 pad0[0x28];
	u32 command, command_inv;
	u64 command_generation, command_generation_inv;
	u64 entry, entry_inv;
	u64 stack, stack_inv;
	u64 cookie, cookie_inv;
	u8 pad1[0x38];
	u32 status, status_inv;
	u64 seen_generation, seen_generation_inv;
	u64 seen_mpidr;
	u32 error, error_inv;
	u64 sequence, last_pc;
	u8 pad2[0x48];
};
static_assert(sizeof(struct cstar_mbox) == 0x180);
static_assert(offsetof(struct cstar_mbox, command) == CSTAR_MBOX_COMMAND);
static_assert(offsetof(struct cstar_mbox, command_generation) ==
	      CSTAR_MBOX_COMMAND_GENERATION);
static_assert(offsetof(struct cstar_mbox, entry) == CSTAR_MBOX_ENTRY);
static_assert(offsetof(struct cstar_mbox, stack) == CSTAR_MBOX_STACK);
static_assert(offsetof(struct cstar_mbox, status) == CSTAR_MBOX_STATUS);

/* m1n1: struct warm_linux_list */
struct cstar_table_list {
	u64 magic, next, count, reserved;
	u64 pa[];
};
#define LIST_MAX	((PAGE_SIZE - sizeof(struct cstar_table_list)) / sizeof(u64))

/* m1n1's "apple,cstar-m1n1" property */
struct cstar_m1n1 {
	u64 base, start, boot_args, canvas_lo, canvas_hi, mair;
};

asmlinkage void cstar_restart_jump(u64 sctlr, u64 tcr, u64 mair, u64 vbar,
				   u64 root, u64 boot_args, u64 entry);
asmlinkage void cstar_restart_pen(u64 sctlr, u64 mailbox, u64 generation);

static struct cstar_m1n1 m1n1;
static u64 older_tables;
static DEFINE_MUTEX(body_lock);
static void *body;
static size_t body_len;
static void *body_dst;
static struct cstar_mbox *mbox;
static struct cstar_table_list *tables;
static bool armed;

static u64 mmu_off_sctlr(void)
{
	return __cstar_regs.sctlr &
	       ~(u64)(SCTLR_ELx_M | SCTLR_ELx_C | SCTLR_ELx_I);
}

/* The one place in the body with @magic followed by an unused address pair */
static u64 *find_config(u64 magic)
{
	u64 *p = body, *found = NULL;
	size_t i;

	for (i = 0; i + 3 <= body_len / sizeof(u64); i++) {
		if (p[i] != magic || p[i + 1] || p[i + 2] != ~0ULL)
			continue;
		if (found)
			return NULL;
		found = &p[i];
	}
	return found;
}

/* Called with the body complete.  Everything that can fail happens here. */
static int cstar_restart_arm(void)
{
	u64 generation = get_random_u64() | 1;
	u64 *smp, *linux_cfg;
	u32 first;

	if (body_len < m1n1.start + 4 || body_len % 4 ||
	    m1n1.base + body_len > m1n1.canvas_hi)
		return -EINVAL;
	first = *(u32 *)(body + m1n1.start);
	smp = find_config(SMP_CONFIG_MAGIC);
	linux_cfg = find_config(LINUX_CONFIG_MAGIC);
	if (!first || !smp || !linux_cfg) {
		pr_err("CSTAR restart: not an m1n1 that can be entered from Linux\n");
		return -ENOEXEC;
	}

	smp[1] = virt_to_phys(mbox);
	smp[2] = ~smp[1];
	smp[3] = generation;
	smp[4] = ~generation;
	linux_cfg[1] = virt_to_phys(tables);
	linux_cfg[2] = ~linux_cfg[1];

	memset(mbox, 0, sizeof(*mbox));
	mbox->magic = MBOX_MAGIC;
	mbox->magic_inv = ~MBOX_MAGIC;
	mbox->version = 1;
	mbox->size = sizeof(*mbox);
	mbox->generation = generation;
	mbox->generation_inv = ~generation;
	mbox->pen = __pa_symbol(cstar_restart_pen);
	mbox->pen_inv = ~mbox->pen;
	mbox->mpidr = 1;
	mbox->canvas_lo = m1n1.canvas_lo;
	mbox->canvas_hi = m1n1.canvas_hi;
	mbox->flags_inv = ~0;
	mbox->command = MBOX_ARM;
	mbox->command_inv = ~MBOX_ARM;
	mbox->command_generation = generation;
	mbox->command_generation_inv = ~generation;
	mbox->seen_generation = generation;
	mbox->seen_generation_inv = ~generation;
	mbox->seen_mpidr = 1;

	/*
	 * The pen and m1n1 use the mailbox with their caches off: no dirty line
	 * of ours may land on it later.  From here on it is only read.
	 */
	dcache_clean_inval_poc((unsigned long)mbox,
			       (unsigned long)mbox + PAGE_SIZE);

	smp_store_release(&armed, true);
	pr_info("CSTAR restart: through m1n1 (%zu bytes) at %#llx\n", body_len,
		m1n1.base);
	return 0;
}

static bool list_table(u64 pa)
{
	if (tables->count == LIST_MAX)
		return false;
	tables->pa[tables->count++] = pa;
	return true;
}

/* Every table page below the slots of this kernel in the inherited root */
static bool list_tables(void)
{
	unsigned int slot, i, j;

	tables->magic = LIST_MAGIC;
	tables->next = older_tables;
	tables->count = 0;
	for (slot = 0; slot < PTRS_PER_PGD; slot++) {
		pgd_t pgd = READ_ONCE(swapper_pg_dir[slot]);
		pmd_t *pmd;

		if (!cstar_linux_slot(slot) || !pgd_present(pgd))
			continue;
		if (!list_table(__pgd_to_phys(pgd)))
			return false;
		pmd = __va(__pgd_to_phys(pgd));
		for (i = 0; i < PTRS_PER_PMD; i++) {
			pmd_t val = READ_ONCE(pmd[i]);

			if (!pmd_table(val))
				continue;
			for (j = 0; j < tables->count; j++)
				if (tables->pa[j] == __pmd_to_phys(val))
					break;
			if (j == tables->count &&
			    !list_table(__pmd_to_phys(val)))
				return false;
		}
	}
	return true;
}

/* IPI_CPU_STOP: this CPU is offline and masks everything */
void cstar_restart_park_cpu(void)
{
	typeof(cstar_restart_pen) *pen;

	if (!smp_load_acquire(&armed) || system_state != SYSTEM_RESTART)
		return;

	cpu_install_idmap();
	pen = (void *)__pa_symbol(cstar_restart_pen);
	pen(mmu_off_sctlr(), virt_to_phys(mbox), mbox->generation);
	unreachable();
}

static int cstar_restart(struct sys_off_data *data)
{
	typeof(cstar_restart_jump) *jump;
	unsigned int i;

	if (!armed)
		return NOTIFY_DONE;

	/* The pen writes with its cache off */
	for (i = 0; i < 1000; i++) {
		dcache_inval_poc((unsigned long)&mbox->status,
				 (unsigned long)&mbox->status + 8);
		if (READ_ONCE(mbox->status) == CSTAR_MBOX_PARKED)
			break;
		udelay(1000);
	}
	if (i == 1000) {
		pr_emerg("CSTAR restart: the second CPU did not park\n");
		return NOTIFY_DONE;
	}
	if (!list_tables()) {
		pr_emerg("CSTAR restart: more page tables than the list holds\n");
		return NOTIFY_DONE;
	}

	pr_emerg("CSTAR restart: entering m1n1, %llu tables retained\n",
		 tables->count);
	local_daif_mask();
	memcpy(body_dst, body, body_len);
	dcache_clean_inval_poc((unsigned long)body_dst,
			       (unsigned long)body_dst + body_len);
	dcache_clean_inval_poc((unsigned long)tables,
			       (unsigned long)tables + PAGE_SIZE);

	cpu_install_idmap();
	jump = (void *)__pa_symbol(cstar_restart_jump);
	jump(mmu_off_sctlr(), __cstar_regs.tcr, m1n1.mair, cstar_xnu_vbar,
	     cstar_root_pa, m1n1.boot_args, m1n1.base + m1n1.start);
	unreachable();
}

static int cstar_m1n1_open(struct inode *inode, struct file *file)
{
	int ret = 0;

	if (!capable(CAP_SYS_BOOT))
		return -EPERM;
	if ((file->f_flags & O_ACCMODE) != O_WRONLY)
		return -EINVAL;
	mutex_lock(&body_lock);
	if (body)
		ret = -EBUSY;			/* one body for each boot */
	else
		body = vzalloc(BODY_MAX);
	if (!ret && !body)
		ret = -ENOMEM;
	body_len = ret ? body_len : 0;
	mutex_unlock(&body_lock);
	return ret ?: nonseekable_open(inode, file);
}

static ssize_t cstar_m1n1_write(struct file *file, const char __user *buf,
				size_t count, loff_t *pos)
{
	ssize_t ret = count;

	mutex_lock(&body_lock);
	if (armed)
		ret = -EBUSY;
	else if (count > BODY_MAX - body_len)
		ret = -EFBIG;
	else if (copy_from_user(body + body_len, buf, count))
		ret = -EFAULT;
	else
		body_len += count;
	mutex_unlock(&body_lock);
	return ret;
}

/* The body is complete: close() reports whether it can be used */
static int cstar_m1n1_flush(struct file *file, fl_owner_t id)
{
	int ret = 0;

	mutex_lock(&body_lock);
	if (body && !armed)
		ret = cstar_restart_arm();
	mutex_unlock(&body_lock);
	return ret;
}

static int cstar_m1n1_release(struct inode *inode, struct file *file)
{
	mutex_lock(&body_lock);
	if (!armed) {
		vfree(body);
		body = NULL;
	}
	mutex_unlock(&body_lock);
	return 0;
}

static const struct file_operations cstar_m1n1_fops = {
	.owner = THIS_MODULE,
	.open = cstar_m1n1_open,
	.write = cstar_m1n1_write,
	.flush = cstar_m1n1_flush,
	.release = cstar_m1n1_release,
};

static struct miscdevice cstar_m1n1_dev = {
	.minor = MISC_DYNAMIC_MINOR,
	.name = "cstar-m1n1",
	.fops = &cstar_m1n1_fops,
	.mode = 0200,
};

static int __init cstar_restart_init(void)
{
	struct sys_off_handler *handler;

	if (of_property_read_u64_array(of_chosen, "apple,cstar-m1n1",
				       (u64 *)&m1n1, sizeof(m1n1) / 8) ||
	    of_property_read_u64(of_chosen, "apple,cstar-tables", &older_tables)) {
		pr_info("CSTAR restart: this m1n1 cannot be entered from Linux\n");
		return 0;
	}
	if (num_possible_cpus() != 2 || num_online_cpus() != 2 ||
	    m1n1.base < m1n1.canvas_lo || m1n1.base >= m1n1.canvas_hi ||
	    !IS_ALIGNED(m1n1.base, PAGE_SIZE) || pfn_is_map_memory(PHYS_PFN(m1n1.base))) {
		pr_warn("CSTAR restart: unexpected CPUs or m1n1 address\n");
		return 0;
	}

	body_dst = memremap(m1n1.base, min_t(u64, BODY_MAX,
					     m1n1.canvas_hi - m1n1.base),
			    MEMREMAP_WB);
	mbox = (void *)get_zeroed_page(GFP_KERNEL);
	tables = (void *)get_zeroed_page(GFP_KERNEL);
	if (!body_dst || !mbox || !tables)
		goto err;

	/* Ahead of the watchdog, whose reset ends in the previous OS */
	handler = register_sys_off_handler(SYS_OFF_MODE_RESTART,
					   SYS_OFF_PRIO_FIRMWARE + 16,
					   cstar_restart, NULL);
	if (IS_ERR(handler))
		goto err;
	return misc_register(&cstar_m1n1_dev);
err:
	if (body_dst)
		memunmap(body_dst);
	free_page((unsigned long)mbox);
	free_page((unsigned long)tables);
	return -ENOMEM;
}
late_initcall(cstar_restart_init);
