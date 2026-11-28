// SPDX-License-Identifier: GPL-2.0-only
/*
 * Persistent PRAM kernel log ring (earlycon=pram[,<phys>[,<size>]]).
 *
 * Captures every printk from parse_early_param() in setup_arch() all the way
 * through initramfs, panic(), and watchdog reset into an uncached slice of
 * iBoot's pram@0xbfffc000 (default 0xbfffe000, size 0x1f00 = 7936 bytes:
 * upper half of iBoot's SHMC output ring, well above normal iOS boot text and
 * below the 16-byte SHMC trailer at 0xbffffff0; completely separate from
 * m1n1's 256-byte breadcrumb record at 0xbfffc400).
 *
 * Phase 1 (earlycon): maps the 1 MiB section containing <phys> at a high idle
 * virtual address (PRAM_EARLY_VIRT) as Shared Device, XN, checking and
 * restoring the section entry on every write while prepare_page_table() and
 * devicemaps_init() clear kernel page tables (same mechanism as j1_earlyfb.c).
 *
 * Phase 2 (core_initcall): takes over with a permanent ioremap() Device
 * mapping and a non-__init persistent console (CON_ENABLED | CON_ANYTIME) that
 * continues appending at the exact same write_pos with zero duplication.
 *
 * Read back from iOS after watchdog reset via `n42tool klog`.
 *
 * The same ring works in plain DRAM, up to 1 MiB (one section, so <phys> +
 * <size> must not cross a 1 MiB boundary).  N42's live boot log uses
 * earlycon=pram,0x87f00000,0x100000: m1n1, still running on CPU1, copies new
 * text out of the ring to its USB serial while Linux runs (linux-a9
 * docs/a6/n42-livelog.md).  A ring in DRAM must not be RAM Linux maps:
 * outside the memory node or in a no-map reserved-memory region, or the
 * phase 2 ioremap() refuses it.  Readers take write_pos (a running byte
 * count; the text of byte n sits at n % buf_size) and then the bytes before
 * it, so the text is written first.
 */
#include <linux/console.h>
#include <linux/init.h>
#include <linux/io.h>
#include <linux/mm_types.h>
#include <linux/serial_core.h>
#include <linux/spinlock.h>
#include <asm/barrier.h>
#include <asm/domain.h>
#include <asm/pgtable.h>
#include <asm/tlbflush.h>

#define PRAM_KLOG_DEFAULT_PHYS	0xbfffe000UL
#define PRAM_KLOG_DEFAULT_SIZE	0x1f00UL
#define PRAM_KLOG_MAX_SIZE	SECTION_SIZE
#define PRAM_KLOG_HDR_SIZE	32U

#define PRAM_KLOG_MAGIC		0x676f6c6bU	/* 'klog' */
#define PRAM_KLOG_VERSION	1U

#define PRAM_KLOG_FLAG_EARLY	BIT(0)
#define PRAM_KLOG_FLAG_PERM	BIT(1)

/* Offsets inside the 32-byte header (little-endian u32 words) */
#define KLOG_MAGIC		0x00
#define KLOG_VERSION		0x04
#define KLOG_BUF_SIZE		0x08
#define KLOG_WRITE_POS		0x0c
#define KLOG_BOOT_SEQ		0x10
#define KLOG_FLAGS		0x14
#define KLOG_RESERVED0		0x18
#define KLOG_RESERVED1		0x1c

/* High idle 1 MiB section below J1FB_VIRT (0xfd000000), used only before core_initcall */
#define PRAM_EARLY_VIRT		0xfce00000UL
#define PRAM_SECT_PROT		(PMD_TYPE_SECT | PMD_SECT_AP_WRITE | \
				 PMD_SECT_BUFFERABLE | PMD_SECT_S | \
				 PMD_SECT_XN | PMD_DOMAIN(DOMAIN_IO))

static DEFINE_RAW_SPINLOCK(pram_klog_lock);
static phys_addr_t pram_phys;
static u32 pram_size;
static u32 pram_buf_size;
static u32 pram_write_pos;
static bool pram_early_enabled;
static void __iomem *pram_perm_base;

static bool __init pram_early_map(void)
{
	u32 *hw = (u32 *)init_mm.pgd + (PRAM_EARLY_VIRT >> SECTION_SHIFT);
	u32 sect_phys = (u32)(pram_phys & ~(SECTION_SIZE - 1));
	u32 want = sect_phys | PRAM_SECT_PROT;

	if (*hw == want)
		return true;
	if (*hw != 0)
		return false;
	*hw = want;
	flush_pmd_entry((pmd_t *)hw);
	local_flush_tlb_all();
	return true;
}

static void __init pram_early_unmap(void)
{
	u32 *hw = (u32 *)init_mm.pgd + (PRAM_EARLY_VIRT >> SECTION_SHIFT);
	u32 sect_phys = (u32)(pram_phys & ~(SECTION_SIZE - 1));
	u32 want = sect_phys | PRAM_SECT_PROT;

	if (*hw == want) {
		*hw = 0;
		flush_pmd_entry((pmd_t *)hw);
		local_flush_tlb_all();
	}
}

static inline void __iomem *pram_early_base(void)
{
	return (void __iomem *)(PRAM_EARLY_VIRT + (pram_phys & (SECTION_SIZE - 1)));
}

static void pram_append_locked(void __iomem *base, const char *s, unsigned int n)
{
	void __iomem *ring = base + PRAM_KLOG_HDR_SIZE;
	u32 pos = pram_write_pos;
	u32 bsz = pram_buf_size;
	unsigned int i;

	if (!bsz)
		return;

	for (i = 0; i < n; i++) {
		u32 idx = pos % bsz;

		writeb_relaxed((u8)s[i], ring + idx);
		pos++;
	}
	pram_write_pos = pos;
	/* The text before the position that announces it (a live reader on another CPU) */
	wmb();
	writel_relaxed(pos, base + KLOG_WRITE_POS);
	wmb();
}

static void __init pram_early_write(struct console *con, const char *s, unsigned int n)
{
	unsigned long flags;

	if (!n || READ_ONCE(pram_perm_base))
		return;

	raw_spin_lock_irqsave(&pram_klog_lock, flags);
	if (!pram_perm_base && pram_early_map())
		pram_append_locked(pram_early_base(), s, n);
	raw_spin_unlock_irqrestore(&pram_klog_lock, flags);
}

static void pram_perm_write(struct console *con, const char *s, unsigned int n)
{
	unsigned long flags;
	void __iomem *base;

	if (!n)
		return;

	raw_spin_lock_irqsave(&pram_klog_lock, flags);
	base = pram_perm_base;
	if (base)
		pram_append_locked(base, s, n);
	raw_spin_unlock_irqrestore(&pram_klog_lock, flags);
}

static struct console pram_klog_console = {
	.name	= "pramklog",
	.write	= pram_perm_write,
	.flags	= CON_ENABLED | CON_ANYTIME,
	.index	= -1,
};

static int __init apple_pram_earlycon_setup(struct earlycon_device *dev, const char *opt)
{
	void __iomem *base;
	u32 seq = 1;
	u32 i;

	pram_phys = dev->port.mapbase ? (phys_addr_t)dev->port.mapbase : PRAM_KLOG_DEFAULT_PHYS;
	if (dev->baud >= PRAM_KLOG_HDR_SIZE + 64 && dev->baud <= PRAM_KLOG_MAX_SIZE)
		pram_size = dev->baud;
	else
		pram_size = PRAM_KLOG_DEFAULT_SIZE;

	/* Must stay within a single 1 MiB section for the early section map. */
	if (((pram_phys & (SECTION_SIZE - 1)) + pram_size) > SECTION_SIZE)
		return -EINVAL;

	if (!pram_early_map())
		return -EBUSY;

	base = pram_early_base();
	if (readl_relaxed(base + KLOG_MAGIC) == PRAM_KLOG_MAGIC &&
	    readl_relaxed(base + KLOG_VERSION) == PRAM_KLOG_VERSION)
		seq = readl_relaxed(base + KLOG_BOOT_SEQ) + 1;

	pram_buf_size = (pram_size - PRAM_KLOG_HDR_SIZE) & ~3U;
	pram_write_pos = 0;

	/* Clear magic first while initializing, then zero the ring so old text never mixes in */
	writel_relaxed(0, base + KLOG_MAGIC);
	wmb();

	for (i = PRAM_KLOG_HDR_SIZE; i < PRAM_KLOG_HDR_SIZE + pram_buf_size; i += 4)
		writel_relaxed(0, base + i);

	writel_relaxed(PRAM_KLOG_VERSION, base + KLOG_VERSION);
	writel_relaxed(pram_buf_size, base + KLOG_BUF_SIZE);
	writel_relaxed(0, base + KLOG_WRITE_POS);
	writel_relaxed(seq, base + KLOG_BOOT_SEQ);
	writel_relaxed(PRAM_KLOG_FLAG_EARLY, base + KLOG_FLAGS);
	writel_relaxed(0, base + KLOG_RESERVED0);
	writel_relaxed(0, base + KLOG_RESERVED1);
	wmb();
	writel_relaxed(PRAM_KLOG_MAGIC, base + KLOG_MAGIC);
	wmb();

	pram_early_enabled = true;
	dev->con->write = pram_early_write;
	return 0;
}
EARLYCON_DECLARE(pram, apple_pram_earlycon_setup);

static int __init apple_pram_klog_init(void)
{
	void __iomem *base;
	unsigned long flags;

	if (!pram_early_enabled || !pram_phys || !pram_size)
		return 0;

	base = ioremap(pram_phys, pram_size);
	if (!base) {
		pr_err("pramklog: ioremap(%pa, %#x) failed\n", &pram_phys, pram_size);
		return -ENOMEM;
	}

	raw_spin_lock_irqsave(&pram_klog_lock, flags);
	pram_perm_base = base;
	writel_relaxed(PRAM_KLOG_FLAG_EARLY | PRAM_KLOG_FLAG_PERM, base + KLOG_FLAGS);
	wmb();
	pram_early_unmap();
	raw_spin_unlock_irqrestore(&pram_klog_lock, flags);

	register_console(&pram_klog_console);
	pr_info("pramklog: persistent PRAM log active at %pa (size %#x, ring %u B)\n",
		&pram_phys, pram_size, pram_buf_size);
	return 0;
}
core_initcall(apple_pram_klog_init);
