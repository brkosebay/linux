// SPDX-License-Identifier: GPL-2.0-only
/*
 * earlycon=n42fb: the boot log on the iPhone 5's screen, from
 * parse_early_param on, the way j1_earlyfb.c does it for the iPad 3.
 *
 * iPhone5,1/5,2 (N41/N42) panel: 640x1136 portrait, x8r8g8b8, stride 2560,
 * at 0xbf7aa000 (boot_args32.video.base as iBEC 12H321 sets it). The 8x8
 * font at scale 2 gives 40 columns by 71 rows; it wraps to the top and
 * clears the line ahead instead of scrolling, with a grey marker line under
 * the newest text.
 *
 * The scanout is not section aligned: the four 1 MiB sections from
 * 0xbf700000 hold it. Each write checks those section entries at N42FB_VIRT
 * and puts back any that prepare_page_table/devicemaps_init cleared, as
 * shared device memory, XN; an entry taken by something else drops the text.
 *
 * Everything is __init: printk_late_init unregisters this boot console at
 * late_initcall, and simplefb/fbcon (console=tty0) own the panel from when
 * a framebuffer registers. It stops drawing at that point.
 */
#include <linux/console.h>
#include <linux/init.h>
#include <linux/mm_types.h>
#include <linux/serial_core.h>
#include <asm/domain.h>
#include <asm/pgtable.h>
#include <asm/tlbflush.h>

#include "font8x8.h"

#define N42FB_PHYS	0xbf7aa000UL
#define N42FB_SECT_PHYS	(N42FB_PHYS & ~(SECTION_SIZE - 1))
#define N42FB_W		640
#define N42FB_H		1136
#define N42FB_STRIDE	2560
#define N42FB_SECTIONS	DIV_ROUND_UP((N42FB_PHYS - N42FB_SECT_PHYS) + N42FB_H * N42FB_STRIDE, \
				     SECTION_SIZE)
#define N42FB_VIRT	0xfd000000UL		/* high in vmalloc, idle this early */
#define N42FB_SCALE	2
#define N42FB_CELL	(FONT8_W * N42FB_SCALE)
#define N42FB_COLS	(N42FB_W / N42FB_CELL)
#define N42FB_ROWS	(N42FB_H / N42FB_CELL)
#define N42FB_FG	0x00ffffffu
#define N42FB_BG	0x00000000u
#define N42FB_MARK	0x00404040u

static unsigned int n42fb_col __initdata, n42fb_row __initdata;

/* fbdev's count (fbmem.c); not in <linux/fb.h> */
extern int num_registered_fb;

static inline u8 __iomem *n42fb_px(unsigned int x, unsigned int y)
{
	return (u8 __iomem *)N42FB_VIRT + (N42FB_PHYS - N42FB_SECT_PHYS) +
	       y * N42FB_STRIDE + x * 4;
}

/* Shared device, kernel RW, never executable. */
#define N42FB_SECT_PROT	(PMD_TYPE_SECT | PMD_SECT_AP_WRITE | PMD_SECT_BUFFERABLE | \
			 PMD_SECT_S | PMD_SECT_XN | PMD_DOMAIN(DOMAIN_IO))

/* Returns false if any section is owned by something else now. */
static bool __init n42fb_mapped(void)
{
	u32 *hw = (u32 *)init_mm.pgd + (N42FB_VIRT >> SECTION_SHIFT);
	bool changed = false;
	unsigned int i;

	for (i = 0; i < N42FB_SECTIONS; i++) {
		u32 want = (N42FB_SECT_PHYS + (i << SECTION_SHIFT)) | N42FB_SECT_PROT;

		if (hw[i] == want)
			continue;
		if (hw[i] != 0)
			return false;
		hw[i] = want;
		flush_pmd_entry((pmd_t *)&hw[i]);
		changed = true;
	}
	if (changed)
		local_flush_tlb_all();
	return true;
}

static void __init n42fb_fill(unsigned int row, u32 color)
{
	unsigned int x, y;

	for (y = 0; y < N42FB_CELL; y++)
		for (x = 0; x < N42FB_W; x++)
			writel_relaxed(color, n42fb_px(x, row * N42FB_CELL + y));
}

static void __init n42fb_glyph(unsigned int col, unsigned int row, char ch)
{
	const unsigned char *g;
	unsigned int y, x;

	if (ch < FONT8_FIRST || ch > FONT8_LAST)
		ch = '?';
	g = &font8x8[(ch - FONT8_FIRST) * FONT8_H];
	for (y = 0; y < N42FB_CELL; y++) {
		u8 bits = g[y / N42FB_SCALE];

		/* font8x8 stores the leftmost pixel in bit 0 */
		for (x = 0; x < N42FB_CELL; x++)
			writel_relaxed((bits >> (x / N42FB_SCALE)) & 1 ? N42FB_FG : N42FB_BG,
				       n42fb_px(col * N42FB_CELL + x, row * N42FB_CELL + y));
	}
}

static void __init n42fb_newline(void)
{
	n42fb_col = 0;
	n42fb_row = (n42fb_row + 1) % N42FB_ROWS;
	n42fb_fill(n42fb_row, N42FB_BG);
	n42fb_fill((n42fb_row + 1) % N42FB_ROWS, N42FB_MARK);
}

static void __init n42fb_write(struct console *con, const char *s, unsigned int n)
{
	if (IS_BUILTIN(CONFIG_FB_CORE) && READ_ONCE(num_registered_fb))
		return;		/* fbcon has the panel */
	if (!n42fb_mapped())
		return;
	while (n--) {
		char ch = *s++;

		if (ch == '\n') {
			n42fb_newline();
			continue;
		}
		if (ch == '\r')
			continue;
		if (n42fb_col >= N42FB_COLS)
			n42fb_newline();
		n42fb_glyph(n42fb_col++, n42fb_row, ch);
	}
	wmb();
}

static int __init n42fb_setup(struct earlycon_device *dev, const char *opt)
{
	if (!n42fb_mapped())
		return -EBUSY;
	/* iBoot's picture off: a black screen, as a normal boot starts */
	for (n42fb_row = 0; n42fb_row < N42FB_ROWS; n42fb_row++)
		n42fb_fill(n42fb_row, N42FB_BG);
	n42fb_row = 0;
	n42fb_col = 0;
	n42fb_fill(1, N42FB_MARK);
	dev->con->write = n42fb_write;
	return 0;
}
EARLYCON_DECLARE(n42fb, n42fb_setup);
