// SPDX-License-Identifier: GPL-2.0-only
/*
 * Read-only normal/SLC PPNS page capture for the iPhone 5 (N42, S5L8950X).
 *
 * Ported and extended from OrchardLinux's P105 capture module
 * (kernel/modules/p105/capture/p105_capture.c, Shayne Legault) for the N42
 * 16 GB SanDisk PPN 1.5.5 geometry (2 buses x 2 CAUs x 1056 blocks, 256 MLC /
 * 128 SLC pages per block, row layout page_bits=8, block_bits=11, cau_bits=4,
 * SLC bit 23).
 *
 * Strictly read-only: no program or erase callback is ever referenced or
 * reachable, block 0 (FPart/boot area) is rejected, and writes to the device
 * node return -EROFS.
 */
#include <linux/bits.h>
#include <linux/capability.h>
#include <linux/debugfs.h>
#include <linux/fs.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/mtd/apple-ppn.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/slab.h>

#define N42_BUSES		2U
#define N42_CAUS		2U
#define N42_LANES		(N42_BUSES * N42_CAUS)
#define N42_BLOCKS		1056U
#define N42_NORMAL_PAGES	256U
#define N42_SLC_PAGES		128U

#define N42_VIEW_NORMAL		0U
#define N42_VIEW_SLC		1U
#define N42_VIEW_BOTH		2U

static u32 cap_bus;
module_param_named(bus, cap_bus, uint, 0444);
MODULE_PARM_DESC(bus, "Physical H2FMI bus for neighbor capture (0..1)");

static u32 cap_cau;
module_param_named(cau, cap_cau, uint, 0444);
MODULE_PARM_DESC(cau, "Physical CAU for neighbor capture (0..1)");

static u32 cap_block = UINT_MAX;
module_param_named(block, cap_block, uint, 0444);
MODULE_PARM_DESC(block, "Physical block index to capture (1..1055; block 0 excluded)");

static u32 cap_view = N42_VIEW_BOTH;
module_param_named(view, cap_view, uint, 0444);
MODULE_PARM_DESC(view, "View selector: 0=normal, 1=SLC, 2=both");

static u32 cap_neighbors = 1;
module_param_named(neighbors, cap_neighbors, uint, 0444);
MODULE_PARM_DESC(neighbors, "Include block-1 (when >1) and block+1 on (bus,cau): 0=no, 1=yes");

static struct device *cap_parent, *cap_child;
static struct dentry *cap_dir;

struct ppns_record {
	u8 magic[4];
	u8 version, bus, cau, status;
	__le32 row, length;
	u8 raw[APPLE_PPN_PAGE_SIZE + APPLE_PPN_OOB_SIZE];
};

struct n42_capture {
	struct mutex lock;
	u32 bus, cau, block, view, neighbors;
	u32 groups, pages_per_group;
	u32 next;
	size_t record_bytes;
	loff_t offset;
	int error;
	struct ppns_record record;
	u8 data[APPLE_PPN_PAGE_SIZE];
	u8 oob[APPLE_PPN_OOB_SIZE];
};

static int match_controller(struct device *dev, const void *unused)
{
	return of_device_is_compatible(dev->of_node, "apple,s5l8950x-fmi");
}

static int match_sftl(struct device *dev, const void *controller)
{
	return !strcmp(to_platform_device(dev)->name, "apple-sftl") &&
	       dev->parent == controller;
}

static int read_record(struct n42_capture *s)
{
	struct ppns_record *r = &s->record;
	const struct apple_ppn *ppn;
	u32 index = s->next / s->pages_per_group;
	u32 page = s->next % s->pages_per_group;
	u32 physical = s->block;
	bool slc;
	int ret, i;

	if (index < N42_LANES) {
		/* Lane order matches apple-sftl: lane = cau * 2 + bus. */
		r->bus = index & 1;
		r->cau = index >> 1;
	} else {
		r->bus = s->bus;
		r->cau = s->cau;
		/* Never step down to block 0 (FPart/boot area). */
		physical = (index == N42_LANES && s->block > 1) ?
			   s->block - 1 : s->block + 1;
	}

	if (s->view == N42_VIEW_NORMAL) {
		slc = false;
	} else if (s->view == N42_VIEW_SLC) {
		slc = true;
	} else {
		slc = page >= N42_NORMAL_PAGES;
		if (slc)
			page -= N42_NORMAL_PAGES;
	}

	/*
	 * The parent owns the provider and destroys the child before freeing
	 * it. Lock both in driver-core order so unbind cannot free its data.
	 * Strictly read-only: require no program/erase callbacks on provider.
	 */
	device_lock(cap_parent);
	device_lock(cap_child);
	ppn = dev_get_platdata(cap_child);
	if (!device_is_registered(cap_child) || !device_is_bound(cap_parent) ||
	    strcmp(dev_driver_string(cap_parent), "apple-h2fmi") ||
	    !device_is_bound(cap_child) || !ppn || ppn->dev != cap_parent ||
	    ppn->buses != N42_BUSES || ppn->caus != N42_CAUS ||
	    ppn->blocks != N42_BLOCKS || ppn->pages != N42_NORMAL_PAGES ||
	    !ppn->ops || !ppn->ops->read_page ||
	    (!IS_ENABLED(CONFIG_MTD_APPLE_SFTL_N42_WRITE_TEST) && ppn->ops->program_page) ||
	    ppn->ops->erase_block) {
		ret = -ENODEV;
	} else {
		r->status = 0;
		ret = ppn->ops->read_page(ppn->priv, r->bus, r->cau, physical,
					  page, slc, s->data, s->oob, &r->status);
	}
	device_unlock(cap_child);
	device_unlock(cap_parent);

	memcpy(r->magic, "PPNS", 4);
	r->version = 1;
	r->row = cpu_to_le32((slc ? BIT(23) : 0) | (r->cau << 19) |
			     (physical << 8) | page);

	/*
	 * Retired rows (0x45) and SLC reads of MLC blocks (0x61) carry no data
	 * phase. Record a zero-length header instead of aborting the scan.
	 */
	if ((!ret && r->status == 0x45) || (ret == -EIO && slc && r->status == 0x61)) {
		r->length = cpu_to_le32(0);
		s->record_bytes = offsetof(struct ppns_record, raw);
		return 0;
	}
	if (ret)
		return ret;
	if (r->status != 0x40 && r->status != 0x42 && r->status != 0x49)
		return -EIO;

	r->length = cpu_to_le32(sizeof(r->raw));
	for (i = 0; i < 4; i++) {
		u8 *dst = r->raw + 4112 * i;
		const u8 *data = s->data + 4096 * i;

		memcpy(dst, data, 1024);
		memcpy(dst + 1024, s->oob + 16 * i, 16);
		memcpy(dst + 1040, data + 1024, 3072);
	}
	s->record_bytes = sizeof(s->record);
	return 0;
}

static int capture_open(struct inode *inode, struct file *file)
{
	struct n42_capture *s;
	u32 bus = READ_ONCE(cap_bus);
	u32 cau = READ_ONCE(cap_cau);
	u32 block = READ_ONCE(cap_block);
	u32 view = READ_ONCE(cap_view);
	u32 neighbors = READ_ONCE(cap_neighbors);

	if (!capable(CAP_SYS_RAWIO))
		return -EPERM;
	if (file->f_mode & FMODE_WRITE)
		return -EROFS;
	if (bus >= N42_BUSES || cau >= N42_CAUS || !block || block >= N42_BLOCKS ||
	    view > N42_VIEW_BOTH || neighbors > 1)
		return -EINVAL;

	s = kvzalloc(sizeof(*s), GFP_KERNEL);
	if (!s)
		return -ENOMEM;
	mutex_init(&s->lock);
	s->bus = bus;
	s->cau = cau;
	s->block = block;
	s->view = view;
	s->neighbors = neighbors;
	s->groups = N42_LANES;
	if (neighbors) {
		if (block > 1)
			s->groups++;
		if (block + 1 < N42_BLOCKS)
			s->groups++;
	}
	s->pages_per_group = view == N42_VIEW_NORMAL ? N42_NORMAL_PAGES :
			     view == N42_VIEW_SLC ? N42_SLC_PAGES :
			     N42_NORMAL_PAGES + N42_SLC_PAGES;
	s->record_bytes = 0;
	s->offset = 0;
	file->private_data = s;
	return stream_open(inode, file);
}

static ssize_t capture_read(struct file *file, char __user *out, size_t count, loff_t *pos)
{
	struct n42_capture *s = file->private_data;
	ssize_t ret;

	if (!count)
		return 0;
	if (mutex_lock_interruptible(&s->lock))
		return -ERESTARTSYS;
	ret = s->error;
	if (ret)
		goto out;
	if (s->offset == s->record_bytes) {
		if (s->next == s->groups * s->pages_per_group)
			goto out;
		ret = read_record(s);
		if (ret) {
			s->error = ret;
			goto out;
		}
		s->next++;
		s->offset = 0;
	}
	ret = simple_read_from_buffer(out, count, &s->offset, &s->record, s->record_bytes);
out:
	mutex_unlock(&s->lock);
	return ret;
}

static int capture_release(struct inode *inode, struct file *file)
{
	kvfree(file->private_data);
	return 0;
}

static const struct file_operations capture_ops = {
	.owner = THIS_MODULE,
	.open = capture_open,
	.read = capture_read,
	.release = capture_release,
};

static struct miscdevice capture_device = {
	.minor = MISC_DYNAMIC_MINOR,
	.name = "n42-capture",
	.fops = &capture_ops,
	.mode = 0400,
};

static int __init n42_capture_init(void)
{
	int ret;

	static_assert(sizeof(struct ppns_record) == 16 + 16448);
	if (!of_machine_is_compatible("apple,n42ap"))
		return 0;
	cap_parent = bus_find_device(&platform_bus_type, NULL, NULL, match_controller);
	if (!cap_parent)
		return 0;
	cap_child = bus_find_device(&platform_bus_type, NULL, cap_parent, match_sftl);
	if (!cap_child) {
		put_device(cap_parent);
		cap_parent = NULL;
		return 0;
	}
	ret = misc_register(&capture_device);
	if (ret) {
		put_device(cap_child);
		put_device(cap_parent);
		cap_child = NULL;
		cap_parent = NULL;
		return ret;
	}
	cap_dir = debugfs_create_dir("n42_capture", NULL);
	if (!IS_ERR_OR_NULL(cap_dir)) {
		debugfs_create_u32("bus", 0600, cap_dir, &cap_bus);
		debugfs_create_u32("cau", 0600, cap_dir, &cap_cau);
		debugfs_create_u32("block", 0600, cap_dir, &cap_block);
		debugfs_create_u32("view", 0600, cap_dir, &cap_view);
		debugfs_create_u32("neighbors", 0600, cap_dir, &cap_neighbors);
	}
	return 0;
}

static void __exit n42_capture_exit(void)
{
	if (!cap_child)
		return;
	debugfs_remove_recursive(cap_dir);
	misc_deregister(&capture_device);
	put_device(cap_child);
	put_device(cap_parent);
}

late_initcall(n42_capture_init);
module_exit(n42_capture_exit);
MODULE_DESCRIPTION("Read-only iPhone 5 (N42) normal/SLC PPNS capture");
MODULE_LICENSE("GPL");
