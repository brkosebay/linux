// SPDX-License-Identifier: GPL-2.0-only OR MIT
/* Copyright (c) 2023 Imagination Technologies Ltd. */

#include "pvr_debugfs.h"

#include "pvr_apple.h"
#include "pvr_device.h"
#include "pvr_gem.h"
#include "pvr_fw_trace.h"

#include <linux/dcache.h>
#include <linux/debugfs.h>
#include <linux/err.h>
#include <linux/kernel.h>
#include <linux/types.h>

#include <drm/drm_device.h>
#include <drm/drm_file.h>
#include <drm/drm_gpuvm.h>
#include <linux/seq_file.h>
#include <drm/drm_print.h>

/* One row per client handle, then the native BOs on the reclaim lists
 * (including kernel allocations and exports whose handles have closed).
 * Use the object ID to deduplicate rows. A busy reservation is reported
 * explicitly so a census never waits for a submission under an LRU lock.
 */
static void pvr_gem_bo_row(struct seq_file *m, struct drm_gem_object *obj,
			   u64 client, unsigned long handle)
{
	struct pvr_gem_object *bo = gem_to_pvr_gem(obj);
	struct drm_gpuvm_bo *vm_bo;
	struct drm_gpuva *va;
	u64 mapped = 0;

	seq_printf(m, "%llu %lu %llu %zu", client, handle, bo->debug_id, obj->size);
	if (!dma_resv_trylock(obj->resv)) {
		seq_puts(m, " busy\n");
		return;
	}
	drm_gem_for_each_gpuvm_bo(vm_bo, obj)
		drm_gpuvm_bo_for_each_va(va, vm_bo)
			mapped += va->va.range;
	seq_printf(m, " %llu %llu %#llx %d %d %d\n", bo->pinned_bytes, mapped,
		   bo->flags, drm_gem_is_imported(obj), bo->exported, bo->pages_evicted);
	dma_resv_unlock(obj->resv);
}

static int pvr_gem_bos_show(struct seq_file *m, void *unused)
{
	struct pvr_device *dev = m->private;
	struct drm_gem_lru *lists[] = { &dev->gem_reclaim.pinned, &dev->gem_reclaim.evictable,
				       &dev->gem_reclaim.dontneed };
	struct drm_gem_object *obj;
	struct drm_file *file;
	unsigned int i;

	seq_puts(m, "client handle object size held_bytes va_bytes flags imported exported evicted\n");
	mutex_lock(&dev->base.filelist_mutex);
	list_for_each_entry(file, &dev->base.filelist, lhead) {
		unsigned long handle = 0;

		do {
			spin_lock(&file->table_lock);
			obj = idr_get_next_ul(&file->object_idr, &handle);
			if (obj)
				drm_gem_object_get(obj);
			spin_unlock(&file->table_lock);
			if (!obj)
				break;
			pvr_gem_bo_row(m, obj, file->client_id, handle);
			drm_gem_object_put(obj);
			handle++;
		} while (!seq_has_overflowed(m));
		if (seq_has_overflowed(m))
			break;
	}
	mutex_unlock(&dev->base.filelist_mutex);

	mutex_lock(&dev->base.gem_lru_mutex);
	for (i = 0; i < ARRAY_SIZE(lists); i++) {
		list_for_each_entry(obj, &lists[i]->list, lru_node) {
			if (seq_has_overflowed(m))
				break;
			pvr_gem_bo_row(m, obj, 0, 0);
		}
	}
	mutex_unlock(&dev->base.gem_lru_mutex);
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(pvr_gem_bos);

static const struct pvr_debugfs_entry pvr_debugfs_entries[] = {
	{"pvr_fw", pvr_fw_trace_debugfs_init},
};

void
pvr_debugfs_init(struct drm_minor *minor)
{
	struct drm_device *drm_dev = minor->dev;
	struct pvr_device *pvr_dev = to_pvr_device(drm_dev);
	struct dentry *root = minor->debugfs_root;

	pvr_apple_debugfs_init(pvr_dev, root);
	pvr_gem_shrinker_debugfs_init(pvr_dev, root);
	debugfs_create_file("gem_bos", 0400, root, pvr_dev, &pvr_gem_bos_fops);

	for (size_t i = 0; i < ARRAY_SIZE(pvr_debugfs_entries); ++i) {
		const struct pvr_debugfs_entry *entry = &pvr_debugfs_entries[i];
		struct dentry *dir;

		dir = debugfs_create_dir(entry->name, root);
		if (IS_ERR(dir)) {
			drm_warn(drm_dev,
				 "failed to create debugfs dir '%s' (err=%d)",
				 entry->name, (int)PTR_ERR(dir));
			continue;
		}

		entry->init(pvr_dev, dir);
	}
}

/*
 * Since all entries are created under &drm_minor->debugfs_root, there's no
 * need for a pvr_debugfs_fini() as DRM will clean up everything under its root
 * automatically.
 */
