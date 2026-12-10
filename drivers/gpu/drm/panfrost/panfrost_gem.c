// SPDX-License-Identifier: GPL-2.0
/* Copyright 2019 Linaro, Ltd, Rob Herring <robh@kernel.org> */

#include <linux/err.h>
#include <linux/hashtable.h>
#include <linux/pid.h>
#include <linux/rcupdate.h>
#include <linux/sched.h>
#include <linux/slab.h>
#include <linux/dma-buf.h>
#include <linux/dma-mapping.h>
#ifdef CONFIG_TRACE_GPU_MEM
#include <trace/events/gpu_mem.h>
#endif

#include <drm/drm_file.h>
#include <drm/panfrost_drm.h>
#include "panfrost_device.h"
#include "panfrost_gem.h"
#include "panfrost_mmu.h"

#ifdef CONFIG_TRACE_GPU_MEM
struct panfrost_gpu_mem_proc {
	struct hlist_node node;
	pid_t tgid;
	u64 size;
	unsigned int refcount;
};

static struct panfrost_gpu_mem_proc *
panfrost_gpu_mem_proc_get(struct panfrost_device *pfdev, pid_t tgid)
{
	struct panfrost_gpu_mem_proc *proc, *new_proc;

	if (tgid <= 0)
		return NULL;

	spin_lock(&pfdev->gpu_mem_lock);
	hash_for_each_possible(pfdev->gpu_mem_procs, proc, node, (u32)tgid) {
		if (proc->tgid == tgid) {
			proc->refcount++;
			spin_unlock(&pfdev->gpu_mem_lock);
			return proc;
		}
	}
	spin_unlock(&pfdev->gpu_mem_lock);

	new_proc = kzalloc(sizeof(*new_proc), GFP_KERNEL);
	if (!new_proc)
		return NULL;

	spin_lock(&pfdev->gpu_mem_lock);
	hash_for_each_possible(pfdev->gpu_mem_procs, proc, node, (u32)tgid) {
		if (proc->tgid == tgid) {
			proc->refcount++;
			spin_unlock(&pfdev->gpu_mem_lock);
			kfree(new_proc);
			return proc;
		}
	}

	new_proc->tgid = tgid;
	new_proc->refcount = 1;
	hash_add(pfdev->gpu_mem_procs, &new_proc->node, (u32)tgid);
	spin_unlock(&pfdev->gpu_mem_lock);

	return new_proc;
}

static void panfrost_gem_mem_account_add(struct panfrost_device *pfdev,
					 struct panfrost_gem_object *bo,
					 struct panfrost_gem_mapping *mapping,
					 size_t size, bool is_heap_chunk)
{
	if (!size)
		return;

	spin_lock(&pfdev->gpu_mem_lock);
	if (is_heap_chunk || bo->gpu_mem_size == 0) {
		bo->gpu_mem_size += size;
		pfdev->gpu_mem_total += size;
		trace_gpu_mem_total(0, 0, pfdev->gpu_mem_total);
	}
	if (mapping->mem_proc) {
		mapping->accounted_size += size;
		mapping->mem_proc->size += size;
		trace_gpu_mem_total(0, (u32)mapping->mem_proc->tgid,
				    mapping->mem_proc->size);
	}
	spin_unlock(&pfdev->gpu_mem_lock);
}

void panfrost_gem_mem_add_heap_chunk(struct panfrost_device *pfdev,
				     struct panfrost_gem_object *bo,
				     struct panfrost_gem_mapping *mapping,
				     size_t size)
{
	panfrost_gem_mem_account_add(pfdev, bo, mapping, size, true);
}

static void panfrost_gem_mem_release_mapping(struct panfrost_gem_mapping *mapping)
{
	struct panfrost_device *pfdev = mapping->obj->base.base.dev->dev_private;
	struct panfrost_gpu_mem_proc *proc = mapping->mem_proc;
	struct panfrost_gpu_mem_proc *to_free = NULL;

	if (!proc)
		return;

	spin_lock(&pfdev->gpu_mem_lock);
	if (mapping->accounted_size) {
		size_t bytes = mapping->accounted_size;

		mapping->accounted_size = 0;
		if (WARN_ON_ONCE(proc->size < bytes))
			proc->size = 0;
		else
			proc->size -= bytes;
		trace_gpu_mem_total(0, (u32)proc->tgid, proc->size);
	}
	if (--proc->refcount == 0) {
		if (WARN_ON_ONCE(proc->size != 0)) {
			proc->size = 0;
			trace_gpu_mem_total(0, (u32)proc->tgid, 0);
		}
		hash_del(&proc->node);
		to_free = proc;
	}
	spin_unlock(&pfdev->gpu_mem_lock);

	mapping->mem_proc = NULL;
	kfree(to_free);
}

static void panfrost_gem_mem_release_bo(struct panfrost_gem_object *bo)
{
	struct panfrost_device *pfdev = bo->base.base.dev->dev_private;

	spin_lock(&pfdev->gpu_mem_lock);
	if (bo->gpu_mem_size) {
		size_t bytes = bo->gpu_mem_size;

		bo->gpu_mem_size = 0;
		if (WARN_ON_ONCE(pfdev->gpu_mem_total < bytes))
			pfdev->gpu_mem_total = 0;
		else
			pfdev->gpu_mem_total -= bytes;
		trace_gpu_mem_total(0, 0, pfdev->gpu_mem_total);
	}
	spin_unlock(&pfdev->gpu_mem_lock);
}

void panfrost_gem_mem_purge_locked(struct panfrost_gem_object *bo)
{
	struct panfrost_device *pfdev = bo->base.base.dev->dev_private;
	struct panfrost_gem_mapping *mapping;

	spin_lock(&pfdev->gpu_mem_lock);
	list_for_each_entry(mapping, &bo->mappings.list, node) {
		if (mapping->mem_proc && mapping->accounted_size) {
			size_t bytes = mapping->accounted_size;

			mapping->accounted_size = 0;
			if (WARN_ON_ONCE(mapping->mem_proc->size < bytes))
				mapping->mem_proc->size = 0;
			else
				mapping->mem_proc->size -= bytes;
			trace_gpu_mem_total(0, (u32)mapping->mem_proc->tgid,
					    mapping->mem_proc->size);
		}
	}
	if (bo->gpu_mem_size) {
		size_t bytes = bo->gpu_mem_size;

		bo->gpu_mem_size = 0;
		if (WARN_ON_ONCE(pfdev->gpu_mem_total < bytes))
			pfdev->gpu_mem_total = 0;
		else
			pfdev->gpu_mem_total -= bytes;
		trace_gpu_mem_total(0, 0, pfdev->gpu_mem_total);
	}
	spin_unlock(&pfdev->gpu_mem_lock);
}
#else
static inline struct panfrost_gpu_mem_proc *
panfrost_gpu_mem_proc_get(struct panfrost_device *pfdev, pid_t tgid)
{
	return NULL;
}
static inline void
panfrost_gem_mem_account_add(struct panfrost_device *pfdev,
			     struct panfrost_gem_object *bo,
			     struct panfrost_gem_mapping *mapping,
			     size_t size, bool is_heap_chunk)
{
}
static inline void
panfrost_gem_mem_release_mapping(struct panfrost_gem_mapping *mapping)
{
}
static inline void
panfrost_gem_mem_release_bo(struct panfrost_gem_object *bo)
{
}
#endif

/* Called DRM core on the last userspace/kernel unreference of the
 * BO.
 */
static void panfrost_gem_free_object(struct drm_gem_object *obj)
{
	struct panfrost_gem_object *bo = to_panfrost_bo(obj);
	struct panfrost_device *pfdev = obj->dev->dev_private;

	/*
	 * Make sure the BO is no longer inserted in the shrinker list before
	 * taking care of the destruction itself. If we don't do that we have a
	 * race condition between this function and what's done in
	 * panfrost_gem_shrinker_scan().
	 */
	mutex_lock(&pfdev->shrinker_lock);
	list_del_init(&bo->base.madv_list);
	mutex_unlock(&pfdev->shrinker_lock);

	/*
	 * If we still have mappings attached to the BO, there's a problem in
	 * our refcounting.
	 */
	WARN_ON_ONCE(!list_empty(&bo->mappings.list));

	if (bo->sgts) {
		int i;
		int n_sgt = bo->base.base.size / SZ_2M;

		for (i = 0; i < n_sgt; i++) {
			if (bo->sgts[i].sgl) {
				dma_unmap_sgtable(pfdev->dev, &bo->sgts[i],
						  DMA_BIDIRECTIONAL, 0);
				sg_free_table(&bo->sgts[i]);
			}
		}
		kvfree(bo->sgts);
	}

	panfrost_gem_mem_release_bo(bo);
	drm_gem_shmem_free(&bo->base);
}

struct panfrost_gem_mapping *
panfrost_gem_mapping_get(struct panfrost_gem_object *bo,
			 struct panfrost_file_priv *priv)
{
	struct panfrost_gem_mapping *iter, *mapping = NULL;

	mutex_lock(&bo->mappings.lock);
	list_for_each_entry(iter, &bo->mappings.list, node) {
		if (iter->mmu == priv->mmu) {
			kref_get(&iter->refcount);
			mapping = iter;
			break;
		}
	}
	mutex_unlock(&bo->mappings.lock);

	return mapping;
}

static void
panfrost_gem_teardown_mapping(struct panfrost_gem_mapping *mapping)
{
	if (mapping->active)
		panfrost_mmu_unmap(mapping);

	spin_lock(&mapping->mmu->mm_lock);
	if (drm_mm_node_allocated(&mapping->mmnode))
		drm_mm_remove_node(&mapping->mmnode);
	spin_unlock(&mapping->mmu->mm_lock);
}

static void panfrost_gem_mapping_release(struct kref *kref)
{
	struct panfrost_gem_mapping *mapping;

	mapping = container_of(kref, struct panfrost_gem_mapping, refcount);

	panfrost_gem_teardown_mapping(mapping);
	panfrost_gem_mem_release_mapping(mapping);
	drm_gem_object_put(&mapping->obj->base.base);
	panfrost_mmu_ctx_put(mapping->mmu);
	kfree(mapping);
}

void panfrost_gem_mapping_put(struct panfrost_gem_mapping *mapping)
{
	if (!mapping)
		return;

	kref_put(&mapping->refcount, panfrost_gem_mapping_release);
}

void panfrost_gem_teardown_mappings_locked(struct panfrost_gem_object *bo)
{
	struct panfrost_gem_mapping *mapping;

	list_for_each_entry(mapping, &bo->mappings.list, node)
		panfrost_gem_teardown_mapping(mapping);
}

int panfrost_gem_open(struct drm_gem_object *obj, struct drm_file *file_priv)
{
	int ret;
	size_t size = obj->size;
	u64 align;
	struct panfrost_gem_object *bo = to_panfrost_bo(obj);
	unsigned long color = bo->noexec ? PANFROST_BO_NOEXEC : 0;
	struct panfrost_file_priv *priv = file_priv->driver_priv;
	struct panfrost_device *pfdev = obj->dev->dev_private;
	struct panfrost_gem_mapping *mapping;
#ifdef CONFIG_TRACE_GPU_MEM
	pid_t tgid;
#endif

	mapping = kzalloc(sizeof(*mapping), GFP_KERNEL);
	if (!mapping)
		return -ENOMEM;

	INIT_LIST_HEAD(&mapping->node);
	kref_init(&mapping->refcount);
	drm_gem_object_get(obj);
	mapping->obj = bo;
#ifdef CONFIG_TRACE_GPU_MEM
	rcu_read_lock();
	tgid = pid_nr(rcu_dereference(file_priv->pid));
	rcu_read_unlock();
	if (!tgid)
		tgid = task_tgid_nr(current);
	mapping->mem_proc = panfrost_gpu_mem_proc_get(pfdev, tgid);
#endif

	/*
	 * Executable buffers cannot cross a 16MB boundary as the program
	 * counter is 24-bits. We assume executable buffers will be less than
	 * 16MB and aligning executable buffers to their size will avoid
	 * crossing a 16MB boundary.
	 */
	if (!bo->noexec)
		align = size >> PAGE_SHIFT;
	else
		align = size >= SZ_2M ? SZ_2M >> PAGE_SHIFT : 0;

	mapping->mmu = panfrost_mmu_ctx_get(priv->mmu);
	spin_lock(&mapping->mmu->mm_lock);
	ret = drm_mm_insert_node_generic(&mapping->mmu->mm, &mapping->mmnode,
					 size >> PAGE_SHIFT, align, color, 0);
	spin_unlock(&mapping->mmu->mm_lock);
	if (ret)
		goto err;

	if (!bo->is_heap) {
		ret = panfrost_mmu_map(mapping);
		if (ret)
			goto err;
	}

	mutex_lock(&bo->mappings.lock);
	WARN_ON(bo->base.madv != PANFROST_MADV_WILLNEED);
	list_add_tail(&mapping->node, &bo->mappings.list);
	if (!bo->is_heap)
		panfrost_gem_mem_account_add(pfdev, bo, mapping, size, false);
	mutex_unlock(&bo->mappings.lock);

err:
	if (ret)
		panfrost_gem_mapping_put(mapping);
	return ret;
}

void panfrost_gem_close(struct drm_gem_object *obj, struct drm_file *file_priv)
{
	struct panfrost_file_priv *priv = file_priv->driver_priv;
	struct panfrost_gem_object *bo = to_panfrost_bo(obj);
	struct panfrost_gem_mapping *mapping = NULL, *iter;

	mutex_lock(&bo->mappings.lock);
	list_for_each_entry(iter, &bo->mappings.list, node) {
		if (iter->mmu == priv->mmu) {
			mapping = iter;
			list_del(&iter->node);
			break;
		}
	}
	mutex_unlock(&bo->mappings.lock);

	panfrost_gem_mapping_put(mapping);
}

static int panfrost_gem_pin(struct drm_gem_object *obj)
{
	struct panfrost_gem_object *bo = to_panfrost_bo(obj);

	if (bo->is_heap)
		return -EINVAL;

	return drm_gem_shmem_pin(&bo->base);
}

static enum drm_gem_object_status panfrost_gem_status(struct drm_gem_object *obj)
{
	struct panfrost_gem_object *bo = to_panfrost_bo(obj);
	enum drm_gem_object_status res = 0;

	if (bo->base.base.import_attach || bo->base.pages)
		res |= DRM_GEM_OBJECT_RESIDENT;

	if (bo->base.madv == PANFROST_MADV_DONTNEED)
		res |= DRM_GEM_OBJECT_PURGEABLE;

	return res;
}

static const struct drm_gem_object_funcs panfrost_gem_funcs = {
	.free = panfrost_gem_free_object,
	.open = panfrost_gem_open,
	.close = panfrost_gem_close,
	.print_info = drm_gem_shmem_object_print_info,
	.pin = panfrost_gem_pin,
	.unpin = drm_gem_shmem_object_unpin,
	.get_sg_table = drm_gem_shmem_object_get_sg_table,
	.vmap = drm_gem_shmem_object_vmap,
	.vunmap = drm_gem_shmem_object_vunmap,
	.mmap = drm_gem_shmem_object_mmap,
	.status = panfrost_gem_status,
	.vm_ops = &drm_gem_shmem_vm_ops,
};

/**
 * panfrost_gem_create_object - Implementation of driver->gem_create_object.
 * @dev: DRM device
 * @size: Size in bytes of the memory the object will reference
 *
 * This lets the GEM helpers allocate object structs for us, and keep
 * our BO stats correct.
 */
struct drm_gem_object *panfrost_gem_create_object(struct drm_device *dev, size_t size)
{
	struct panfrost_device *pfdev = dev->dev_private;
	struct panfrost_gem_object *obj;

	obj = kzalloc(sizeof(*obj), GFP_KERNEL);
	if (!obj)
		return ERR_PTR(-ENOMEM);

	INIT_LIST_HEAD(&obj->mappings.list);
	mutex_init(&obj->mappings.lock);
	obj->base.base.funcs = &panfrost_gem_funcs;
	obj->base.map_wc = !pfdev->coherent;

	return &obj->base.base;
}

struct panfrost_gem_object *
panfrost_gem_create(struct drm_device *dev, size_t size, u32 flags)
{
	struct drm_gem_shmem_object *shmem;
	struct panfrost_gem_object *bo;

	/* Round up heap allocations to 2MB to keep fault handling simple */
	if (flags & PANFROST_BO_HEAP)
		size = roundup(size, SZ_2M);

	shmem = drm_gem_shmem_create(dev, size);
	if (IS_ERR(shmem))
		return ERR_CAST(shmem);

	bo = to_panfrost_bo(&shmem->base);
	bo->noexec = !!(flags & PANFROST_BO_NOEXEC);
	bo->is_heap = !!(flags & PANFROST_BO_HEAP);

	return bo;
}

struct drm_gem_object *
panfrost_gem_prime_import_sg_table(struct drm_device *dev,
				   struct dma_buf_attachment *attach,
				   struct sg_table *sgt)
{
	struct drm_gem_object *obj;
	struct panfrost_gem_object *bo;

	obj = drm_gem_shmem_prime_import_sg_table(dev, attach, sgt);
	if (IS_ERR(obj))
		return ERR_CAST(obj);

	bo = to_panfrost_bo(obj);
	bo->noexec = true;

	return obj;
}
