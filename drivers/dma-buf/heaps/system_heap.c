// SPDX-License-Identifier: GPL-2.0
/*
 * DMABUF System heap exporter
 *
 * Copyright (C) 2011 Google, Inc.
 * Copyright (C) 2019, 2020 Linaro Ltd.
 *
 * Portions based off of Andrew Davis' SRAM heap:
 * Copyright (C) 2019 Texas Instruments Incorporated - http://www.ti.com/
 *	Andrew F. Davis <afd@ti.com>
 */

#include <linux/atomic.h>
#include <linux/dma-buf.h>
#include <linux/dma-mapping.h>
#include <linux/dma-heap.h>
#include <linux/err.h>
#include <linux/highmem.h>
#include <linux/mm.h>
#include <linux/module.h>
#include <linux/scatterlist.h>
#include <linux/shrinker.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/vmalloc.h>
#include <linux/workqueue.h>

#include "recycle_helper.h"

static struct dma_heap *sys_heap;
static struct dma_heap *sys_uncached_heap;

struct system_heap_buffer {
	struct dma_heap *heap;
	struct list_head attachments;
	struct mutex lock;
	unsigned long len;
	struct sg_table sg_table;
	int vmap_cnt;
	void *vaddr;

	bool uncached;
};

struct system_heap_recycle_ctx {
	struct sg_recycle_plan plan;
	struct sg_table **out_tables;
	struct dma_buf **out_bufs;
	u32 out_count;
};

struct dma_heap_attachment {
	struct device *dev;
	struct sg_table *table;
	struct list_head list;
	bool mapped;

	bool uncached;
};

#define LOW_ORDER_GFP (GFP_HIGHUSER | __GFP_ZERO | __GFP_RETRY_MAYFAIL)
#define HIGH_ORDER_GFP  (((GFP_HIGHUSER | __GFP_ZERO | __GFP_NOWARN \
				| __GFP_NORETRY) & ~__GFP_RECLAIM) \
				| __GFP_COMP)
static gfp_t order_flags[] = {HIGH_ORDER_GFP, HIGH_ORDER_GFP, LOW_ORDER_GFP};
/*
 * The selection of the orders used for allocation (1MB, 64K, 4K) is designed
 * to match with the sizes often found in IOMMUs. Using order 4 pages instead
 * of order 0 pages can significantly improve the performance of many IOMMUs
 * by reducing TLB pressure and time spent updating page tables.
 *
 * Note: When the order is 0, the minimum allocation is PAGE_SIZE. The possible
 * page sizes for ARM devices could be 4K, 16K and 64K.
 */
#define ORDER_1M (20 - PAGE_SHIFT)
#define ORDER_64K (16 - PAGE_SHIFT)
#define ORDER_FOR_PAGE_SIZE (0)
static const unsigned int orders[] = {ORDER_1M, ORDER_64K, ORDER_FOR_PAGE_SIZE};

#define NUM_ORDERS ARRAY_SIZE(orders)

/*
 * Shrinker-backed pre-zeroed & pre-cache-cleaned page pool (48 MiB cap across
 * cached and uncached 1M/64K/4K orders) to eliminate ~30 ms synchronous zeroing
 * and dc-civac cache-flush stalls per 8.3 MiB swapchain / screenshot allocation.
 */
#define SYS_HEAP_POOL_CAP_PAGES ((48UL * SZ_1M) >> PAGE_SHIFT)
#define SYS_HEAP_PREWARM_CACHED_BYTES (16UL * SZ_1M)
#define SYS_HEAP_PREWARM_UNCACHED_BYTES (8UL * SZ_1M)

struct system_heap_page_pool {
	spinlock_t lock;
	struct list_head ready[2][NUM_ORDERS];
	struct list_head dirty[2][NUM_ORDERS];
	unsigned long total_pages;
	unsigned long ready_pages;
	struct work_struct zero_work;
	struct delayed_work prewarm_work;
	struct shrinker shrinker;
	bool initialized;
};

static struct system_heap_page_pool sys_pool;

static inline int system_heap_order_to_idx(unsigned int order)
{
	int i;

	for (i = 0; i < NUM_ORDERS; i++) {
		if (orders[i] == order)
			return i;
	}
	return -1;
}

static void system_heap_zero_compound_page(struct page *page, unsigned int order)
{
	unsigned int nr = 1U << order;
	unsigned int i;

	for (i = 0; i < nr; i++)
		clear_highpage(nth_page(page, i));
}

static bool system_heap_flush_uncached_page(struct page *page, unsigned int order)
{
	struct device *dev;
	dma_addr_t addr;
	size_t sz = PAGE_SIZE << order;

	if (unlikely(!sys_uncached_heap))
		return false;

	dev = dma_heap_get_dev(sys_uncached_heap);
	addr = dma_map_page(dev, page, 0, sz, DMA_BIDIRECTIONAL);
	if (unlikely(dma_mapping_error(dev, addr)))
		return false;
	dma_unmap_page(dev, addr, sz, DMA_BIDIRECTIONAL);
	return true;
}

static void system_heap_pool_zero_work_fn(struct work_struct *work)
{
	unsigned long processed_pages = 0;

	for (;;) {
		struct page *page = NULL;
		int u_pick = -1, oi_pick = -1;
		unsigned int ord = 0;
		int oi, u;

		spin_lock(&sys_pool.lock);
		for (oi = 0; oi < NUM_ORDERS && !page; oi++) {
			for (u = 0; u < 2; u++) {
				if (!list_empty(&sys_pool.dirty[u][oi])) {
					page = list_first_entry(&sys_pool.dirty[u][oi],
								struct page, lru);
					list_del(&page->lru);
					u_pick = u;
					oi_pick = oi;
					ord = orders[oi];
					break;
				}
			}
		}
		spin_unlock(&sys_pool.lock);

		if (!page)
			break;

		system_heap_zero_compound_page(page, ord);
		if (u_pick == 1 && !system_heap_flush_uncached_page(page, ord)) {
			spin_lock(&sys_pool.lock);
			sys_pool.total_pages -= (1UL << ord);
			spin_unlock(&sys_pool.lock);
			__free_pages(page, ord);
			continue;
		}

		spin_lock(&sys_pool.lock);
		if (sys_pool.total_pages > SYS_HEAP_POOL_CAP_PAGES) {
			sys_pool.total_pages -= (1UL << ord);
			spin_unlock(&sys_pool.lock);
			__free_pages(page, ord);
		} else {
			list_add(&page->lru, &sys_pool.ready[u_pick][oi_pick]);
			sys_pool.ready_pages += (1UL << ord);
			spin_unlock(&sys_pool.lock);
		}

		processed_pages += (1UL << ord);
		if (processed_pages >= (SZ_2M >> PAGE_SHIFT)) {
			processed_pages = 0;
			cond_resched();
		}
	}
}

static struct page *system_heap_pool_pop(unsigned long size,
					 unsigned int max_order,
					 bool uncached)
{
	int u = uncached ? 1 : 0;
	struct page *page = NULL;
	int i;

	if (unlikely(!READ_ONCE(sys_pool.initialized) ||
		     !READ_ONCE(sys_pool.ready_pages)))
		return NULL;

	spin_lock(&sys_pool.lock);
	for (i = 0; i < NUM_ORDERS; i++) {
		unsigned int ord = orders[i];

		if (size < (PAGE_SIZE << ord) || max_order < ord)
			continue;
		if (!list_empty(&sys_pool.ready[u][i])) {
			page = list_first_entry(&sys_pool.ready[u][i],
						struct page, lru);
			list_del(&page->lru);
			sys_pool.ready_pages -= (1UL << ord);
			sys_pool.total_pages -= (1UL << ord);
			break;
		}
	}
	spin_unlock(&sys_pool.lock);

	return page;
}

static bool system_heap_pool_push_dirty(struct page *page, bool uncached)
{
	unsigned int ord = compound_order(page);
	unsigned long nr = 1UL << ord;
	int oi = system_heap_order_to_idx(ord);
	int u = uncached ? 1 : 0;

	if (oi < 0 || unlikely(!READ_ONCE(sys_pool.initialized)))
		return false;

	spin_lock(&sys_pool.lock);
	if (sys_pool.total_pages + nr > SYS_HEAP_POOL_CAP_PAGES) {
		spin_unlock(&sys_pool.lock);
		return false;
	}
	list_add(&page->lru, &sys_pool.dirty[u][oi]);
	sys_pool.total_pages += nr;
	spin_unlock(&sys_pool.lock);

	return true;
}

static unsigned long system_heap_pool_shrink_count(struct shrinker *shrinker,
						   struct shrink_control *sc)
{
	return READ_ONCE(sys_pool.total_pages);
}

static unsigned long system_heap_pool_shrink_scan(struct shrinker *shrinker,
						  struct shrink_control *sc)
{
	unsigned long nr_to_scan = sc->nr_to_scan ? sc->nr_to_scan : 256;
	unsigned long freed = 0;
	LIST_HEAD(reclaim_list);
	struct page *page, *tmp;
	int pass, oi, u;

	spin_lock(&sys_pool.lock);
	/* Reclaim unzeroed dirty pages first, then lowest-order ready pages */
	for (pass = 0; pass < 2 && freed < nr_to_scan; pass++) {
		for (oi = NUM_ORDERS - 1; oi >= 0 && freed < nr_to_scan; oi--) {
			unsigned long step = 1UL << orders[oi];

			for (u = 0; u < 2 && freed < nr_to_scan; u++) {
				struct list_head *head = (pass == 0) ?
					&sys_pool.dirty[u][oi] :
					&sys_pool.ready[u][oi];

				while (!list_empty(head) && freed < nr_to_scan) {
					page = list_last_entry(head, struct page, lru);
					list_move(&page->lru, &reclaim_list);
					sys_pool.total_pages -= step;
					if (pass == 1)
						sys_pool.ready_pages -= step;
					freed += step;
				}
			}
		}
	}
	spin_unlock(&sys_pool.lock);

	list_for_each_entry_safe(page, tmp, &reclaim_list, lru) {
		list_del(&page->lru);
		__free_pages(page, compound_order(page));
	}

	return freed ? freed : SHRINK_STOP;
}

static struct sg_table *dup_sg_table(struct sg_table *table)
{
	struct sg_table *new_table;
	int ret, i;
	struct scatterlist *sg, *new_sg;

	new_table = kzalloc(sizeof(*new_table), GFP_KERNEL);
	if (!new_table)
		return ERR_PTR(-ENOMEM);

	ret = sg_alloc_table(new_table, table->orig_nents, GFP_KERNEL);
	if (ret) {
		kfree(new_table);
		return ERR_PTR(-ENOMEM);
	}

	new_sg = new_table->sgl;
	for_each_sgtable_sg(table, sg, i) {
		sg_set_page(new_sg, sg_page(sg), sg->length, sg->offset);
		new_sg = sg_next(new_sg);
	}

	return new_table;
}

static int system_heap_attach(struct dma_buf *dmabuf,
			      struct dma_buf_attachment *attachment)
{
	struct system_heap_buffer *buffer = dmabuf->priv;
	struct dma_heap_attachment *a;
	struct sg_table *table;

	a = kzalloc(sizeof(*a), GFP_KERNEL);
	if (!a)
		return -ENOMEM;

	table = dup_sg_table(&buffer->sg_table);
	if (IS_ERR(table)) {
		kfree(a);
		return -ENOMEM;
	}

	a->table = table;
	a->dev = attachment->dev;
	INIT_LIST_HEAD(&a->list);
	a->mapped = false;
	a->uncached = buffer->uncached;
	attachment->priv = a;

	mutex_lock(&buffer->lock);
	list_add(&a->list, &buffer->attachments);
	mutex_unlock(&buffer->lock);

	return 0;
}

static void system_heap_detach(struct dma_buf *dmabuf,
			       struct dma_buf_attachment *attachment)
{
	struct system_heap_buffer *buffer = dmabuf->priv;
	struct dma_heap_attachment *a = attachment->priv;

	mutex_lock(&buffer->lock);
	list_del(&a->list);
	mutex_unlock(&buffer->lock);

	sg_free_table(a->table);
	kfree(a->table);
	kfree(a);
}

static struct sg_table *system_heap_map_dma_buf(struct dma_buf_attachment *attachment,
						enum dma_data_direction direction)
{
	struct dma_heap_attachment *a = attachment->priv;
	struct sg_table *table = a->table;
	int attr = attachment->dma_map_attrs;
	int ret;

	if (a->uncached)
		attr |= DMA_ATTR_SKIP_CPU_SYNC;

	ret = dma_map_sgtable(attachment->dev, table, direction, attr);
	if (ret)
		return ERR_PTR(ret);

	a->mapped = true;
	return table;
}

static void system_heap_unmap_dma_buf(struct dma_buf_attachment *attachment,
				      struct sg_table *table,
				      enum dma_data_direction direction)
{
	struct dma_heap_attachment *a = attachment->priv;
	int attr = attachment->dma_map_attrs;

	if (a->uncached)
		attr |= DMA_ATTR_SKIP_CPU_SYNC;
	a->mapped = false;
	dma_unmap_sgtable(attachment->dev, table, direction, attr);
}

static int system_heap_dma_buf_begin_cpu_access(struct dma_buf *dmabuf,
						enum dma_data_direction direction)
{
	struct system_heap_buffer *buffer = dmabuf->priv;
	struct dma_heap_attachment *a;

	mutex_lock(&buffer->lock);

	if (buffer->vmap_cnt)
		invalidate_kernel_vmap_range(buffer->vaddr, buffer->len);

	if (!buffer->uncached) {
		list_for_each_entry(a, &buffer->attachments, list) {
			if (!a->mapped)
				continue;
			dma_sync_sgtable_for_cpu(a->dev, a->table, direction);
		}
	}
	mutex_unlock(&buffer->lock);

	return 0;
}

static int system_heap_dma_buf_end_cpu_access(struct dma_buf *dmabuf,
					      enum dma_data_direction direction)
{
	struct system_heap_buffer *buffer = dmabuf->priv;
	struct dma_heap_attachment *a;

	mutex_lock(&buffer->lock);

	if (buffer->vmap_cnt)
		flush_kernel_vmap_range(buffer->vaddr, buffer->len);

	if (!buffer->uncached) {
		list_for_each_entry(a, &buffer->attachments, list) {
			if (!a->mapped)
				continue;
			dma_sync_sgtable_for_device(a->dev, a->table, direction);
		}
	}
	mutex_unlock(&buffer->lock);

	return 0;
}

static int system_heap_mmap(struct dma_buf *dmabuf, struct vm_area_struct *vma)
{
	struct system_heap_buffer *buffer = dmabuf->priv;
	struct sg_table *table = &buffer->sg_table;
	unsigned long addr = vma->vm_start;
	struct sg_page_iter piter;
	int ret;

	if (buffer->uncached)
		vma->vm_page_prot = pgprot_writecombine(vma->vm_page_prot);

	for_each_sgtable_page(table, &piter, vma->vm_pgoff) {
		struct page *page = sg_page_iter_page(&piter);

		ret = remap_pfn_range(vma, addr, page_to_pfn(page), PAGE_SIZE,
				      vma->vm_page_prot);
		if (ret)
			return ret;
		addr += PAGE_SIZE;
		if (addr >= vma->vm_end)
			return 0;
	}
	return 0;
}

static void *system_heap_do_vmap(struct system_heap_buffer *buffer)
{
	struct sg_table *table = &buffer->sg_table;
	int npages = PAGE_ALIGN(buffer->len) / PAGE_SIZE;
	struct page **pages = vmalloc(sizeof(struct page *) * npages);
	struct page **tmp = pages;
	struct sg_page_iter piter;
	pgprot_t pgprot = PAGE_KERNEL;
	void *vaddr;

	if (!pages)
		return ERR_PTR(-ENOMEM);

	if (buffer->uncached)
		pgprot = pgprot_writecombine(PAGE_KERNEL);

	for_each_sgtable_page(table, &piter, 0) {
		WARN_ON(tmp - pages >= npages);
		*tmp++ = sg_page_iter_page(&piter);
	}

	vaddr = vmap(pages, npages, VM_MAP, pgprot);
	vfree(pages);

	if (!vaddr)
		return ERR_PTR(-ENOMEM);

	return vaddr;
}

static int system_heap_vmap(struct dma_buf *dmabuf, struct iosys_map *map)
{
	struct system_heap_buffer *buffer = dmabuf->priv;
	void *vaddr;
	int ret = 0;

	mutex_lock(&buffer->lock);
	if (buffer->vmap_cnt) {
		buffer->vmap_cnt++;
		iosys_map_set_vaddr(map, buffer->vaddr);
		goto out;
	}

	vaddr = system_heap_do_vmap(buffer);
	if (IS_ERR(vaddr)) {
		ret = PTR_ERR(vaddr);
		goto out;
	}

	buffer->vaddr = vaddr;
	buffer->vmap_cnt++;
	iosys_map_set_vaddr(map, buffer->vaddr);
out:
	mutex_unlock(&buffer->lock);

	return ret;
}

static void system_heap_vunmap(struct dma_buf *dmabuf, struct iosys_map *map)
{
	struct system_heap_buffer *buffer = dmabuf->priv;

	mutex_lock(&buffer->lock);
	if (!--buffer->vmap_cnt) {
		vunmap(buffer->vaddr);
		buffer->vaddr = NULL;
	}
	mutex_unlock(&buffer->lock);
	iosys_map_clear(map);
}

static void system_heap_dma_buf_release(struct dma_buf *dmabuf)
{
	struct system_heap_buffer *buffer = dmabuf->priv;
	struct sg_table *table;
	struct scatterlist *sg;
	bool kick_pool = false;
	int i;

	table = &buffer->sg_table;
	for_each_sgtable_sg(table, sg, i) {
		struct page *page = sg_page(sg);

		if (system_heap_pool_push_dirty(page, buffer->uncached))
			kick_pool = true;
		else
			__free_pages(page, compound_order(page));
	}
	if (kick_pool)
		queue_work(system_unbound_wq, &sys_pool.zero_work);

	sg_free_table(table);
	kfree(buffer);
}

static const struct dma_buf_ops system_heap_buf_ops = {
	.attach = system_heap_attach,
	.detach = system_heap_detach,
	.map_dma_buf = system_heap_map_dma_buf,
	.unmap_dma_buf = system_heap_unmap_dma_buf,
	.begin_cpu_access = system_heap_dma_buf_begin_cpu_access,
	.end_cpu_access = system_heap_dma_buf_end_cpu_access,
	.mmap = system_heap_mmap,
	.vmap = system_heap_vmap,
	.vunmap = system_heap_vunmap,
	.release = system_heap_dma_buf_release,
};

static struct page *alloc_largest_available(unsigned long size,
					    unsigned int max_order)
{
	struct page *page;
	int i;

	for (i = 0; i < NUM_ORDERS; i++) {
		if (size < (PAGE_SIZE << orders[i]))
			continue;
		if (max_order < orders[i])
			continue;

		page = alloc_pages(order_flags[i], orders[i]);
		if (!page)
			continue;
		return page;
	}
	return NULL;
}

static struct dma_buf *system_heap_do_allocate(struct dma_heap *heap,
					       unsigned long len,
					       u32 fd_flags,
					       u64 heap_flags,
					       bool uncached)
{
	struct system_heap_buffer *buffer;
	DEFINE_DMA_BUF_EXPORT_INFO(exp_info);
	unsigned long size_remaining = len;
	unsigned int max_order = orders[0];
	struct dma_buf *dmabuf;
	struct sg_table *table;
	struct scatterlist *sg;
	struct list_head pages;
	struct page *page, *tmp_page;
	int i, ret = -ENOMEM;

	if (len / PAGE_SIZE > totalram_pages())
		return ERR_PTR(-ENOMEM);

	buffer = kzalloc(sizeof(*buffer), GFP_KERNEL);
	if (!buffer)
		return ERR_PTR(-ENOMEM);

	INIT_LIST_HEAD(&buffer->attachments);
	mutex_init(&buffer->lock);
	buffer->heap = heap;
	buffer->len = len;
	buffer->uncached = uncached;

	INIT_LIST_HEAD(&pages);
	i = 0;
	while (size_remaining > 0) {
		bool from_pool = false;
		/*
		 * Avoid trying to allocate memory if the process
		 * has been killed by SIGKILL
		 */
		if (fatal_signal_pending(current)) {
			ret = -EINTR;
			goto free_buffer;
		}

		page = system_heap_pool_pop(size_remaining, max_order, uncached);
		if (page) {
			from_pool = true;
		} else {
			page = alloc_largest_available(size_remaining, max_order);
			if (!page)
				goto free_buffer;
			if (uncached &&
			    !system_heap_flush_uncached_page(page, compound_order(page))) {
				__free_pages(page, compound_order(page));
				goto free_buffer;
			}
		}

		list_add_tail(&page->lru, &pages);
		size_remaining -= page_size(page);
		if (!from_pool)
			max_order = compound_order(page);
		i++;
	}

	table = &buffer->sg_table;
	if (sg_alloc_table(table, i, GFP_KERNEL))
		goto free_buffer;

	sg = table->sgl;
	list_for_each_entry_safe(page, tmp_page, &pages, lru) {
		sg_set_page(sg, page, page_size(page), 0);
		sg = sg_next(sg);
		list_del(&page->lru);
	}

	/* create the dmabuf */
	exp_info.exp_name = dma_heap_get_name(heap);
	exp_info.ops = &system_heap_buf_ops;
	exp_info.size = buffer->len;
	exp_info.flags = fd_flags;
	exp_info.priv = buffer;
	dmabuf = dma_buf_export(&exp_info);
	if (IS_ERR(dmabuf)) {
		ret = PTR_ERR(dmabuf);
		goto free_pages;
	}

	return dmabuf;

free_pages:
	for_each_sgtable_sg(table, sg, i) {
		struct page *p = sg_page(sg);

		__free_pages(p, compound_order(p));
	}
	sg_free_table(table);
free_buffer:
	list_for_each_entry_safe(page, tmp_page, &pages, lru)
		__free_pages(page, compound_order(page));
	kfree(buffer);

	return ERR_PTR(ret);
}

static struct dma_buf *system_heap_allocate(struct dma_heap *heap,
					    unsigned long len,
					    u32 fd_flags,
					    u64 heap_flags)
{
	return system_heap_do_allocate(heap, len, fd_flags, heap_flags, false);
}

static struct page *system_heap_alloc_pages_cb(void *priv, unsigned long size_remaining,
					       unsigned int max_order)
{
	struct page *page = system_heap_pool_pop(size_remaining, max_order, false);

	if (page)
		return page;
	return alloc_largest_available(size_remaining, max_order);
}

/* Like system_heap_alloc_pages_cb(), but also flush dirty cache lines from zeroing to RAM. */
static struct page *system_uncached_heap_alloc_pages_cb(void *priv, unsigned long size_remaining,
							unsigned int max_order)
{
	struct device *dev = dma_heap_get_dev(priv);
	struct page *page;
	dma_addr_t addr;

	page = system_heap_pool_pop(size_remaining, max_order, true);
	if (page)
		return page;

	page = alloc_largest_available(size_remaining, max_order);
	if (!page)
		return NULL;

	/*
	 * Pages are allocated with __GFP_ZERO, so the CPU zeroes them through the cacheable linear
	 * map leaving dirty cache lines. Uncached buffers bypass the CPU cache, so if those dirty
	 * lines were evicted later they would overwrite buffer contents with stale zeros. Map
	 * (which cleans and invalidates the cache) and unmap the page now so RAM holds the zeros
	 * and no dirty cache lines remain.
	 */
	addr = dma_map_page(dev, page, 0, page_size(page), DMA_BIDIRECTIONAL);
	if (dma_mapping_error(dev, addr)) {
		__free_pages(page, compound_order(page));
		return NULL;
	}
	dma_unmap_page(dev, addr, page_size(page), DMA_BIDIRECTIONAL);

	return page;
}

static void system_heap_free_recycle_ctx(struct system_heap_recycle_ctx *ctx)
{
	kfree(ctx->out_bufs);
	kfree(ctx->out_tables);
	kfree(ctx);
}

static void system_heap_abort_recycle(struct dma_heap *heap, void *recycle_priv)
{
	struct system_heap_recycle_ctx *ctx = recycle_priv;

	sg_recycle_plan_abort(&ctx->plan);
	for (u32 i = 0; ctx->out_bufs && i < ctx->out_count; i++) {
		if (ctx->out_bufs[i])
			dma_buf_put(ctx->out_bufs[i]);
	}
	system_heap_free_recycle_ctx(ctx);
}

static int validate_input_bufs(struct dma_heap *heap, bool uncached, u32 in_count,
			       struct dma_buf **in_bufs, struct sg_table **in_tables)
{
	for (u32 i = 0; i < in_count; i++) {
		struct system_heap_buffer *in_buf;
		bool busy;

		if (in_bufs[i]->ops != &system_heap_buf_ops)
			return -EINVAL;

		in_buf = in_bufs[i]->priv;
		if (in_buf->heap != heap || in_buf->uncached != uncached)
			return -EINVAL;

		mutex_lock(&in_buf->lock);
		busy = !list_empty(&in_buf->attachments) || in_buf->vmap_cnt;
		mutex_unlock(&in_buf->lock);
		if (busy)
			return -EBUSY;

		/* A buffer's sg_table never changes, so plan around it while it's held. */
		in_tables[i] = &in_buf->sg_table;
	}

	return 0;
}

static void *system_heap_do_prepare_recycle(struct dma_heap *heap, u32 in_count,
					    struct dma_buf **in_bufs, u32 out_count,
					    const u64 *out_lens, u32 fd_flags, bool uncached)
{
	struct system_heap_recycle_ctx *ctx;
	struct sg_table **in_tables;
	int ret;

	ctx = kzalloc(sizeof(*ctx), GFP_KERNEL);
	if (!ctx)
		return ERR_PTR(-ENOMEM);
	ctx->out_count = out_count;

	in_tables = kmalloc_array(in_count, sizeof(*in_tables), GFP_KERNEL);
	ctx->out_tables = kmalloc_array(out_count, sizeof(*ctx->out_tables), GFP_KERNEL);
	ctx->out_bufs = kcalloc(out_count, sizeof(*ctx->out_bufs), GFP_KERNEL);
	if (!in_tables || !ctx->out_tables || !ctx->out_bufs) {
		ret = -ENOMEM;
		goto err_abort;
	}

	ret = validate_input_bufs(heap, uncached, in_count, in_bufs, in_tables);
	if (ret)
		goto err_abort;

	ret = sg_recycle_plan_prepare(&ctx->plan, in_count, in_tables, out_count, out_lens,
				      orders[0],
				      uncached ? system_uncached_heap_alloc_pages_cb :
						 system_heap_alloc_pages_cb,
				      heap);
	if (ret)
		goto err_abort;

	/*
	 * Export the outputs with empty sg_tables, which system_heap_dma_buf_release() handles if
	 * the recycle is aborted. Nothing can access them before system_heap_recycle() populates
	 * them, since their FDs are only installed afterwards.
	 */
	for (u32 i = 0; i < out_count; i++) {
		DEFINE_DMA_BUF_EXPORT_INFO(exp_info);
		struct system_heap_buffer *buf;
		struct dma_buf *dmabuf;

		buf = kzalloc(sizeof(*buf), GFP_KERNEL);
		if (!buf) {
			ret = -ENOMEM;
			goto err_abort;
		}

		INIT_LIST_HEAD(&buf->attachments);
		mutex_init(&buf->lock);
		buf->heap = heap;
		buf->len = out_lens[i];
		buf->uncached = uncached;

		exp_info.exp_name = dma_heap_get_name(heap);
		exp_info.ops = &system_heap_buf_ops;
		exp_info.size = buf->len;
		exp_info.flags = fd_flags;
		exp_info.priv = buf;

		dmabuf = dma_buf_export(&exp_info);
		if (IS_ERR(dmabuf)) {
			kfree(buf);
			ret = PTR_ERR(dmabuf);
			goto err_abort;
		}

		ctx->out_bufs[i] = dmabuf;
		ctx->out_tables[i] = &buf->sg_table;
	}

	kfree(in_tables);
	return ctx;

err_abort:
	kfree(in_tables);
	system_heap_abort_recycle(heap, ctx);
	return ERR_PTR(ret);
}

static void system_heap_recycle(struct dma_heap *heap, void *recycle_priv,
				struct dma_buf **out_bufs)
{
	struct system_heap_recycle_ctx *ctx = recycle_priv;

	sg_recycle_plan_commit(&ctx->plan, ctx->out_tables);
	for (u32 i = 0; i < ctx->out_count; i++)
		out_bufs[i] = ctx->out_bufs[i];
	system_heap_free_recycle_ctx(ctx);
}

static void *system_heap_prepare_recycle(struct dma_heap *heap, u32 in_count,
					 struct dma_buf **in_bufs, u32 out_count,
					 const u64 *out_lens, u32 fd_flags, u64 heap_flags)
{
	return system_heap_do_prepare_recycle(heap, in_count, in_bufs, out_count, out_lens,
					      fd_flags, false);
}

static const struct dma_heap_ops_ext system_heap_ops = {
	.ops = {
		.allocate = system_heap_allocate,
	},
	.prepare_recycle = system_heap_prepare_recycle,
	.abort_recycle = system_heap_abort_recycle,
	.recycle = system_heap_recycle,
};

static struct dma_buf *system_uncached_heap_allocate(struct dma_heap *heap,
						     unsigned long len,
						     u32 fd_flags,
						     u64 heap_flags)
{
	return system_heap_do_allocate(heap, len, fd_flags, heap_flags, true);
}

static void *system_uncached_heap_prepare_recycle(struct dma_heap *heap, u32 in_count,
						  struct dma_buf **in_bufs, u32 out_count,
						  const u64 *out_lens, u32 fd_flags,
						  u64 heap_flags)
{
	return system_heap_do_prepare_recycle(heap, in_count, in_bufs, out_count, out_lens,
					      fd_flags, true);
}

/* Dummy function to be used until we can call coerce_mask_and_coherent */
static struct dma_buf *system_uncached_heap_not_initialized(struct dma_heap *heap,
							    unsigned long len,
							    u32 fd_flags,
							    u64 heap_flags)
{
	return ERR_PTR(-EBUSY);
}

static void *system_uncached_heap_prepare_recycle_not_initialized(struct dma_heap *heap,
								  u32 in_count,
								  struct dma_buf **in_bufs,
								  u32 out_count,
								  const u64 *out_lens,
								  u32 fd_flags, u64 heap_flags)
{
	return ERR_PTR(-EBUSY);
}

static struct dma_heap_ops_ext system_uncached_heap_ops = {
	/* After system_heap_create is complete, we will swap these */
	.ops = {
		.allocate = system_uncached_heap_not_initialized,
	},
	.prepare_recycle = system_uncached_heap_prepare_recycle_not_initialized,
	.abort_recycle = system_heap_abort_recycle,
	.recycle = system_heap_recycle,
};

static void system_heap_prewarm_work_fn(struct work_struct *work)
{
	unsigned long targets[2] = {
		SYS_HEAP_PREWARM_CACHED_BYTES >> PAGE_SHIFT,
		SYS_HEAP_PREWARM_UNCACHED_BYTES >> PAGE_SHIFT,
	};
	int u;

	for (u = 0; u < 2; u++) {
		unsigned long filled = 0;

		while (filled < targets[u]) {
			unsigned long rem_bytes = (targets[u] - filled) << PAGE_SHIFT;
			struct page *page;
			unsigned int ord;
			int oi;

			if (READ_ONCE(sys_pool.total_pages) >= SYS_HEAP_POOL_CAP_PAGES)
				return;

			page = alloc_largest_available(rem_bytes, orders[0]);
			if (!page)
				break;
			ord = compound_order(page);
			oi = system_heap_order_to_idx(ord);
			if (oi < 0 ||
			    (u == 1 && !system_heap_flush_uncached_page(page, ord))) {
				__free_pages(page, ord);
				break;
			}

			spin_lock(&sys_pool.lock);
			if (sys_pool.total_pages + (1UL << ord) > SYS_HEAP_POOL_CAP_PAGES) {
				spin_unlock(&sys_pool.lock);
				__free_pages(page, ord);
				return;
			}
			list_add(&page->lru, &sys_pool.ready[u][oi]);
			sys_pool.total_pages += (1UL << ord);
			sys_pool.ready_pages += (1UL << ord);
			spin_unlock(&sys_pool.lock);

			filled += (1UL << ord);
			cond_resched();
		}
	}
}

static void system_heap_pool_init(void)
{
	int u, oi;

	spin_lock_init(&sys_pool.lock);
	for (u = 0; u < 2; u++) {
		for (oi = 0; oi < NUM_ORDERS; oi++) {
			INIT_LIST_HEAD(&sys_pool.ready[u][oi]);
			INIT_LIST_HEAD(&sys_pool.dirty[u][oi]);
		}
	}
	INIT_WORK(&sys_pool.zero_work, system_heap_pool_zero_work_fn);
	INIT_DELAYED_WORK(&sys_pool.prewarm_work, system_heap_prewarm_work_fn);

	sys_pool.shrinker.count_objects = system_heap_pool_shrink_count;
	sys_pool.shrinker.scan_objects = system_heap_pool_shrink_scan;
	sys_pool.shrinker.seeks = DEFAULT_SEEKS;
	if (!register_shrinker(&sys_pool.shrinker, "dma-heap-sys-pool")) {
		WRITE_ONCE(sys_pool.initialized, true);
		queue_delayed_work(system_unbound_wq, &sys_pool.prewarm_work,
				   msecs_to_jiffies(4000));
	}
}

static int system_heap_create(void)
{
	struct dma_heap_export_info_ext exp_info;

	exp_info.name = "system";
	exp_info.ops = &system_heap_ops;
	exp_info.priv = NULL;

	sys_heap = dma_heap_add_ext(&exp_info);
	if (IS_ERR(sys_heap))
		return PTR_ERR(sys_heap);

	exp_info.name = "system-uncached";
	exp_info.ops = &system_uncached_heap_ops;
	exp_info.priv = NULL;

	sys_uncached_heap = dma_heap_add_ext(&exp_info);
	if (IS_ERR(sys_uncached_heap))
		return PTR_ERR(sys_uncached_heap);

	dma_coerce_mask_and_coherent(dma_heap_get_dev(sys_uncached_heap), DMA_BIT_MASK(64));
	mb(); /* make sure we only set allocate/prepare_recycle after dma_mask is set */
	system_uncached_heap_ops.ops.allocate = system_uncached_heap_allocate;
	system_uncached_heap_ops.prepare_recycle = system_uncached_heap_prepare_recycle;

	system_heap_pool_init();

	return 0;
}
module_init(system_heap_create);
MODULE_LICENSE("GPL v2");
MODULE_IMPORT_NS(DMA_BUF);
