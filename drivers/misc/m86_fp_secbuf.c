// SPDX-License-Identifier: GPL-2.0-only
/*
 * Meizu PRO 5 (m86 / Exynos 7420) TEE Fingerprint Secure Buffer Shim
 *
 * Exposes the minimal legacy /dev/ion (ALLOC/SHARE/MAP/FREE/SYNC) and
 * /dev/s5p-smem (SECMEM_IOC_GET_FD_PHYS_ADDR = 0xc0105308) ioctls required
 * by Flyme 8.0.5.0A lib_fpc_tac_shared.so to pass a contiguous 32-bit physical
 * DMA buffer to TrustZone 0702.tlbin (SecSPI_DMA_Init / PDMA1).
 *
 * Allocations are strictly backed by a dedicated non-reusable 8 MiB < 4 GiB
 * reserved-memory shared-dma-pool (no-map) attached via of_reserved_mem_device_init(),
 * guaranteeing zero global CMA contention under GPU/display load and zero
 * cache aliasing with TrustZone DMA.
 */

#include <linux/anon_inodes.h>
#include <linux/device.h>
#include <linux/dma-mapping.h>
#include <linux/err.h>
#include <linux/file.h>
#include <linux/fs.h>
#include <linux/idr.h>
#include <linux/ioctl.h>
#include <linux/kref.h>
#include <linux/limits.h>
#include <linux/miscdevice.h>
#include <linux/mm.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_reserved_mem.h>
#include <linux/platform_device.h>
#include <linux/sizes.h>
#include <linux/slab.h>
#include <linux/types.h>
#include <linux/uaccess.h>

#define M86_FP_SECBUF_MAX_ALLOC_SIZE	SZ_4M
#define M86_FP_MAX_HANDLES_PER_CLIENT	16

/* Exact userspace ioctl ABI verified from Flyme 8 lib_fpc_tac_shared.so DWARF */
struct m86_ion_allocation_data {
	__u64 len;
	__u64 align;
	__u32 heap_id_mask;
	__u32 flags;
	__s32 handle;
	__u32 pad;
};

struct m86_ion_handle_data {
	__s32 handle;
};

struct m86_ion_fd_data {
	__s32 handle;
	__s32 fd;
};

struct m86_secfd_info {
	__s32 fd;
	__u32 pad;
	__u64 phys;
};

#define M86_ION_IOC_MAGIC		'I'
#define M86_ION_IOC_ALLOC		_IOWR(M86_ION_IOC_MAGIC, 0, struct m86_ion_allocation_data)
#define M86_ION_IOC_FREE		_IOWR(M86_ION_IOC_MAGIC, 1, struct m86_ion_handle_data)
#define M86_ION_IOC_MAP			_IOWR(M86_ION_IOC_MAGIC, 2, struct m86_ion_fd_data)
#define M86_ION_IOC_SHARE		_IOWR(M86_ION_IOC_MAGIC, 4, struct m86_ion_fd_data)
#define M86_ION_IOC_SYNC		_IOWR(M86_ION_IOC_MAGIC, 7, struct m86_ion_fd_data)

#define M86_SECMEM_IOC_GET_FD_PHYS_ADDR	_IOWR('S', 8, struct m86_secfd_info)

static_assert(sizeof(struct m86_ion_allocation_data) == 0x20);
static_assert(sizeof(struct m86_ion_handle_data) == 0x04);
static_assert(sizeof(struct m86_ion_fd_data) == 0x08);
static_assert(sizeof(struct m86_secfd_info) == 0x10);
static_assert(M86_ION_IOC_ALLOC == 0xc0204900U);
static_assert(M86_ION_IOC_FREE == 0xc0044901U);
static_assert(M86_ION_IOC_SHARE == 0xc0084904U);
static_assert(M86_SECMEM_IOC_GET_FD_PHYS_ADDR == 0xc0105308U);

struct m86_fp_secbuf_dev {
	struct device *dev;
	struct miscdevice ion_misc;
	struct miscdevice smem_misc;
};

struct m86_secbuf {
	struct kref ref;
	struct m86_fp_secbuf_dev *sdev;
	void *vaddr;
	dma_addr_t dma_addr;
	size_t size;
};

struct m86_ion_client {
	struct m86_fp_secbuf_dev *sdev;
	struct mutex lock;
	struct idr handles;
	unsigned int handle_count;
};

static void m86_secbuf_destroy(struct kref *kref)
{
	struct m86_secbuf *buf = container_of(kref, struct m86_secbuf, ref);
	struct m86_fp_secbuf_dev *sdev = buf->sdev;

	if (buf->vaddr) {
		memset(buf->vaddr, 0, buf->size);
		dma_free_coherent(sdev->dev, buf->size, buf->vaddr, buf->dma_addr);
	}
	kfree(buf);
	module_put(THIS_MODULE);
}

static int m86_secbuf_mmap(struct file *file, struct vm_area_struct *vma)
{
	struct m86_secbuf *buf = file->private_data;
	unsigned long map_size = vma->vm_end - vma->vm_start;

	if (!buf || !buf->vaddr)
		return -EINVAL;
	if (vma->vm_pgoff != 0 || map_size == 0 || map_size > buf->size)
		return -EINVAL;

	return dma_mmap_coherent(buf->sdev->dev, vma, buf->vaddr,
				 buf->dma_addr, buf->size);
}

static int m86_secbuf_release(struct inode *inode, struct file *file)
{
	struct m86_secbuf *buf = file->private_data;

	if (buf)
		kref_put(&buf->ref, m86_secbuf_destroy);
	return 0;
}

static const struct file_operations m86_secbuf_fops = {
	.owner		= THIS_MODULE,
	.mmap		= m86_secbuf_mmap,
	.release	= m86_secbuf_release,
};

static int m86_ion_open(struct inode *inode, struct file *file)
{
	struct miscdevice *misc = file->private_data;
	struct m86_fp_secbuf_dev *sdev =
		container_of(misc, struct m86_fp_secbuf_dev, ion_misc);
	struct m86_ion_client *client;

	client = kzalloc(sizeof(*client), GFP_KERNEL);
	if (!client)
		return -ENOMEM;

	client->sdev = sdev;
	mutex_init(&client->lock);
	idr_init(&client->handles);
	file->private_data = client;
	return 0;
}

static int m86_ion_release(struct inode *inode, struct file *file)
{
	struct m86_ion_client *client = file->private_data;
	struct m86_secbuf *buf;
	int id;

	if (!client)
		return 0;

	mutex_lock(&client->lock);
	idr_for_each_entry(&client->handles, buf, id) {
		idr_remove(&client->handles, id);
		kref_put(&buf->ref, m86_secbuf_destroy);
	}
	idr_destroy(&client->handles);
	client->handle_count = 0;
	mutex_unlock(&client->lock);

	kfree(client);
	return 0;
}

static long m86_ion_ioctl_alloc(struct m86_ion_client *client, unsigned long arg)
{
	struct m86_ion_allocation_data data;
	struct m86_secbuf *buf;
	size_t size;
	int handle;

	if (copy_from_user(&data, (void __user *)arg, sizeof(data)))
		return -EFAULT;

	if (data.len == 0 || data.len > M86_FP_SECBUF_MAX_ALLOC_SIZE)
		return -EINVAL;

	size = PAGE_ALIGN((size_t)data.len);
	if (size == 0 || size > M86_FP_SECBUF_MAX_ALLOC_SIZE)
		return -EINVAL;

	if (!try_module_get(THIS_MODULE))
		return -ENODEV;

	buf = kzalloc(sizeof(*buf), GFP_KERNEL);
	if (!buf) {
		module_put(THIS_MODULE);
		return -ENOMEM;
	}

	kref_init(&buf->ref);
	buf->sdev = client->sdev;
	buf->size = size;
	buf->vaddr = dma_alloc_coherent(client->sdev->dev, size,
					&buf->dma_addr, GFP_KERNEL);
	if (!buf->vaddr) {
		dev_err(client->sdev->dev,
			"dma_alloc_coherent(%zu B) from dedicated fp-secbuf pool failed\n",
			size);
		kfree(buf);
		module_put(THIS_MODULE);
		return -ENOMEM;
	}

	if ((u64)buf->dma_addr + size > (u64)U32_MAX + 1ULL) {
		dev_err(client->sdev->dev,
			"allocated fp-secbuf PA %pad exceeds 32-bit TrustZone DMA range\n",
			&buf->dma_addr);
		kref_put(&buf->ref, m86_secbuf_destroy);
		return -EOVERFLOW;
	}

	memset(buf->vaddr, 0, size);

	mutex_lock(&client->lock);
	if (client->handle_count >= M86_FP_MAX_HANDLES_PER_CLIENT) {
		mutex_unlock(&client->lock);
		kref_put(&buf->ref, m86_secbuf_destroy);
		return -ENOSPC;
	}
	/* Positive handles >= 1 required by lib_fpc_tac_shared.so ion_free() */
	handle = idr_alloc(&client->handles, buf, 1, INT_MAX, GFP_KERNEL);
	if (handle < 0) {
		mutex_unlock(&client->lock);
		kref_put(&buf->ref, m86_secbuf_destroy);
		return handle;
	}
	client->handle_count++;
	mutex_unlock(&client->lock);

	data.handle = handle;
	if (copy_to_user((void __user *)arg, &data, sizeof(data))) {
		struct m86_secbuf *removed;

		mutex_lock(&client->lock);
		removed = idr_remove(&client->handles, handle);
		if (removed == buf)
			client->handle_count--;
		mutex_unlock(&client->lock);
		if (removed == buf)
			kref_put(&buf->ref, m86_secbuf_destroy);
		return -EFAULT;
	}

	return 0;
}

static long m86_ion_ioctl_share(struct m86_ion_client *client, unsigned long arg)
{
	struct m86_ion_fd_data data;
	struct m86_secbuf *buf;
	struct file *file;
	int fd;

	if (copy_from_user(&data, (void __user *)arg, sizeof(data)))
		return -EFAULT;

	mutex_lock(&client->lock);
	buf = idr_find(&client->handles, data.handle);
	if (buf)
		kref_get(&buf->ref);
	mutex_unlock(&client->lock);

	if (!buf)
		return -EINVAL;

	fd = get_unused_fd_flags(O_RDWR | O_CLOEXEC);
	if (fd < 0) {
		kref_put(&buf->ref, m86_secbuf_destroy);
		return fd;
	}

	file = anon_inode_getfile("m86-fp-secbuf", &m86_secbuf_fops, buf,
				  O_RDWR | O_CLOEXEC);
	if (IS_ERR(file)) {
		put_unused_fd(fd);
		kref_put(&buf->ref, m86_secbuf_destroy);
		return PTR_ERR(file);
	}

	data.fd = fd;
	if (copy_to_user((void __user *)arg, &data, sizeof(data))) {
		/* fput() invokes m86_secbuf_release(), dropping buf->ref */
		fput(file);
		put_unused_fd(fd);
		return -EFAULT;
	}

	fd_install(fd, file);
	return 0;
}

static long m86_ion_ioctl_free(struct m86_ion_client *client, unsigned long arg)
{
	struct m86_ion_handle_data data;
	struct m86_secbuf *buf;

	if (copy_from_user(&data, (void __user *)arg, sizeof(data)))
		return -EFAULT;

	mutex_lock(&client->lock);
	buf = idr_remove(&client->handles, data.handle);
	if (buf)
		client->handle_count--;
	mutex_unlock(&client->lock);

	if (!buf)
		return -EINVAL;

	kref_put(&buf->ref, m86_secbuf_destroy);
	return 0;
}

static long m86_ion_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
	struct m86_ion_client *client = file->private_data;

	if (!client)
		return -EINVAL;

	switch (cmd) {
	case M86_ION_IOC_ALLOC:
		return m86_ion_ioctl_alloc(client, arg);
	case M86_ION_IOC_SHARE:
	case M86_ION_IOC_MAP:
		return m86_ion_ioctl_share(client, arg);
	case M86_ION_IOC_FREE:
		return m86_ion_ioctl_free(client, arg);
	case M86_ION_IOC_SYNC:
		/* Buffer is mapped dma-coherent (WC); no extra cache flush needed. */
		return 0;
	default:
		return -ENOTTY;
	}
}

static const struct file_operations m86_ion_fops = {
	.owner		= THIS_MODULE,
	.open		= m86_ion_open,
	.release	= m86_ion_release,
	.unlocked_ioctl	= m86_ion_ioctl,
};

static long m86_smem_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
	struct m86_secfd_info info;
	struct file *buf_file;
	struct m86_secbuf *buf;

	if (cmd != M86_SECMEM_IOC_GET_FD_PHYS_ADDR)
		return -ENOTTY;

	if (copy_from_user(&info, (void __user *)arg, sizeof(info)))
		return -EFAULT;

	buf_file = fget(info.fd);
	if (!buf_file)
		return -EBADF;

	/* Strictly accept only buffers allocated by this driver. */
	if (buf_file->f_op != &m86_secbuf_fops) {
		fput(buf_file);
		return -EINVAL;
	}

	buf = buf_file->private_data;
	info.phys = (u64)buf->dma_addr;
	fput(buf_file);

	if (copy_to_user((void __user *)arg, &info, sizeof(info)))
		return -EFAULT;

	return 0;
}

static const struct file_operations m86_smem_fops = {
	.owner		= THIS_MODULE,
	.unlocked_ioctl	= m86_smem_ioctl,
};

static int m86_fp_secbuf_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct m86_fp_secbuf_dev *sdev;
	int ret;

	ret = of_reserved_mem_device_init(dev);
	if (ret) {
		dev_err(dev, "dedicated fp-secbuf reserved-memory init failed: %d\n", ret);
		return ret;
	}

	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (ret) {
		dev_err(dev, "failed to set 32-bit DMA mask: %d\n", ret);
		of_reserved_mem_device_release(dev);
		return ret;
	}

	sdev = devm_kzalloc(dev, sizeof(*sdev), GFP_KERNEL);
	if (!sdev) {
		of_reserved_mem_device_release(dev);
		return -ENOMEM;
	}

	sdev->dev = dev;
	sdev->ion_misc.minor = MISC_DYNAMIC_MINOR;
	sdev->ion_misc.name = "ion";
	sdev->ion_misc.fops = &m86_ion_fops;
	sdev->ion_misc.parent = dev;

	sdev->smem_misc.minor = MISC_DYNAMIC_MINOR;
	sdev->smem_misc.name = "s5p-smem";
	sdev->smem_misc.fops = &m86_smem_fops;
	sdev->smem_misc.parent = dev;

	ret = misc_register(&sdev->ion_misc);
	if (ret) {
		dev_err(dev, "failed to register /dev/ion: %d\n", ret);
		of_reserved_mem_device_release(dev);
		return ret;
	}

	ret = misc_register(&sdev->smem_misc);
	if (ret) {
		dev_err(dev, "failed to register /dev/s5p-smem: %d\n", ret);
		misc_deregister(&sdev->ion_misc);
		of_reserved_mem_device_release(dev);
		return ret;
	}

	platform_set_drvdata(pdev, sdev);
	dev_info(dev, "registered /dev/ion and /dev/s5p-smem backed by dedicated 32-bit DMA pool\n");
	return 0;
}

static int m86_fp_secbuf_remove(struct platform_device *pdev)
{
	struct m86_fp_secbuf_dev *sdev = platform_get_drvdata(pdev);

	if (sdev) {
		misc_deregister(&sdev->smem_misc);
		misc_deregister(&sdev->ion_misc);
	}
	of_reserved_mem_device_release(&pdev->dev);
	return 0;
}

static const struct of_device_id m86_fp_secbuf_of_match[] = {
	{ .compatible = "meizu,m86-fp-secbuf" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, m86_fp_secbuf_of_match);

static struct platform_driver m86_fp_secbuf_driver = {
	.probe	= m86_fp_secbuf_probe,
	.remove	= m86_fp_secbuf_remove,
	.driver	= {
		.name			= "m86-fp-secbuf",
		.of_match_table		= m86_fp_secbuf_of_match,
		.suppress_bind_attrs	= true,
	},
};
module_platform_driver(m86_fp_secbuf_driver);

MODULE_AUTHOR("Meizu PRO 5 Mainline Project");
MODULE_DESCRIPTION("Meizu PRO 5 dedicated DMA-pool /dev/ion & /dev/s5p-smem shim for TEE fingerprint");
MODULE_LICENSE("GPL");
