// SPDX-License-Identifier: GPL-2.0-only
/* Preserve U-Boot's initrd placement while retaining the private m86 DT. */
#define pr_fmt(fmt) "PRO5-INITRD-r2: " fmt

#include <linux/errno.h>
#include <linux/init.h>
#include <linux/io.h>
#include <linux/kernel.h>
#include <linux/libfdt.h>
#include <linux/mm.h>
#include <linux/sizes.h>
#include <linux/types.h>
#include <asm/m86-initrd.h>
#include <asm/page.h>

/* The conservative 3 GiB low map and 1 GiB high bank on 4 GiB SKUs. */
#define M86_DRAM_START      0x40000000ULL
#define M86_DRAM_END        0x100000000ULL
#define M86_HIGH_DRAM_START 0x100000000ULL
#define M86_HIGH_DRAM_MAX   0x40000000ULL

static void __init m86_import_firmware_memory(void *builtin, const void *firmware)
{
	const fdt64_t *fw_reg;
	fdt64_t *bi_reg;
	int node, bi_mem, fw_len, bi_len, i, count;
	int low_banks = 0;
	u64 low_start = 0, low_end = 0, low_total = 0;
	u64 high_end = M86_HIGH_DRAM_START;
	u64 high_size = 0;

	/*
	 * U-Boot fdt_fixup_memory_banks() writes 16 banks of (be64 start, be64 size)
	 * to /memory reg (256 bytes total). On 4 GiB units, banks 12..15 cover
	 * [0x1_0000_0000, 0x1_4000_0000) in four 256 MiB chunks.
	 * Scan all root memory subnodes (/memory and /memory@40000000).
	 */
	fdt_for_each_subnode(node, firmware, 0) {
		const char *name = fdt_get_name(firmware, node, NULL);
		bool high_done = false;

		if (!name || (strcmp(name, "memory") != 0 &&
			      strncmp(name, "memory@", 7) != 0))
			continue;

		fw_reg = fdt_getprop(firmware, node, "reg", &fw_len);
		if (!fw_reg || fw_len < 16 || (fw_len % 16) != 0)
			continue;

		low_banks = 0;
		low_start = 0;
		low_end = 0;
		low_total = 0;
		high_end = M86_HIGH_DRAM_START;
		count = fw_len / 16;
		for (i = 0; i < count; i++) {
			u64 base = fdt64_ld(&fw_reg[i * 2]);
			u64 size = fdt64_ld(&fw_reg[i * 2 + 1]);

			if (!size)
				continue;
			if (base < M86_HIGH_DRAM_START) {
				if (size > M86_HIGH_DRAM_START - base)
					size = M86_HIGH_DRAM_START - base;
				if (!low_banks) {
					low_start = base;
					low_end = base + size;
				} else if (base == low_end) {
					low_end += size;
				} else {
					pr_notice("firmware low DRAM bank[%d]=[%#llx,%#llx) after %#llx\n",
						  i, base, base + size, low_end);
					low_end = base + size;
				}
				low_total += size;
				low_banks++;
				continue;
			}
			if (high_done)
				continue;
			if (base != high_end ||
			    size > (M86_HIGH_DRAM_START + M86_HIGH_DRAM_MAX) - high_end) {
				high_done = true;
				continue;
			}
			high_end += size;
		}
		if (low_banks || high_end > M86_HIGH_DRAM_START) {
			high_size = high_end - M86_HIGH_DRAM_START;
			break;
		}
	}

	if (low_banks)
		pr_notice("firmware low DRAM=[%#llx,%#llx) banks=%d total=%llu MiB\n",
			  low_start, low_end, low_banks, low_total >> 20);

	if (!high_size) {
		pr_notice("firmware FDT reports 3 GiB SKU (no high DRAM banks)\n");
		return;
	}

	bi_mem = fdt_path_offset(builtin, "/memory@40000000");
	if (bi_mem < 0)
		bi_mem = fdt_path_offset(builtin, "/memory");
	if (bi_mem < 0)
		return;

	bi_reg = fdt_getprop_w(builtin, bi_mem, "reg", &bi_len);
	if (!bi_reg || bi_len < 32) {
		pr_warn("builtin FDT /memory reg too small (%d) for high DRAM bank\n",
			bi_len);
		return;
	}

	bi_reg[2] = cpu_to_fdt64(M86_HIGH_DRAM_START);
	bi_reg[3] = cpu_to_fdt64(high_size);
	pr_notice("accepted high DRAM=[%#llx,%#llx) size=%#llx (%llu MiB) from firmware FDT\n",
		  M86_HIGH_DRAM_START, high_end, high_size, high_size >> 20);
}

static void __init m86_import_firmware_bootinfo(void *builtin,
						const void *firmware)
{
	int fw_node, bi_node, len;
	const fdt32_t *fw_ver;

	fw_node = fdt_path_offset(firmware, "/bootinfo");
	bi_node = fdt_path_offset(builtin, "/bootinfo");
	if (fw_node < 0 || bi_node < 0)
		return;

	fw_ver = fdt_getprop(firmware, fw_node, "board_version", &len);
	if (fw_ver && len == sizeof(fdt32_t)) {
		if (!fdt_setprop_inplace(builtin, bi_node, "board_version",
					 fw_ver, sizeof(fdt32_t)))
			pr_notice("firmware bootinfo: board_version=%u\n",
				  fdt32_to_cpu(*fw_ver));
	}
}

static bool __init m86_dram_range(u64 start, u64 size)
{
	return size && start >= M86_DRAM_START && start < M86_DRAM_END &&
	       size <= M86_DRAM_END - start;
}

static bool __init m86_overlap(u64 start, u64 end, u64 other, u64 size)
{
	/* Callers have already checked other + size for overflow. */
	return size && start < other + size && other < end;
}

static int __init m86_address(const void *fdt, int node, const char *name,
			     u64 *value, int *width)
{
	const void *p;
	int len;

	p = fdt_getprop(fdt, node, name, &len);
	if (!p || (len != 4 && len != 8))
		return -EINVAL;
	*value = len == 4 ? fdt32_ld(p) : fdt64_ld(p);
	*width = len;
	return 0;
}

static int __init m86_set_address(void *fdt, int node, const char *name,
				 u64 value, int width)
{
	if (width == 4) {
		if (value > U32_MAX)
			return -ERANGE;
		return fdt_setprop_inplace_u32(fdt, node, name, value);
	}
	if (width == 8)
		return fdt_setprop_inplace_u64(fdt, node, name, value);
	return -EINVAL;
}

static u64 __init m86_cells(const fdt32_t *p, int count)
{
	return count == 1 ? fdt32_ld(p) :
	       ((u64)fdt32_ld(p) << 32) | fdt32_ld(p + 1);
}

static int __init m86_reserved_conflict(const void *fdt, u64 start, u64 end)
{
	const fdt32_t *reg;
	const void *ranges;
	int parent, node, ac, sc, len, step, i;
	u64 base, size;

	parent = fdt_path_offset(fdt, "/reserved-memory");
	if (parent < 0)
		return -EINVAL;
	ac = fdt_address_cells(fdt, parent);
	sc = fdt_size_cells(fdt, parent);
	if ((ac != 1 && ac != 2) || (sc != 1 && sc != 2))
		return -EINVAL;
	ranges = fdt_getprop(fdt, parent, "ranges", &len);
	if (!ranges || len)
		return -EINVAL; /* Only the current identity-mapped reserved bus. */
	step = ac + sc;
	fdt_for_each_subnode(node, fdt, parent) {
		reg = fdt_getprop(fdt, node, "reg", &len);
		if (!reg) {
			/* Pure IOVA reservations (iommu-addresses without reg) do not occupy DRAM */
			if (fdt_getprop(fdt, node, "iommu-addresses", NULL))
				continue;
			return -EINVAL; /* Dynamic reservations are not this contract. */
		}
		if (len <= 0 || len % (step * sizeof(*reg)))
			return -EINVAL;
		for (i = 0; i < len / (int)sizeof(*reg); i += step) {
			base = m86_cells(reg + i, ac);
			size = m86_cells(reg + i + ac, sc);
			if (size > U64_MAX - base)
				return -EINVAL;
			if (m86_overlap(start, end, base, size)) {
				pr_err("reject overlap reserved-memory/%s [%#llx,%#llx)\n",
				       fdt_get_name(fdt, node, NULL), base, base + size);
				return -EBUSY;
			}
		}
	}
	return node == -FDT_ERR_NOTFOUND ? 0 : -EINVAL;
}

int __init m86_import_firmware_initrd(void *builtin, phys_addr_t builtin_pa,
				     phys_addr_t firmware_pa,
				     phys_addr_t kernel_start,
				     phys_addr_t kernel_end)
{
	const struct fdt_header *header;
	const unsigned char *gzip;
	const void *firmware = NULL;
	u64 old_start, old_end, start, end, expected_size;
	u32 total;
	int chosen, fw_chosen, start_width, end_width, fw_width, ret;
	const char *reason = "invalid embedded initrd properties";

	if (fdt_check_header(builtin))
		return -EINVAL; /* setup_machine_fdt also rejects an invalid tree. */
	chosen = fdt_path_offset(builtin, "/chosen");
	if (chosen < 0)
		return -EINVAL;
	ret = m86_address(builtin, chosen, "linux,initrd-start", &old_start,
			  &start_width);
	ret |= m86_address(builtin, chosen, "linux,initrd-end", &old_end,
			   &end_width);
	if (ret) {
		/* Prevent a surviving half of a malformed pair from being used. */
		fdt_nop_property(builtin, chosen, "linux,initrd-start");
		fdt_nop_property(builtin, chosen, "linux,initrd-end");
		pr_err("reject: %s; initrd disabled\n", reason);
		return -EINVAL;
	}

	pr_notice("firmware_fdt=%pa builtin_fdt=%pa template=[%#llx,%#llx)\n",
		  &firmware_pa, &builtin_pa, old_start, old_end);
	/* On every subsequent failure, stale fixed addresses stay disabled. */
	ret = m86_set_address(builtin, chosen, "linux,initrd-start", 0, start_width);
	ret |= m86_set_address(builtin, chosen, "linux,initrd-end", 0, end_width);
	if (ret)
		return -EINVAL;
	if (old_end <= old_start)
		goto reject;
	expected_size = old_end - old_start;
	if (expected_size < 3)
		goto reject;
	reason = "kernel or embedded FDT outside bounded DRAM";
	if (kernel_end <= kernel_start ||
	    !m86_dram_range(kernel_start, kernel_end - kernel_start) ||
	    !m86_dram_range(builtin_pa, fdt_totalsize(builtin)))
		goto reject;

	reason = "firmware FDT pointer outside bounded DRAM or unaligned";
	if ((firmware_pa & 7) ||
	    !m86_dram_range(firmware_pa, sizeof(*header)))
		goto reject;
	header = early_memremap(firmware_pa, sizeof(*header));
	reason = "cannot map firmware FDT header";
	if (!header)
		goto reject;
	total = fdt_totalsize(header);
	ret = fdt_magic(header) == FDT_MAGIC;
	early_memunmap((void *)header, sizeof(*header));
	reason = "firmware FDT size/magic or early mapping limit";
	if (!ret || total < sizeof(*header) ||
	    !m86_dram_range(firmware_pa, total) ||
	    total > SZ_256K - offset_in_page(firmware_pa))
		goto reject;
	reason = "firmware FDT overlaps kernel or embedded FDT";
	if (kernel_end <= kernel_start ||
	    m86_overlap(firmware_pa, firmware_pa + total, kernel_start,
			kernel_end - kernel_start) ||
	    m86_overlap(firmware_pa, firmware_pa + total, builtin_pa,
			fdt_totalsize(builtin)))
		goto reject;
	firmware = early_memremap(firmware_pa, total);
	reason = "firmware FDT header or complete mapping invalid";
	if (!firmware || fdt_totalsize(firmware) != total ||
	    fdt_check_header(firmware))
		goto reject;
	fw_chosen = fdt_path_offset(firmware, "/chosen");
	reason = "firmware chosen/initrd pair missing or not 32/64-bit cells";
	if (fw_chosen < 0 ||
	    m86_address(firmware, fw_chosen, "linux,initrd-start", &start, &fw_width) ||
	    m86_address(firmware, fw_chosen, "linux,initrd-end", &end, &fw_width))
		goto reject;
	pr_notice("firmware initrd=[%#llx,%#llx) expected_size=%#llx\n",
		  start, end, expected_size);
	m86_import_firmware_memory(builtin, firmware);
	m86_import_firmware_bootinfo(builtin, firmware);
	early_memunmap((void *)firmware, total);
	firmware = NULL;
	reason = "initrd range/length outside build contract";
	if (end <= start || end - start != expected_size ||
	    !m86_dram_range(start, end - start))
		goto reject;
	reason = "initrd overlaps kernel, firmware FDT or embedded FDT";
	if (m86_overlap(start, end, kernel_start, kernel_end - kernel_start) ||
	    m86_overlap(start, end, firmware_pa, total) ||
	    m86_overlap(start, end, builtin_pa, fdt_totalsize(builtin)))
		goto reject;
	reason = "initrd conflicts with embedded reserved-memory contract";
	if (m86_reserved_conflict(builtin, start, end))
		goto reject;
	reason = "runtime address does not fit embedded property width";
	if ((start_width == 4 && start > U32_MAX) ||
	    (end_width == 4 && end > U32_MAX))
		goto reject;
	reason = "initrd gzip signature unavailable or invalid";
	gzip = early_memremap(start, 3);
	if (!gzip)
		goto reject;
	ret = gzip[0] == 0x1f && gzip[1] == 0x8b && gzip[2] == 8;
	early_memunmap((void *)gzip, 3);
	if (!ret)
		goto reject;
	ret = m86_set_address(builtin, chosen, "linux,initrd-start", start, start_width);
	ret |= m86_set_address(builtin, chosen, "linux,initrd-end", end, end_width);
	if (ret) {
		m86_set_address(builtin, chosen, "linux,initrd-start", 0, start_width);
		m86_set_address(builtin, chosen, "linux,initrd-end", 0, end_width);
		reason = "in-place initrd update failed";
		goto reject;
	}
	pr_notice("accepted initrd=[%#llx,%#llx) size=%#llx widths=%d/%d; private DT retained\n",
		  start, end, end - start, start_width, end_width);
	return 0;

reject:
	if (firmware)
		early_memunmap((void *)firmware, total);
	pr_err("reject: %s; initrd disabled\n", reason);
	return -EINVAL;
}
