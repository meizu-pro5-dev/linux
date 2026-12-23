// SPDX-License-Identifier: GPL-2.0-only
/*
 * Preserve S-Boot / U-Boot runtime handoff (memory, bootinfo, cmdline bootargs,
 * and dynamic multi-format initrd) while retaining the private m86 DT.
 *
 * Bootargs merge order (written into builtin /chosen/bootargs before
 * early_init_dt_scan):
 *   1. Builtin exynos7420-m86.dts /chosen/bootargs base tokens (preserving
 *      critical PRO 5 early bootargs such as rdinit=/init, maxcpus=8,
 *      panic=5, oops=panic, drm.*; no serial console since UART2 is unwired
 *      and disabled in DT, pstore ramoops keeps logs), omitting any
 *      token duplicated or overridden by firmware, and omitting Ubuntu-only
 *      args (systemd.*, root=, splash, quiet) when firmware passes androidboot.*.
 *   2. Firmware (S-Boot + boot.img/recovery.img BOARD_KERNEL_CMDLINE) tokens
 *      in original order, with stock-3.10-incompatible tokens stripped
 *      (no_console_suspend, console=ttyFIQ*), serial console tokens from
 *      older boot/recovery headers stripped (earlycon*, console=ttySAC*),
 *      and internal duplicate/override keys collapsed so the last value wins.
 */
#define pr_fmt(fmt) "PRO5-INITRD-r3: " fmt

#include <linux/async.h>
#include <linux/blkdev.h>
#include <linux/ctype.h>
#include <linux/delay.h>
#include <linux/device/driver.h>
#include <linux/errno.h>
#include <linux/highmem.h>
#include <linux/init.h>
#include <linux/io.h>
#include <linux/kernel.h>
#include <linux/libfdt.h>
#include <linux/mm.h>
#include <linux/pagemap.h>
#include <linux/sizes.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <linux/types.h>
#include <asm/m86-initrd.h>
#include <asm/page.h>
#include <asm/setup.h>
#include <asm/unaligned.h>

/* The conservative 3 GiB low map and 1 GiB high bank on 4 GiB SKUs. */
#define M86_DRAM_START         0x40000000ULL
#define M86_DRAM_END           0x100000000ULL
#define M86_HIGH_DRAM_START    0x100000000ULL
#define M86_HIGH_DRAM_MAX      0x40000000ULL

#define M86_INITRD_MIN_SIZE    6ULL
#define M86_INITRD_MAX_SIZE    SZ_64M
#define M86_INITRD_MAGIC_LEN   6
#define M86_MAX_CMDLINE_TOKENS 128

struct m86_cmdline_tok {
	const char *ptr;
	size_t len;
};

static struct m86_cmdline_tok m86_fw_raw[M86_MAX_CMDLINE_TOKENS] __initdata;
static struct m86_cmdline_tok m86_fw_toks[M86_MAX_CMDLINE_TOKENS] __initdata;
static struct m86_cmdline_tok m86_bi_toks[M86_MAX_CMDLINE_TOKENS] __initdata;
static char m86_merged_bootargs[COMMAND_LINE_SIZE] __initdata;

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

static bool __init m86_is_space(char c)
{
	return c == ' ' || c == '\t' || c == '\n' || c == '\r';
}

static size_t __init m86_tokenize_cmdline(const char *s, size_t slen,
					  struct m86_cmdline_tok *out,
					  size_t max_toks)
{
	size_t i = 0, count = 0;

	while (i < slen && s[i] != '\0') {
		size_t start;
		bool in_quote = false;

		while (i < slen && s[i] != '\0' && m86_is_space(s[i]))
			i++;
		if (i >= slen || s[i] == '\0')
			break;
		start = i;
		while (i < slen && s[i] != '\0') {
			if (s[i] == '"')
				in_quote = !in_quote;
			else if (!in_quote && m86_is_space(s[i]))
				break;
			i++;
		}
		if (count < max_toks) {
			out[count].ptr = s + start;
			out[count].len = i - start;
			count++;
		}
	}
	return count;
}

static bool __init m86_tok_eq(const struct m86_cmdline_tok *t, const char *lit)
{
	size_t len = strlen(lit);

	return t->len == len && !memcmp(t->ptr, lit, len);
}

static bool __init m86_tok_starts_with(const struct m86_cmdline_tok *t,
				       const char *pfx)
{
	size_t plen = strlen(pfx);

	return t->len >= plen && !memcmp(t->ptr, pfx, plen);
}

static bool __init m86_tok_same(const struct m86_cmdline_tok *a,
				const struct m86_cmdline_tok *b)
{
	return a->len == b->len && !memcmp(a->ptr, b->ptr, a->len);
}

static size_t __init m86_tok_key_len(const struct m86_cmdline_tok *t)
{
	const char *eq = memchr(t->ptr, '=', t->len);

	return eq ? (size_t)(eq - t->ptr + 1) : 0;
}

static bool __init m86_is_override_key(const struct m86_cmdline_tok *t)
{
	static const char * const keys[] __initconst = {
		"root=",
		"rdinit=",
		"init=",
		"earlycon=",
		"loglevel=",
		"panic=",
		"oops=",
		"maxcpus=",
		"log_buf_len=",
		"ro.hardware=",
	};
	size_t i;

	if (m86_tok_starts_with(t, "androidboot.") && m86_tok_key_len(t))
		return true;
	for (i = 0; i < ARRAY_SIZE(keys); i++) {
		if (m86_tok_starts_with(t, keys[i]))
			return true;
	}
	return false;
}

static bool __init m86_tok_same_override_key(const struct m86_cmdline_tok *a,
					     const struct m86_cmdline_tok *b)
{
	size_t ka = m86_tok_key_len(a);
	size_t kb = m86_tok_key_len(b);

	if (!ka || ka != kb)
		return false;
	if (!m86_is_override_key(a))
		return false;
	return !memcmp(a->ptr, b->ptr, ka);
}

static bool __init m86_drop_fw_token(const struct m86_cmdline_tok *t)
{
	/* Strip stock 3.10 S-Boot tokens incompatible with mainline 6.6 on PRO 5. */
	if (m86_tok_eq(t, "no_console_suspend"))
		return true;
	if (m86_tok_starts_with(t, "console=ttyFIQ"))
		return true;
	/*
	 * UART2 is unwired and disabled in DT (ttySAC4 is the BT UART). An
	 * earlycon from an older boot/recovery header would stay registered
	 * (no tty-backed console replaces it) and keep writing UART2 MMIO after
	 * clk_disable_unused gates its clocks; console=ttySAC* would steal BT.
	 */
	if (m86_tok_eq(t, "earlycon") || m86_tok_starts_with(t, "earlycon="))
		return true;
	if (m86_tok_starts_with(t, "console=ttySAC"))
		return true;
	return false;
}

static bool __init m86_is_ubuntu_only_token(const struct m86_cmdline_tok *t)
{
	return m86_tok_starts_with(t, "systemd.") ||
	       m86_tok_starts_with(t, "root=") ||
	       m86_tok_eq(t, "splash") ||
	       m86_tok_eq(t, "quiet");
}

static bool __init m86_append_tok(char *dst, size_t *pos, size_t cap,
				  const struct m86_cmdline_tok *t)
{
	size_t need = (*pos ? 1 : 0) + t->len;

	if (*pos + need >= cap)
		return false;
	if (*pos)
		dst[(*pos)++] = ' ';
	memcpy(dst + *pos, t->ptr, t->len);
	*pos += t->len;
	dst[*pos] = '\0';
	return true;
}

static void __init m86_import_firmware_bootargs(void *builtin,
						const void *firmware)
{
	const char *fw_args, *bi_args;
	int fw_chosen, bi_chosen, fw_len = 0, bi_len = 0, ret;
	size_t fw_slen, bi_slen, raw_n, fw_n = 0, bi_n = 0, i, j, pos = 0;
	bool fw_is_android = false, truncated = false;

	fw_chosen = fdt_path_offset(firmware, "/chosen");
	if (fw_chosen < 0)
		return;
	fw_args = fdt_getprop(firmware, fw_chosen, "bootargs", &fw_len);
	if (!fw_args || fw_len <= 0) {
		pr_notice("firmware bootargs: absent; keeping builtin bootargs\n");
		return;
	}
	fw_slen = strnlen(fw_args, fw_len);
	if (!fw_slen) {
		pr_notice("firmware bootargs: empty; keeping builtin bootargs\n");
		return;
	}

	raw_n = m86_tokenize_cmdline(fw_args, fw_slen, m86_fw_raw,
				     ARRAY_SIZE(m86_fw_raw));
	/* Filter stock-3.10-only tokens and collapse duplicates (last wins). */
	for (i = 0; i < raw_n; i++) {
		bool superseded = false;

		if (m86_drop_fw_token(&m86_fw_raw[i]))
			continue;
		for (j = i + 1; j < raw_n; j++) {
			if (m86_drop_fw_token(&m86_fw_raw[j]))
				continue;
			if (m86_tok_same(&m86_fw_raw[i], &m86_fw_raw[j]) ||
			    m86_tok_same_override_key(&m86_fw_raw[i],
						      &m86_fw_raw[j])) {
				superseded = true;
				break;
			}
		}
		if (!superseded) {
			if (m86_tok_starts_with(&m86_fw_raw[i], "androidboot."))
				fw_is_android = true;
			m86_fw_toks[fw_n++] = m86_fw_raw[i];
		}
	}

	if (!fw_n) {
		pr_notice("firmware bootargs: filtered to empty; keeping builtin bootargs\n");
		return;
	}

	bi_chosen = fdt_path_offset(builtin, "/chosen");
	if (bi_chosen < 0)
		return;
	bi_args = fdt_getprop(builtin, bi_chosen, "bootargs", &bi_len);
	if (bi_args && bi_len > 0) {
		bi_slen = strnlen(bi_args, bi_len);
		bi_n = m86_tokenize_cmdline(bi_args, bi_slen, m86_bi_toks,
					    ARRAY_SIZE(m86_bi_toks));
	}

	m86_merged_bootargs[0] = '\0';

	/* 1. Builtin base tokens (unless overridden, duplicated, or Ubuntu-only on Android). */
	for (i = 0; i < bi_n; i++) {
		bool skip = false;

		if (fw_is_android && m86_is_ubuntu_only_token(&m86_bi_toks[i]))
			continue;
		for (j = 0; j < fw_n; j++) {
			if (m86_tok_same(&m86_bi_toks[i], &m86_fw_toks[j]) ||
			    m86_tok_same_override_key(&m86_bi_toks[i],
						      &m86_fw_toks[j])) {
				skip = true;
				break;
			}
		}
		if (!skip && !m86_append_tok(m86_merged_bootargs, &pos,
					     sizeof(m86_merged_bootargs),
					     &m86_bi_toks[i])) {
			truncated = true;
			break;
		}
	}

	/* 2. Filtered firmware / S-Boot / BOARD_KERNEL_CMDLINE tokens. */
	for (j = 0; j < fw_n && !truncated; j++) {
		if (!m86_append_tok(m86_merged_bootargs, &pos,
				    sizeof(m86_merged_bootargs),
				    &m86_fw_toks[j]))
			truncated = true;
	}

	ret = fdt_setprop(builtin, bi_chosen, "bootargs", m86_merged_bootargs,
			  pos + 1);
	if (ret) {
		pr_warn("failed to update builtin /chosen/bootargs (%d, len=%zu); keeping builtin bootargs\n",
			ret, pos);
		return;
	}

	pr_notice("merged bootargs (%zu bytes%s): %s\n",
		  pos, truncated ? ", truncated" : "", m86_merged_bootargs);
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

static const char * __init m86_detect_initrd_format(const unsigned char magic[M86_INITRD_MAGIC_LEN])
{
	if (magic[0] == 0x1f && magic[1] == 0x8b)
		return "gzip";
	if (magic[0] == 0xfd && magic[1] == 0x37 && magic[2] == 0x7a &&
	    magic[3] == 0x58 && magic[4] == 0x5a && magic[5] == 0x00)
		return "xz";
	if (magic[0] == 0x5d && magic[1] == 0x00 && magic[2] == 0x00)
		return "lzma";
	if (magic[0] == 0x02 && magic[1] == 0x21 &&
	    magic[2] == 0x4c && magic[3] == 0x18)
		return "lz4-legacy";
	if (magic[0] == 0x04 && magic[1] == 0x22 &&
	    magic[2] == 0x4d && magic[3] == 0x18)
		return "lz4-frame";
	if (!memcmp(magic, "070701", 6))
		return "cpio-newc";
	if (!memcmp(magic, "070702", 6))
		return "cpio-crc";
	return NULL;
}

int __init m86_import_firmware_initrd(void *builtin, phys_addr_t builtin_pa,
				     phys_addr_t firmware_pa,
				     phys_addr_t kernel_start,
				     phys_addr_t kernel_end)
{
	const struct fdt_header *header;
	const unsigned char *hdr;
	const void *firmware = NULL;
	unsigned char magic[M86_INITRD_MAGIC_LEN];
	u64 old_start, old_end, start = 0, end = 0, size;
	u32 total;
	int chosen, fw_chosen, start_width, end_width, fw_width, ret;
	bool has_initrd = false;
	const char *fmt;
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

	/*
	 * Import memory banks, board_version, and merged cmdline bootargs before
	 * initrd checks so they always apply even on ramdisk-less boots.
	 */
	m86_import_firmware_memory(builtin, firmware);
	m86_import_firmware_bootinfo(builtin, firmware);
	m86_import_firmware_bootargs(builtin, firmware);

	/* Re-fetch /chosen offset in case fdt_setprop shifted structure offsets. */
	chosen = fdt_path_offset(builtin, "/chosen");
	if (chosen < 0) {
		reason = "builtin /chosen lost after bootargs merge";
		goto reject;
	}

	fw_chosen = fdt_path_offset(firmware, "/chosen");
	if (fw_chosen >= 0 &&
	    !m86_address(firmware, fw_chosen, "linux,initrd-start", &start, &fw_width) &&
	    !m86_address(firmware, fw_chosen, "linux,initrd-end", &end, &fw_width))
		has_initrd = true;

	early_memunmap((void *)firmware, total);
	firmware = NULL;

	if (!has_initrd || (start == 0 && end == 0)) {
		pr_notice("firmware FDT provides no initrd; initrd disabled\n");
		return 0;
	}

	pr_notice("firmware initrd=[%#llx,%#llx) size=%#llx (%llu bytes)\n",
		  start, end, end > start ? end - start : 0ULL,
		  end > start ? end - start : 0ULL);

	reason = "initrd end <= start or size outside [6 B, 64 MiB] bounds";
	if (end <= start)
		goto reject;
	size = end - start;
	if (size < M86_INITRD_MIN_SIZE || size > M86_INITRD_MAX_SIZE)
		goto reject;
	reason = "initrd range outside bounded low DRAM";
	if (!m86_dram_range(start, size))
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

	reason = "cannot map initrd header";
	hdr = early_memremap(start, M86_INITRD_MAGIC_LEN);
	if (!hdr)
		goto reject;
	memcpy(magic, hdr, sizeof(magic));
	early_memunmap((void *)hdr, M86_INITRD_MAGIC_LEN);

	fmt = m86_detect_initrd_format(magic);
	if (!fmt) {
		pr_err("reject: unsupported initrd magic %6ph; initrd disabled\n",
		       magic);
		return -EINVAL;
	}

	ret = m86_set_address(builtin, chosen, "linux,initrd-start", start, start_width);
	ret |= m86_set_address(builtin, chosen, "linux,initrd-end", end, end_width);
	if (ret) {
		m86_set_address(builtin, chosen, "linux,initrd-start", 0, start_width);
		m86_set_address(builtin, chosen, "linux,initrd-end", 0, end_width);
		reason = "in-place initrd update failed";
		goto reject;
	}
	pr_notice("accepted initrd=[%#llx,%#llx) size=%llu (%#llx) format=%s widths=%d/%d; private DT retained\n",
		  start, end, size, size, fmt, start_width, end_width);
	return 0;

reject:
	if (firmware)
		early_memunmap((void *)firmware, total);
	pr_err("reject: %s; initrd disabled\n", reason);
	return -EINVAL;
}

#define M86_PRIV_SLOT0_SIZE	0x400
#define M86_PRIV_SN_LEN_OFF	0x100
#define M86_PRIV_SN_DATA_OFF	0x102
#define M86_PRIV_SN_MIN		4
#define M86_PRIV_SN_MAX		64
#define M86_PRIV_WAIT_MS	3000
#define M86_PRIV_POLL_MS	25

static bool __init m86_cmdline_has_key(const char *cmdline, const char *key)
{
	size_t klen = strlen(key);
	const char *p = cmdline;

	while ((p = strstr(p, key)) != NULL) {
		if (p == cmdline || isspace((unsigned char)p[-1])) {
			const char *val = p + klen;

			if (*val && !isspace((unsigned char)*val))
				return true;
		}
		p += klen;
	}
	return false;
}

static bool __init m86_parse_private_slot0_serial(const u8 *slot0, size_t len,
						  char *out, size_t out_sz)
{
	u16 sn_len;
	size_t i;

	if (!slot0 || len < M86_PRIV_SN_DATA_OFF + M86_PRIV_SN_MIN)
		return false;

	sn_len = get_unaligned_le16(slot0 + M86_PRIV_SN_LEN_OFF);
	if (sn_len < M86_PRIV_SN_MIN || sn_len > M86_PRIV_SN_MAX)
		return false;
	if (M86_PRIV_SN_DATA_OFF + sn_len > len || sn_len >= out_sz)
		return false;

	for (i = 0; i < sn_len; i++) {
		unsigned char c = slot0[M86_PRIV_SN_DATA_OFF + i];

		if (!isascii(c) || !isalnum(c))
			return false;
		out[i] = (char)c;
	}
	out[sn_len] = '\0';
	return true;
}

static bool __init m86_read_private_serial(char *out, size_t out_sz)
{
	struct block_device *bdev;
	struct page *page;
	const void *ptr;
	dev_t devt = 0;
	u8 *buf;
	int elapsed;
	bool ok = false;

	wait_for_device_probe();
	async_synchronize_full();

	for (elapsed = 0; elapsed <= M86_PRIV_WAIT_MS;
	     elapsed += M86_PRIV_POLL_MS) {
		if (!early_lookup_bdev("PARTLABEL=private", &devt))
			break;
		msleep(M86_PRIV_POLL_MS);
	}
	if (!devt) {
		pr_warn("PARTLABEL=private not found after %d ms\n",
			M86_PRIV_WAIT_MS);
		return false;
	}

	bdev = blkdev_get_by_dev(devt, BLK_OPEN_READ, NULL, NULL);
	if (IS_ERR(bdev)) {
		pr_warn("failed to open private bdev (%ld)\n", PTR_ERR(bdev));
		return false;
	}

	buf = kmalloc(M86_PRIV_SLOT0_SIZE, GFP_KERNEL);
	if (!buf) {
		blkdev_put(bdev, NULL);
		return false;
	}

	page = read_mapping_page(bdev->bd_inode->i_mapping, 0, NULL);
	if (IS_ERR(page)) {
		pr_warn("failed to read private page 0 (%ld)\n", PTR_ERR(page));
		goto out_free;
	}

	ptr = kmap_local_page(page);
	memcpy(buf, ptr, M86_PRIV_SLOT0_SIZE);
	kunmap_local(ptr);
	put_page(page);

	ok = m86_parse_private_slot0_serial(buf, M86_PRIV_SLOT0_SIZE,
					    out, out_sz);
	if (!ok)
		pr_warn("private slot 0 serial validation failed\n");

out_free:
	kfree(buf);
	blkdev_put(bdev, NULL);
	return ok;
}

void __init m86_inject_serialno_cmdline(void)
{
	char serial[M86_PRIV_SN_MAX + 1];
	const char *src = "private-slot0";
	char *new_cmdline;

	if (!saved_command_line ||
	    m86_cmdline_has_key(saved_command_line, "androidboot.serialno="))
		return;

	if (!m86_read_private_serial(serial, sizeof(serial))) {
		strscpy(serial, "m86-android", sizeof(serial));
		src = "fallback-default";
	}

	new_cmdline = kasprintf(GFP_KERNEL, "%s androidboot.serialno=%s",
				saved_command_line, serial);
	if (!new_cmdline) {
		pr_warn("failed to allocate cmdline for androidboot.serialno\n");
		return;
	}

	saved_command_line = new_cmdline;
	saved_command_line_len = strlen(new_cmdline);
	proc_cmdline_update_size();

	pr_notice("injected androidboot.serialno (src=%s, len=%zu)\n",
		  src, strlen(serial));
}
