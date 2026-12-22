// SPDX-License-Identifier: GPL-2.0-only
/*
 * PRO5 channel-1 enumeration candidate. See host-design.md for provenance.
 * PHY CAL and controller sequencing derived from Samsung vendor driver:
 * Copyright (C) 2013-2014 Samsung Electronics Co., Ltd.
 * Original PHY author: Kyoungil Kim <ki0351.kim@samsung.com>
 */
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/io.h>
#include <linux/irq.h>
#include <linux/irqdesc.h>
#include <linux/irqchip/chained_irq.h>
#include <linux/iopoll.h>
#include <linux/mfd/syscon.h>
#include <linux/regmap.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/pci.h>
#include <linux/pinctrl/consumer.h>
#include <linux/platform_device.h>
#include <linux/pm.h>
#include <linux/spinlock.h>
#include <linux/suspend.h>
#include "pcie-designware.h"

/* ELBI registers */
#define PCIE_IRQ_PULSE			0x000
#define PCIE_IRQ_RADM_PM_TO_ACK		BIT(18)
#define PCIE_IRQ_LEVEL			0x004
#define PCIE_IRQ_SPECIAL		0x008
#define PCIE_IRQ_EN_PULSE		0x00c
#define PCIE_IRQ_EN_LEVEL		0x010
#define IRQ_MSI_ENABLE			BIT(1)
#define PCIE_IRQ_EN_SPECIAL		0x014
#define PCIE_SW_WAKE			0x018
#define PCIE_BUS_EN			BIT(1)
#define PCIE_APP_LTSSM_ENABLE		0x02c
#define PCIE_L1_BUG_FIX_ENABLE		0x038
#define PCIE_APP_REQ_EXIT_L1		0x040
#define PCIE_ELBI_RDLH_LINKUP		0x074
#define PCIE_LTSSM_STATE_MASK		0x1f
#define PCIE_LTSSM_L0			0x0d
#define PCIE_LTSSM_L1_IDLE		0x14
#define PCIE_LTSSM_L2_IDLE		0x15
#define PCIE_PM_DSTATE			0x088
#define PCIE_PM_DSTATE_MASK		0x7
#define PCIE_D0_UNINIT			0x4
#define PCIE_CORE_RESETN_DISABLE	0x0f0
#define PCIE_APP_REQ_EXIT_L1_MODE	0x0f4
#define PCIE_PCS_GLOBAL_RESET		0x130
#define PCIE_PMA_INIT_RESET		0x134

/* DesignWare Port Logic L1 substate registers (stock Exynos 7420 ch1) */
#define PCIE_AUX_CLK_FREQ_OFF		0xB40
#define PCIE_AUX_CLK_FREQ_24MHZ		0x18
#define PCIE_L1_SUBSTATES_OFF		0xB44
#define PCIE_L1_SUBSTATES_7420_CH1	0xD2

/* L1 PM Substates timing & LTR parameters (PCIe r5.0 + stock BCM43455) */
#define PRO5_L1SS_TCOMMON_32US		(0x20U << 8)
#define PRO5_L1SS_TCOMMON_10US		(0x0AU << 8)
#define PRO5_L1SS_TPOWERON_130US	0x69U
#define PRO5_L1SS_LTR_TH_172US		((2U << 29) | (0xA8U << 16))
#define PRO5_L1SS_ENABLE_ALL		(PCI_L1SS_CTL1_PCIPM_L1_2 | \
					 PCI_L1SS_CTL1_PCIPM_L1_1 | \
					 PCI_L1SS_CTL1_ASPM_L1_2 | \
					 PCI_L1SS_CTL1_ASPM_L1_1)
#define PRO5_EP_LTR_MAX_LAT		0x10031003U

/* PMU channel-1 PHY isolation */
#define PCIE_PMU_WIFI1_PHY_CONTROL	0x71c

#define PCIE_PME_TIMEOUT_US		10000
#define PCIE_PERST_RETRY_DELAY_MS	15
#define PCIE_LINK_RESET_PULSE_US	20
#define PCIE_RETRAIN_WAIT_US		20000

static bool link_reset_pulse = true;
module_param(link_reset_pulse, bool, 0644);
MODULE_PARM_DESC(link_reset_pulse,
		 "pulse the WAKE pin before each link training after sleep");

static unsigned int retrain_tries = 10;
module_param(retrain_tries, uint, 0644);
MODULE_PARM_DESC(retrain_tries, "link training attempts after sleep");

static bool l1ss_enable = true;
module_param(l1ss_enable, bool, 0644);
MODULE_PARM_DESC(l1ss_enable, "enable ASPM L1, L1.2 (L1SS), LTR and CLKPM");

struct pro5_pcie {
	struct dw_pcie pci;
	void __iomem *elbi, *phy, *pcs;
	struct regmap *sysreg, *pmu, *cmu;
	u32 sysreg_offset;
	struct clk_bulk_data clks[12];
	struct gpio_desc *perst, *reg_on;
	struct pinctrl *pinctrl;
	struct pinctrl_state *pins_default, *pins_reset;
	struct pci_dev *rc_dev, *ep_dev;
	struct mutex l1ss_lock;
	raw_spinlock_t l1_lock;
	unsigned int l1_depth;
	bool powered;
	bool asleep;
	bool msi_installed;
	bool l1ss_active;
};

static const char * const pro5_clock_names[] = {
	"aclk_xiu_wifi1x", "aclk_ahb2axi_pcie_wifi1",
	"aclk_pcie_wifi1_mstr_aclk", "aclk_pcie_wifi1_slv_aclk",
	"aclk_pcie_wifi1_dbi_aclk", "aclk_combo_phy_pcs_pclk_wifi1",
	"pclk_async_combo_phy_wifi1", "sclk_pcie_link_wifi1_gated",
	"sclk_combo_phy_wifi1_26m_gated", "sclk_phy_fsys1_gated",
	"phyclk_pcie_wifi1_tx0_gated", "phyclk_pcie_wifi1_rx0_gated",
};

/* Select only PCIe-specific mux fields, after manual probe logging begins. */
static int pro5_select_clock_parents(struct device *dev)
{
	static const char * const mux_names[] = {
		"combo-ref-mux", "phy-tx-mux", "phy-rx-mux", "phy-user-mux",
	};
	static const char * const parent_names[] = {
		"combo-ref-parent", "phy-tx-parent", "phy-rx-parent", "phy-user-parent",
	};
	struct clk *mux[4], *parent[4];
	unsigned int i;
	int ret;

	for (i = 0; i < ARRAY_SIZE(mux); i++) {
		mux[i] = devm_clk_get(dev, mux_names[i]);
		if (IS_ERR(mux[i]))
			return dev_err_probe(dev, PTR_ERR(mux[i]), "missing PCIe mux %s\n",
					     mux_names[i]);
		parent[i] = devm_clk_get(dev, parent_names[i]);
		if (IS_ERR(parent[i]))
			return dev_err_probe(dev, PTR_ERR(parent[i]), "missing parent %s\n",
					     parent_names[i]);
	}
	dev_info(dev, "stage 1: select four PCIe-only clock mux parents\n");
	for (i = 0; i < ARRAY_SIZE(mux); i++) {
		ret = clk_set_parent(mux[i], parent[i]);
		if (ret)
			return dev_err_probe(dev, ret, "cannot select parent for %s\n",
					     mux_names[i]);
	}
	return 0;
}

static struct pro5_pcie *to_pro5(struct dw_pcie *pci)
{
	return container_of(pci, struct pro5_pcie, pci);
}

/* Exact 24MHz Gen1 vendor CAL values, pci-exynos7420_cal.c:16-62. */
static int pro5_phy_init(struct pro5_pcie *p)
{
	static const u32 cmn[] = {
		0x01, 0x0f, 0xa6, 0x71, 0x90, 0x62, 0x20, 0x00, 0x00,
		0xa7, 0x0a, 0x37, 0x20, 0x08, 0xef, 0xfc, 0x96, 0x14,
		0x00, 0x10, 0x68, 0x01, 0x00, 0x00, 0x04, 0x20,
	};
	static const u32 trsv[] = {
		0x31, 0xf4, 0xf4, 0x80, 0x25, 0x40, 0xc0, 0x03, 0x35,
		0x55, 0x4c, 0xc3, 0x10, 0x54, 0x70, 0xc5, 0x00, 0x2f,
		0x44, 0xa4, 0x00, 0x3b, 0x34, 0xa7, 0x64, 0x00, 0x1f,
		0x83, 0x1b, 0x01, 0xe0, 0x00, 0x00, 0x02, 0x00, 0x00,
		0x00, 0x00, 0x00, 0x1d, 0x00,
	};
	unsigned int i;
	int ret;

	ret = regmap_update_bits(p->sysreg, p->sysreg_offset, GENMASK(5, 4), 0);
	if (ret)
		return ret;
	ret = regmap_update_bits(p->sysreg, p->sysreg_offset, GENMASK(3, 2), BIT(2));
	if (ret)
		return ret;
	writel(1, p->elbi + 0x130);
	udelay(10);
	writel(0, p->elbi + 0x130);
	udelay(10);
	writel(1, p->elbi + 0x134);
	udelay(10);
	writel(0, p->elbi + 0x134);
	udelay(10);
	for (i = 0; i < ARRAY_SIZE(cmn); i++)
		writel(cmn[i], p->phy + i * 4);
	for (i = 0; i < ARRAY_SIZE(trsv); i++)
		writel(trsv[i], p->phy + (0x30 + i) * 4);
	writel(2, p->pcs);
	ret = regmap_update_bits(p->sysreg, p->sysreg_offset, BIT(7), 0);
	if (ret)
		return ret;
	ret = regmap_update_bits(p->sysreg, p->sysreg_offset, BIT(7), BIT(7));
	if (ret)
		return ret;
	udelay(20);
	return regmap_update_bits(p->sysreg, p->sysreg_offset, BIT(7), 0);
}

/* 7420 uses exit-L1 guards, not the 5433 DBI sideband bit. */
static void pro5_l1_exit_get(struct pro5_pcie *p)
{
	unsigned long flags;

	raw_spin_lock_irqsave(&p->l1_lock, flags);
	if (!p->l1_depth++) {
		writel(1, p->elbi + PCIE_APP_REQ_EXIT_L1);
		writel(0, p->elbi + PCIE_APP_REQ_EXIT_L1_MODE);
	}
	raw_spin_unlock_irqrestore(&p->l1_lock, flags);
}

static void pro5_l1_exit_put(struct pro5_pcie *p)
{
	unsigned long flags;

	raw_spin_lock_irqsave(&p->l1_lock, flags);
	if (!--p->l1_depth) {
		writel(1, p->elbi + PCIE_APP_REQ_EXIT_L1_MODE);
		writel(0, p->elbi + PCIE_APP_REQ_EXIT_L1);
	}
	raw_spin_unlock_irqrestore(&p->l1_lock, flags);
}

static void pro5_irq_mask_all(struct pro5_pcie *p)
{
	writel(0, p->elbi + PCIE_IRQ_EN_PULSE);
	writel(0, p->elbi + PCIE_IRQ_EN_LEVEL);
	writel(0, p->elbi + PCIE_IRQ_EN_SPECIAL);
}

static u32 pro5_read_dbi(struct dw_pcie *pci, void __iomem *base,
			 u32 reg, size_t size)
{
	struct pro5_pcie *p = to_pro5(pci);
	u32 val = ~0U;

	if (!p->powered)
		return ~0U;

	pro5_l1_exit_get(p);
	dw_pcie_read(base + reg, size, &val);
	pro5_l1_exit_put(p);
	return val;
}

static void pro5_write_dbi(struct dw_pcie *pci, void __iomem *base,
			  u32 reg, size_t size, u32 val)
{
	struct pro5_pcie *p = to_pro5(pci);

	if (!p->powered)
		return;

	pro5_l1_exit_get(p);
	dw_pcie_write(base + reg, size, val);
	pro5_l1_exit_put(p);
}

static int pro5_link_up(struct dw_pcie *pci)
{
	struct pro5_pcie *p = to_pro5(pci);
	u32 state;

	if (!p->powered)
		return 0;

	state = readl(p->elbi + PCIE_ELBI_RDLH_LINKUP) & PCIE_LTSSM_STATE_MASK;

	return state >= PCIE_LTSSM_L0 && state <= PCIE_LTSSM_L2_IDLE;
}

static int pro5_validate_inbound(struct dw_pcie *pci)
{
	u32 saved, ctrl1, ctrl2, base_lo, base_hi, limit, target_lo, target_hi;
	u64 msi = pci->pp.msi_data;

	/* Viewport registers are relative to 0x904; every access is guarded. */
	saved = dw_pcie_readl_dbi(pci, PCIE_ATU_VIEWPORT);
	dw_pcie_writel_dbi(pci, PCIE_ATU_VIEWPORT, PCIE_ATU_REGION_DIR_IB);
	ctrl1 = dw_pcie_readl_dbi(pci, PCIE_ATU_VIEWPORT_BASE + PCIE_ATU_REGION_CTRL1);
	ctrl2 = dw_pcie_readl_dbi(pci, PCIE_ATU_VIEWPORT_BASE + PCIE_ATU_REGION_CTRL2);
	base_lo = dw_pcie_readl_dbi(pci, PCIE_ATU_VIEWPORT_BASE + PCIE_ATU_LOWER_BASE);
	base_hi = dw_pcie_readl_dbi(pci, PCIE_ATU_VIEWPORT_BASE + PCIE_ATU_UPPER_BASE);
	limit = dw_pcie_readl_dbi(pci, PCIE_ATU_VIEWPORT_BASE + PCIE_ATU_LIMIT);
	target_lo = dw_pcie_readl_dbi(pci, PCIE_ATU_VIEWPORT_BASE + PCIE_ATU_LOWER_TARGET);
	target_hi = dw_pcie_readl_dbi(pci, PCIE_ATU_VIEWPORT_BASE + PCIE_ATU_UPPER_TARGET);
	dw_pcie_writel_dbi(pci, PCIE_ATU_VIEWPORT, saved);
	dev_info(pci->dev, "pre-scan inbound0 ctrl=%08x/%08x base=%08x:%08x limit=%08x target=%08x:%08x MSI=%llx\n",
		 ctrl1, ctrl2, base_hi, base_lo, limit, target_hi, target_lo,
		 (unsigned long long)msi);
	if (ctrl1 != PCIE_ATU_TYPE_MEM || !(ctrl2 & PCIE_ATU_ENABLE) ||
	    (ctrl2 & PCIE_ATU_BAR_MODE_ENABLE) || base_lo != 0x40000000 ||
	    base_hi || limit != 0xffffffff || target_lo != 0x40000000 ||
	    target_hi || msi < 0x40000000ULL || msi > 0xffffffffULL)
		return dev_err_probe(pci->dev, -EINVAL,
			"inbound0/MSI target does not match verified 3GB identity DRAM aperture\n");
	return 0;
}

static void pro5_msi_irq_handler(struct irq_desc *desc);

static int pro5_start_link(struct dw_pcie *pci)
{
	struct pro5_pcie *p = to_pro5(pci);
	u32 state;
	u16 link_ctl;
	u8 cap;
	int ret;

	dev_info(pci->dev, "stage 7: root complex ready, disable ASPM and train Gen1\n");
	ret = pro5_validate_inbound(pci);
	if (ret)
		return ret;
	/* Standard PCIe capability: enumerate with ASPM disabled. */
	cap = dw_pcie_find_capability(pci, PCI_CAP_ID_EXP);
	if (!cap)
		return -ENODEV;
	link_ctl = dw_pcie_readw_dbi(pci, cap + PCI_EXP_LNKCTL);
	dw_pcie_writew_dbi(pci, cap + PCI_EXP_LNKCTL,
			    link_ctl & ~PCI_EXP_LNKCTL_ASPMC);
	writel(1, p->elbi + 0x2c);
	ret = readl_poll_timeout(p->elbi + 0x74, state,
		(state & 0x1f) >= 0x0d && (state & 0x1f) <= 0x15, 10, 10000);
	if (ret)
		dev_err(pci->dev, "PCIe link failed, LTSSM=0x%x\n", state & 0x1f);
	if (!ret) {
		if (!pci->pp.has_msi_ctrl || !pci->pp.irq_domain)
			return -ENODEV;
		/* DW MSI domain and target exist here; pci_host_probe has not run. */
		irq_set_chained_handler_and_data(pci->pp.msi_irq[0],
						pro5_msi_irq_handler, p);
		p->msi_installed = true;
		writel(readl(p->elbi + 0x004), p->elbi + 0x004);
		writel(readl(p->elbi + 0x000), p->elbi + 0x000);
		writel(BIT(1), p->elbi + 0x010);
		dev_info(pci->dev, "stage 8: pre-scan MSI IRQ=%d target=0x%llx LTSSM=0x%x\n",
			 pci->pp.msi_irq[0], (unsigned long long)pci->pp.msi_data,
			 state & 0x1f);
	}
	return ret;
}

static void pro5_stop_link(struct dw_pcie *pci)
{
	struct pro5_pcie *p = to_pro5(pci);

	writel(0, p->elbi + 0x010);
	if (p->msi_installed) {
		synchronize_irq(pci->pp.msi_irq[0]);
		/* DW frees the MSI domain and clears the handler next. */
		p->msi_installed = false;
	}
	writel(0, p->elbi + 0x2c);
}

static const struct dw_pcie_ops pro5_ops = {
	.read_dbi = pro5_read_dbi,
	.write_dbi = pro5_write_dbi,
	.link_up = pro5_link_up,
	.start_link = pro5_start_link,
	.stop_link = pro5_stop_link,
};

/* Same dispatch as DW's unexported dw_handle_msi_irq(), then ELBI W1C.
 * One32-vector bank suffices for the Broadcom single-MSI endpoint.
 */
static void pro5_msi_irq_handler(struct irq_desc *desc)
{
	struct pro5_pcie *p = irq_desc_get_handler_data(desc);
	struct dw_pcie_rp *pp = &p->pci.pp;
	struct irq_chip *chip = irq_desc_get_chip(desc);
	unsigned long status;
	unsigned int bit;
	u32 level, pulse;

	chained_irq_enter(chip, desc);
	status = dw_pcie_readl_dbi(&p->pci, PCIE_MSI_INTR0_STATUS);
	for_each_set_bit(bit, &status, MAX_MSI_IRQS_PER_CTRL)
		generic_handle_domain_irq(pp->irq_domain, bit);
	/* Vendor pci-exynos.c:646-663 acknowledges ELBI after MSI status. */
	level = readl(p->elbi + 0x004);
	writel(level, p->elbi + 0x004);
	pulse = readl(p->elbi + 0x000);
	writel(pulse, p->elbi + 0x000);
	chained_irq_exit(chip, desc);
}

/* Root config access must retain the 7420 exit-L1 DBI guard. */
static int pro5_rd_own_conf(struct pci_bus *bus, unsigned int devfn,
			 int where, int size, u32 *val)
{
	struct dw_pcie *pci = to_dw_pcie_from_pp(bus->sysdata);
	struct pro5_pcie *p = to_pro5(pci);

	if (PCI_SLOT(devfn) || !p->powered) {
		*val = ~0U;
		return PCIBIOS_DEVICE_NOT_FOUND;
	}
	*val = dw_pcie_read_dbi(pci, where, size);
	return PCIBIOS_SUCCESSFUL;
}

static int pro5_wr_own_conf(struct pci_bus *bus, unsigned int devfn,
			 int where, int size, u32 val)
{
	struct dw_pcie *pci = to_dw_pcie_from_pp(bus->sysdata);
	struct pro5_pcie *p = to_pro5(pci);

	if (PCI_SLOT(devfn) || !p->powered)
		return PCIBIOS_DEVICE_NOT_FOUND;
	dw_pcie_write_dbi(pci, where, size, val);
	return PCIBIOS_SUCCESSFUL;
}

static struct pci_ops pro5_root_pci_ops = {
	.read = pro5_rd_own_conf,
	.write = pro5_wr_own_conf,
};

static int pro5_host_init(struct dw_pcie_rp *pp)
{
	struct dw_pcie *pci = to_dw_pcie_from_pp(pp);
	struct pro5_pcie *p = to_pro5(pci);
	u32 state;

	pp->bridge->ops = &pro5_root_pci_ops;
	/* Guarantee generic DW calls start_link and our pre-scan MSI hook. */
	writel(0, p->elbi + 0x2c);
	return readl_poll_timeout(p->elbi + 0x74, state,
		(state & 0x1f) < 0x0d || (state & 0x1f) > 0x15, 10, 10000);
}

static const struct dw_pcie_host_ops pro5_host_ops = {
	.host_init = pro5_host_init,
};

static void pro5_power_off(void *data)
{
	struct pro5_pcie *p = data;

	pro5_irq_mask_all(p);
	pro5_stop_link(&p->pci);
	p->powered = false;
	gpiod_set_value_cansleep(p->perst, 1);
	gpiod_set_value_cansleep(p->reg_on, 0);
	clk_bulk_disable_unprepare(2, p->clks + 10);
	regmap_update_bits(p->pmu, PCIE_PMU_WIFI1_PHY_CONTROL, BIT(0), 0);
	clk_bulk_disable_unprepare(10, p->clks);
}

static void pro5_pcie_program_pl_l1ss(struct pro5_pcie *p)
{
	dw_pcie_writel_dbi(&p->pci, PCIE_AUX_CLK_FREQ_OFF,
			   PCIE_AUX_CLK_FREQ_24MHZ);
	dw_pcie_writel_dbi(&p->pci, PCIE_L1_SUBSTATES_OFF,
			   PCIE_L1_SUBSTATES_7420_CH1);
}

static void pro5_pci_clear_and_set_dword(struct pci_dev *dev, int pos,
					 u32 clear, u32 set)
{
	u32 val;

	if (pci_read_config_dword(dev, pos, &val))
		return;
	val &= ~clear;
	val |= set;
	pci_write_config_dword(dev, pos, val);
}

static int pro5_pcie_config_l1ss(struct pro5_pcie *p, bool enable)
{
	struct pci_dev *rc, *ep;
	int rc_l1ss, ep_l1ss, ep_ltr;
	u32 clr_mask;

	mutex_lock(&p->l1ss_lock);
	rc = p->rc_dev;
	ep = p->ep_dev;
	if (!p->powered || !rc || !ep) {
		mutex_unlock(&p->l1ss_lock);
		return -ENODEV;
	}

	rc_l1ss = pci_find_ext_capability(rc, PCI_EXT_CAP_ID_L1SS);
	ep_l1ss = pci_find_ext_capability(ep, PCI_EXT_CAP_ID_L1SS);
	ep_ltr = pci_find_ext_capability(ep, PCI_EXT_CAP_ID_LTR);
	if (!rc_l1ss || !ep_l1ss) {
		mutex_unlock(&p->l1ss_lock);
		return -EOPNOTSUPP;
	}

	pro5_l1_exit_get(p);

	/* Always disable ASPM L1/CLKPM and L1SS first (EP -> RC). */
	pcie_capability_clear_word(ep, PCI_EXP_LNKCTL,
				   PCI_EXP_LNKCTL_ASPMC |
				   PCI_EXP_LNKCTL_CLKREQ_EN);
	pcie_capability_clear_word(rc, PCI_EXP_LNKCTL, PCI_EXP_LNKCTL_ASPMC);
	pro5_pci_clear_and_set_dword(ep, ep_l1ss + PCI_L1SS_CTL1,
				     PRO5_L1SS_ENABLE_ALL, 0);
	pro5_pci_clear_and_set_dword(rc, rc_l1ss + PCI_L1SS_CTL1,
				     PRO5_L1SS_ENABLE_ALL, 0);

	if (!enable) {
		pro5_l1_exit_put(p);
		p->l1ss_active = false;
		mutex_unlock(&p->l1ss_lock);
		dev_info(p->pci.dev, "disabled ASPM L1/L1SS/CLKPM\n");
		return 0;
	}

	pro5_pcie_program_pl_l1ss(p);

	if (ep_ltr)
		pci_write_config_dword(ep, ep_ltr + PCI_LTR_MAX_SNOOP_LAT,
				       PRO5_EP_LTR_MAX_LAT);

	/* Enable LTR upstream-then-downstream before enabling L1.2. */
	pcie_capability_set_word(rc, PCI_EXP_DEVCTL2, PCI_EXP_DEVCTL2_LTR_EN);
	pcie_capability_set_word(ep, PCI_EXP_DEVCTL2, PCI_EXP_DEVCTL2_LTR_EN);

	pci_write_config_dword(rc, rc_l1ss + PCI_L1SS_CTL2,
			       PRO5_L1SS_TPOWERON_130US);
	pci_write_config_dword(ep, ep_l1ss + PCI_L1SS_CTL2,
			       PRO5_L1SS_TPOWERON_130US);

	clr_mask = PCI_L1SS_CTL1_CM_RESTORE_TIME |
		   PCI_L1SS_CTL1_LTR_L12_TH_VALUE |
		   PCI_L1SS_CTL1_LTR_L12_TH_SCALE |
		   PRO5_L1SS_ENABLE_ALL;

	/* Enable L1SS upstream (RC) then downstream (EP). */
	pro5_pci_clear_and_set_dword(rc, rc_l1ss + PCI_L1SS_CTL1, clr_mask,
				     PRO5_L1SS_TCOMMON_32US |
				     PRO5_L1SS_LTR_TH_172US |
				     PRO5_L1SS_ENABLE_ALL);
	pro5_pci_clear_and_set_dword(ep, ep_l1ss + PCI_L1SS_CTL1, clr_mask,
				     PRO5_L1SS_TCOMMON_10US |
				     PRO5_L1SS_LTR_TH_172US |
				     PRO5_L1SS_ENABLE_ALL);

	/* Enable ASPM L1 + CCC on RC, then CLKPM + CCC + ASPM L1 on EP. */
	pcie_capability_clear_and_set_word(rc, PCI_EXP_LNKCTL,
					   PCI_EXP_LNKCTL_ASPMC,
					   PCI_EXP_LNKCTL_CCC |
					   PCI_EXP_LNKCTL_ASPM_L1);
	pcie_capability_clear_and_set_word(ep, PCI_EXP_LNKCTL,
					   PCI_EXP_LNKCTL_ASPMC,
					   PCI_EXP_LNKCTL_CLKREQ_EN |
					   PCI_EXP_LNKCTL_CCC |
					   PCI_EXP_LNKCTL_ASPM_L1);

	pro5_l1_exit_put(p);
	p->l1ss_active = true;
	mutex_unlock(&p->l1ss_lock);
	dev_info(p->pci.dev, "enabled ASPM L1 + L1.2 (L1SS) + LTR + CLKPM\n");
	return 0;
}

static ssize_t l1ss_enable_show(struct device *dev,
				struct device_attribute *attr, char *buf)
{
	struct pro5_pcie *p = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%d\n", p->l1ss_active ? 1 : 0);
}

static ssize_t l1ss_enable_store(struct device *dev,
				 struct device_attribute *attr,
				 const char *buf, size_t count)
{
	struct pro5_pcie *p = dev_get_drvdata(dev);
	bool val;
	int ret;

	ret = kstrtobool(buf, &val);
	if (ret)
		return ret;

	l1ss_enable = val;
	ret = pro5_pcie_config_l1ss(p, val);
	if (ret)
		return ret;

	return count;
}
static DEVICE_ATTR_RW(l1ss_enable);

static ssize_t link_debug_show(struct device *dev,
			       struct device_attribute *attr, char *buf)
{
	struct pro5_pcie *p = dev_get_drvdata(dev);
	u32 ltssm, dstate, aux_clk = 0, pl_l1ss = 0;
	u16 rc_lnkctl = 0, rc_devctl2 = 0, ep_lnkctl = 0, ep_devctl2 = 0;
	u32 rc_ctl1 = 0, rc_ctl2 = 0, ep_ctl1 = 0, ep_ctl2 = 0, ep_ltr_val = 0;
	int rc_l1ss, ep_l1ss, ep_ltr;

	mutex_lock(&p->l1ss_lock);
	if (!p->powered) {
		mutex_unlock(&p->l1ss_lock);
		return sysfs_emit(buf, "powered=0\n");
	}

	/* Sample ELBI LTSSM/PM_DSTATE before any DBI/config read wakes L1.2. */
	ltssm = readl(p->elbi + PCIE_ELBI_RDLH_LINKUP) & PCIE_LTSSM_STATE_MASK;
	dstate = readl(p->elbi + PCIE_PM_DSTATE) & PCIE_PM_DSTATE_MASK;

	pro5_l1_exit_get(p);
	aux_clk = dw_pcie_readl_dbi(&p->pci, PCIE_AUX_CLK_FREQ_OFF);
	pl_l1ss = dw_pcie_readl_dbi(&p->pci, PCIE_L1_SUBSTATES_OFF);
	if (p->rc_dev) {
		pcie_capability_read_word(p->rc_dev, PCI_EXP_LNKCTL, &rc_lnkctl);
		pcie_capability_read_word(p->rc_dev, PCI_EXP_DEVCTL2, &rc_devctl2);
		rc_l1ss = pci_find_ext_capability(p->rc_dev, PCI_EXT_CAP_ID_L1SS);
		if (rc_l1ss) {
			pci_read_config_dword(p->rc_dev, rc_l1ss + PCI_L1SS_CTL1,
					      &rc_ctl1);
			pci_read_config_dword(p->rc_dev, rc_l1ss + PCI_L1SS_CTL2,
					      &rc_ctl2);
		}
	}
	if (p->ep_dev) {
		pcie_capability_read_word(p->ep_dev, PCI_EXP_LNKCTL, &ep_lnkctl);
		pcie_capability_read_word(p->ep_dev, PCI_EXP_DEVCTL2, &ep_devctl2);
		ep_ltr = pci_find_ext_capability(p->ep_dev, PCI_EXT_CAP_ID_LTR);
		if (ep_ltr)
			pci_read_config_dword(p->ep_dev,
					      ep_ltr + PCI_LTR_MAX_SNOOP_LAT,
					      &ep_ltr_val);
		ep_l1ss = pci_find_ext_capability(p->ep_dev, PCI_EXT_CAP_ID_L1SS);
		if (ep_l1ss) {
			pci_read_config_dword(p->ep_dev, ep_l1ss + PCI_L1SS_CTL1,
					      &ep_ctl1);
			pci_read_config_dword(p->ep_dev, ep_l1ss + PCI_L1SS_CTL2,
					      &ep_ctl2);
		}
	}
	pro5_l1_exit_put(p);
	mutex_unlock(&p->l1ss_lock);

	return sysfs_emit(buf,
		"LTSSM=0x%02x DSTATE=D%u l1ss_active=%d\n"
		"RC: 0xB40=0x%02x 0xB44=0x%02x LNKCTL=0x%04x DEVCTL2=0x%04x L1SS_CTL1=0x%08x L1SS_CTL2=0x%08x\n"
		"EP: LNKCTL=0x%04x DEVCTL2=0x%04x LTR=0x%08x L1SS_CTL1=0x%08x L1SS_CTL2=0x%08x\n",
		ltssm, dstate, p->l1ss_active ? 1 : 0,
		aux_clk, pl_l1ss, rc_lnkctl, rc_devctl2, rc_ctl1, rc_ctl2,
		ep_lnkctl, ep_devctl2, ep_ltr_val, ep_ctl1, ep_ctl2);
}
static DEVICE_ATTR_RO(link_debug);

static struct attribute *pro5_pcie_attrs[] = {
	&dev_attr_l1ss_enable.attr,
	&dev_attr_link_debug.attr,
	NULL,
};
ATTRIBUTE_GROUPS(pro5_pcie);

static int pro5_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct pro5_pcie *p;
	void __iomem **bases[3];
	static const char * const names[] = {
		"elbi", "phy", "pcs",
	};
	unsigned int i;
	u32 root_id, viewport;
	int ret;

	dev_info(dev, "stage 0: manual enumeration probe begins\n");
	p = devm_kzalloc(dev, sizeof(*p), GFP_KERNEL);
	if (!p)
		return -ENOMEM;
	p->pci.dev = dev;
	p->pci.ops = &pro5_ops;
	p->pci.pp.ops = &pro5_host_ops;
	mutex_init(&p->l1ss_lock);
	raw_spin_lock_init(&p->l1_lock);
	platform_set_drvdata(pdev, p);
	if (!IS_ENABLED(CONFIG_PCI_MSI))
		return dev_err_probe(dev, -EOPNOTSUPP, "MSI kernel support required\n");
	p->pci.pp.msi_irq[0] = platform_get_irq_byname(pdev, "elbi");
	if (p->pci.pp.msi_irq[0] < 0)
		return dev_err_probe(dev, p->pci.pp.msi_irq[0], "ELBI IRQ missing\n");
	p->pci.pp.num_vectors = MAX_MSI_IRQS_PER_CTRL;
	bases[0] = &p->elbi;
	bases[1] = &p->phy;
	bases[2] = &p->pcs;
	for (i = 0; i < ARRAY_SIZE(names); i++) {
		*bases[i] = devm_platform_ioremap_resource_byname(pdev, names[i]);
		if (IS_ERR(*bases[i]))
			return PTR_ERR(*bases[i]);
	}
	p->sysreg = syscon_regmap_lookup_by_phandle(dev->of_node, "samsung,pcie-sysreg");
	if (IS_ERR(p->sysreg))
		return dev_err_probe(dev, PTR_ERR(p->sysreg), "SYSREG syscon missing\n");
	if (of_property_read_u32_index(dev->of_node, "samsung,pcie-sysreg", 1, &p->sysreg_offset))
		p->sysreg_offset = 0;
	p->pmu = syscon_regmap_lookup_by_phandle(dev->of_node, "samsung,pmu-syscon");
	if (IS_ERR(p->pmu))
		return dev_err_probe(dev, PTR_ERR(p->pmu), "PMU syscon missing\n");
	p->cmu = syscon_regmap_lookup_by_phandle(dev->of_node, "samsung,pcie-cmu-control");
	if (IS_ERR(p->cmu))
		return dev_err_probe(dev, PTR_ERR(p->cmu), "CMU control syscon missing\n");
	p->pci.dbi_base = devm_platform_ioremap_resource_byname(pdev, "dbi");
	if (IS_ERR(p->pci.dbi_base))
		return PTR_ERR(p->pci.dbi_base);
	for (i = 0; i < ARRAY_SIZE(p->clks); i++)
		p->clks[i].id = pro5_clock_names[i];
	ret = devm_clk_bulk_get(dev, ARRAY_SIZE(p->clks), p->clks);
	if (ret)
		return dev_err_probe(dev, ret, "missing channel-1 clocks\n");
	p->perst = devm_gpiod_get(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(p->perst))
		return dev_err_probe(dev, PTR_ERR(p->perst), "PERST missing\n");
	p->reg_on = devm_gpiod_get(dev, "reg-on", GPIOD_OUT_LOW);
	if (IS_ERR(p->reg_on))
		return dev_err_probe(dev, PTR_ERR(p->reg_on), "REG_ON missing\n");

	/* Optional WAKE# pull states for the post-sleep link reset pulse. */
	p->pinctrl = devm_pinctrl_get(dev);
	if (!IS_ERR(p->pinctrl)) {
		p->pins_default = pinctrl_lookup_state(p->pinctrl,
						       PINCTRL_STATE_DEFAULT);
		p->pins_reset = pinctrl_lookup_state(p->pinctrl, "pcie_reset");
		if (IS_ERR(p->pins_default) || IS_ERR(p->pins_reset)) {
			dev_info(dev, "no pcie_reset pin state, not pulsing WAKE\n");
			p->pins_default = NULL;
			p->pins_reset = NULL;
		}
	} else {
		p->pinctrl = NULL;
	}
	ret = pro5_select_clock_parents(dev);
	if (ret)
		return ret;
	/* CAL is explicitly validated only for the vendor 24MHz Gen1 input. */
	if (clk_get_rate(p->clks[8].clk) != 24000000)
		return dev_err_probe(dev, -EINVAL, "PHY CAL requires a verified 24MHz input\n");
	dev_info(dev, "stage 1: parents selected and resources ready; PHY reference=%lu Hz\n",
		 clk_get_rate(p->clks[8].clk));
	dev_info(dev, "stage 2: enable controller/reference clocks and PMU isolation release\n");
	ret = clk_bulk_prepare_enable(10, p->clks);
	if (ret)
		return ret;
	ret = regmap_update_bits(p->pmu, 0x71c, BIT(0), BIT(0));
	if (ret) {
		clk_bulk_disable_unprepare(10, p->clks);
		return ret;
	}
	dev_info(dev, "stage 3: PHY power-down clear; REG_ON high and PERST release\n");
	/* pci-exynos.c:1113, PHY all-power-down clear. */
	writel(readl(p->phy + 0x15 * 4) & ~(0xf << 3), p->phy + 0x15 * 4);
	writel(0, p->phy + 0x4e * 4);
	writel(0, p->phy + 0x4f * 4);
	gpiod_set_value_cansleep(p->reg_on, 1);
	gpiod_set_value_cansleep(p->perst, 0);
	msleep(80);
	writel(1, p->elbi + 0xf4);
	writel(1, p->elbi + 0xf0);
	dev_info(dev, "stage 4: initialize CMU control and vendor 24MHz Gen1 PHY CAL\n");
	ret = regmap_update_bits(p->cmu, 0, BIT(0), BIT(0));
	if (!ret)
		ret = pro5_phy_init(p);
	if (!ret) {
		dev_info(dev, "stage 5: PHY CAL complete; enable PHY TX/RX clocks\n");
		ret = clk_bulk_prepare_enable(2, p->clks + 10);
	}
	if (ret) {
		gpiod_set_value_cansleep(p->perst, 1);
		gpiod_set_value_cansleep(p->reg_on, 0);
		regmap_update_bits(p->pmu, 0x71c, BIT(0), 0);
		clk_bulk_disable_unprepare(10, p->clks);
		return ret;
	}
	ret = devm_add_action_or_reset(dev, pro5_power_off, p);
	if (ret)
		return ret;
	p->powered = true;
	writel(readl(p->elbi + PCIE_SW_WAKE) & ~PCIE_BUS_EN,
	       p->elbi + PCIE_SW_WAKE);
	writel(1, p->elbi + PCIE_L1_BUG_FIX_ENABLE);
	/* Keep interrupts masked while reading endpoint configuration space. */
	pro5_irq_mask_all(p);
	dev_info(dev, "stage 6: all endpoint IRQs masked; initialize DesignWare bridge\n");
	/* Vendor7420 uses viewport iATU@0x900, within the4KiB DBI map.
	 * An all-ones read makes generic DW detection select unrolled iATU
	 * at DBI+3MiB. That address is not mapped or justified on this board.
	 */
	root_id = dw_pcie_readl_dbi(&p->pci, PCI_VENDOR_ID);
	viewport = dw_pcie_readl_dbi(&p->pci, PCIE_ATU_VIEWPORT);
	dev_info(dev, "stage 6: DBI vendor/device=0x%08x, iATU viewport=0x%08x\n",
		 root_id, viewport);
	if (root_id == ~0U || viewport == ~0U)
		return dev_err_probe(dev, -ENODEV,
			"invalid DBI/viewport read; refusing unverified unrolled iATU mapping\n");
	ret = dw_pcie_host_init(&p->pci.pp);
	if (ret)
		return ret;

	if (p->pci.pp.bridge && p->pci.pp.bridge->bus) {
		p->rc_dev = pci_get_slot(p->pci.pp.bridge->bus, 0);
		if (p->rc_dev && p->rc_dev->subordinate)
			p->ep_dev = pci_get_slot(p->rc_dev->subordinate, 0);
	}
	if (l1ss_enable && p->rc_dev && p->ep_dev) {
		ret = pro5_pcie_config_l1ss(p, true);
		if (ret)
			dev_warn(dev, "failed to enable ASPM L1/L1SS: %d\n", ret);
	}

	return 0;
}

static int pro5_remove(struct platform_device *pdev)
{
	struct pro5_pcie *p = platform_get_drvdata(pdev);

	pci_dev_put(p->ep_dev);
	pci_dev_put(p->rc_dev);
	p->ep_dev = NULL;
	p->rc_dev = NULL;
	dw_pcie_host_deinit(&p->pci.pp);
	return 0;
}

/*
 * Send PME_Turn_Off and wait for L23_READY following Samsung's stock
 * exynos_pcie_send_pme_turn_off() sequence: temporarily adjust PHY settings
 * while the PME_Turn_Off message goes out, then restore them.
 */
static void pro5_pme_turn_off(struct pro5_pcie *p)
{
	static const u16 phy_reg[] = { 0x5c, 0x4a, 0x3f, 0x15, 0x4e, 0x4f };
	struct device *dev = p->pci.dev;
	void __iomem *elbi = p->elbi;
	u32 saved[ARRAY_SIZE(phy_reg)], val;
	int i, ret;

	writel(0, elbi + 0xa8);
	writel(0, elbi + PCIE_APP_REQ_EXIT_L1_MODE);
	for (i = 0; i < ARRAY_SIZE(phy_reg); i++)
		saved[i] = readl(p->phy + phy_reg[i] * 4);

	writel(0x41, p->phy + phy_reg[3] * 4);
	writel(0xe0, p->phy + phy_reg[4] * 4);
	writel(0x28, p->phy + phy_reg[5] * 4);
	writel(0xcd, p->phy + phy_reg[2] * 4);
	writel(0xdf, p->phy + phy_reg[1] * 4);
	writel(0x54, p->phy + phy_reg[0] * 4);

	writel(1, elbi + PCIE_APP_REQ_EXIT_L1);
	writel(1, elbi + 0xac);
	writel(0x13, elbi + 0xb0);
	writel(0x19, elbi + 0xd0);
	writel(1, elbi + 0xa8);

	ret = readl_poll_timeout_atomic(elbi + PCIE_IRQ_PULSE, val,
					val & PCIE_IRQ_RADM_PM_TO_ACK,
					10, PCIE_PME_TIMEOUT_US);
	if (ret)
		dev_warn(dev, "no PME_TO_Ack from BCM43455\n");
	writel(0, elbi + PCIE_APP_REQ_EXIT_L1);

	ret = readl_poll_timeout_atomic(elbi + PCIE_ELBI_RDLH_LINKUP, val,
					(val & PCIE_LTSSM_STATE_MASK) ==
					PCIE_LTSSM_L2_IDLE,
					10, PCIE_PME_TIMEOUT_US);
	if (ret)
		dev_warn(dev, "link did not reach L23_READY: %#x\n", val);

	for (i = 0; i < ARRAY_SIZE(phy_reg); i++)
		writel(saved[i], p->phy + phy_reg[i] * 4);
}

static void pro5_phy_power_on(struct pro5_pcie *p)
{
	regmap_update_bits(p->pmu, PCIE_PMU_WIFI1_PHY_CONTROL, BIT(0), BIT(0));
	writel(readl(p->phy + 0x15 * 4) & ~(0xf << 3), p->phy + 0x15 * 4);
	writel(0, p->phy + 0x4e * 4);
	writel(0, p->phy + 0x4f * 4);
}

/*
 * Stock Exynos 7420 "link reset by using wake pin": pull WAKE# (gpg2-2) down
 * for 20 us and release it before training the link after deep sleep.
 */
static void pro5_link_reset_pulse(struct pro5_pcie *p)
{
	if (!link_reset_pulse || !p->pinctrl || !p->pins_reset)
		return;

	pinctrl_select_state(p->pinctrl, p->pins_reset);
	udelay(PCIE_LINK_RESET_PULSE_US);
	pinctrl_select_state(p->pinctrl, p->pins_default);
}

static int pro5_pcie_retrain(struct pro5_pcie *p)
{
	struct dw_pcie *pci = &p->pci;
	struct device *dev = pci->dev;
	void __iomem *elbi = p->elbi;
	unsigned int tries = max(retrain_tries, 1U);
	unsigned int i;
	u32 val, dstate;
	u16 link_ctl;
	u8 cap;
	int ret;

	for (i = 0; i < tries; i++) {
		if (i) {
			gpiod_set_value_cansleep(p->perst, 1);
			writel(0, elbi + PCIE_APP_LTSSM_ENABLE);
			msleep(PCIE_PERST_RETRY_DELAY_MS);
		}

		pro5_link_reset_pulse(p);
		gpiod_set_value_cansleep(p->perst, 0);
		usleep_range(18000, 20000);

		writel(1, elbi + PCIE_APP_REQ_EXIT_L1_MODE);
		writel(1, elbi + PCIE_CORE_RESETN_DISABLE);
		ret = regmap_update_bits(p->cmu, 0, BIT(0), BIT(0));
		if (!ret)
			ret = pro5_phy_init(p);
		if (ret) {
			dev_warn(dev, "attempt %u: PHY init failed: %d\n",
				 i + 1, ret);
			continue;
		}

		writel(readl(elbi + PCIE_SW_WAKE) & ~PCIE_BUS_EN,
		       elbi + PCIE_SW_WAKE);
		writel(1, elbi + PCIE_L1_BUG_FIX_ENABLE);
		pro5_irq_mask_all(p);

		/*
		 * Restores root port DBI, bus numbers, MSI target/masks, and
		 * inbound/outbound iATU (3 GiB DRAM identity aperture).
		 */
		ret = dw_pcie_setup_rc(&pci->pp);
		if (ret) {
			dev_warn(dev, "attempt %u: dw_pcie_setup_rc failed: %d\n",
				 i + 1, ret);
			continue;
		}
		pro5_pcie_program_pl_l1ss(p);

		cap = dw_pcie_find_capability(pci, PCI_CAP_ID_EXP);
		if (cap) {
			link_ctl = dw_pcie_readw_dbi(pci, cap + PCI_EXP_LNKCTL);
			dw_pcie_writew_dbi(pci, cap + PCI_EXP_LNKCTL,
					   link_ctl & ~PCI_EXP_LNKCTL_ASPMC);
		}

		writel(1, elbi + PCIE_APP_LTSSM_ENABLE);
		ret = readl_poll_timeout(elbi + PCIE_ELBI_RDLH_LINKUP, val,
					 (val & PCIE_LTSSM_STATE_MASK) >= PCIE_LTSSM_L0 &&
					 (val & PCIE_LTSSM_STATE_MASK) <= PCIE_LTSSM_L2_IDLE,
					 100, PCIE_RETRAIN_WAIT_US);
		/* A link that immediately drops into D0_UNINIT is not up. */
		usleep_range(1000, 1100);
		dstate = readl(elbi + PCIE_PM_DSTATE) & PCIE_PM_DSTATE_MASK;
		if (!ret && dstate != PCIE_D0_UNINIT) {
			writel(readl(elbi + PCIE_IRQ_SPECIAL),
			       elbi + PCIE_IRQ_SPECIAL);
			writel(readl(elbi + PCIE_IRQ_LEVEL),
			       elbi + PCIE_IRQ_LEVEL);
			writel(readl(elbi + PCIE_IRQ_PULSE),
			       elbi + PCIE_IRQ_PULSE);
			writel(IRQ_MSI_ENABLE, elbi + PCIE_IRQ_EN_LEVEL);
			dev_info(dev, "link trained on attempt %u, LTSSM %#x D%u\n",
				 i + 1, val & PCIE_LTSSM_STATE_MASK, dstate);
			return 0;
		}
		dev_warn(dev,
			 "attempt %u: link not up, LINKUP %#x DSTATE %#x IRQ %#x/%#x/%#x\n",
			 i + 1, readl(elbi + PCIE_ELBI_RDLH_LINKUP),
			 readl(elbi + PCIE_PM_DSTATE),
			 readl(elbi + PCIE_IRQ_PULSE),
			 readl(elbi + PCIE_IRQ_LEVEL),
			 readl(elbi + PCIE_IRQ_SPECIAL));
	}

	return -ETIMEDOUT;
}

/*
 * System sleep follows stock Exynos 7420: send PME_Turn_Off, hold PERST#
 * asserted through sleep, and leave REG_ON (gpf5-6, CON_PDN=PREV) and clocks
 * untouched so BCM43455C0 retains its firmware and Wi-Fi association for
 * WoWLAN (gpa2-3). True SYS_SLEEP cuts FSYS1 itself; s2idle keeps L0 intact.
 */
static int pro5_pcie_suspend_noirq(struct device *dev)
{
	struct pro5_pcie *p = dev_get_drvdata(dev);

	if (pm_suspend_target_state != PM_SUSPEND_MEM)
		return 0;

	if (pro5_link_up(&p->pci))
		pro5_pme_turn_off(p);

	gpiod_set_value_cansleep(p->perst, 1);
	writel(0, p->elbi + PCIE_APP_LTSSM_ENABLE);
	pro5_irq_mask_all(p);
	p->asleep = true;
	dev_info(dev, "link held in reset for sleep\n");
	return 0;
}

static int pro5_pcie_resume_noirq(struct device *dev)
{
	struct pro5_pcie *p = dev_get_drvdata(dev);
	int ret;

	if (!p->asleep)
		return 0;
	p->asleep = false;

	/* Clear the PME_Turn_Off request left set by suspend_noirq. */
	writel(0, p->elbi + 0xa8);
	pro5_phy_power_on(p);
	pro5_irq_mask_all(p);

	ret = pro5_pcie_retrain(p);
	if (ret) {
		/*
		 * Keep controller powered with PERST# asserted and LTSSM off:
		 * root port config accesses stay safe (no SError) and the
		 * endpoint is reported absent through pro5_link_up().
		 */
		dev_err(dev, "link did not come back after sleep: %d\n", ret);
		gpiod_set_value_cansleep(p->perst, 1);
		writel(0, p->elbi + PCIE_APP_LTSSM_ENABLE);
		pro5_irq_mask_all(p);
		return 0;
	}

	dw_pcie_wait_for_link(&p->pci);
	dev_info(dev, "link up again after sleep\n");
	return 0;
}

static int pro5_pcie_resume(struct device *dev)
{
	struct pro5_pcie *p = dev_get_drvdata(dev);

	if ((l1ss_enable || p->l1ss_active) && pro5_link_up(&p->pci)) {
		int ret = pro5_pcie_config_l1ss(p, true);

		if (ret)
			dev_warn(dev, "failed to restore ASPM L1/L1SS after resume: %d\n",
				 ret);
	}
	return 0;
}

static const struct dev_pm_ops pro5_pcie_pm_ops = {
	SYSTEM_SLEEP_PM_OPS(NULL, pro5_pcie_resume)
	NOIRQ_SYSTEM_SLEEP_PM_OPS(pro5_pcie_suspend_noirq,
				  pro5_pcie_resume_noirq)
};

static const struct of_device_id pro5_match[] = {
	{ .compatible = "samsung,exynos7420-pro5-pcie-enumeration" },
	{ }
};
MODULE_DEVICE_TABLE(of, pro5_match);
static struct platform_driver pro5_driver = {
	.probe = pro5_probe,
	.remove = pro5_remove,
	.driver = {
		.name = "exynos7420-pro5-pcie-enumeration",
		.of_match_table = pro5_match,
		.pm = &pro5_pcie_pm_ops,
		.dev_groups = pro5_pcie_groups,
	},
};
static void quirk_pro5_bcm43455_skip_bus_pm(struct pci_dev *pdev)
{
	pdev->skip_bus_pm = true;
}
DECLARE_PCI_FIXUP_SUSPEND(PCI_VENDOR_ID_BROADCOM, 0x43ab, quirk_pro5_bcm43455_skip_bus_pm);
DECLARE_PCI_FIXUP_SUSPEND(PCI_VENDOR_ID_BROADCOM, 0x4356, quirk_pro5_bcm43455_skip_bus_pm);

module_platform_driver(pro5_driver);
MODULE_LICENSE("GPL");
