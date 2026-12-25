// SPDX-License-Identifier: GPL-2.0-only
/*
 * PCIe host controller driver for the Google gs101 SoC
 *
 * gs101 has two DesignWare PCIe Gen4 root complexes, each with its own
 * two-lane PHY. The vendor's driver was read as documentation for the
 * bring-up order and the ELBI registers; no code is taken from it.
 */

#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/interrupt.h>
#include <linux/iopoll.h>
#include <linux/irq.h>
#include <linux/irqdomain.h>
#include <linux/mfd/syscon.h>
#include <linux/mod_devicetable.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/of_reserved_mem.h>
#include <linux/pci.h>
#include <linux/pci-pwrctrl.h>
#include <linux/phy/phy.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/sizes.h>

#include "../../pci.h"
#include "pcie-designware.h"

#define to_gs101_pcie(x)	dev_get_drvdata((x)->dev)

/* ELBI registers */
#define PCIE_IRQ0			0x000
#define   PCIE_IRQ0_INTX_BIT(n)		BIT(14 + 2 * (n))
#define   PCIE_IRQ0_PM_TO_ACK		BIT(29)
#define PCIE_IRQ1			0x004
#define   PCIE_IRQ1_LINK_DOWN		BIT(10)
#define PCIE_IRQ2			0x008
#define   PCIE_IRQ2_MSI			BIT(17)
#define   PCIE_IRQ2_CPL_TIMEOUT		BIT(24)
#define PCIE_IRQ0_EN			0x010
#define PCIE_IRQ1_EN			0x014
#define PCIE_IRQ2_EN			0x018
#define PCIE_APP_LTSSM_ENABLE		0x054
#define   PCIE_LTSSM_ENABLE		BIT(0)
#define PCIE_APP_REQ_EXIT_L1_NOW	0x06c
#define PCIE_DEVICE_TYPE		0x080
#define   PCIE_DEVICE_TYPE_RC		0x4
#define PCIE_XMIT_PME_TURNOFF		0x118
#define PCIE_ELBI_LTSSM_STATE		0x2c8
#define   PCIE_LTSSM_STATE		GENMASK(5, 0)
#define PCIE_IA_IRQ_SEL			0x388
#define   PCIE_IA_IRQ_LINK_UP		BIT(10)
#define PCIE_LINKDOWN_RST_SEL		0x3a0
#define   PCIE_LINKDOWN_RST_MANUAL	BIT(1)
#define PCIE_SOFT_RESET			0x3a4
#define   PCIE_SOFT_PWR_RESET		BIT(1)
#define   PCIE_SOFT_NON_STICKY_RESET	BIT(3)
#define PCIE_QCH_SEL			0x3a8
#define   PCIE_QCH_GATING_MASK		GENMASK(11, 0)
#define PCIE_APP_REQ_EXIT_L1		0x3bc
#define   PCIE_APP_REQ_EXIT_L1_MODE	BIT(0)
#define   PCIE_L1_REQ_NAK_CONTROL	BIT(4)
#define PCIE_MSTR_PEND_SEL_NAK		0x474
#define PCIE_DBI_L1_EXIT_DISABLE	0x1078
/* The PHY's reset inputs, active low */
#define PCIE_PHY_CMN_RST_N		0x1400
#define PCIE_PHY_INIT_RST_N		0x1404
#define PCIE_PHY_PORT_RST_N		0x1408

/* gs201 DBI and sysreg additions */
#define GS201_DBI_AUX_CLK_FREQ		0xb40
#define GS201_DBI_AUX_CLK_FREQ_26MHZ	26
#define GS201_SYSREG_SHARABLE_MASK	GENMASK(1, 0)
#define GS201_SYSREG_SHARABLE_ENABLE	0x3
#define GS201_PCIE_DEVICE_ID		0xeced
#define GS201_IA_EN			0x000
#define GS201_IA_ELBI_BASE		0x030
#define GS201_IA_PMA_BASE		0x034
#define GS201_IA_IA_BASE		0x038
#define GS201_LINK_POLL_US		10
#define GS201_LINK_TIMEOUT_US		48000
#define GS201_LINK_TRIES		3

/* The shadow (DBI2) registers are 1 MB above the DBI ones */
#define GS101_DBI2_OFFSET		SZ_1M
/* the expansion ROM BAR's mask in DBI2, at its Type 0 header place */
#define GS101_DBI2_ROM_BAR_MASK		PCI_ROM_ADDRESS

/*
 * A Root Port reset retrains from a fresh PERST# a few times, waiting briefly
 * each time: a try that misses does not train however long it waits, and
 * the modem gives up about a second after it raised its wakeup line.
 */
#define GS101_RETRAIN_TRIES		10
#define GS101_RETRAIN_PERST_US		20000
#define GS101_RETRAIN_WAIT_US		50000
#define GS101_RETRAIN_POLL_US		1000

/* PME_Turn_Off to PME_TO_Ack, and on to L2 */
#define GS101_L2_POLL_US		10
#define GS101_L2_TIMEOUT_US		20000

/* LTSSM states in which the data link is up */
#define LTSSM_RCVRY_LOCK		0x0d
#define LTSSM_L0			0x11
#define LTSSM_L1_IDLE			0x14
#define LTSSM_L2_IDLE			0x15

struct gs101_pcie_soc {
	bool use_intx;
	bool iocc;
	bool setup_ia;
	bool gs201_quirks;
};

struct gs101_pcie {
	struct dw_pcie pci;
	const struct gs101_pcie_soc *soc;
	void __iomem *ia;
	resource_size_t elbi_phys;
	resource_size_t ia_phys;
	resource_size_t pma_phys;
	struct regmap *sysreg;
	u32 sysreg_offset;
	struct clk_bulk_data *clks;
	int num_clks;
	struct phy *phy;
	struct gpio_desc *perst;
	int irq;
	struct irq_domain *intx_domain;
	raw_spinlock_t intx_lock;
	/* the controller is clocked and its IRQs can be read */
	bool irq_ready;
	/* powered off with the link, and again by the Root Port reset */
	bool phy_on;
};

/* gs201 I/A microcode for L1.2 exit CDR relock */
static const struct { u16 off; u32 val; } gs201_ia_seq[] = {
	{ 0x040, 0x00023000 },
	{ 0x100, 0x50000004 }, { 0x104, 0x00000100 },
	{ 0x108, 0x20420008 }, { 0x10c, 0x00000100 },
	{ 0x110, 0x50000004 }, { 0x114, 0x00000400 },
	{ 0x118, 0x10000008 }, { 0x11c, 0x00000000 },
	{ 0x120, 0x40020008 }, { 0x124, 0x00000100 },
	{ 0x128, 0x50000004 }, { 0x12c, 0x000000f0 },
	{ 0x130, 0x20d10fc0 }, { 0x134, 0x000000f0 },
	{ 0x138, 0x40010a48 }, { 0x13c, 0x00000020 },
	{ 0x140, 0x40010a48 }, { 0x144, 0x00000030 },
	{ 0x148, 0x40010a48 }, { 0x14c, 0x00000000 },
	{ 0x150, 0x40010bf4 }, { 0x154, 0x00000005 },
	{ 0x158, 0x40010bf4 }, { 0x15c, 0x00000004 },
	{ 0x160, 0x30010fc0 }, { 0x164, 0x000000f0 },
	{ 0x168, 0x40010bf4 }, { 0x16c, 0x00000005 },
	{ 0x170, 0x40000008 }, { 0x174, 0x00000400 },
	{ 0x178, 0x80000000 }, { 0x17c, 0x00000000 },
};

static u32 gs101_pcie_readl(struct gs101_pcie *pcie, u32 reg)
{
	return readl(pcie->pci.elbi_base + reg);
}

static void gs101_pcie_writel(struct gs101_pcie *pcie, u32 val, u32 reg)
{
	writel(val, pcie->pci.elbi_base + reg);
}

static void gs101_pcie_phy_resets(struct gs101_pcie *pcie, u32 val)
{
	gs101_pcie_writel(pcie, val, PCIE_PHY_INIT_RST_N);
	gs101_pcie_writel(pcie, val, PCIE_PHY_PORT_RST_N);
	gs101_pcie_writel(pcie, val, PCIE_PHY_CMN_RST_N);
}

static int gs101_pcie_phy_on(struct gs101_pcie *pcie)
{
	int ret;

	ret = phy_init(pcie->phy);
	if (ret)
		return ret;

	/* Pulse all PHY resets, then take the PHY out of its init reset. */
	gs101_pcie_phy_resets(pcie, 1);
	gs101_pcie_phy_resets(pcie, 0);
	usleep_range(10, 20);
	gs101_pcie_writel(pcie, 1, PCIE_PHY_INIT_RST_N);
	usleep_range(10, 20);

	ret = phy_power_on(pcie->phy);
	if (ret)
		goto err_exit;

	gs101_pcie_writel(pcie, 1, PCIE_PHY_CMN_RST_N);
	gs101_pcie_writel(pcie, 1, PCIE_PHY_PORT_RST_N);

	ret = phy_calibrate(pcie->phy);
	if (ret)
		goto err_power_off;

	pcie->phy_on = true;
	return 0;

err_power_off:
	phy_power_off(pcie->phy);
err_exit:
	phy_exit(pcie->phy);
	return ret;
}

static void gs101_pcie_phy_off(struct gs101_pcie *pcie)
{
	if (!pcie->phy_on)
		return;
	pcie->phy_on = false;
	phy_power_off(pcie->phy);
	phy_exit(pcie->phy);
}

static u32 gs101_pcie_ltssm(struct gs101_pcie *pcie)
{
	return FIELD_GET(PCIE_LTSSM_STATE,
			 gs101_pcie_readl(pcie, PCIE_ELBI_LTSSM_STATE));
}

static bool gs101_pcie_link_up(struct dw_pcie *pci)
{
	u32 state = gs101_pcie_ltssm(to_gs101_pcie(pci));

	return state >= LTSSM_RCVRY_LOCK && state <= LTSSM_L1_IDLE;
}

static void gs101_pcie_ia_program(struct gs101_pcie *pcie)
{
	unsigned int i;

	if (!pcie->ia)
		return;

	gs101_pcie_writel(pcie, PCIE_IA_IRQ_LINK_UP, PCIE_IA_IRQ_SEL);
	writel(lower_32_bits(pcie->elbi_phys), pcie->ia + GS201_IA_ELBI_BASE);
	writel(lower_32_bits(pcie->pma_phys), pcie->ia + GS201_IA_PMA_BASE);
	writel(lower_32_bits(pcie->ia_phys), pcie->ia + GS201_IA_IA_BASE);
	for (i = 0; i < ARRAY_SIZE(gs201_ia_seq); i++)
		writel(gs201_ia_seq[i].val, pcie->ia + gs201_ia_seq[i].off);
	writel(1, pcie->ia + GS201_IA_EN);
}

static void gs101_pcie_set_iocc(struct gs101_pcie *pcie, bool enable)
{
	if (!pcie->sysreg)
		return;

	dw_pcie_writel_dbi(&pcie->pci, COHERENCY_CONTROL_3_OFF,
			   enable ? 0x10101010 : 0);
	regmap_update_bits(pcie->sysreg, pcie->sysreg_offset,
			   GS201_SYSREG_SHARABLE_MASK,
			   enable ? GS201_SYSREG_SHARABLE_ENABLE : 0);
}

static void gs201_pcie_setup_dbi(struct gs101_pcie *pcie)
{
	struct dw_pcie *pci = &pcie->pci;
	u8 cap = dw_pcie_find_capability(pci, PCI_CAP_ID_EXP);
	u32 val;

	dw_pcie_dbi_ro_wr_en(pci);
	dw_pcie_writew_dbi(pci, PCI_VENDOR_ID, PCI_VENDOR_ID_SAMSUNG);
	dw_pcie_writew_dbi(pci, PCI_DEVICE_ID, GS201_PCIE_DEVICE_ID);
	dw_pcie_writel_dbi(pci, GEN3_RELATED_OFF,
			   GEN3_RELATED_OFF_GEN3_EQ_DISABLE |
			   GEN3_RELATED_OFF_RXEQ_RGRDLESS_RXTS);
	dw_pcie_writel_dbi(pci, GS201_DBI_AUX_CLK_FREQ,
			   GS201_DBI_AUX_CLK_FREQ_26MHZ);
	if (cap) {
		val = dw_pcie_readl_dbi(pci, cap + PCI_EXP_LNKCAP);
		val &= ~PCI_EXP_LNKCAP_L1EL;
		val |= FIELD_PREP(PCI_EXP_LNKCAP_L1EL, 7);
		dw_pcie_writel_dbi(pci, cap + PCI_EXP_LNKCAP, val);

		val = dw_pcie_readl_dbi(pci, cap + PCI_EXP_DEVCTL2);
		val &= ~PCI_EXP_DEVCTL2_COMP_TIMEOUT;
		val |= 0x5;
		dw_pcie_writel_dbi(pci, cap + PCI_EXP_DEVCTL2, val);
	}
	dw_pcie_dbi_ro_wr_dis(pci);
	gs101_pcie_set_iocc(pcie, true);
}

static int gs101_pcie_link_on(struct gs101_pcie *pcie, bool soft_reset,
			      unsigned int perst_us);
static void gs101_pcie_link_off(struct gs101_pcie *pcie);

static void gs101_pcie_no_rp_bars(struct dw_pcie *pci);

static int gs101_pcie_start_link(struct dw_pcie *pci)
{
	struct gs101_pcie *pcie = to_gs101_pcie(pci);
	unsigned int try;
	u32 val;
	int ret;

	if (!pcie->soc->gs201_quirks) {
		gs101_pcie_writel(pcie, PCIE_LTSSM_ENABLE,
				  PCIE_APP_LTSSM_ENABLE);
		return 0;
	}

	for (try = 1; try <= GS201_LINK_TRIES; try++) {
		gs201_pcie_setup_dbi(pcie);
		gs101_pcie_writel(pcie, PCIE_LTSSM_ENABLE,
				  PCIE_APP_LTSSM_ENABLE);

		ret = readl_poll_timeout(pci->elbi_base + PCIE_ELBI_LTSSM_STATE,
					 val,
					 FIELD_GET(PCIE_LTSSM_STATE, val) ==
					 LTSSM_L0,
					 GS201_LINK_POLL_US,
					 GS201_LINK_TIMEOUT_US);
		if (!ret || try == GS201_LINK_TRIES)
			break;

		gs101_pcie_writel(pcie, 0, PCIE_APP_LTSSM_ENABLE);
		gs101_pcie_link_off(pcie);
		ret = gs101_pcie_link_on(pcie, true, GS101_RETRAIN_PERST_US);
		if (ret)
			return ret;
		ret = dw_pcie_setup_rc(&pci->pp);
		if (ret)
			return ret;
		/* A retry resets DBI2. Keep the modem's fixed BAR window
		 * free even when its endpoint is still powered down.
		 */
		if (device_property_present(pci->dev, "memory-region"))
			gs101_pcie_no_rp_bars(pci);
	}

	return 0;
}

static void gs101_pcie_stop_link(struct dw_pcie *pci)
{
	gs101_pcie_writel(to_gs101_pcie(pci), 0, PCIE_APP_LTSSM_ENABLE);
}

/*
 * The MSI receiver's output reaches the GIC only through IRQ2, which
 * latches its rising edge. That output is the OR of all unmasked pending
 * vectors, so a vector that becomes pending while another is being
 * handled raises no new edge, and would never interrupt again. Mask and
 * unmask all vectors after handling them, so that a vector still pending
 * raises a new edge.
 */
static void gs101_pcie_msi_rearm(struct dw_pcie_rp *pp)
{
	struct dw_pcie *pci = to_dw_pcie_from_pp(pp);
	unsigned int i, num_ctrls = pp->num_vectors / MAX_MSI_IRQS_PER_CTRL;

	guard(raw_spinlock_irqsave)(&pp->lock);

	for (i = 0; i < num_ctrls; i++) {
		u32 reg = PCIE_MSI_INTR0_MASK + i * MSI_REG_CTRL_BLOCK_SIZE;

		dw_pcie_writel_dbi(pci, reg, ~0);
		dw_pcie_readl_dbi(pci, reg);
		dw_pcie_writel_dbi(pci, reg, pp->irq_mask[i]);
	}
}

static irqreturn_t gs101_pcie_irq_handler(int irq, void *arg)
{
	struct gs101_pcie *pcie = arg;
	struct dw_pcie_rp *pp = &pcie->pci.pp;
	u32 val, irq0, irq1;
	int bit;

	/*
	 * The line is shared and requested before the host is up: the ELBI
	 * registers are not readable until host_init has enabled the clocks.
	 */
	if (!READ_ONCE(pcie->irq_ready))
		return IRQ_NONE;

	irq0 = gs101_pcie_readl(pcie, PCIE_IRQ0);
	irq1 = gs101_pcie_readl(pcie, PCIE_IRQ1);
	val = gs101_pcie_readl(pcie, PCIE_IRQ2);

	if (pcie->soc->use_intx) {
		if (!(irq0 || irq1 || val))
			return IRQ_NONE;
		if (irq0)
			gs101_pcie_writel(pcie, irq0, PCIE_IRQ0);
		if (irq1)
			gs101_pcie_writel(pcie, irq1, PCIE_IRQ1);
		if (val)
			gs101_pcie_writel(pcie, val, PCIE_IRQ2);

		for (bit = 0; bit < PCI_NUM_INTX; bit++)
			if (irq0 & PCIE_IRQ0_INTX_BIT(bit))
				generic_handle_domain_irq(pcie->intx_domain, bit);
		return IRQ_HANDLED;
	}

	if (!val)
		return IRQ_NONE;

	gs101_pcie_writel(pcie, val, PCIE_IRQ2);

	if (val & PCIE_IRQ2_MSI) {
		dw_handle_msi_irq(pp);
		gs101_pcie_msi_rearm(pp);
	}

	return IRQ_HANDLED;
}

/* Reset the controller's power domain and its non-sticky registers */
static void gs101_pcie_soft_reset(struct gs101_pcie *pcie)
{
	u32 val;

	val = gs101_pcie_readl(pcie, PCIE_SOFT_RESET);
	gs101_pcie_writel(pcie, val & ~PCIE_SOFT_PWR_RESET, PCIE_SOFT_RESET);
	usleep_range(1000, 1100);
	gs101_pcie_writel(pcie, val | PCIE_SOFT_PWR_RESET, PCIE_SOFT_RESET);

	gs101_pcie_writel(pcie, PCIE_DEVICE_TYPE_RC, PCIE_DEVICE_TYPE);

	val = gs101_pcie_readl(pcie, PCIE_SOFT_RESET);
	gs101_pcie_writel(pcie, val & ~PCIE_SOFT_NON_STICKY_RESET, PCIE_SOFT_RESET);
	usleep_range(1000, 1100);
	gs101_pcie_writel(pcie, val | PCIE_SOFT_NON_STICKY_RESET, PCIE_SOFT_RESET);
}

/*
 * Take the link out of reset: PHY on, optionally the controller reset,
 * PERST# released, MSIs through IRQ2.
 */
static int gs101_pcie_link_on(struct gs101_pcie *pcie, bool soft_reset,
			      unsigned int perst_us)
{
	u32 val;
	int ret;

	ret = gs101_pcie_phy_on(pcie);
	if (ret)
		return ret;

	if (pcie->soc->setup_ia)
		gs101_pcie_ia_program(pcie);

	if (soft_reset)
		gs101_pcie_soft_reset(pcie);

	gpiod_set_value_cansleep(pcie->perst, 0);
	fsleep(perst_us);

	val = gs101_pcie_readl(pcie, PCIE_APP_REQ_EXIT_L1);
	val |= PCIE_APP_REQ_EXIT_L1_MODE | PCIE_L1_REQ_NAK_CONTROL;
	gs101_pcie_writel(pcie, val, PCIE_APP_REQ_EXIT_L1);

	if (pcie->soc->gs201_quirks) {
		gs101_pcie_writel(pcie, PCIE_LINKDOWN_RST_MANUAL,
				  PCIE_LINKDOWN_RST_SEL);
		val = gs101_pcie_readl(pcie, PCIE_QCH_SEL);
		gs101_pcie_writel(pcie, val & ~PCIE_QCH_GATING_MASK,
				  PCIE_QCH_SEL);
		gs101_pcie_writel(pcie, 1, PCIE_MSTR_PEND_SEL_NAK);
		gs101_pcie_writel(pcie, 1, PCIE_DBI_L1_EXIT_DISABLE);
		gs201_pcie_setup_dbi(pcie);
	}

	if (!pcie->soc->use_intx) {
		val = gs101_pcie_readl(pcie, PCIE_IRQ2_EN);
		gs101_pcie_writel(pcie, val | PCIE_IRQ2_MSI, PCIE_IRQ2_EN);
	} else {
		gs101_pcie_writel(pcie, PCIE_IRQ1_LINK_DOWN, PCIE_IRQ1_EN);
		gs101_pcie_writel(pcie, PCIE_IRQ2_CPL_TIMEOUT, PCIE_IRQ2_EN);
	}

	WRITE_ONCE(pcie->irq_ready, true);

	return 0;
}

static void gs101_pcie_link_off(struct gs101_pcie *pcie)
{
	if (pcie->soc->use_intx) {
		gs101_pcie_writel(pcie, 0, PCIE_IRQ0_EN);
		gs101_pcie_writel(pcie, 0, PCIE_IRQ1_EN);
	}
	gs101_pcie_writel(pcie, 0, PCIE_IRQ2_EN);
	WRITE_ONCE(pcie->irq_ready, false);
	synchronize_irq(pcie->irq);
	gpiod_set_value_cansleep(pcie->perst, 1);
	gs101_pcie_set_iocc(pcie, false);
	if (pcie->ia)
		writel(0, pcie->ia + GS201_IA_EN);
	gs101_pcie_phy_off(pcie);
}

/*
 * The Root Port's BAR and expansion ROM decode nothing, but the PCI core
 * still sizes them from their masks and gives them the bottom of the
 * window. Clear the masks so that the window starts with the device's own
 * BARs: the Pixel modem's firmware expects its BAR 0 there. They are reset
 * with the controller's non-sticky registers.
 */
static void gs101_pcie_no_rp_bars(struct dw_pcie *pci)
{
	dw_pcie_dbi_ro_wr_en(pci);
	dw_pcie_writel_dbi2(pci, PCI_BASE_ADDRESS_0, 0);
	dw_pcie_writel_dbi2(pci, GS101_DBI2_ROM_BAR_MASK, 0);
	dw_pcie_dbi_ro_wr_dis(pci);
}

/*
 * The vendor driver turns Gen3 equalization off before it trains. Without
 * that, the modem's link comes back from a Root Port reset at 2.5 GT/s
 * and does not reach 8 GT/s again.
 */
static void gs101_pcie_gen3_eq_off(struct dw_pcie *pci)
{
	u32 val;

	val = dw_pcie_readl_dbi(pci, GEN3_RELATED_OFF);
	val |= GEN3_RELATED_OFF_GEN3_EQ_DISABLE |
	       GEN3_RELATED_OFF_RXEQ_RGRDLESS_RXTS;
	dw_pcie_writel_dbi(pci, GEN3_RELATED_OFF, val);
}

/*
 * A device that comes up after the host, like the modem, which brings its
 * endpoint up only once it is booted, finds the LTSSM stuck in
 * Polling.Compliance. Train the link again from a PHY and controller reset
 * and a fresh PERST#, as the vendor driver does each time it powers the
 * link on.
 */
static int gs101_pcie_reset_root_port(struct pci_host_bridge *bridge,
				      struct pci_dev *pdev)
{
	struct dw_pcie_rp *pp = bridge->bus->sysdata;
	struct dw_pcie *pci = to_dw_pcie_from_pp(pp);
	struct gs101_pcie *pcie = to_gs101_pcie(pci);
	u32 ltssm;
	bool up;
	int i, ret;

	for (i = 0; i < GS101_RETRAIN_TRIES; i++) {
		dw_pcie_stop_link(pci);
		gs101_pcie_link_off(pcie);

		ret = gs101_pcie_link_on(pcie, true, GS101_RETRAIN_PERST_US);
		if (ret)
			return ret;

		ret = dw_pcie_setup_rc(pp);
		if (ret)
			return ret;
		gs101_pcie_no_rp_bars(pci);
		gs101_pcie_gen3_eq_off(pci);

		ret = dw_pcie_start_link(pci);
		if (ret)
			return ret;

		ret = read_poll_timeout(gs101_pcie_link_up, up, up,
					GS101_RETRAIN_POLL_US,
					GS101_RETRAIN_WAIT_US, false, pci);
		if (!ret) {
			dev_dbg(pci->dev, "link trained (try %d)\n", i + 1);
			/*
			 * A device already on the bus is being woken, and may
			 * be waiting for the link: the PCI core waits after
			 * the reset as long as the device needs.
			 */
			if (pdev->subordinate &&
			    !list_empty(&pdev->subordinate->devices))
				return 0;
			/* reports the speed and width */
			return dw_pcie_wait_for_link(pci);
		}
		ltssm = gs101_pcie_ltssm(pcie);
		dev_dbg(pci->dev, "no link, LTSSM 0x%x (try %d)\n", ltssm, i + 1);
	}

	dev_err(pci->dev, "no link after %d tries\n", GS101_RETRAIN_TRIES);
	return -ETIMEDOUT;
}

/*
 * Power the link off as the vendor driver does when the modem lets it go:
 * PME_Turn_Off, wait for PME_TO_Ack and L2, stop the LTSSM, assert PERST#
 * and power the PHY off, which stops the reference clock. The controller
 * stays clocked, for the Root Port's config space. reset_root_port() brings
 * the link back.
 */
static int gs101_pcie_power_off_root_port_link(struct pci_host_bridge *bridge,
					       struct pci_dev *pdev)
{
	struct dw_pcie_rp *pp = bridge->bus->sysdata;
	struct dw_pcie *pci = to_dw_pcie_from_pp(pp);
	struct gs101_pcie *pcie = to_gs101_pcie(pci);
	u32 val;
	int ret;

	if (gs101_pcie_link_up(pci)) {
		/* leave L1 and refuse it from here on */
		gs101_pcie_writel(pcie, 1, PCIE_APP_REQ_EXIT_L1_NOW);
		val = gs101_pcie_readl(pcie, PCIE_APP_REQ_EXIT_L1);
		val &= ~PCIE_APP_REQ_EXIT_L1_MODE;
		val |= PCIE_L1_REQ_NAK_CONTROL;
		gs101_pcie_writel(pcie, val, PCIE_APP_REQ_EXIT_L1);

		gs101_pcie_writel(pcie, 1, PCIE_XMIT_PME_TURNOFF);
		ret = read_poll_timeout(gs101_pcie_readl, val,
					val & PCIE_IRQ0_PM_TO_ACK,
					GS101_L2_POLL_US, GS101_L2_TIMEOUT_US,
					false, pcie, PCIE_IRQ0);
		gs101_pcie_writel(pcie, PCIE_IRQ0_PM_TO_ACK, PCIE_IRQ0);
		gs101_pcie_writel(pcie, 0, PCIE_XMIT_PME_TURNOFF);
		if (ret)
			dev_warn(pci->dev, "no PME_TO_Ack\n");

		ret = read_poll_timeout(gs101_pcie_ltssm, val,
					val == LTSSM_L2_IDLE,
					GS101_L2_POLL_US, GS101_L2_TIMEOUT_US,
					false, pcie);
		if (ret)
			dev_warn(pci->dev, "no L2, LTSSM 0x%x\n", val);
	}

	dw_pcie_stop_link(pci);
	gs101_pcie_link_off(pcie);
	dev_dbg(pci->dev, "link off, LTSSM 0x%x\n", gs101_pcie_ltssm(pcie));

	return 0;
}

static int gs101_pcie_host_init(struct dw_pcie_rp *pp)
{
	struct dw_pcie *pci = to_dw_pcie_from_pp(pp);
	struct gs101_pcie *pcie = to_gs101_pcie(pci);
	int ret;

	gpiod_set_value_cansleep(pcie->perst, 1);
	pci->dbi_base2 = pci->dbi_base + GS101_DBI2_OFFSET;

	ret = clk_bulk_prepare_enable(pcie->num_clks, pcie->clks);
	if (ret)
		return ret;

	ret = pci_pwrctrl_create_devices(pci->dev);
	if (ret)
		goto err_clk;

	ret = pci_pwrctrl_power_on_devices(pci->dev);
	if (ret)
		goto err_pwrctrl_destroy;

	ret = gs101_pcie_link_on(pcie, pcie->soc->gs201_quirks,
				 PCIE_T_PVPERL_MS * USEC_PER_MSEC);
	if (ret)
		goto err_pwrctrl_off;

	pp->bridge->reset_root_port = gs101_pcie_reset_root_port;
	pp->bridge->power_off_root_port_link =
		gs101_pcie_power_off_root_port_link;
	gs101_pcie_no_rp_bars(pci);

	return 0;

err_pwrctrl_off:
	pci_pwrctrl_power_off_devices(pci->dev);
err_pwrctrl_destroy:
	if (ret != -EPROBE_DEFER)
		pci_pwrctrl_destroy_devices(pci->dev);
err_clk:
	clk_bulk_disable_unprepare(pcie->num_clks, pcie->clks);
	return ret;
}

static void gs101_pcie_host_deinit(struct dw_pcie_rp *pp)
{
	struct dw_pcie *pci = to_dw_pcie_from_pp(pp);
	struct gs101_pcie *pcie = to_gs101_pcie(pci);

	gs101_pcie_link_off(pcie);
	pci_pwrctrl_power_off_devices(pci->dev);
	pci_pwrctrl_destroy_devices(pci->dev);
	clk_bulk_disable_unprepare(pcie->num_clks, pcie->clks);
}

/*
 * A board can give the MSI target a reserved page of its own
 * (memory-region). The Pixel modem's boot loader sends its MSIs to the
 * address in its MSI capability, but its main firmware to a fixed page of
 * host memory: the receiver has to decode that page.
 */
static int gs101_pcie_msi_init(struct dw_pcie_rp *pp)
{
	struct dw_pcie *pci = to_dw_pcie_from_pp(pp);
	struct gs101_pcie *pcie = to_gs101_pcie(pci);
	struct resource res;
	int ret;

	if (pcie->soc->use_intx)
		return 0;

	/*
	 * Having this op turns the core's own MSI receiver off; it is still
	 * the one in use.
	 */
	pp->use_imsi_rx = true;
	ret = dw_pcie_msi_host_init(pp);
	if (ret)
		return ret;

	if (!of_reserved_mem_region_to_resource(pci->dev->of_node, 0, &res)) {
		pp->msi_data = res.start;
		dev_dbg(pci->dev, "MSI target %pa\n", &pp->msi_data);
	}
	return 0;
}

static void gs101_pcie_intx_mask(struct irq_data *d)
{
	struct gs101_pcie *pcie = irq_data_get_irq_chip_data(d);
	unsigned long flags;
	u32 val;

	raw_spin_lock_irqsave(&pcie->intx_lock, flags);
	val = gs101_pcie_readl(pcie, PCIE_IRQ0_EN);
	val &= ~PCIE_IRQ0_INTX_BIT(irqd_to_hwirq(d));
	gs101_pcie_writel(pcie, val, PCIE_IRQ0_EN);
	raw_spin_unlock_irqrestore(&pcie->intx_lock, flags);
}

static void gs101_pcie_intx_unmask(struct irq_data *d)
{
	struct gs101_pcie *pcie = irq_data_get_irq_chip_data(d);
	unsigned long flags;
	u32 val;

	raw_spin_lock_irqsave(&pcie->intx_lock, flags);
	val = gs101_pcie_readl(pcie, PCIE_IRQ0_EN);
	val |= PCIE_IRQ0_INTX_BIT(irqd_to_hwirq(d));
	gs101_pcie_writel(pcie, val, PCIE_IRQ0_EN);
	raw_spin_unlock_irqrestore(&pcie->intx_lock, flags);
}

static struct irq_chip gs101_pcie_intx_chip = {
	.name		= "gs201-pcie-intx",
	.irq_mask	= gs101_pcie_intx_mask,
	.irq_unmask	= gs101_pcie_intx_unmask,
};

static int gs101_pcie_intx_map(struct irq_domain *domain, unsigned int irq,
			       irq_hw_number_t hwirq)
{
	irq_set_chip_and_handler(irq, &gs101_pcie_intx_chip, handle_level_irq);
	irq_set_chip_data(irq, domain->host_data);

	return 0;
}

static const struct irq_domain_ops gs101_pcie_intx_domain_ops = {
	.map	= gs101_pcie_intx_map,
	.xlate	= pci_irqd_intx_xlate,
};

static void gs101_pcie_remove_intx_domain(void *data)
{
	irq_domain_remove(data);
}

static int gs101_pcie_init_intx(struct gs101_pcie *pcie, struct device *dev)
{
	struct device_node *intc __free(device_node) =
		of_get_child_by_name(dev->of_node,
				     "legacy-interrupt-controller");

	if (!intc)
		return dev_err_probe(dev, -ENODEV,
				     "missing legacy-interrupt-controller\n");

	pcie->intx_domain = irq_domain_create_linear(of_fwnode_handle(intc),
						     PCI_NUM_INTX,
						     &gs101_pcie_intx_domain_ops,
						     pcie);
	if (!pcie->intx_domain)
		return -ENOMEM;

	return devm_add_action_or_reset(dev, gs101_pcie_remove_intx_domain,
					pcie->intx_domain);
}

static int gs101_pcie_init_ia(struct gs101_pcie *pcie,
			      struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct device_node *phy_np __free(device_node) = NULL;
	struct resource *res, pma;
	int idx, ret;

	res = platform_get_resource_byname(pdev, IORESOURCE_MEM, "ia");
	if (!res)
		return 0;

	phy_np = of_parse_phandle(dev->of_node, "phys", 0);
	if (!phy_np)
		return -ENODEV;

	idx = of_property_match_string(phy_np, "reg-names", "pma");
	ret = idx < 0 ? idx : of_address_to_resource(phy_np, idx, &pma);
	if (ret)
		return dev_err_probe(dev, ret, "no PMA address for I/A\n");

	pcie->ia = devm_ioremap_resource(dev, res);
	if (IS_ERR(pcie->ia))
		return PTR_ERR(pcie->ia);

	pcie->ia_phys = res->start;
	pcie->pma_phys = pma.start;
	return 0;
}

static const struct dw_pcie_host_ops gs101_pcie_host_ops = {
	.msi_init = gs101_pcie_msi_init,
	.init = gs101_pcie_host_init,
	.deinit = gs101_pcie_host_deinit,
};

static const struct dw_pcie_ops gs101_pcie_ops = {
	.link_up = gs101_pcie_link_up,
	.start_link = gs101_pcie_start_link,
	.stop_link = gs101_pcie_stop_link,
};

static int gs101_pcie_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct gs101_pcie *pcie;
	struct dw_pcie_rp *pp;
	struct resource *elbi_res;
	u32 lanes = 0;
	int ret;

	pcie = devm_kzalloc(dev, sizeof(*pcie), GFP_KERNEL);
	if (!pcie)
		return -ENOMEM;

	pcie->soc = device_get_match_data(dev);
	raw_spin_lock_init(&pcie->intx_lock);
	pcie->pci.dev = dev;
	pcie->pci.ops = &gs101_pcie_ops;
	pp = &pcie->pci.pp;
	pp->ops = &gs101_pcie_host_ops;
	platform_set_drvdata(pdev, pcie);

	elbi_res = platform_get_resource_byname(pdev, IORESOURCE_MEM, "elbi");
	if (!elbi_res)
		return -EINVAL;
	pcie->elbi_phys = elbi_res->start;
	pcie->pci.elbi_base = devm_ioremap_resource(dev, elbi_res);
	if (IS_ERR(pcie->pci.elbi_base))
		return PTR_ERR(pcie->pci.elbi_base);

	if (pcie->soc->iocc) {
		pcie->sysreg = syscon_regmap_lookup_by_phandle_args(dev->of_node,
								    "samsung,sysreg",
								    1,
								    &pcie->sysreg_offset);
		if (IS_ERR(pcie->sysreg)) {
			if (PTR_ERR(pcie->sysreg) == -EPROBE_DEFER)
				return -EPROBE_DEFER;
			pcie->sysreg = NULL;
		}
	}

	if (pcie->soc->setup_ia) {
		ret = gs101_pcie_init_ia(pcie, pdev);
		if (ret)
			return ret;
	}

	pcie->num_clks = devm_clk_bulk_get_all(dev, &pcie->clks);
	if (pcie->num_clks < 0)
		return dev_err_probe(dev, pcie->num_clks,
				     "failed to get clocks\n");

	pcie->phy = devm_phy_get(dev, NULL);
	if (IS_ERR(pcie->phy))
		return dev_err_probe(dev, PTR_ERR(pcie->phy),
				     "failed to get the PHY\n");

	if (!of_property_read_u32(dev->of_node, "num-lanes", &lanes) && lanes)
		phy_set_bus_width(pcie->phy, lanes);

	pcie->perst = devm_gpiod_get(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(pcie->perst))
		return dev_err_probe(dev, PTR_ERR(pcie->perst),
				     "failed to get the PERST# GPIO\n");

	/*
	 * The controller's interrupts, MSI among them, share one line and
	 * are told apart in IRQ2. Demultiplex the MSIs here rather than in a
	 * chained handler of the DesignWare core. The root port's services
	 * (AER, PME, bandwidth control) share the line too.
	 */
	pcie->irq = platform_get_irq(pdev, 0);
	if (pcie->irq < 0)
		return pcie->irq;

	if (pcie->soc->use_intx) {
		ret = gs101_pcie_init_intx(pcie, dev);
		if (ret)
			return ret;
	}

	ret = devm_request_irq(dev, pcie->irq, gs101_pcie_irq_handler,
			       IRQF_SHARED, dev_name(dev), pcie);
	if (ret)
		return dev_err_probe(dev, ret, "failed to request the IRQ\n");

	pp->msi_irq[0] = -ENODEV;

	return dw_pcie_host_init(pp);
}

static const struct gs101_pcie_soc gs101_pcie_soc = {
};

static const struct gs101_pcie_soc gs201_pcie_soc = {
	.use_intx = false,
	.iocc = true,
	.setup_ia = true,
	.gs201_quirks = true,
};

static const struct of_device_id gs101_pcie_of_match[] = {
	{ .compatible = "google,gs101-pcie", .data = &gs101_pcie_soc },
	{ .compatible = "google,gs201-pcie", .data = &gs201_pcie_soc },
	{ }
};

static struct platform_driver gs101_pcie_driver = {
	.probe = gs101_pcie_probe,
	.driver = {
		.name = "gs101-pcie",
		.of_match_table = gs101_pcie_of_match,
		.suppress_bind_attrs = true,
		.probe_type = PROBE_PREFER_ASYNCHRONOUS,
	},
};
builtin_platform_driver(gs101_pcie_driver);
