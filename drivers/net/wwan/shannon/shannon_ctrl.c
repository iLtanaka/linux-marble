// SPDX-License-Identifier: GPL-2.0-only
/*
 * Samsung Shannon modem control: power, reset and the first boot stage.
 *
 * The modem is a separate chip with its own PMIC. The application
 * processor powers it and takes it out of reset with GPIOs, then sends its
 * boot loader (the BOOT section of the modem image) over SPI on S5123. The boot
 * loader brings up the modem's PCIe endpoint and raises CP2AP_WAKEUP; the
 * rest of the image goes over PCIe. On S5300 the ROM itself trains the
 * link and reads the loader from host memory before the second training.
 *
 * While the modem is online, the link is powered off whenever the CP leaves
 * it idle (see "Link power" below).
 *
 * The modem does not start at probe: userspace boots it, once the files it
 * needs are in place, with "devlink dev reload" (DRIVER_REINIT), which also
 * restarts it. The reload powers the modem off ("down"), then runs the
 * first stage, brings the link up, and has the PCI side run the second stage
 * and wait for the modem to come online ("up").
 *
 * Samsung's cpif driver was read for the power sequence and the boot
 * order; no code is taken from it.
 */

#include <linux/delay.h>
#include <net/devlink.h>
#include <linux/firmware.h>
#include <linux/gpio/consumer.h>
#include <linux/interrupt.h>
#include <linux/irq.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_reserved_mem.h>
#include <linux/pci.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/property.h>
#include <linux/slab.h>
#include <linux/spi/spi.h>
#include <linux/workqueue.h>

#include "shannon.h"

/* the default; boards name theirs with firmware-name */
#define SHANNON_FW_NAME		"google/gs101-modem/modem.bin"

/* The image starts with a table of contents of 32-byte entries */
#define SHANNON_TOC_MAX		64
#define SHANNON_BOOT_MAX	SZ_128K

struct shannon_toc_entry {
	char name[12];
	__le32 offset;
	__le32 load_addr;
	__le32 size;
	__le32 crc;
	__le32 id;
} __packed;

/* CP2AP_WAKEUP rises ~0.6 s after the boot loader starts on stock */
#define SHANNON_WAKEUP_POLL_MS	20
#define SHANNON_WAKEUP_TIMEOUT_MS 4000

struct shannon_ctrl {
	struct device *dev;
	struct spi_device *spi;
	void __iomem *rom;
	phys_addr_t ipc_phys;
	struct gpio_desc *pmic_reset;
	struct gpio_desc *warm_reset;
	struct devlink *devlink;
	/* the modem's PCI node, under its Root Port */
	struct device_node *pci_np;
	/* its Root Port, held active while the modem is on the link */
	struct pci_dev *rp;
	/* the host memory the modem boots and talks through */
	void __iomem *shm;
	/* serialises power on and off (devlink reload, remove, shutdown) */
	struct mutex lock;
	bool powered;
	const char *fw_name;

	/* AP to CP */
	struct gpio_desc *power;
	struct gpio_desc *reset;
	struct gpio_desc *ap_active;
	struct gpio_desc *ap_wakeup;
	struct gpio_desc *dump;
	/* CP to AP */
	struct gpio_desc *cp_active;
	struct gpio_desc *cp_wakeup;
	struct gpio_desc *ps_hold;

	/* link power, while the modem is online */
	struct mutex link_lock;	/* the fields below and the link */
	struct pci_dev *modem;	/* set while the link power is managed */
	bool link_off;
	bool link_lost;		/* did not come back: the CP has stopped */
	int wake_irq;		/* CP2AP_WAKEUP */
	struct delayed_work idle_work;
	struct work_struct wake_work;
	struct work_struct lost_work;
};

/*
 * Link power
 *
 * The CP sends nothing of its own while the link is up and idle: it holds
 * its indications, and the requests it makes, until the host has powered
 * the link off. It then asks for the link with CP2AP_WAKEUP whenever it has
 * something to send. So, as the stock driver does:
 *
 * - CP2AP_WAKEUP falls: after SHANNON_IDLE_MS, if it is still low and the
 *   AP has nothing queued for the CP, power the link off and lower
 *   AP2CP_WAKEUP.
 * - CP2AP_WAKEUP rises, or the AP rings the CP while the link is off:
 *   raise AP2CP_WAKEUP and power the link on. The CP answers an
 *   AP2CP_WAKEUP with CP2AP_WAKEUP.
 *
 * Two things the CP needs on the way up: after the reset it waits for Bus
 * Master Enable to go from 0 to 1, and the link has to stay out of L1 until
 * then. Its endpoint keeps its configuration across PERST#, so restoring
 * its state writes neither: ASPM is turned off before the state is saved,
 * and Bus Master Enable is cleared and set again by hand.
 *
 * ASPM stays off from the first time the link is powered off: with L1 and
 * its substates enabled again after each power on, the CP stops answering
 * on the link after a few hundred cycles, and does not recover. The link is
 * up for a small part of the time only, so L1 would save little.
 *
 * A link that does not come back means a CP that has stopped: it is not
 * tried again, as each try takes the Root Port through all its retrains.
 * The modem is powered off instead, which takes its ports away, for
 * userspace to boot it again.
 */
#define SHANNON_IDLE_MS		30
#define SHANNON_BUSY_RETRY_MS	100
/* the CP answers AP2CP_WAKEUP within a few ms */
#define SHANNON_WAKE_ANSWER_MS	1000

/* The link trains at 5 GT/s after a reset: take it to its target speed */
static void shannon_link_retrain(struct shannon_ctrl *sc)
{
	u16 sta = 0;
	int i;

	pcie_capability_set_word(sc->rp, PCI_EXP_LNKCTL, PCI_EXP_LNKCTL_RL);
	for (i = 0; i < 100; i++) {
		usleep_range(1000, 1100);
		pcie_capability_read_word(sc->rp, PCI_EXP_LNKSTA, &sta);
		if (!(sta & PCI_EXP_LNKSTA_LT))
			return;
	}
	pci_warn(sc->rp, "link retrain: still training, LNKSTA %#x\n", sta);
}

/* link_lock held */
static void shannon_link_power_off(struct shannon_ctrl *sc)
{
	struct pci_dev *modem = sc->modem;
	u16 flags;
	int ret;

	if (shannon_pci_link_release(modem)) {
		dev_dbg(sc->dev, "TX pending, the link stays on\n");
		mod_delayed_work(system_percpu_wq, &sc->idle_work,
				 msecs_to_jiffies(SHANNON_BUSY_RETRY_MS));
		return;
	}

	/*
	 * ASPM off, for good, and kept in the saved state so that the link
	 * stays in L0 on the way up; clock PM stays as it is.
	 */
	pci_enable_link_state(modem, PCIE_LINK_STATE_CLKPM);
	pci_save_state(sc->rp);
	pci_save_state(modem);

	/* as stock: no bus mastering, no MSI, D3hot */
	pci_cfg_access_lock(modem);
	pci_clear_master(modem);
	pci_read_config_word(modem, modem->msi_cap + PCI_MSI_FLAGS, &flags);
	pci_write_config_word(modem, modem->msi_cap + PCI_MSI_FLAGS,
			      flags & ~PCI_MSI_FLAGS_ENABLE);
	pci_set_power_state(modem, PCI_D3hot);

	gpiod_set_value_cansleep(sc->ap_wakeup, 0);
	usleep_range(5000, 6000);
	ret = pci_root_port_power_off_link(sc->rp);
	if (ret)
		pci_warn(sc->rp, "link power off: %d\n", ret);
	sc->link_off = true;
	dev_dbg(sc->dev, "link off\n");
}

/* link_lock held */
static int shannon_link_power_on(struct shannon_ctrl *sc)
{
	struct pci_dev *modem = sc->modem;
	int ret;

	if (!sc->link_off)
		return 0;
	if (sc->link_lost)
		return -ENODEV;

	gpiod_set_value_cansleep(sc->ap_wakeup, 1);
	usleep_range(5000, 6000);

	/* the reset trains the link and restores the Root Port */
	pci_cfg_access_lock(sc->rp);
	ret = pci_bridge_secondary_bus_reset(sc->rp);
	pci_cfg_access_unlock(sc->rp);
	/* a failed Root Port reset is not reported: look for the modem */
	if (!ret && !pci_device_is_present(modem))
		ret = -ENODEV;
	if (ret) {
		dev_err(sc->dev,
			"link power on: %d (CP2AP_WAKEUP %d, PHONE_ACTIVE %d, PS_HOLD %d)\n",
			ret, gpiod_get_value_cansleep(sc->cp_wakeup),
			gpiod_get_value_cansleep(sc->cp_active),
			gpiod_get_value_cansleep(sc->ps_hold));
		sc->link_lost = true;
		schedule_work(&sc->lost_work);
		return ret;
	}

	pci_set_power_state(modem, PCI_D0);
	pci_restore_state(modem);
	/* the CP waits for a Bus Master Enable edge */
	pci_clear_master(modem);
	usleep_range(1000, 1100);
	pci_set_master(modem);
	pci_cfg_access_unlock(modem);

	shannon_link_retrain(sc);
	sc->link_off = false;
	shannon_pci_link_restored(modem);
	dev_dbg(sc->dev, "link on\n");

	/* an AP wake the CP did not answer leaves no edge to wait for */
	if (!gpiod_get_value_cansleep(sc->cp_wakeup))
		mod_delayed_work(system_percpu_wq, &sc->idle_work,
				 msecs_to_jiffies(SHANNON_IDLE_MS));
	return 0;
}

static void shannon_idle_work(struct work_struct *work)
{
	struct shannon_ctrl *sc = container_of(to_delayed_work(work),
					       struct shannon_ctrl, idle_work);

	guard(mutex)(&sc->link_lock);
	if (!sc->modem || sc->link_off ||
	    gpiod_get_value_cansleep(sc->cp_wakeup))
		return;
	shannon_link_power_off(sc);
}

/* The AP has rung the CP while the link is off */
static void shannon_wake_work(struct work_struct *work)
{
	struct shannon_ctrl *sc = container_of(work, struct shannon_ctrl,
					       wake_work);
	int val, ret;

	guard(mutex)(&sc->link_lock);
	if (!sc->modem || !sc->link_off)
		return;
	gpiod_set_value_cansleep(sc->ap_wakeup, 1);
	ret = read_poll_timeout(gpiod_get_value_cansleep, val, val, 1000,
				SHANNON_WAKE_ANSWER_MS * USEC_PER_MSEC, false,
				sc->cp_wakeup);
	if (ret)
		dev_warn(sc->dev, "no CP2AP_WAKEUP after AP2CP_WAKEUP\n");
	shannon_link_power_on(sc);
}

static void shannon_wake(void *ctx)
{
	struct shannon_ctrl *sc = ctx;

	schedule_work(&sc->wake_work);
}

/*
 * The CP2AP_WAKEUP interrupt is level triggered, armed for the level the
 * line does not have, as the vendor driver does: the CP can drop the line
 * again within milliseconds of raising it, while the link is coming up,
 * and the GPIO controller can lose such an edge. A level is not lost: it
 * fires once the handler has unmasked the line.
 */
static void shannon_wake_irq_arm(struct shannon_ctrl *sc, int level)
{
	/* LEVEL is logical, the trigger is the line's */
	bool high = level ^ gpiod_is_active_low(sc->cp_wakeup);

	irq_set_irq_type(sc->wake_irq,
			 high ? IRQ_TYPE_LEVEL_LOW : IRQ_TYPE_LEVEL_HIGH);
}

/* CP2AP_WAKEUP changed: the CP asks for the link, or lets it go */
static irqreturn_t shannon_cp_wakeup_irq(int irq, void *data)
{
	struct shannon_ctrl *sc = data;
	int level;

	guard(mutex)(&sc->link_lock);
	level = gpiod_get_value_cansleep(sc->cp_wakeup);
	shannon_wake_irq_arm(sc, level);
	if (!sc->modem)
		return IRQ_HANDLED;
	if (level) {
		cancel_delayed_work(&sc->idle_work);
		shannon_link_power_on(sc);
	} else if (!sc->link_off) {
		mod_delayed_work(system_percpu_wq, &sc->idle_work,
				 msecs_to_jiffies(SHANNON_IDLE_MS));
	}
	return IRQ_HANDLED;
}

static void shannon_link_pm_start(struct shannon_ctrl *sc, struct pci_dev *modem)
{
	int level;

	/* the CP is up and waiting for the link: no delay after a reset */
	modem->d3cold_delay = 0;
	shannon_pci_set_waker(modem, shannon_wake, sc);
	scoped_guard(mutex, &sc->link_lock) {
		sc->modem = pci_dev_get(modem);
		sc->link_off = false;
		sc->link_lost = false;
	}
	level = gpiod_get_value_cansleep(sc->cp_wakeup);
	shannon_wake_irq_arm(sc, level);
	enable_irq(sc->wake_irq);
	/* the CP may have let the link go already */
	if (!level)
		mod_delayed_work(system_percpu_wq, &sc->idle_work,
				 msecs_to_jiffies(SHANNON_IDLE_MS));
}

/* Leave the link on, for the modem to be taken off the bus */
static void shannon_link_pm_stop(struct shannon_ctrl *sc)
{
	struct pci_dev *modem;

	if (!sc->modem)
		return;
	disable_irq(sc->wake_irq);
	/* from here on the PCI side queues no wake_work */
	shannon_pci_set_waker(sc->modem, NULL, NULL);
	cancel_delayed_work_sync(&sc->idle_work);
	cancel_work_sync(&sc->wake_work);
	scoped_guard(mutex, &sc->link_lock) {
		if (sc->link_off && shannon_link_power_on(sc)) {
			/*
			 * Gone with the CP. The PCI side keeps the link off,
			 * so the removal rings nothing.
			 */
			pci_cfg_access_unlock(sc->modem);
			sc->link_off = false;
		}
		modem = sc->modem;
		sc->modem = NULL;
	}
	/* the power on above may have queued idle_work again */
	cancel_delayed_work_sync(&sc->idle_work);
	pci_dev_put(modem);
}

/* Take the modem off the bus before its link goes away */
static void shannon_pci_remove(struct shannon_ctrl *sc)
{
	struct device *d;

	d = bus_find_device(&pci_bus_type, NULL, sc->pci_np, device_match_of_node);
	if (!d)
		return;
	pci_stop_and_remove_bus_device_locked(to_pci_dev(d));
	put_device(d);
}

static void shannon_power_off(struct shannon_ctrl *sc)
{
	shannon_link_pm_stop(sc);
	shannon_pci_remove(sc);
	if (sc->rp) {
		pm_runtime_put(&sc->rp->dev);
		pci_dev_put(sc->rp);
		sc->rp = NULL;
	}
	gpiod_set_value_cansleep(sc->ap_wakeup, 0);
	gpiod_set_value_cansleep(sc->reset, 1);
	if (sc->rom) {
		gpiod_set_value_cansleep(sc->warm_reset, 1);
		gpiod_set_value_cansleep(sc->power, 0);
		msleep(30);
		gpiod_set_value_cansleep(sc->pmic_reset, 1);
	}
	msleep(50);
	gpiod_set_value_cansleep(sc->power, 0);
	sc->powered = false;
}

static void shannon_power_on(struct shannon_ctrl *sc)
{
	gpiod_set_value_cansleep(sc->ap_active, 1);
	gpiod_set_value_cansleep(sc->dump, 0);

	shannon_power_off(sc);
	if (sc->rom) {
		gpiod_set_value_cansleep(sc->pmic_reset, 0);
		usleep_range(10000, 11000);
		gpiod_set_value_cansleep(sc->power, 1);
		usleep_range(10000, 11000);
		gpiod_set_value_cansleep(sc->reset, 0);
		usleep_range(10000, 11000);
		gpiod_set_value_cansleep(sc->warm_reset, 0);
		sc->powered = true;
		return;
	}
	usleep_range(50, 100);

	gpiod_set_value_cansleep(sc->power, 1);
	msleep(50);
	gpiod_set_value_cansleep(sc->reset, 0);
	msleep(50);
	sc->powered = true;
}

/* The link did not come back: power the modem off */
static void shannon_lost_work(struct work_struct *work)
{
	struct shannon_ctrl *sc = container_of(work, struct shannon_ctrl,
					       lost_work);

	guard(mutex)(&sc->lock);
	scoped_guard(mutex, &sc->link_lock)
		if (!sc->modem || !sc->link_lost)
			return;
	dev_err(sc->dev, "modem lost on its link, powering it off\n");
	shannon_power_off(sc);
}

/* Read the BOOT section of the image into a buffer of its own size */
static int shannon_read_boot(struct shannon_ctrl *sc, void **buf, size_t *len)
{
	struct device *dev = sc->dev;
	struct shannon_toc_entry *toc, *e = NULL;
	const struct firmware *fw;
	size_t toc_size = SHANNON_TOC_MAX * sizeof(*toc);
	u32 off, size;
	int i, ret;

	toc = kzalloc(toc_size, GFP_KERNEL);
	if (!toc)
		return -ENOMEM;

	ret = request_partial_firmware_into_buf(&fw, sc->fw_name, dev,
						toc, toc_size, 0);
	if (ret)
		goto out_toc;
	release_firmware(fw);

	if (strncmp(toc[0].name, "TOC", sizeof(toc[0].name))) {
		dev_err(dev, "no table of contents in %s\n", sc->fw_name);
		ret = -EINVAL;
		goto out_toc;
	}

	for (i = 1; i < SHANNON_TOC_MAX; i++) {
		if (!strncmp(toc[i].name, "BOOT", sizeof(toc[i].name))) {
			e = &toc[i];
			break;
		}
	}
	if (!e) {
		dev_err(dev, "no BOOT section in %s\n", sc->fw_name);
		ret = -EINVAL;
		goto out_toc;
	}

	off = le32_to_cpu(e->offset);
	size = le32_to_cpu(e->size);
	if (!size || size > SHANNON_BOOT_MAX) {
		dev_err(dev, "BOOT section size %u\n", size);
		ret = -EINVAL;
		goto out_toc;
	}

	/* PIO transfer, so any kernel memory will do */
	*buf = kvmalloc(size, GFP_KERNEL);
	if (!*buf) {
		ret = -ENOMEM;
		goto out_toc;
	}

	ret = request_partial_firmware_into_buf(&fw, sc->fw_name, dev,
						*buf, size, off);
	if (ret) {
		kvfree(*buf);
		goto out_toc;
	}
	if (fw->size != size) {
		dev_err(dev, "BOOT section: read %zu of %u bytes\n",
			fw->size, size);
		release_firmware(fw);
		kvfree(*buf);
		ret = -EIO;
		goto out_toc;
	}
	release_firmware(fw);
	*len = size;
	dev_info(dev, "BOOT section: %u bytes at 0x%x\n", size, off);

out_toc:
	kfree(toc);
	return ret;
}

/*
 * The handover block. The Pixel bootloader reports the board in /chosen/plat
 * and the IMEIs in /chosen/config, which fdt-handoff keeps; the signature is
 * a file of the device's own, beside the image.
 */
/* A value of the board, 0 when the bootloader does not give it */
static u32 shannon_plat(struct device_node *np, const char *name)
{
	u32 v = 0;

	of_property_read_u32(np, name, &v);
	return v;
}

static void shannon_handover_fill(struct shannon_ctrl *sc,
				  struct shannon_handover *hb)
{
	struct device *dev = sc->dev;
	struct device_node *np;
	const struct firmware *fw;
	const char *imei;
	char *path;

	memset(hb, 0, sizeof(*hb));
	hb->version = cpu_to_le32(1);

	np = of_find_node_by_path("/chosen/plat");
	if (np) {
		hb->platform = cpu_to_le32(shannon_plat(np, "platform"));
		hb->major = cpu_to_le32(shannon_plat(np, "major"));
		hb->minor = cpu_to_le16(shannon_plat(np, "minor"));
		hb->modem_sku = cpu_to_le32(shannon_plat(np, "modem_sku"));
		hb->modem_hw = cpu_to_le16(shannon_plat(np, "modem_hw"));
		hb->rf_sub = cpu_to_le32(shannon_plat(np, "rf_sub"));
		hb->rf_config = cpu_to_le32(shannon_plat(np, "rfid"));
		hb->product = cpu_to_le16(shannon_plat(np, "product"));
		hb->stage = cpu_to_le32(shannon_plat(np, "stage"));
		hb->variant = cpu_to_le16(shannon_plat(np, "variant"));
		of_node_put(np);
	} else {
		dev_warn(dev, "no /chosen/plat: the CP will not know the board\n");
	}

	np = of_find_node_by_path("/chosen/config");
	if (np) {
		if (!of_property_read_string(np, "imei1", &imei))
			strscpy_pad(hb->cpid[0], imei);
		if (!of_property_read_string(np, "imei2", &imei))
			strscpy_pad(hb->cpid[1], imei);
		of_node_put(np);
	}

	path = shannon_fw_path(sc->fw_name, "cpsha");
	if (path && !firmware_request_nowarn(&fw, path, dev)) {
		memcpy(hb->cpsig, fw->data, min(fw->size, sizeof(hb->cpsig) - 1));
		release_firmware(fw);
	}
	kfree(path);
}

/*
 * The endpoint appears only now, after the host trained its link long ago:
 * reset the Root Port so that it trains again, then add the modem as a
 * hotplug driver would. The Root Port's window was sized at boot for an
 * empty bus, so it is sized again for the modem's BARs.
 */
static int shannon_link_up(struct shannon_ctrl *sc, struct pci_dev **modem)
{
	struct device *dev = sc->dev;
	struct device_node *rp_np;
	struct device *rp_dev;
	struct pci_dev *rp, *pdev;
	struct shannon_handover hb;
	struct pci_bus *bus;
	int ret;

	rp_np = of_get_parent(sc->pci_np);
	rp_dev = bus_find_device(&pci_bus_type, NULL, rp_np, device_match_of_node);
	of_node_put(rp_np);
	if (!rp_dev) {
		dev_err(dev, "no Root Port for %pOF\n", sc->pci_np);
		return -ENODEV;
	}
	rp = to_pci_dev(rp_dev);
	bus = rp->subordinate;

	ret = pm_runtime_resume_and_get(&rp->dev);
	if (ret) {
		pci_err(rp, "resume: %d\n", ret);
		pci_dev_put(rp);
		return ret;
	}
	sc->rp = rp;

	shannon_handover_fill(sc, &hb);
	if (sc->rom && (!hb.cpid[0][0] || !hb.cpsig[0])) {
		memzero_explicit(&hb, sizeof(hb));
		return dev_err_probe(dev, -ENODATA, "missing modem handover\n");
	}
	shannon_shm_boot_init(sc->shm, &hb, !!sc->rom);
	memzero_explicit(&hb, sizeof(hb));

	/* The modem trains its link only while the AP holds it awake */
	gpiod_set_value_cansleep(sc->ap_wakeup, 1);
	usleep_range(5000, 6000);

	pci_cfg_access_lock(rp);
	ret = pci_bridge_secondary_bus_reset(rp);
	pci_cfg_access_unlock(rp);
	if (ret) {
		pci_err(rp, "link to the modem: %d\n", ret);
		return ret;
	}

	pci_lock_rescan_remove();
	pdev = pci_get_slot(bus, PCI_DEVFN(0, 0));
	if (pdev) {
		/* left from an earlier boot: take it off first */
		pci_stop_and_remove_bus_device(pdev);
		pci_dev_put(pdev);
	}
	if (!pci_scan_slot(bus, PCI_DEVFN(0, 0))) {
		pci_unlock_rescan_remove();
		dev_err(dev, "modem not found on %s\n", pci_name(rp));
		return -ENODEV;
	}
	pci_assign_unassigned_bridge_resources(rp);
	pcie_bus_configure_settings(bus);
	pci_bus_add_devices(bus);
	pci_unlock_rescan_remove();

	*modem = pci_get_slot(bus, PCI_DEVFN(0, 0));
	return *modem ? 0 : -ENODEV;
}

/* ROM mailbox in the reserved MSI page. The image must be 64K aligned. */
#define S5300_STAGE		0x10
#define S5300_STAGE_DONE	GENMASK(13, 0)
#define S5300_ADDR_LO		0x14
#define S5300_ADDR_HI		0x18
#define S5300_SIZE		0x1c

static int s5300_load_rom(struct shannon_ctrl *sc, struct pci_dev *modem,
			  const void *buf, size_t len)
{
	phys_addr_t addr = sc->ipc_phys + SZ_64K;
	u32 stage;
	int ret, val;

	if (modem->driver != &shannon_pci_driver)
		return -ENODEV;
	memcpy_toio(sc->shm + SZ_64K, buf, len);
	writel(lower_32_bits(addr), sc->rom + S5300_ADDR_LO);
	writel(upper_32_bits(addr), sc->rom + S5300_ADDR_HI);
	writel(len, sc->rom + S5300_SIZE);
	shannon_rom_start(modem);
	ret = readl_poll_timeout(sc->rom + S5300_STAGE, stage,
				 stage == S5300_STAGE_DONE, 10000, 2000000);
	if (ret) {
		dev_err(sc->dev, "ROM stopped at stage %#x\n", stage);
		return ret;
	}

	/* The ROM hands PCIe to the loader. Restore the endpoint's saved
	 * BARs and MSI configuration only once the loader signals wake.
	 */
	pci_save_state(sc->rp);
	pci_save_state(modem);
	pci_clear_master(modem);
	gpiod_set_value_cansleep(sc->ap_wakeup, 0);
	ret = pci_root_port_power_off_link(sc->rp);
	if (ret)
		return ret;
	ret = read_poll_timeout(gpiod_get_value_cansleep, val, val == 1,
				10000, 2000000, false, sc->cp_wakeup);
	gpiod_set_value_cansleep(sc->ap_wakeup, 1);
	usleep_range(5000, 6000);
	pci_cfg_access_lock(sc->rp);
	val = pci_bridge_secondary_bus_reset(sc->rp);
	pci_cfg_access_unlock(sc->rp);
	if (val || !pci_device_is_present(modem))
		return -ENODEV;
	pci_restore_state(modem);
	pci_set_master(modem);
	return ret;
}

static int shannon_boot(struct shannon_ctrl *sc)
{
	struct device *dev = sc->dev;
	struct pci_dev *modem;
	size_t len;
	void *buf;
	int ret, val;

	ret = shannon_read_boot(sc, &buf, &len);
	if (ret)
		return ret;

	if (sc->rom)
		writel(0, sc->rom + S5300_STAGE);
	shannon_power_on(sc);

	if (sc->rom) {
		ret = shannon_link_up(sc, &modem);
		if (ret) {
			kvfree(buf);
			goto err_off;
		}
		ret = s5300_load_rom(sc, modem, buf, len);
		kvfree(buf);
		if (ret) {
			pci_dev_put(modem);
			goto err_off;
		}
		goto stage2;
	}

	ret = spi_write(sc->spi, buf, len);
	kvfree(buf);
	if (ret) {
		dev_err(dev, "sending the boot loader: %d\n", ret);
		goto err_off;
	}

	ret = read_poll_timeout(gpiod_get_value_cansleep, val, val == 1,
				SHANNON_WAKEUP_POLL_MS * USEC_PER_MSEC,
				SHANNON_WAKEUP_TIMEOUT_MS * USEC_PER_MSEC,
				false, sc->cp_wakeup);
	if (ret) {
		dev_err(dev, "no CP2AP_WAKEUP after the boot loader\n");
		goto err_off;
	}

	ret = shannon_link_up(sc, &modem);
	if (ret)
		goto err_off;

stage2:
	ret = shannon_pci_boot(modem, sc->fw_name);
	if (!ret)
		shannon_link_pm_start(sc, modem);
	pci_dev_put(modem);
	if (ret)
		goto err_off;
	return 0;

err_off:
	shannon_power_off(sc);
	return ret;
}

static int shannon_reload_down(struct devlink *devlink, bool netns_change,
			       enum devlink_reload_action action,
			       enum devlink_reload_limit limit,
			       struct netlink_ext_ack *extack)
{
	struct shannon_ctrl *sc = *(struct shannon_ctrl **)devlink_priv(devlink);

	if (netns_change) {
		NL_SET_ERR_MSG_MOD(extack, "the modem cannot change namespaces");
		return -EOPNOTSUPP;
	}
	guard(mutex)(&sc->lock);
	shannon_power_off(sc);
	return 0;
}

static int shannon_reload_up(struct devlink *devlink,
			     enum devlink_reload_action action,
			     enum devlink_reload_limit limit,
			     u32 *actions_performed,
			     struct netlink_ext_ack *extack)
{
	struct shannon_ctrl *sc = *(struct shannon_ctrl **)devlink_priv(devlink);
	int ret;

	*actions_performed = BIT(DEVLINK_RELOAD_ACTION_DRIVER_REINIT);
	guard(mutex)(&sc->lock);
	ret = shannon_boot(sc);
	if (ret)
		NL_SET_ERR_MSG_MOD(extack, "the modem did not boot, see the kernel log");
	return ret;
}

static const struct devlink_ops shannon_devlink_ops = {
	.reload_actions = BIT(DEVLINK_RELOAD_ACTION_DRIVER_REINIT),
	.reload_down = shannon_reload_down,
	.reload_up = shannon_reload_up,
};

static void shannon_devlink_free(void *devlink)
{
	devlink_free(devlink);
}

static void shannon_put_node(void *np)
{
	of_node_put(np);
}

static int shannon_ctrl_probe(struct device *dev, struct spi_device *spi)
{
	struct shannon_ctrl *sc;
	int ret;

	sc = devm_kzalloc(dev, sizeof(*sc), GFP_KERNEL);
	if (!sc)
		return -ENOMEM;
	sc->dev = dev;
	sc->spi = spi;
	ret = devm_mutex_init(dev, &sc->lock);
	if (ret)
		return ret;

	sc->devlink = devlink_alloc(&shannon_devlink_ops, sizeof(sc), dev);
	if (!sc->devlink)
		return -ENOMEM;
	*(struct shannon_ctrl **)devlink_priv(sc->devlink) = sc;
	ret = devm_add_action_or_reset(dev, shannon_devlink_free, sc->devlink);
	if (ret)
		return ret;

	/* The modem stays off until it is booted */
	sc->power = devm_gpiod_get(dev, "enable", GPIOD_OUT_LOW);
	if (IS_ERR(sc->power))
		return dev_err_probe(dev, PTR_ERR(sc->power), "enable GPIO\n");
	sc->reset = devm_gpiod_get(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(sc->reset))
		return dev_err_probe(dev, PTR_ERR(sc->reset), "reset GPIO\n");
	sc->ap_active = devm_gpiod_get(dev, "pda-active", GPIOD_OUT_LOW);
	if (IS_ERR(sc->ap_active))
		return dev_err_probe(dev, PTR_ERR(sc->ap_active), "pda-active GPIO\n");
	sc->ap_wakeup = devm_gpiod_get(dev, "ap2cp-wakeup", GPIOD_OUT_LOW);
	if (IS_ERR(sc->ap_wakeup))
		return dev_err_probe(dev, PTR_ERR(sc->ap_wakeup), "ap2cp-wakeup GPIO\n");
	sc->dump = devm_gpiod_get_optional(dev, "dump-noti", GPIOD_OUT_LOW);
	if (IS_ERR(sc->dump))
		return dev_err_probe(dev, PTR_ERR(sc->dump), "dump-noti GPIO\n");
	sc->cp_active = devm_gpiod_get(dev, "phone-active", GPIOD_IN);
	if (IS_ERR(sc->cp_active))
		return dev_err_probe(dev, PTR_ERR(sc->cp_active), "phone-active GPIO\n");
	sc->cp_wakeup = devm_gpiod_get(dev, "cp2ap-wakeup", GPIOD_IN);
	if (IS_ERR(sc->cp_wakeup))
		return dev_err_probe(dev, PTR_ERR(sc->cp_wakeup), "cp2ap-wakeup GPIO\n");
	sc->ps_hold = devm_gpiod_get(dev, "ps-hold", GPIOD_IN);
	if (IS_ERR(sc->ps_hold))
		return dev_err_probe(dev, PTR_ERR(sc->ps_hold), "ps-hold GPIO\n");

	ret = devm_mutex_init(dev, &sc->link_lock);
	if (ret)
		return ret;
	/* cancelled when the modem is powered off, which remove does */
	INIT_DELAYED_WORK(&sc->idle_work, shannon_idle_work);
	INIT_WORK(&sc->wake_work, shannon_wake_work);
	INIT_WORK(&sc->lost_work, shannon_lost_work);
	sc->wake_irq = gpiod_to_irq(sc->cp_wakeup);
	if (sc->wake_irq < 0)
		return dev_err_probe(dev, sc->wake_irq, "cp2ap-wakeup interrupt\n");
	ret = devm_request_threaded_irq(dev, sc->wake_irq, NULL,
					shannon_cp_wakeup_irq,
					IRQF_TRIGGER_HIGH | IRQF_ONESHOT |
					IRQF_NO_AUTOEN,
					"shannon-cp2ap-wakeup", sc);
	if (ret)
		return dev_err_probe(dev, ret, "cp2ap-wakeup interrupt\n");

	sc->fw_name = SHANNON_FW_NAME;
	device_property_read_string(dev, "firmware-name", &sc->fw_name);

	sc->pci_np = of_parse_phandle(dev->of_node, "samsung,pcie-device", 0);
	if (!sc->pci_np)
		return dev_err_probe(dev, -EINVAL, "no samsung,pcie-device\n");
	ret = devm_add_action_or_reset(dev, shannon_put_node, sc->pci_np);
	if (ret)
		return ret;

	{
		struct resource res;

		ret = of_reserved_mem_region_to_resource_byname(sc->pci_np, "ipc", &res);
		if (ret)
			return dev_err_probe(dev, ret, "no ipc memory region\n");
		if (!spi && resource_size(&res) < SZ_8M)
			return dev_err_probe(dev, -EINVAL, "short S5300 IPC region\n");
		sc->ipc_phys = res.start;
		sc->shm = devm_ioremap_wc(dev, res.start, resource_size(&res));
		if (!sc->shm)
			return -ENOMEM;
	}

	if (spi) {
		spi->bits_per_word = 8;
		ret = spi_setup(spi);
		if (ret)
			return dev_err_probe(dev, ret, "SPI setup\n");
	} else {
		struct resource res;

		ret = of_reserved_mem_region_to_resource(dev->of_node, 0, &res);
		if (ret || resource_size(&res) < SZ_4K)
			return dev_err_probe(dev, ret ?: -EINVAL, "no ROM mailbox\n");
		sc->rom = devm_ioremap(dev, res.start, SZ_4K);
		if (!sc->rom)
			return -ENOMEM;
		sc->warm_reset = devm_gpiod_get(dev, "warm-reset", GPIOD_OUT_HIGH);
		if (IS_ERR(sc->warm_reset))
			return dev_err_probe(dev, PTR_ERR(sc->warm_reset), "warm reset\n");
		sc->pmic_reset = devm_gpiod_get(dev, "pmic-reset", GPIOD_OUT_HIGH);
		if (IS_ERR(sc->pmic_reset))
			return dev_err_probe(dev, PTR_ERR(sc->pmic_reset), "PMIC reset\n");
	}

	dev_set_drvdata(dev, sc);
	devlink_register(sc->devlink);
	return 0;
}

static int shannon_probe(struct spi_device *spi)
{
	return shannon_ctrl_probe(&spi->dev, spi);
}

static void shannon_remove_ctrl(struct device *dev)
{
	struct shannon_ctrl *sc = dev_get_drvdata(dev);

	devlink_unregister(sc->devlink);
	scoped_guard(mutex, &sc->lock)
		shannon_power_off(sc);
	/* powered off, nothing queues it again */
	cancel_work_sync(&sc->lost_work);
}

static void shannon_remove(struct spi_device *spi)
{
	shannon_remove_ctrl(&spi->dev);
}

/* The modem holds the link: it has to be off before the host goes down */
static void shannon_shutdown(struct spi_device *spi)
{
	struct shannon_ctrl *sc = spi_get_drvdata(spi);

	scoped_guard(mutex, &sc->lock)
		shannon_power_off(sc);
	cancel_work_sync(&sc->lost_work);
}

static const struct of_device_id shannon_of_match[] = {
	{ .compatible = "samsung,s5123" },
	{ }
};
MODULE_DEVICE_TABLE(of, shannon_of_match);

static const struct spi_device_id shannon_spi_id[] = {
	{ "s5123" },
	{ }
};
MODULE_DEVICE_TABLE(spi, shannon_spi_id);

static struct spi_driver shannon_ctrl_driver = {
	.driver = {
		.name = "shannon-ctrl",
		.of_match_table = shannon_of_match,
	},
	.id_table = shannon_spi_id,
	.probe = shannon_probe,
	.remove = shannon_remove,
	.shutdown = shannon_shutdown,
};

static int s5300_probe(struct platform_device *pdev)
{
	return shannon_ctrl_probe(&pdev->dev, NULL);
}

static void s5300_remove(struct platform_device *pdev)
{
	shannon_remove_ctrl(&pdev->dev);
}

static void s5300_shutdown(struct platform_device *pdev)
{
	struct shannon_ctrl *sc = platform_get_drvdata(pdev);

	scoped_guard(mutex, &sc->lock)
		shannon_power_off(sc);
	cancel_work_sync(&sc->lost_work);
}

static const struct of_device_id s5300_match[] = {
	{ .compatible = "samsung,s5300" },
	{ }
};
MODULE_DEVICE_TABLE(of, s5300_match);

static struct platform_driver s5300_driver = {
	.driver = {
		.name = "shannon-s5300",
		.of_match_table = s5300_match,
	},
	.probe = s5300_probe,
	.remove = s5300_remove,
	.shutdown = s5300_shutdown,
};

static int __init shannon_init(void)
{
	int ret;

	ret = pci_register_driver(&shannon_pci_driver);
	if (ret)
		return ret;
	ret = spi_register_driver(&shannon_ctrl_driver);
	if (!ret) {
		ret = platform_driver_register(&s5300_driver);
		if (ret)
			spi_unregister_driver(&shannon_ctrl_driver);
	}
	if (ret)
		pci_unregister_driver(&shannon_pci_driver);
	return ret;
}
module_init(shannon_init);

static void __exit shannon_exit(void)
{
	platform_driver_unregister(&s5300_driver);
	spi_unregister_driver(&shannon_ctrl_driver);
	pci_unregister_driver(&shannon_pci_driver);
}
module_exit(shannon_exit);

MODULE_DESCRIPTION("Samsung Shannon modem control");
MODULE_LICENSE("GPL");
MODULE_FIRMWARE(SHANNON_FW_NAME);
