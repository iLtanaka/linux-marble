// SPDX-License-Identifier: GPL-2.0-only
/*
 * The gs101 Always-on Compute (AoC) subsystem, as a remote processor.
 *
 * The AoC's firmware image is a signed header followed by its body. The
 * application processor powers the subsystem on, copies the body to the
 * carveout the firmware runs from, maps the regions the header's table asks
 * for into the AoC's System MMU, has the Google Security Anchor (GSA)
 * authenticate the image, leaves the firmware its parameters and has it
 * started. The firmware then publishes its control block where the
 * parameters were.
 */

#include <linux/delay.h>
#include <linux/firmware.h>
#include <linux/firmware/google/gs101-gsa.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iommu.h>
#include <linux/ioport.h>
#include <linux/iopoll.h>
#include <linux/mailbox_client.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_reserved_mem.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/random.h>
#include <linux/remoteproc.h>
#include <linux/rpmsg/gs101_aoc.h>
#include <linux/slab.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>
#include <linux/soc/samsung/exynos-pmu.h>
#include <linux/sys_soc.h>
#include <linux/unaligned.h>

/* The power request register, and where the subsystem acknowledges it */
#define AOC_REQ				0x0
#define AOC_REQ_ACK			0x40
#define AOC_REQ_TIMEOUT_US		(2 * USEC_PER_SEC)

/* The signed header in front of the image */
#define AOC_AUTH_HEADER_SIZE		4096
#define AOC_AUTH_MAGIC			0x00434f41
#define AOC_AUTH_HDR_OFFSET		1024	/* after signature and key */

/* The image's own header, at the start of its body */
#define AOC_SUPERBIN_MAGIC		0xaabbccdd

/* An entry of the header's table of regions to map for the AoC */
#define AOC_IOMMU_VA(e)			((u64)((e) & GENMASK_ULL(19, 0)) << 12)
#define AOC_IOMMU_PA(e)			((u64)(((e) >> 20) & GENMASK_ULL(23, 0)) << 12)
#define AOC_IOMMU_SIZE(e)		((u64)(((e) >> 44) & GENMASK_ULL(19, 0)) << 12)

/* The parameters the firmware reads at boot */
#define AOC_PARAM_MAGIC			0x0a0cda7a

enum aoc_param {
	AOC_PARAM_BOARD_ID = 0x1001,
	AOC_PARAM_BOARD_REV = 0x1002,
	AOC_PARAM_SRAM_REPAIRED = 0x1003,
	AOC_PARAM_CARVEOUT_ADDR = 0x1005,
	AOC_PARAM_CARVEOUT_SIZE = 0x1006,
	AOC_PARAM_SENSOR_HEAP_ADDR = 0x1007,
	AOC_PARAM_SENSOR_HEAP_SIZE = 0x1008,
	AOC_PARAM_FORCE_VNOM = 0x1009,
	AOC_PARAM_DISABLE_MM = 0x100a,
	AOC_PARAM_ENABLE_UART = 0x100b,
	AOC_PARAM_PLAYBACK_HEAP_ADDR = 0x100c,
	AOC_PARAM_PLAYBACK_HEAP_SIZE = 0x100d,
	AOC_PARAM_CAPTURE_HEAP_ADDR = 0x100e,
	AOC_PARAM_CAPTURE_HEAP_SIZE = 0x100f,
	AOC_PARAM_FORCE_ULTRASONIC = 0x1010,
	AOC_PARAM_RAND_SEED = 0x1011,
	AOC_PARAM_CHIP_REVISION = 0x1012,
	AOC_PARAM_CHIP_TYPE = 0x1013,
	AOC_PARAM_GNSS_TYPE = 0x1014,
	AOC_PARAM_VOLTE_RELEASE_MIF = 0x1015,
	AOC_PARAM_CHIP_PRODUCT_ID = 0x1016,
	AOC_PARAM_WIFI_CHIP = 0x1017,
};

/* Buffers the firmware shares with clients, at the top of the carveout */
#define AOC_SENSOR_HEAP_SIZE		SZ_4M
#define AOC_PLAYBACK_HEAP_SIZE		SZ_16K
#define AOC_CAPTURE_HEAP_SIZE		SZ_64K

/* Once up, the firmware publishes its control block. */
#define AOC_ONLINE_TIMEOUT_US		(5 * USEC_PER_SEC)

#define AOC_MAX_DOORBELLS		48

/* Optional stage-2 MPU, in BLK_AOC */
#define AOC_S2MPU_CTRL0			0x0

/* The AoC's watchdog, in its power control unit */
#define AOC_PCU				0xb00000
#define AOC_PCU_WDT_CTRL		0x3000
#define AOC_PCU_WDT_CTRL_KEY_ENABLED	BIT(2)
#define AOC_PCU_WDT_CTRL_RESET		0x3f
#define AOC_PCU_WDT_KEY			0x3004
#define AOC_PCU_WDT_KEY_UNLOCK		0xa55aa55a
#define AOC_PCU_WDT_VALUE		0x3008
/* 4100 ticks are 1 ms. */
#define AOC_PCU_WDT_100MS		(4100 * 100)

/* The PMU's view of the AoC: this bit is clear once the AoC is in reset. */
#define AOC_PMU_RUNNING			BIT(4)
#define AOC_RESET_TIMEOUT_US		USEC_PER_SEC

/* The sensors behind the AoC stay unpowered this long between runs. */
#define AOC_SENSORS_OFF_MS		150

static const char * const gs101_aoc_sensor_supplies[] = {
	"sensors-1v8", "sensors-3v3",
};

/* Product IDs, as the chip ID block reports them */
#define GS101_PRODUCT_ID		0x09845000
#define GS201_PRODUCT_ID		0x09855000

struct gs101_aoc_soc {
	u32 product_id;
	bool force_vnom;
	bool cycle_sensors;
	bool pm_runtime_iommu;
};

struct aoc_auth_header {
	__le32 magic;
	__le32 generation;
	__le32 rollback_info;
	__le32 length;
	u8 flags[16];
	/* hash, then chip ID, auth config and image config */
} __packed;

struct aoc_image_config {
	__le32 version;
	__le32 fw_start;
	__le32 fw_size;
	__le32 privilege_level;
	__le16 bl_offset;
	__le16 bl_size;
	__le16 iommu_offset;
	__le16 iommu_size;
} __packed;

#define AOC_IMAGE_CONFIG_SIZE		256

struct aoc_superbin_header {
	__le32 magic;
	__le32 release_type;
	__le32 reserved;
	__le32 image_size;
	__le32 bootloader_low;
	__le32 bootloader_high;
	__le32 bootloader_offset;
	__le32 bootloader_size;
	__le32 uuid_table_offset;
	__le32 uuid_table_size;
	u8 version_prefix[8];
	u8 version_string[64];
} __packed;

struct aoc_iommu_region {
	u64 va;
	phys_addr_t pa;
	size_t size;
};

/**
 * struct gs101_aoc - the AoC's driver data.
 * @dev:		the AoC's device.
 * @soc:		what differs between SoCs.
 * @rproc:		its remote processor.
 * @req:		the power request register.
 * @blk:		the subsystem's own registers.
 * @pcu:		the power control unit's registers.
 * @s2mpu:		the AoC's S2MPU, opened at power on where no hypervisor
 *			manages it.
 * @pmu:		the PMU, which reports the AoC's reset.
 * @pmu_offset:		where, in the PMU.
 * @gsa:		the GSA that authenticates and starts its firmware.
 * @sensors:		the supplies of the sensors attached to the AoC.
 * @sensors_cycled:	the sensor supplies were cycled before the first run.
 * @carveout_pa:	where the carveout is.
 * @carveout_size:	how large.
 * @carveout:		the carveout, mapped.
 * @aoc_dram:		the carveout's address for the AoC.
 * @board_id:		the board's identifier for the firmware.
 * @board_rev:		the board's revision for the firmware.
 * @header:		the loaded image's signed header.
 * @regions:		the regions to map for the AoC.
 * @num_regions:	how many.
 * @ipc_offset:		where the parameters and the control block are, in
 *			the carveout.
 * @loaded:		the GSA holds the image.
 * @num_doorbells:	how many doorbells the device tree gives.
 * @cl:			the doorbells' clients.
 * @chans:		the doorbells.
 * @doorbells:		how many doorbells the AoC rang.
 * @services:		its services, as rpmsg devices.
 * @wdt_irq:		the AoC's watchdog interrupt, enabled while it runs.
 * @wdt_armed:		the watchdog interrupt is enabled.
 */
struct gs101_aoc {
	struct device *dev;
	const struct gs101_aoc_soc *soc;
	struct rproc *rproc;
	void __iomem *req;
	void __iomem *blk;
	void __iomem *pcu;
	void __iomem *s2mpu;
	struct regmap *pmu;
	u32 pmu_offset;
	struct gs101_gsa *gsa;
	struct regulator_bulk_data sensors[ARRAY_SIZE(gs101_aoc_sensor_supplies)];
	bool sensors_cycled;
	phys_addr_t carveout_pa;
	size_t carveout_size;
	void *carveout;
	u64 aoc_dram;
	u32 board_id;
	u32 board_rev;
	void *header;
	struct aoc_iommu_region *regions;
	unsigned int num_regions;
	u32 ipc_offset;
	bool loaded;
	unsigned int num_doorbells;
	struct mbox_client cl[AOC_MAX_DOORBELLS];
	struct mbox_chan *chans[AOC_MAX_DOORBELLS];
	atomic_t doorbells;
	struct rproc_subdev *services;
	int wdt_irq;
	atomic_t wdt_armed;
};

static const struct aoc_image_config *
aoc_image_config(const struct firmware *fw)
{
	const struct aoc_auth_header *hdr =
		(const void *)(fw->data + AOC_AUTH_HDR_OFFSET);
	/* The hash grew from 32 to 64 bytes in the second generation. */
	size_t hash = le32_to_cpu(hdr->generation) == 2 ? 64 : 32;

	return (const void *)((const u8 *)(hdr + 1) + hash + 32 + 256);
}

static int gs101_aoc_sanity_check(struct rproc *rproc,
				  const struct firmware *fw)
{
	struct gs101_aoc *aoc = rproc->priv;
	const struct aoc_auth_header *hdr;
	const struct aoc_superbin_header *sb;
	const struct aoc_image_config *cfg;
	u32 gen, image_size;

	if (fw->size < AOC_AUTH_HEADER_SIZE + sizeof(*sb))
		return -EINVAL;

	hdr = (const void *)(fw->data + AOC_AUTH_HDR_OFFSET);
	gen = le32_to_cpu(hdr->generation);
	if (le32_to_cpu(hdr->magic) != AOC_AUTH_MAGIC || (gen != 1 && gen != 2)) {
		dev_err(aoc->dev, "the image is not signed\n");
		return -EINVAL;
	}

	cfg = aoc_image_config(fw);
	if (le32_to_cpu(cfg->fw_start) != aoc->carveout_pa ||
	    le32_to_cpu(cfg->fw_size) > aoc->carveout_size) {
		dev_err(aoc->dev, "the image is for %#x+%#x, not the carveout\n",
			le32_to_cpu(cfg->fw_start), le32_to_cpu(cfg->fw_size));
		return -EINVAL;
	}
	if (le16_to_cpu(cfg->iommu_offset) + le16_to_cpu(cfg->iommu_size) >
	    AOC_IMAGE_CONFIG_SIZE || le16_to_cpu(cfg->iommu_size) % 8) {
		dev_err(aoc->dev, "bad region table\n");
		return -EINVAL;
	}

	sb = (const void *)(fw->data + AOC_AUTH_HEADER_SIZE);
	image_size = le32_to_cpu(sb->image_size);
	if (le32_to_cpu(sb->magic) != AOC_SUPERBIN_MAGIC ||
	    fw->size - AOC_AUTH_HEADER_SIZE > image_size ||
	    image_size + sizeof(struct gs101_aoc_control_block) >
	    aoc->carveout_size) {
		dev_err(aoc->dev, "bad image\n");
		return -EINVAL;
	}

	return 0;
}

/* Take the region table, refusing any region of the kernel's own memory. */
static int gs101_aoc_parse_regions(struct gs101_aoc *aoc,
				   const struct firmware *fw)
{
	const struct aoc_image_config *cfg = aoc_image_config(fw);
	unsigned int i, n = le16_to_cpu(cfg->iommu_size) / 8;
	const u8 *table = (const u8 *)cfg + le16_to_cpu(cfg->iommu_offset);
	struct aoc_iommu_region *r;

	r = devm_kcalloc(aoc->dev, n, sizeof(*r), GFP_KERNEL);
	if (!r)
		return -ENOMEM;

	aoc->aoc_dram = 0;
	for (i = 0; i < n; i++) {
		u64 e = get_unaligned_le64(table + 8 * i);

		r[i].va = AOC_IOMMU_VA(e);
		r[i].pa = AOC_IOMMU_PA(e);
		r[i].size = AOC_IOMMU_SIZE(e);

		if (!r[i].size ||
		    region_intersects(r[i].pa, r[i].size, IORESOURCE_SYSTEM_RAM,
				      IORES_DESC_NONE) != REGION_DISJOINT) {
			dev_err(aoc->dev, "refusing to map %pa+%#zx for the AoC\n",
				&r[i].pa, r[i].size);
			return -EINVAL;
		}

		if (r[i].pa == aoc->carveout_pa)
			aoc->aoc_dram = r[i].va;
	}

	if (!aoc->aoc_dram) {
		dev_err(aoc->dev, "the image does not map the carveout\n");
		return -EINVAL;
	}

	if (aoc->regions)
		devm_kfree(aoc->dev, aoc->regions);
	aoc->regions = r;
	aoc->num_regions = n;
	return 0;
}

static int gs101_aoc_load(struct rproc *rproc, const struct firmware *fw)
{
	struct gs101_aoc *aoc = rproc->priv;
	const struct aoc_superbin_header *sb =
		(const void *)(fw->data + AOC_AUTH_HEADER_SIZE);
	int ret;

	ret = gs101_aoc_parse_regions(aoc, fw);
	if (ret)
		return ret;

	kfree(aoc->header);
	aoc->header = kmemdup(fw->data, AOC_AUTH_HEADER_SIZE, GFP_KERNEL);
	if (!aoc->header)
		return -ENOMEM;

	aoc->ipc_offset = le32_to_cpu(sb->image_size);

	dev_info(aoc->dev, "firmware %.64s\n", sb->version_string);

	memcpy(aoc->carveout, fw->data + AOC_AUTH_HEADER_SIZE,
	       fw->size - AOC_AUTH_HEADER_SIZE);
	/* The carveout is write-combining: finish the copy before the GSA reads it. */
	wmb();

	return 0;
}

static u32 gs101_aoc_chip_revision(void)
{
	static const struct soc_device_attribute aoc_revs[] = {
		{ .soc_id = "GS101", .revision = "10", .data = (void *)0x10 },
		{ .soc_id = "GS101", .revision = "11", .data = (void *)0x11 },
		{ .soc_id = "GS101", .revision = "20", .data = (void *)0x20 },
		{ .soc_id = "GS201", .revision = "10", .data = (void *)0x10 },
		{ .soc_id = "GS201", .revision = "11", .data = (void *)0x11 },
		{ .soc_id = "GS201", .revision = "20", .data = (void *)0x20 },
		{ }
	};
	const struct soc_device_attribute *m = soc_device_match(aoc_revs);

	return m ? (uintptr_t)m->data : 0;
}

static void gs101_aoc_write_params(struct gs101_aoc *aoc)
{
	u64 top = aoc->aoc_dram + aoc->carveout_size;
	u64 sensor = top - AOC_SENSOR_HEAP_SIZE;
	u64 playback = sensor - AOC_PLAYBACK_HEAP_SIZE;
	u64 capture = playback - AOC_CAPTURE_HEAP_SIZE;
	const u32 params[][2] = {
		{ AOC_PARAM_BOARD_ID, aoc->board_id },
		{ AOC_PARAM_BOARD_REV, aoc->board_rev },
		{ AOC_PARAM_SRAM_REPAIRED, 0 },
		{ AOC_PARAM_CARVEOUT_ADDR, aoc->carveout_pa },
		{ AOC_PARAM_CARVEOUT_SIZE, aoc->carveout_size },
		{ AOC_PARAM_SENSOR_HEAP_ADDR, sensor },
		{ AOC_PARAM_SENSOR_HEAP_SIZE, AOC_SENSOR_HEAP_SIZE },
		{ AOC_PARAM_PLAYBACK_HEAP_ADDR, playback },
		{ AOC_PARAM_PLAYBACK_HEAP_SIZE, AOC_PLAYBACK_HEAP_SIZE },
		{ AOC_PARAM_CAPTURE_HEAP_ADDR, capture },
		{ AOC_PARAM_CAPTURE_HEAP_SIZE, AOC_CAPTURE_HEAP_SIZE },
		{ AOC_PARAM_FORCE_VNOM, aoc->soc->force_vnom },
		{ AOC_PARAM_DISABLE_MM, 0 },
		{ AOC_PARAM_ENABLE_UART, 0 },
		{ AOC_PARAM_FORCE_ULTRASONIC, 0 },
		{ AOC_PARAM_RAND_SEED, get_random_u32() },
		{ AOC_PARAM_CHIP_REVISION, gs101_aoc_chip_revision() },
		{ AOC_PARAM_CHIP_TYPE, 0 },
		{ AOC_PARAM_GNSS_TYPE, 0 },
		{ AOC_PARAM_VOLTE_RELEASE_MIF, 0 },
		{ AOC_PARAM_CHIP_PRODUCT_ID, aoc->soc->product_id },
		{ AOC_PARAM_WIFI_CHIP, 0 },
	};
	u32 *p = aoc->carveout + aoc->ipc_offset;
	unsigned int i, n = ARRAY_SIZE(params);

	/* magic, count, length, then each parameter as key, size, value */
	*p++ = AOC_PARAM_MAGIC;
	*p++ = n;
	*p++ = 12 + n * 12;
	for (i = 0; i < n; i++) {
		*p++ = params[i][0];
		*p++ = sizeof(u32);
		*p++ = params[i][1];
	}

	/* Write-combining again: done before the firmware starts. */
	wmb();
}

static void gs101_aoc_unmap(struct gs101_aoc *aoc, unsigned int n)
{
	while (n--)
		iommu_unmap(aoc->rproc->domain, aoc->regions[n].va,
			    aoc->regions[n].size);
}

static int gs101_aoc_map(struct gs101_aoc *aoc)
{
	unsigned int i;
	int ret;

	for (i = 0; i < aoc->num_regions; i++) {
		struct aoc_iommu_region *r = &aoc->regions[i];

		ret = iommu_map(aoc->rproc->domain, r->va, r->pa, r->size,
				IOMMU_READ | IOMMU_WRITE, GFP_KERNEL);
		if (ret) {
			dev_err(aoc->dev, "mapping %pa+%#zx at %#llx: %d\n",
				&r->pa, r->size, r->va, ret);
			gs101_aoc_unmap(aoc, i);
			return ret;
		}
	}

	return 0;
}

static int gs101_aoc_prepare(struct rproc *rproc)
{
	struct gs101_aoc *aoc = rproc->priv;
	u32 ack;
	int ret;

	/*
	 * Sensor rails can stay on across a warm reboot, leaving the I3C
	 * sensors in their prior AoC state; cycle them before the first run.
	 */
	if (aoc->soc->cycle_sensors && !aoc->sensors_cycled) {
		aoc->sensors_cycled = true;
		if (regulator_is_enabled(aoc->sensors[0].consumer) > 0 ||
		    regulator_is_enabled(aoc->sensors[1].consumer) > 0) {
			ret = regulator_bulk_enable(ARRAY_SIZE(aoc->sensors),
						    aoc->sensors);
			if (!ret) {
				regulator_bulk_disable(ARRAY_SIZE(aoc->sensors),
						       aoc->sensors);
				msleep(AOC_SENSORS_OFF_MS);
			}
		}
	}

	/* The firmware looks for its sensors as it comes up. */
	ret = regulator_bulk_enable(ARRAY_SIZE(aoc->sensors), aoc->sensors);
	if (ret) {
		dev_err(aoc->dev, "the sensors did not power on: %d\n", ret);
		return ret;
	}

	writel(1, aoc->req + AOC_REQ);
	ret = readl_poll_timeout(aoc->req + AOC_REQ_ACK, ack, ack, 1000,
				 AOC_REQ_TIMEOUT_US);
	if (ret) {
		dev_err(aoc->dev, "the subsystem did not power on\n");
		goto err_power_off;
	}

	/*
	 * Without a hypervisor managing the AoC's S2MPU, open CTRL0 once
	 * BLK_AOC is powered on.
	 */
	if (aoc->s2mpu)
		writel(0, aoc->s2mpu + AOC_S2MPU_CTRL0);

	if (aoc->soc->pm_runtime_iommu) {
		ret = pm_runtime_resume_and_get(aoc->dev);
		if (ret) {
			dev_err(aoc->dev, "IOMMU resume failed: %d\n", ret);
			goto err_power_off;
		}
	}

	return 0;

err_power_off:
	writel(0, aoc->req + AOC_REQ);
	regulator_bulk_disable(ARRAY_SIZE(aoc->sensors), aoc->sensors);
	return ret;
}

static int gs101_aoc_unprepare(struct rproc *rproc)
{
	struct gs101_aoc *aoc = rproc->priv;

	if (aoc->soc->pm_runtime_iommu)
		pm_runtime_put_sync(aoc->dev);

	writel(0, aoc->req + AOC_REQ);

	/* Power-cycle the sensors between runs, as Google's driver does. */
	regulator_bulk_disable(ARRAY_SIZE(aoc->sensors), aoc->sensors);
	msleep(AOC_SENSORS_OFF_MS);
	return 0;
}

static void gs101_aoc_unload(struct gs101_aoc *aoc)
{
	if (!aoc->loaded)
		return;

	/* The GSA keeps a loaded image until it is told to drop it. */
	if (gs101_gsa_aoc_hwmgr_unload(aoc->gsa))
		dev_err(aoc->dev, "the GSA kept the image\n");
	aoc->loaded = false;
}

/*
 * Put the AoC back in reset, so that it can run an image again: let its
 * watchdog expire, which the APM handles by resetting the subsystem.
 */
static int gs101_aoc_reset(struct gs101_aoc *aoc)
{
	void __iomem *pcu = aoc->pcu;
	u32 val;
	int ret;

	writel(AOC_PCU_WDT_KEY_UNLOCK, pcu + AOC_PCU_WDT_KEY);
	if (!(readl(pcu + AOC_PCU_WDT_CTRL) & AOC_PCU_WDT_CTRL_KEY_ENABLED))
		dev_warn(aoc->dev, "the watchdog did not unlock\n");
	writel(AOC_PCU_WDT_100MS, pcu + AOC_PCU_WDT_VALUE);
	writel(AOC_PCU_WDT_CTRL_RESET, pcu + AOC_PCU_WDT_CTRL);

	ret = regmap_read_poll_timeout(aoc->pmu, aoc->pmu_offset, val,
				       !(val & AOC_PMU_RUNNING), 10000,
				       AOC_RESET_TIMEOUT_US);
	if (ret)
		dev_err(aoc->dev, "the AoC did not reset (%#x)\n", val);

	return ret;
}

/* Stop the AoC, have its image dropped and put it back in reset. */
static int gs101_aoc_shutdown(struct gs101_aoc *aoc)
{
	int ret, err;

	ret = gs101_gsa_aoc_hwmgr_cmd(aoc->gsa, GS101_GSA_AOC_SHUTDOWN, NULL);
	if (ret)
		dev_err(aoc->dev, "the GSA did not stop the AoC: %d\n", ret);

	gs101_aoc_unload(aoc);

	err = gs101_aoc_reset(aoc);
	return ret ?: err;
}

static int gs101_aoc_start(struct rproc *rproc)
{
	struct gs101_aoc *aoc = rproc->priv;
	struct gs101_aoc_control_block *cb = aoc->carveout + aoc->ipc_offset;
	u32 state, magic;
	int ret;

	ret = gs101_aoc_map(aoc);
	if (ret)
		return ret;

	ret = gs101_gsa_aoc_load(aoc->gsa, aoc->header, AOC_AUTH_HEADER_SIZE,
				 aoc->carveout_pa);
	if (ret) {
		dev_err(aoc->dev, "the GSA refused the image: %d\n", ret);
		goto err_unmap;
	}
	aoc->loaded = true;

	gs101_aoc_write_params(aoc);

	atomic_set(&aoc->doorbells, 0);
	ret = gs101_gsa_aoc_hwmgr_cmd(aoc->gsa, GS101_GSA_AOC_START, &state);
	if (ret) {
		dev_err(aoc->dev, "the GSA did not start the AoC: %d\n", ret);
		goto err_unload;
	}
	dev_info(aoc->dev, "started, state %u\n", state);

	ret = read_poll_timeout(READ_ONCE, magic, magic == GS101_AOC_CONTROL_MAGIC,
				10000, AOC_ONLINE_TIMEOUT_US, false, cb->magic);
	if (ret) {
		dev_err(aoc->dev, "no control block (magic %#x, %d doorbells)\n",
			magic, atomic_read(&aoc->doorbells));
		goto err_stop;
	}

	dev_info(aoc->dev, "online: firmware %.48s, %u services, %d doorbells\n",
		 cb->fw_version_name, cb->services,
		 atomic_read(&aoc->doorbells));
	atomic_set(&aoc->wdt_armed, 1);
	enable_irq(aoc->wdt_irq);
	return 0;

err_stop:
	gs101_aoc_shutdown(aoc);
	goto err_unmap;
err_unload:
	gs101_aoc_unload(aoc);
err_unmap:
	gs101_aoc_unmap(aoc, aoc->num_regions);
	return ret;
}

static int gs101_aoc_stop(struct rproc *rproc)
{
	struct gs101_aoc *aoc = rproc->priv;
	int ret;

	/*
	 * The reset below lets the watchdog expire, which the APM handles:
	 * mask it here. A watchdog that fired left it masked already.
	 */
	if (atomic_xchg(&aoc->wdt_armed, 0))
		disable_irq(aoc->wdt_irq);

	ret = gs101_aoc_shutdown(aoc);
	gs101_aoc_unmap(aoc, aoc->num_regions);
	return ret;
}

static const struct rproc_ops gs101_aoc_ops = {
	.prepare = gs101_aoc_prepare,
	.unprepare = gs101_aoc_unprepare,
	.start = gs101_aoc_start,
	.stop = gs101_aoc_stop,
	.sanity_check = gs101_aoc_sanity_check,
	.load = gs101_aoc_load,
};

static irqreturn_t gs101_aoc_watchdog(int irq, void *data)
{
	struct gs101_aoc *aoc = data;

	if (atomic_xchg(&aoc->wdt_armed, 0))
		disable_irq_nosync(irq);
	rproc_report_crash(aoc->rproc, RPROC_WATCHDOG);
	return IRQ_HANDLED;
}

static void gs101_aoc_doorbell(struct mbox_client *cl, void *msg)
{
	struct gs101_aoc *aoc = dev_get_drvdata(cl->dev);

	atomic_inc(&aoc->doorbells);
	gs101_aoc_rpmsg_doorbell(aoc->services, cl - aoc->cl);
}

static void *gs101_aoc_ipc(struct device *dev, size_t *size)
{
	struct gs101_aoc *aoc = dev_get_drvdata(dev);

	*size = aoc->carveout_size - aoc->ipc_offset;
	return aoc->carveout + aoc->ipc_offset;
}

static int gs101_aoc_ring(struct device *dev, unsigned int doorbell)
{
	struct gs101_aoc *aoc = dev_get_drvdata(dev);
	int ret;

	if (doorbell >= aoc->num_doorbells)
		return -EINVAL;

	ret = mbox_send_message(aoc->chans[doorbell], NULL);
	return ret < 0 ? ret : 0;
}

static const struct gs101_aoc_rpmsg_ops gs101_aoc_rpmsg_ops = {
	.ipc = gs101_aoc_ipc,
	.ring = gs101_aoc_ring,
};

static void gs101_aoc_remove_services(void *data)
{
	struct gs101_aoc *aoc = data;

	rproc_remove_subdev(aoc->rproc, aoc->services);
	gs101_aoc_rpmsg_destroy_subdev(aoc->services);
}

static void gs101_aoc_free_doorbells(void *data)
{
	struct gs101_aoc *aoc = data;
	unsigned int i;

	for (i = 0; i < aoc->num_doorbells; i++)
		if (!IS_ERR_OR_NULL(aoc->chans[i]))
			mbox_free_channel(aoc->chans[i]);
}

static int gs101_aoc_request_doorbells(struct gs101_aoc *aoc)
{
	int count;
	unsigned int i;

	count = of_count_phandle_with_args(aoc->dev->of_node, "mboxes",
					   "#mbox-cells");
	if (count <= 0 || count > AOC_MAX_DOORBELLS)
		return dev_err_probe(aoc->dev, count < 0 ? count : -EINVAL,
				     "bad doorbell count %d\n", count);
	aoc->num_doorbells = count;

	for (i = 0; i < aoc->num_doorbells; i++) {
		aoc->cl[i].dev = aoc->dev;
		aoc->cl[i].rx_callback = gs101_aoc_doorbell;
		aoc->chans[i] = mbox_request_channel(&aoc->cl[i], i);
		if (IS_ERR(aoc->chans[i])) {
			int ret = PTR_ERR(aoc->chans[i]);

			gs101_aoc_free_doorbells(aoc);
			return dev_err_probe(aoc->dev, ret,
					     "Failed to get doorbell %u\n", i);
		}
	}

	return devm_add_action_or_reset(aoc->dev, gs101_aoc_free_doorbells,
					aoc);
}

static void gs101_aoc_free_header(void *data)
{
	struct gs101_aoc *aoc = data;

	kfree(aoc->header);
}

static int gs101_aoc_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	const char *fw_name = "aoc.bin";
	struct reserved_mem *rmem;
	struct device_node *np;
	struct gs101_aoc *aoc;
	struct rproc *rproc;
	unsigned int i;
	int irq, ret;

	of_property_read_string(dev->of_node, "firmware-name", &fw_name);

	rproc = devm_rproc_alloc(dev, dev_name(dev), &gs101_aoc_ops, fw_name,
				 sizeof(*aoc));
	if (!rproc)
		return -ENOMEM;

	aoc = rproc->priv;
	aoc->dev = dev;
	aoc->soc = device_get_match_data(dev);
	aoc->rproc = rproc;
	platform_set_drvdata(pdev, aoc);

	rproc->has_iommu = true;
	rproc->auto_boot = false;

	ret = devm_add_action_or_reset(dev, gs101_aoc_free_header, aoc);
	if (ret)
		return ret;

	if (of_property_read_u32(dev->of_node, "google,board-id",
				 &aoc->board_id) ||
	    of_property_read_u32(dev->of_node, "google,board-rev",
				 &aoc->board_rev))
		return dev_err_probe(dev, -EINVAL, "no board identity\n");

	for (i = 0; i < ARRAY_SIZE(aoc->sensors); i++)
		aoc->sensors[i].supply = gs101_aoc_sensor_supplies[i];
	ret = devm_regulator_bulk_get(dev, ARRAY_SIZE(aoc->sensors),
				      aoc->sensors);
	if (ret)
		return dev_err_probe(dev, ret, "no sensor supplies\n");

	aoc->req = devm_platform_ioremap_resource_byname(pdev, "req");
	if (IS_ERR(aoc->req))
		return PTR_ERR(aoc->req);

	if (platform_get_resource_byname(pdev, IORESOURCE_MEM, "pcu")) {
		aoc->pcu = devm_platform_ioremap_resource_byname(pdev, "pcu");
		if (IS_ERR(aoc->pcu))
			return PTR_ERR(aoc->pcu);
	} else {
		aoc->blk = devm_platform_ioremap_resource_byname(pdev, "aoc");
		if (IS_ERR(aoc->blk))
			return PTR_ERR(aoc->blk);
		aoc->pcu = aoc->blk + AOC_PCU;
	}

	if (platform_get_resource_byname(pdev, IORESOURCE_MEM, "s2mpu")) {
		aoc->s2mpu = devm_platform_ioremap_resource_byname(pdev,
								   "s2mpu");
		if (IS_ERR(aoc->s2mpu))
			return PTR_ERR(aoc->s2mpu);
	}

	aoc->pmu = exynos_get_pmu_regmap_by_phandle(dev->of_node,
						    "samsung,pmu-syscon");
	if (IS_ERR(aoc->pmu))
		return dev_err_probe(dev, PTR_ERR(aoc->pmu), "no PMU\n");
	if (of_property_read_u32_index(dev->of_node, "samsung,pmu-syscon", 1,
				       &aoc->pmu_offset))
		return dev_err_probe(dev, -EINVAL, "no PMU offset\n");

	np = of_parse_phandle(dev->of_node, "memory-region", 0);
	if (!np)
		return dev_err_probe(dev, -EINVAL, "no carveout\n");
	rmem = of_reserved_mem_lookup(np);
	of_node_put(np);
	if (!rmem)
		return dev_err_probe(dev, -EINVAL, "no carveout\n");
	aoc->carveout_pa = rmem->base;
	aoc->carveout_size = rmem->size;
	aoc->carveout = devm_memremap(dev, rmem->base, rmem->size,
				      MEMREMAP_WC);
	if (IS_ERR(aoc->carveout))
		return PTR_ERR(aoc->carveout);

	aoc->gsa = devm_gs101_gsa_get_by_phandle(dev, "google,gsa");
	if (IS_ERR(aoc->gsa))
		return dev_err_probe(dev, PTR_ERR(aoc->gsa), "no GSA\n");

	aoc->services = gs101_aoc_rpmsg_create_subdev(dev, &gs101_aoc_rpmsg_ops);
	if (IS_ERR(aoc->services))
		return PTR_ERR(aoc->services);
	rproc_add_subdev(rproc, aoc->services);
	ret = devm_add_action_or_reset(dev, gs101_aoc_remove_services, aoc);
	if (ret)
		return ret;

	ret = gs101_aoc_request_doorbells(aoc);
	if (ret)
		return ret;

	irq = platform_get_irq_byname(pdev, "watchdog");
	if (irq < 0)
		return irq;
	aoc->wdt_irq = irq;
	ret = devm_request_irq(dev, irq, gs101_aoc_watchdog, IRQF_NO_AUTOEN,
			       "aoc-watchdog", aoc);
	if (ret)
		return ret;

	if (aoc->soc->pm_runtime_iommu) {
		ret = devm_pm_runtime_enable(dev);
		if (ret)
			return ret;
	}

	return devm_rproc_add(dev, rproc);
}

static const struct gs101_aoc_soc gs101_aoc_soc = {
	.product_id = GS101_PRODUCT_ID,
};

static const struct gs101_aoc_soc gs201_aoc_soc = {
	.product_id = GS201_PRODUCT_ID,
	.force_vnom = true,
	.cycle_sensors = true,
	.pm_runtime_iommu = true,
};

static const struct of_device_id gs101_aoc_match[] = {
	{ .compatible = "google,gs101-aoc", .data = &gs101_aoc_soc },
	{ .compatible = "google,gs201-aoc", .data = &gs201_aoc_soc },
	{ }
};
MODULE_DEVICE_TABLE(of, gs101_aoc_match);

static struct platform_driver gs101_aoc_driver = {
	.probe = gs101_aoc_probe,
	.driver = {
		.name = "gs101-aoc",
		.of_match_table = gs101_aoc_match,
	},
};
module_platform_driver(gs101_aoc_driver);

MODULE_DESCRIPTION("gs101 Always-on Compute (AoC) remote processor");
MODULE_LICENSE("GPL");
