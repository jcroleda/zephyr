/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 Analog Devices, Inc.
 * SPDX-License-Identifier: Apache-2.0
 */

#define DT_DRV_COMPAT alif_ensemble_cmp

#include <errno.h>
#include <stdint.h>

#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/clock_control.h>
#include <zephyr/drivers/comparator/alif_cmp.h>
#include <zephyr/kernel.h>
#include <zephyr/spinlock.h>
#include <zephyr/sys/device_mmio.h>
#include <zephyr/sys/sys_io.h>
#include <zephyr/sys/util.h>

/*
 * CMP_COMP_REG2, in CMP0 only: analog peripheral LDO output and precision
 * bandgap trim. Both reset to 0. A trim code is the enum index of the
 * ldo-5-mv or bandgap-calibration-mv property: LDO-5 is 1600 mV plus 20 mV
 * per code, the bandgap 1140 mV plus 6 mV per code.
 * The register also holds the DAC12 reference and the DAC6 controls.
 */
#define CMP_COMP_REG2		0x04U
#define  CMP_REG2_LDO_MSK	GENMASK(9, 6)
#define  CMP_REG2_BG_MSK	GENMASK(4, 1)

struct alif_cmp_config {
	DEVICE_MMIO_ROM;
	const struct device *clock_dev;
	clock_control_subsys_t clock_id;
	/* LDO-5 and bandgap trim codes of CMP_COMP_REG2 */
	uint8_t ldo5_code;
	uint8_t bg_code;
};

struct alif_cmp_data {
	DEVICE_MMIO_RAM;
	/* Serializes the read-modify-writes of CMP_COMP_REG2 */
	struct k_spinlock lock;
};

int alif_cmp_trim_ldo_bandgap(const struct device *dev)
{
	const struct alif_cmp_config *cfg = dev->config;
	struct alif_cmp_data *data = dev->data;
	mm_reg_t reg = DEVICE_MMIO_GET(dev) + CMP_COMP_REG2;
	k_spinlock_key_t key;
	int ret;

	ret = clock_control_on(cfg->clock_dev, cfg->clock_id);
	if (ret < 0) {
		return ret;
	}

	key = k_spin_lock(&data->lock);
	sys_write32((sys_read32(reg) & ~(CMP_REG2_LDO_MSK | CMP_REG2_BG_MSK)) |
			    FIELD_PREP(CMP_REG2_LDO_MSK, cfg->ldo5_code) |
			    FIELD_PREP(CMP_REG2_BG_MSK, cfg->bg_code),
		    reg);
	k_spin_unlock(&data->lock, key);

	return 0;
}

static int alif_cmp_init(const struct device *dev)
{
	const struct alif_cmp_config *cfg = dev->config;

	DEVICE_MMIO_MAP(dev, K_MEM_CACHE_NONE);

	if (!device_is_ready(cfg->clock_dev)) {
		return -ENODEV;
	}

	return 0;
}

#define ALIF_CMP_INIT(n)                                                                           \
	static const struct alif_cmp_config alif_cmp_config_##n = {                                \
		DEVICE_MMIO_ROM_INIT(DT_DRV_INST(n)),                                              \
		.clock_dev = DEVICE_DT_GET(DT_INST_CLOCKS_CTLR(n)),                                \
		.clock_id = (clock_control_subsys_t)DT_INST_CLOCKS_CELL(n, clkid),                 \
		.ldo5_code = DT_INST_ENUM_IDX(n, ldo_5_mv),                                        \
		.bg_code = DT_INST_ENUM_IDX(n, bandgap_calibration_mv),                            \
	};                                                                                         \
                                                                                                   \
	static struct alif_cmp_data alif_cmp_data_##n;                                             \
                                                                                                   \
	DEVICE_DT_INST_DEFINE(n, alif_cmp_init, NULL, &alif_cmp_data_##n, &alif_cmp_config_##n,    \
			      POST_KERNEL, CONFIG_COMPARATOR_INIT_PRIORITY, NULL);

DT_INST_FOREACH_STATUS_OKAY(ALIF_CMP_INIT)
