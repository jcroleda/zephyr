/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 Analog Devices Inc.
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief Regulators of the ANA register block of the Alif Ensemble SoCs
 *
 * The analog peripheral LDO (LDO-5) and the precision bandgap supply the
 * analog blocks of both cores. The reference count of the regulators covers
 * the users of this core only: disabling a regulator also turns it off for
 * the other core.
 */

#define DT_DRV_COMPAT alif_ensemble_ana_regulator

#include <stdbool.h>
#include <stdint.h>

#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/regulator.h>
#include <zephyr/kernel.h>
#include <zephyr/spinlock.h>
#include <zephyr/sys/device_mmio.h>
#include <zephyr/sys/sys_io.h>
#include <zephyr/sys/util.h>

/*
 * VBAT_ANA_REG2: analog peripheral LDO (LDO-5) and precision bandgap enable.
 * The register also holds the LPCMP, oscillator, digital LDO and PMU bandgap
 * settings, which are preserved.
 */
#define VBAT_ANA_REG2		0x3CU
#define  VBAT_ANA_REG2_LDO5_EN	BIT(23)
#define  VBAT_ANA_REG2_BG_EN	BIT(22)

struct regulator_alif_ana_config {
	struct regulator_common_config common;
	DEVICE_MMIO_NAMED_ROM(regs);
	/* Offset in the ANA block of the register with the enable bit */
	uint32_t offset;
	uint32_t en_mask;
};

struct regulator_alif_ana_data {
	struct regulator_common_data common;
	DEVICE_MMIO_NAMED_RAM(regs);
};

#define DEV_DATA(dev) ((struct regulator_alif_ana_data *)((dev)->data))
#define DEV_CFG(dev)  ((const struct regulator_alif_ana_config *)((dev)->config))

/* Serializes the read-modify-writes of the ANA registers between the regulators */
static struct k_spinlock ana_lock;

static mm_reg_t regulator_alif_ana_reg(const struct device *dev)
{
	const struct regulator_alif_ana_config *config = dev->config;

	return DEVICE_MMIO_NAMED_GET(dev, regs) + config->offset;
}

static void regulator_alif_ana_set(const struct device *dev, bool enable)
{
	const struct regulator_alif_ana_config *config = dev->config;
	mm_reg_t reg = regulator_alif_ana_reg(dev);
	k_spinlock_key_t key = k_spin_lock(&ana_lock);
	uint32_t val = sys_read32(reg);

	if (enable) {
		val |= config->en_mask;
	} else {
		val &= ~config->en_mask;
	}

	sys_write32(val, reg);

	k_spin_unlock(&ana_lock, key);
}

static int regulator_alif_ana_enable(const struct device *dev)
{
	regulator_alif_ana_set(dev, true);

	return 0;
}

static int regulator_alif_ana_disable(const struct device *dev)
{
	regulator_alif_ana_set(dev, false);

	return 0;
}

static DEVICE_API(regulator, regulator_alif_ana_api) = {
	.enable = regulator_alif_ana_enable,
	.disable = regulator_alif_ana_disable,
};

static int regulator_alif_ana_init(const struct device *dev)
{
	const struct regulator_alif_ana_config *config = dev->config;
	bool enabled;

	DEVICE_MMIO_NAMED_MAP(dev, regs, K_MEM_CACHE_NONE);

	regulator_common_data_init(dev);

	/* The ANA block is not reset with the core: a previous image can leave it enabled */
	enabled = (sys_read32(regulator_alif_ana_reg(dev)) & config->en_mask) != 0U;

	return regulator_common_init(dev, enabled);
}

#define REGULATOR_ALIF_ANA_DEFINE(node_id, reg_offset, mask)                                       \
	static struct regulator_alif_ana_data data_##node_id;                                      \
                                                                                                   \
	static const struct regulator_alif_ana_config config_##node_id = {                         \
		.common = REGULATOR_DT_COMMON_CONFIG_INIT(node_id),                                \
		DEVICE_MMIO_NAMED_ROM_INIT(regs, DT_PARENT(node_id)),                              \
		.offset = (reg_offset),                                                            \
		.en_mask = (mask),                                                                 \
	};                                                                                         \
                                                                                                   \
	DEVICE_DT_DEFINE(node_id, regulator_alif_ana_init, NULL, &data_##node_id,                  \
			 &config_##node_id, POST_KERNEL, CONFIG_REGULATOR_ALIF_ANA_INIT_PRIORITY,  \
			 &regulator_alif_ana_api);

#define REGULATOR_ALIF_ANA_DEFINE_IF_OKAY(node_id, reg_offset, mask)                               \
	COND_CODE_1(DT_NODE_HAS_STATUS_OKAY(node_id),                                              \
		    (REGULATOR_ALIF_ANA_DEFINE(node_id, reg_offset, mask)), ())

#define REGULATOR_ALIF_ANA_DEFINE_CHILD(inst, child, reg_offset, mask)                             \
	REGULATOR_ALIF_ANA_DEFINE_IF_OKAY(DT_INST_CHILD(inst, child), reg_offset, mask)

#define REGULATOR_ALIF_ANA_DEFINE_ALL(inst)                                                        \
	REGULATOR_ALIF_ANA_DEFINE_CHILD(inst, ldo5, VBAT_ANA_REG2, VBAT_ANA_REG2_LDO5_EN)          \
	REGULATOR_ALIF_ANA_DEFINE_CHILD(inst, bandgap, VBAT_ANA_REG2, VBAT_ANA_REG2_BG_EN)

DT_INST_FOREACH_STATUS_OKAY(REGULATOR_ALIF_ANA_DEFINE_ALL)
