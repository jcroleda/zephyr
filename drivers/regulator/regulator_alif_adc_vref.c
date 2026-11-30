/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 Analog Devices Inc.
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief ADC internal reference buffer (ADC_VREF) of the Alif Ensemble SoCs
 *
 * The buffer drives the VREF_P reference of the ADC12 and ADC24 converters of
 * both cores. The reference count of the regulator covers the users of this
 * core only: disabling it also turns the buffer off for the other core.
 */

#define DT_DRV_COMPAT alif_ensemble_adc_vref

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
 * ADC_VREF_REG: internal reference buffer enable. The SVD also defines a
 * 1.5 V divider enable in bit 16 and an output trim in bits 14:10, which the
 * HRM marks reserved: they are preserved.
 */
#define ADC_VREF_REG		0x00U
#define  ADC_VREF_BUF_EN	BIT(15)

struct regulator_alif_adc_vref_config {
	struct regulator_common_config common;
	DEVICE_MMIO_NAMED_ROM(regs);
};

struct regulator_alif_adc_vref_data {
	struct regulator_common_data common;
	DEVICE_MMIO_NAMED_RAM(regs);
	/* Serializes the read-modify-writes of ADC_VREF_REG */
	struct k_spinlock lock;
};

#define DEV_DATA(dev) ((struct regulator_alif_adc_vref_data *)((dev)->data))
#define DEV_CFG(dev)  ((const struct regulator_alif_adc_vref_config *)((dev)->config))

static mm_reg_t regulator_alif_adc_vref_reg(const struct device *dev)
{
	return DEVICE_MMIO_NAMED_GET(dev, regs) + ADC_VREF_REG;
}

static void regulator_alif_adc_vref_set(const struct device *dev, bool enable)
{
	struct regulator_alif_adc_vref_data *data = dev->data;
	mm_reg_t reg = regulator_alif_adc_vref_reg(dev);
	k_spinlock_key_t key = k_spin_lock(&data->lock);
	uint32_t val = sys_read32(reg);

	if (enable) {
		val |= ADC_VREF_BUF_EN;
	} else {
		val &= ~ADC_VREF_BUF_EN;
	}

	sys_write32(val, reg);

	k_spin_unlock(&data->lock, key);
}

static int regulator_alif_adc_vref_enable(const struct device *dev)
{
	regulator_alif_adc_vref_set(dev, true);

	return 0;
}

static int regulator_alif_adc_vref_disable(const struct device *dev)
{
	regulator_alif_adc_vref_set(dev, false);

	return 0;
}

static DEVICE_API(regulator, regulator_alif_adc_vref_api) = {
	.enable = regulator_alif_adc_vref_enable,
	.disable = regulator_alif_adc_vref_disable,
};

static int regulator_alif_adc_vref_init(const struct device *dev)
{
	bool enabled;

	DEVICE_MMIO_NAMED_MAP(dev, regs, K_MEM_CACHE_NONE);

	regulator_common_data_init(dev);

	/* A previous image or the other core can leave the buffer enabled */
	enabled = (sys_read32(regulator_alif_adc_vref_reg(dev)) & ADC_VREF_BUF_EN) != 0U;

	return regulator_common_init(dev, enabled);
}

#define REGULATOR_ALIF_ADC_VREF_DEFINE(inst)                                                       \
	static struct regulator_alif_adc_vref_data data_##inst;                                    \
                                                                                                   \
	static const struct regulator_alif_adc_vref_config config_##inst = {                       \
		.common = REGULATOR_DT_INST_COMMON_CONFIG_INIT(inst),                              \
		DEVICE_MMIO_NAMED_ROM_INIT(regs, DT_DRV_INST(inst)),                               \
	};                                                                                         \
                                                                                                   \
	DEVICE_DT_INST_DEFINE(inst, regulator_alif_adc_vref_init, NULL, &data_##inst,              \
			      &config_##inst, POST_KERNEL,                                         \
			      CONFIG_REGULATOR_ALIF_ADC_VREF_INIT_PRIORITY,                        \
			      &regulator_alif_adc_vref_api);

DT_INST_FOREACH_STATUS_OKAY(REGULATOR_ALIF_ADC_VREF_DEFINE)
