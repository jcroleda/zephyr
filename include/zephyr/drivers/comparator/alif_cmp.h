/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 Analog Devices, Inc.
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief Functions of the Alif Ensemble high-speed comparators (CMP)
 */

#ifndef ZEPHYR_INCLUDE_DRIVERS_COMPARATOR_ALIF_CMP_H_
#define ZEPHYR_INCLUDE_DRIVERS_COMPARATOR_ALIF_CMP_H_

#include <zephyr/device.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Trim the analog peripheral LDO and the precision bandgap
 *
 * Enables the CMP clock gate and sets the LDO-5 output and precision
 * bandgap trims in CMP_COMP_REG2 to the ldo-5-mv and bandgap-calibration-mv
 * devicetree properties of the device. The other fields of the register are
 * kept. The ADC, DAC and comparator blocks take their supply and reference
 * from LDO-5 and the bandgap.
 *
 * @param dev CMP0 device, the only instance with CMP_COMP_REG2.
 *
 * @return 0 on success, negative errno value from clock_control_on() on
 *         failure.
 */
int alif_cmp_trim_ldo_bandgap(const struct device *dev);

#ifdef __cplusplus
}
#endif

#endif /* ZEPHYR_INCLUDE_DRIVERS_COMPARATOR_ALIF_CMP_H_ */
