/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 Analog Devices, Inc.
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief Threshold comparators of the Alif Ensemble ADC12 and ADC24
 * @ingroup adc_alif_threshold_interface
 */

#ifndef ZEPHYR_INCLUDE_DRIVERS_ADC_ADC_ALIF_THRESHOLD_H_
#define ZEPHYR_INCLUDE_DRIVERS_ADC_ADC_ALIF_THRESHOLD_H_

#include <stdbool.h>
#include <stdint.h>

#include <zephyr/device.h>
#include <zephyr/kernel.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Alif Ensemble ADC threshold comparators
 * @defgroup adc_alif_threshold_interface Alif Ensemble ADC threshold comparators
 * @ingroup adc_interface_ext
 * @since 4.6
 * @version 0.1.0
 *
 * Each ADC instance has two digital comparators, A and B, which compare
 * every result of the instance with thresholds A and B. While a comparator
 * is enabled, the instance converts one channel continuously, and an event
 * submits the work item of the comparator to the system work queue. After an
 * event, the comparator raises no further event until it is enabled again.
 *
 * The channel, mode and oversampling are shared by both comparators.
 * adc_read() and adc_read_async() pause the comparators, and resume them once
 * the read is complete; results of the read raise no event.
 *
 * Requires @kconfig{CONFIG_ADC_ALIF_THRESHOLD}.
 *
 * @{
 */

/** Comparator A */
#define ADC_ALIF_THRESHOLD_A 0U
/** Comparator B */
#define ADC_ALIF_THRESHOLD_B 1U
/** Number of comparators of an ADC instance */
#define ADC_ALIF_THRESHOLD_COUNT 2U

/**
 * Conditions on which comparators A and B raise an event. A result equal to a
 * threshold meets none of them.
 */
enum adc_alif_threshold_mode {
	/** A: result above threshold A. B: result above threshold B. */
	ADC_ALIF_THRESHOLD_MODE_ABOVE = 0,
	/** A: result below threshold A. B: result below threshold B. */
	ADC_ALIF_THRESHOLD_MODE_BELOW = 1,
	/** A: result between thresholds A and B, in either order. B: result outside them. */
	ADC_ALIF_THRESHOLD_MODE_WINDOW = 2,
};

/** Comparator parameter types */
enum adc_alif_threshold_param_type {
	/**
	 * Channel whose results are compared, set up with adc_channel_setup().
	 * Shared by both comparators.
	 */
	ADC_ALIF_THRESHOLD_PARAM_CHNSEL,
	/**
	 * Mode, an @ref adc_alif_threshold_mode value. Shared by both
	 * comparators. Defaults to @ref ADC_ALIF_THRESHOLD_MODE_ABOVE.
	 */
	ADC_ALIF_THRESHOLD_PARAM_MODE,
	/**
	 * Oversampling, 0 to 8: each compared result is the average of 2^val
	 * conversions, and the ADC12 averages two conversions at least. Shared
	 * by both comparators. Defaults to 0.
	 */
	ADC_ALIF_THRESHOLD_PARAM_OVERSAMPLING,
	/** Threshold of the comparator, see @ref adc_alif_threshold_param.val */
	ADC_ALIF_THRESHOLD_PARAM_THVAL,
	/** Work item submitted on an event of the comparator */
	ADC_ALIF_THRESHOLD_PARAM_WORK,
};

/** Comparator parameter */
struct adc_alif_threshold_param {
	/** Parameter type */
	enum adc_alif_threshold_param_type type;
	/**
	 * Value of every parameter type but @ref ADC_ALIF_THRESHOLD_PARAM_WORK.
	 *
	 * A threshold has the format of an adc_read() result of the channel at
	 * a resolution of 12 bits on the ADC12 and 24 bits on the ADC24:
	 * unsigned on a single-ended channel, two's complement on a
	 * differential channel. In the above and below modes, the ADC24
	 * comparators order the results as unsigned two's complement codes: a
	 * negative result is above any threshold of zero or more, and a result
	 * of zero or more is below any negative threshold. ADC12 results, and
	 * windows on both ADCs, keep their order.
	 */
	int32_t val;
	/** Work item of @ref ADC_ALIF_THRESHOLD_PARAM_WORK */
	struct k_work *work;
};

/**
 * @brief Convert a voltage to a threshold.
 *
 * Uses the reference, gain and input mode of the channel selected with
 * @ref ADC_ALIF_THRESHOLD_PARAM_CHNSEL. The threshold is rounded toward zero.
 * Waits for a read in progress to complete, so it must not be called from an
 * ISR.
 *
 * @param dev ADC device.
 * @param val_mv Input voltage in millivolts.
 * @param thrval Threshold, for @ref ADC_ALIF_THRESHOLD_PARAM_THVAL.
 *
 * @retval 0 Threshold stored in @p thrval.
 * @retval -EINVAL No channel selected, or the selected channel is not set up.
 * @retval -ERANGE @p val_mv is outside the input range of the channel.
 * @retval -ENOTSUP @kconfig{CONFIG_ADC_ALIF_THRESHOLD} is disabled, or the
 *                  ADC has no characterized reference voltage (ADC24).
 */
int adc_alif_threshold_mv_to_thrval(const struct device *dev, int32_t val_mv, int32_t *thrval);

/**
 * @brief Set a comparator parameter.
 *
 * Shared parameters apply to both comparators, whichever @p th_sel selects.
 * Waits for a read in progress to complete, so it must not be called from an
 * ISR.
 *
 * @param dev ADC device.
 * @param th_sel Comparator, @ref ADC_ALIF_THRESHOLD_A or @ref ADC_ALIF_THRESHOLD_B.
 * @param param Parameter.
 *
 * @retval 0 Parameter set.
 * @retval -EINVAL Invalid comparator, parameter type or value.
 * @retval -EBUSY A comparator of the ADC is enabled.
 * @retval -ENOTSUP @kconfig{CONFIG_ADC_ALIF_THRESHOLD} is disabled.
 */
int adc_alif_threshold_ctrl_set_param(const struct device *dev, uint8_t th_sel,
				      const struct adc_alif_threshold_param *param);

/**
 * @brief Enable or disable the events of a comparator.
 *
 * Enabling the first comparator of an ADC resumes the device and starts the
 * continuous conversion of the selected channel, and disabling the last one
 * stops it and releases the device. Enabling a comparator that is already
 * enabled, for example after an event, discards the conditions met since its
 * last event: if its condition still holds, the next result raises a new event.
 *
 * While a comparator is enabled, adc_channel_setup() of the selected channel
 * and a device suspend return -EBUSY. A work item submitted before its
 * comparator is disabled still runs. Waits for a read in progress to
 * complete, so it must not be called from an ISR.
 *
 * @param dev ADC device.
 * @param th_sel Comparator, @ref ADC_ALIF_THRESHOLD_A or @ref ADC_ALIF_THRESHOLD_B.
 * @param enable True to enable the events, false to disable them.
 *
 * @retval 0 Events enabled or disabled.
 * @retval -EINVAL Invalid comparator; the channel, a threshold in use or the
 *                 work item is not set; or the channel is not set up.
 * @retval -ERANGE A threshold is outside the range of the channel.
 * @retval -EALREADY The comparator to disable is not enabled.
 * @retval -EBUSY The device is suspended.
 * @retval -ETIMEDOUT The converter did not stop after the last comparator was disabled.
 * @retval -ENOTSUP @kconfig{CONFIG_ADC_ALIF_THRESHOLD} is disabled.
 * @retval -errno Other negative errno code: the device could not be resumed.
 */
int adc_alif_threshold_ctrl_enable(const struct device *dev, uint8_t th_sel, bool enable);

/**
 * @}
 */

#ifdef __cplusplus
}
#endif

#endif /* ZEPHYR_INCLUDE_DRIVERS_ADC_ADC_ALIF_THRESHOLD_H_ */
