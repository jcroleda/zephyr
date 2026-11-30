/*
 * Copyright (c) 2026 Analog Devices Inc.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <errno.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/adc.h>
#include <zephyr/drivers/clock_control.h>
#include <zephyr/drivers/comparator/alif_cmp.h>
#include <zephyr/drivers/pinctrl.h>
#include <zephyr/drivers/regulator.h>
#include <zephyr/irq.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/pm/device.h>
#include <zephyr/sys/device_mmio.h>
#include <zephyr/sys/util.h>

LOG_MODULE_REGISTER(adc_alif, CONFIG_ADC_LOG_LEVEL);

#define ADC_CONTEXT_USES_KERNEL_TIMER
#include "adc_context.h"

/* ADC instance registers */
#define ADC_START_SRC		0x00U
#define  ADC_START_CONTINUOUS	BIT(6)
#define  ADC_START_ENABLE	BIT(7)

#define ADC_CLK_DIVISOR		0x0CU

/*
 * A status bit latches whether it is masked or not.
 */
#define ADC_INTERRUPT		0x10U
#define ADC_INTERRUPT_MASK	0x14U
#define  ADC_INTR_DONE0		BIT(0)
#define  ADC_INTR_DONE1		BIT(1)
#define  ADC_INTR_ALL		GENMASK(3, 0)

/* Sample width in SYST_PCLK cycles */
#define ADC_SAMPLE_WIDTH	0x18U
#define  ADC12_SAMPLE_WIDTH_MSK	GENMASK(15, 0)
#define  ADC12_SAMPLE_WIDTH_MIN	2U
#define  ADC12_SAMPLE_WIDTH_MAX	32U
#define  ADC24_SAMPLE_HOLD_EN	BIT(16)

/* Number of conversions summed into one result, a power of two */
#define ADC_AVG_NUM		0x20U
#define  ADC_AVG_LOG2_MAX	8U
#define  ADC12_AVG_LOG2_MIN	1U

/*
 * Direction encoding as used by the Alif SDK. The driver shifts right only,
 * by at most the 8 bits of a 256-conversion sum. The rest is done in software.
 */
#define ADC_SHIFT_CONTROL	0x24U
#define  ADC_SHIFT_MAX		8U
#define  ADC_SHIFT_RIGHT	BIT(16)

/* Write-only start bit and read-only processing status */
#define ADC_CONTROL			0x30U
#define  ADC_CONTROL_SINGLE_SHOT	BIT(0)
#define  ADC_CONTROL_ACTIVE		BIT(1)

#define ADC_SEQUENCER_CTRL	0x34U
#define  ADC_SEQ_CH_MASK_MSK	GENMASK(8, 0)
#define  ADC_SEQ_INIT_CH_MSK	GENMASK(15, 12)
#define  ADC_SEQ_SINGLE_CH	BIT(16)
#define  ADC_SEQ_MSK		(ADC_SEQ_CH_MASK_MSK | ADC_SEQ_INIT_CH_MSK | ADC_SEQ_SINGLE_CH)

/* ADC12x only */
#define ADC_REG1		0x38U
#define  ADC12_DIFFERENTIAL_EN	BIT(1)
#define  ADC12_COMPARATOR_EN	BIT(2)
#define  ADC12_COMP_BIAS_MSK	GENMASK(4, 3)
#define  ADC12_VCM_DIV		BIT(5)

/* peripheral control */
#define ADC_PERIPH		0x40U
#define  ADC_PGA_EN		BIT(0)
#define  ADC_PGA_GAIN_MSK	GENMASK(3, 1)
#define  ADC24_EN		BIT(12)
#define  ADC24_OUTPUT_RATE_MSK	GENMASK(15, 13)

#define ADC_SAMPLE_REG_0	0x50U

/*
 * Bound for a stopped converter to load its last result: 256 averaged ADC24
 * conversions at the lowest output rate, 1 kS/s.
 */
#define ADC_ALIF_STOP_TIMEOUT_US 300000U

/*
 * ADC12 inputs 0 to 5 are the pins, input 6 is the temperature sensor on
 * ADC120 and ADC122. Inputs 7 and 8 are not connected.
 */
#define ADC12_TSENS_CHANNEL     6U
#define ADC12_NUM_CHANNELS      7U
#define ADC12_NUM_DIFF_CHANNELS 3U
#define ADC24_NUM_CHANNELS      4U
#define ADC_ALIF_MAX_CHANNELS   ADC12_NUM_CHANNELS

/* ADC12 PGA gain code for 12 dB, the only setting close to a Zephyr gain */
#define ADC12_PGA_GAIN_12DB 4U

/* Output of the ADC_VREF internal reference buffer */
#define ADC12_REF_INTERNAL_MV 1800U

/* Width of one conversion */
#define ADC12_RESOLUTION 12U
#define ADC24_RESOLUTION 24U

struct adc_alif_config {
	DEVICE_MMIO_ROM;
	/* Analog supply, bandgap and reference buffer regulators */
	const struct device *vdd_ana;
	const struct device *bandgap;
	const struct device *vref;
	/* CMP0, which holds the analog supply and bandgap trims */
	const struct device *cmp0;
	const struct device *clock_dev;
	const clock_control_subsys_t *clock_ids;
	size_t num_clocks;
	/* Register and sample pulse clock, SYST_PCLK */
	clock_control_subsys_t pclk_id;
	/* Conversion clock before the divider, PERIPH_CLK */
	clock_control_subsys_t adc_clk_id;
	const struct pinctrl_dev_config *pcfg;
	void (*irq_config_func)(void);
	uint32_t clock_div;
	uint32_t sample_width;
	uint32_t comparator_bias;
	uint32_t output_rate;
	bool adc24;
	/* ADC12 input 6 is connected to the temperature sensor */
	bool has_tsens;
};

struct adc_alif_data {
	DEVICE_MMIO_RAM;
	const struct device *dev;
	struct adc_context ctx;
	uint8_t *buffer;
	uint8_t *repeat_buffer;
	size_t sample_size;
	/* Channels still to be converted in the current sampling */
	uint32_t channels;
	/* The current sampling is a sequencer scan of all its channels */
	bool scan;
	/* Results loaded so far in the current scan */
	uint32_t scan_loads;
	uint16_t configured;
	uint16_t differential;
	/* ADC_PERIPH PGA enable and gain bits per channel */
	uint8_t pga[ADC_ALIF_MAX_CHANNELS];
	/* ADC12 sample width per channel, in SYST_PCLK cycles */
	uint8_t sample_width[ADC_ALIF_MAX_CHANNELS];
	/* Width of the values in the sample registers for the current sequence */
	uint8_t stored_bits;
	/* Shift from the sample registers to the resolution of the sequence */
	uint8_t sw_shift;
};

static inline mm_reg_t adc_alif_regs(const struct device *dev)
{
	return DEVICE_MMIO_GET(dev);
}

static void adc_alif_update(mm_reg_t reg, uint32_t mask, uint32_t value)
{
	sys_write32((sys_read32(reg) & ~mask) | (value & mask), reg);
}

/*
 * Program the averaging and shift for the resolution and oversampling of a
 * sequence. The converter sums 2^oversampling conversions, each doubling
 * adds one bit, and shifts the sum right into the sample registers. The
 * ADC12 sums at least two conversions, so without oversampling it averages
 * two. A resolution of up to the conversion width plus the oversampling is
 * supported.
 */
static int adc_alif_set_format(const struct device *dev, const struct adc_sequence *sequence)
{
	const struct adc_alif_config *cfg = dev->config;
	struct adc_alif_data *data = dev->data;
	mm_reg_t regs = adc_alif_regs(dev);
	uint8_t width = cfg->adc24 ? ADC24_RESOLUTION : ADC12_RESOLUTION;
	uint8_t avg_log2;
	uint8_t shift;
	uint8_t hw_shift;

	if (sequence->oversampling > ADC_AVG_LOG2_MAX) {
		LOG_ERR("Oversampling %u not supported, at most %u", sequence->oversampling,
			ADC_AVG_LOG2_MAX);
		return -EINVAL;
	}

	if (sequence->resolution == 0U || sequence->resolution > width + sequence->oversampling) {
		LOG_ERR("Resolution %u not supported, 1 to %u bits", sequence->resolution,
			width + sequence->oversampling);
		return -EINVAL;
	}

	avg_log2 = cfg->adc24 ? sequence->oversampling
			      : MAX(sequence->oversampling, ADC12_AVG_LOG2_MIN);
	shift = width + avg_log2 - sequence->resolution;
	hw_shift = MIN(shift, ADC_SHIFT_MAX);

	data->stored_bits = width + avg_log2 - hw_shift;
	data->sw_shift = shift - hw_shift;

	sys_write32(BIT(avg_log2), regs + ADC_AVG_NUM);
	sys_write32(hw_shift | ADC_SHIFT_RIGHT, regs + ADC_SHIFT_CONTROL);

	return 0;
}

/*
 * ADC_PERIPH PGA bits for a gain. ADC_GAIN_1 bypasses the PGA. The ADC24
 * gain codes 1 to 7 select 6 dB to 42 dB in 6 dB steps. Of the ADC12 gains
 * of 4, 8, 12, 16 and 20 dB, only 12 dB is close to a Zephyr gain.
 */
static int adc_alif_gain_to_pga(bool adc24, enum adc_gain gain, uint8_t *pga)
{
	uint8_t code;

	if (gain == ADC_GAIN_1) {
		*pga = 0U;
		return 0;
	}

	if (!adc24) {
		if (gain != ADC_GAIN_4) {
			return -EINVAL;
		}
		code = ADC12_PGA_GAIN_12DB;
	} else {
		switch (gain) {
		case ADC_GAIN_2:
			code = 1U;
			break;
		case ADC_GAIN_4:
			code = 2U;
			break;
		case ADC_GAIN_8:
			code = 3U;
			break;
		case ADC_GAIN_16:
			code = 4U;
			break;
		case ADC_GAIN_32:
			code = 5U;
			break;
		case ADC_GAIN_64:
			code = 6U;
			break;
		case ADC_GAIN_128:
			code = 7U;
			break;
		default:
			return -EINVAL;
		}
	}

	*pga = (uint8_t)(ADC_PGA_EN | FIELD_PREP(ADC_PGA_GAIN_MSK, code));

	return 0;
}

/*
 * ADC12 sample pulse width in SYST_PCLK cycles for an acquisition time. The
 * pulse must also last 1.5 periods of the conversion clock, PERIPH_CLK / clock-div,
 * so the minimum depends on the rates of both clocks.
 */
static int adc_alif_sample_width(const struct device *dev, uint16_t acq_time, uint32_t *width)
{
	const struct adc_alif_config *cfg = dev->config;
	uint32_t value = ADC_ACQ_TIME_VALUE(acq_time);
	uint32_t pclk;
	uint32_t adc_clk;
	uint64_t cycles;
	uint64_t min;
	int ret;

	ret = clock_control_get_rate(cfg->clock_dev, cfg->pclk_id, &pclk);
	if (ret < 0) {
		return ret;
	}

	ret = clock_control_get_rate(cfg->clock_dev, cfg->adc_clk_id, &adc_clk);
	if (ret < 0) {
		return ret;
	}

	if (pclk == 0U || adc_clk == 0U) {
		return -EIO;
	}

	if (acq_time == ADC_ACQ_TIME_DEFAULT) {
		cycles = cfg->sample_width;
	} else {
		switch (ADC_ACQ_TIME_UNIT(acq_time)) {
		case ADC_ACQ_TIME_TICKS:
			cycles = value;
			break;
		case ADC_ACQ_TIME_NANOSECONDS:
			cycles = DIV_ROUND_UP((uint64_t)value * pclk, NSEC_PER_SEC);
			break;
		case ADC_ACQ_TIME_MICROSECONDS:
			cycles = DIV_ROUND_UP((uint64_t)value * pclk, USEC_PER_SEC);
			break;
		default:
			return -EINVAL;
		}
	}

	/* clamp the min sample width using the 1.5 * clock_div * pclk / adc_clk cycles */
	min = DIV_ROUND_UP(3ULL * cfg->clock_div * pclk, 2ULL * adc_clk);
	min = MAX(min, ADC12_SAMPLE_WIDTH_MIN);

	/* validate the cycles are within range */
	if (cycles < min || cycles > ADC12_SAMPLE_WIDTH_MAX) {
		LOG_ERR("Sample width %u outside %u to %u PCLK cycles",
			(uint32_t)MIN(cycles, UINT32_MAX), (uint32_t)MIN(min, UINT32_MAX),
			ADC12_SAMPLE_WIDTH_MAX);
		return -EINVAL;
	}

	*width = (uint32_t)cycles;

	return 0;
}

static int adc_alif_channel_setup(const struct device *dev,
				  const struct adc_channel_cfg *channel_cfg)
{
	const struct adc_alif_config *cfg = dev->config;
	struct adc_alif_data *data = dev->data;
	uint8_t ch = channel_cfg->channel_id;
	uint32_t width = 0U;
	uint8_t pga;
	int ret;

	if (cfg->adc24) {
		if (!channel_cfg->differential) {
			LOG_ERR("ADC24 channels must be differential");
			return -EINVAL;
		}
		if (ch >= ADC24_NUM_CHANNELS) {
			LOG_ERR("Invalid channel %u", ch);
			return -EINVAL;
		}
	} else if (ch >=
		   (channel_cfg->differential ? ADC12_NUM_DIFF_CHANNELS : ADC12_NUM_CHANNELS)) {
		LOG_ERR("Invalid channel %u", ch);
		return -EINVAL;
	} else if (ch == ADC12_TSENS_CHANNEL && !cfg->has_tsens) {
		LOG_ERR("Channel %u is not connected on this instance", ch);
		return -EINVAL;
	}

	if (channel_cfg->reference != ADC_REF_INTERNAL) {
		LOG_ERR("Only the internal reference is supported");
		return -EINVAL;
	}

	if (cfg->adc24) {
		/* The ADC24 holds the sample signal for the whole conversion */
		if (channel_cfg->acquisition_time != ADC_ACQ_TIME_DEFAULT) {
			LOG_ERR("ADC24 supports the default acquisition time only");
			return -EINVAL;
		}
	} else {
		ret = adc_alif_sample_width(dev, channel_cfg->acquisition_time, &width);
		if (ret < 0) {
			return ret;
		}
	}

	if (adc_alif_gain_to_pga(cfg->adc24, channel_cfg->gain, &pga) != 0) {
		LOG_ERR("Unsupported gain %d", channel_cfg->gain);
		return -EINVAL;
	}

	/* The ADC12 PGA requires differential mode */
	if (!channel_cfg->differential && pga != 0U) {
		LOG_ERR("Single-ended channels support ADC_GAIN_1 only");
		return -EINVAL;
	}

	data->pga[ch] = pga;
	data->sample_width[ch] = (uint8_t)width;
	WRITE_BIT(data->differential, ch, channel_cfg->differential);
	WRITE_BIT(data->configured, ch, 1);

	return 0;
}

/* Apply the analog settings of a channel */
static void adc_alif_set_analog(const struct device *dev, uint8_t ch)
{
	const struct adc_alif_config *cfg = dev->config;
	struct adc_alif_data *data = dev->data;
	mm_reg_t regs = adc_alif_regs(dev);

	if (!cfg->adc24) {
		adc_alif_update(regs + ADC_REG1, ADC12_DIFFERENTIAL_EN,
				(data->differential & BIT(ch)) != 0U ? ADC12_DIFFERENTIAL_EN : 0U);
		adc_alif_update(regs + ADC_SAMPLE_WIDTH, ADC12_SAMPLE_WIDTH_MSK,
				data->sample_width[ch]);
	}

	/* PGA_EN resets to 1, so it is cleared for channels without gain */
	adc_alif_update(regs + ADC_PERIPH, ADC_PGA_EN | ADC_PGA_GAIN_MSK, data->pga[ch]);
}

/*
 * Route a channel to the converter, with its analog settings. The sequencer
 * is fixed on it; the other channels are masked to keep it the only input.
 */
static void adc_alif_select_channel(const struct device *dev, uint8_t ch)
{
	adc_alif_set_analog(dev, ch);
	adc_alif_update(adc_alif_regs(dev) + ADC_SEQUENCER_CTRL, ADC_SEQ_MSK,
			ADC_SEQ_SINGLE_CH | (~BIT(ch) & ADC_SEQ_CH_MASK_MSK) |
				FIELD_PREP(ADC_SEQ_INIT_CH_MSK, (uint32_t)ch));
}

/*
 * Decide whether the driver can hand the whole channel mask to the hardware sequencer,
 * or must convert the channels one at a time. The scan is safe when every channel's
 * analog configuration matches the first.
 * A scan converts all channels of a sampling with the analog settings of the
 * first one, so they must share their differential mode, gain and sample width.
 */
static bool adc_alif_can_scan(const struct adc_alif_data *data, uint32_t channels)
{
	uint8_t first = find_lsb_set(channels) - 1U;
	uint32_t rest = channels & ~BIT(first);

	if (!IS_ENABLED(CONFIG_ADC_ALIF_SEQUENCER_SCAN) || rest == 0U) {
		return false;
	}

	while (rest != 0U) {
		uint8_t ch = find_lsb_set(rest) - 1U;

		//match the configurations with the first channel
		if (((data->differential >> ch) & 1U) != ((data->differential >> first) & 1U) ||
		    data->pga[ch] != data->pga[first] ||
		    data->sample_width[ch] != data->sample_width[first]) {
			return false;
		}

		rest &= ~BIT(ch);
	}

	return true;
}

/*
 * Convert all channels of the sampling continuously, lowest channel first.
 * Each channel has its own sample register, so the results are read once
 * every channel has been converted.
 */
static void adc_alif_start_scan(const struct device *dev)
{
	struct adc_alif_data *data = dev->data;
	mm_reg_t regs = adc_alif_regs(dev);
	uint8_t first = find_lsb_set(data->channels) - 1U;

	adc_alif_set_analog(dev, first);
	adc_alif_update(regs + ADC_SEQUENCER_CTRL, ADC_SEQ_MSK,
			(~data->channels & ADC_SEQ_CH_MASK_MSK) |
				FIELD_PREP(ADC_SEQ_INIT_CH_MSK, (uint32_t)first));

	data->scan_loads = 0U;

	sys_write32(ADC_INTR_ALL, regs + ADC_INTERRUPT);
	sys_write32(ADC_INTR_ALL & ~ADC_INTR_DONE0, regs + ADC_INTERRUPT_MASK);
	sys_write32(ADC_START_CONTINUOUS, regs + ADC_START_SRC);
}

static void adc_alif_start_channel(const struct device *dev)
{
	struct adc_alif_data *data = dev->data;
	mm_reg_t regs = adc_alif_regs(dev);

	adc_alif_select_channel(dev, find_lsb_set(data->channels) - 1U);

	sys_write32(ADC_INTR_ALL, regs + ADC_INTERRUPT);
	sys_write32(ADC_INTR_ALL & ~ADC_INTR_DONE1, regs + ADC_INTERRUPT_MASK);

	sys_set_bits(regs + ADC_START_SRC, ADC_START_ENABLE);
	sys_set_bits(regs + ADC_CONTROL, ADC_CONTROL_SINGLE_SHOT);
}

static void adc_alif_stop(mm_reg_t regs)
{
	sys_write32(0U, regs + ADC_START_SRC);
}

static void adc_alif_store_sample(struct adc_alif_data *data, uint32_t value)
{
	if (data->sample_size == sizeof(uint16_t)) {
		*(uint16_t *)data->buffer = (uint16_t)value;
	} else {
		*(uint32_t *)data->buffer = value;
	}

	data->buffer += data->sample_size;
}

/* Result of a channel in the format of adc_read() results */
static uint32_t adc_alif_get_result(const struct device *dev, uint32_t ch)
{
	const struct adc_alif_data *data = dev->data;
	mm_reg_t reg = adc_alif_regs(dev) + ADC_SAMPLE_REG_0 + (ch * sizeof(uint32_t));
	uint32_t value = sys_read32(reg);

	if (data->stored_bits < 32U) {
		value &= BIT_MASK(data->stored_bits);
	}

	/* Differential results are two's complement */
	if ((data->differential & BIT(ch)) != 0U) {
		return (uint32_t)(int32_t)arithmetic_shift_right(
			sign_extend(value, data->stored_bits - 1U), data->sw_shift);
	}

	return value >> data->sw_shift;
}

/*
 * A scan loads one sample register per DONE0, in sequencer order from the
 * lowest channel. Once there have been as many loads as channels, every
 * register holds a result: the scan is stopped and the results are stored.
 * The sampling completes on DONE1, when the converter has finished the result
 * in progress and stopped.
 */
static void adc_alif_scan_result(const struct device *dev)
{
	struct adc_alif_data *data = dev->data;
	mm_reg_t regs = adc_alif_regs(dev);
	uint32_t rest = data->channels;

	/*
	 * Loads after the stop, including a DONE0 already pending when it is
	 * masked, must not store the results again.
	 */
	data->scan_loads++;
	if (data->scan_loads != (uint32_t)POPCOUNT(data->channels)) {
		return;
	}

	/* stop ADC once enough channels can be loaded */
	adc_alif_stop(regs);
	sys_write32(ADC_INTR_ALL & ~ADC_INTR_DONE1, regs + ADC_INTERRUPT_MASK);

	while (rest != 0U) {
		uint8_t ch = find_lsb_set(rest) - 1U;

		adc_alif_store_sample(data, adc_alif_get_result(dev, ch));
		rest &= ~BIT(ch);
	}
}

/* DONE0 is only unmasked during a scan */
static void adc_alif_done0_isr(const struct device *dev)
{
	struct adc_alif_data *data = dev->data;

	sys_write32(ADC_INTR_DONE0, adc_alif_regs(dev) + ADC_INTERRUPT);

	if (data->scan) {
		adc_alif_scan_result(dev);
	}
}

/*
 * End of a sampling: the converter has stopped. DONE0 and the comparator
 * bits have latched while masked, so all status is cleared to leave none
 * pending.
 */
static void adc_alif_sampling_done(const struct device *dev)
{
	struct adc_alif_data *data = dev->data;
	mm_reg_t regs = adc_alif_regs(dev);

	sys_write32(ADC_INTR_ALL, regs + ADC_INTERRUPT_MASK);
	sys_write32(ADC_INTR_ALL, regs + ADC_INTERRUPT);
	adc_context_on_sampling_done(&data->ctx, dev);
}

static void adc_alif_done1_isr(const struct device *dev)
{
	struct adc_alif_data *data = dev->data;
	mm_reg_t regs = adc_alif_regs(dev);
	uint32_t ch;

	sys_write32(ADC_INTR_DONE1, regs + ADC_INTERRUPT);

	/* No sampling in progress */
	if (data->channels == 0U) {
		return;
	}

	if (data->scan) {
		data->scan = false;
		data->channels = 0U;
		adc_alif_sampling_done(dev);
		return;
	}

	adc_alif_stop(regs);

	/* The sequencer is fixed on the channel being converted */
	ch = find_lsb_set(data->channels) - 1U;
	adc_alif_store_sample(data, adc_alif_get_result(dev, ch));

	data->channels &= ~BIT(ch);
	if (data->channels != 0U) {
		adc_alif_start_channel(dev);
		return;
	}

	adc_alif_sampling_done(dev);
}

static void adc_context_start_sampling(struct adc_context *ctx)
{
	struct adc_alif_data *data = CONTAINER_OF(ctx, struct adc_alif_data, ctx);

	data->channels = ctx->sequence.channels;
	data->repeat_buffer = data->buffer;
	data->scan = adc_alif_can_scan(data, data->channels);

	if (data->scan) {
		adc_alif_start_scan(data->dev);
	} else {
		adc_alif_start_channel(data->dev);
	}
}

static void adc_context_update_buffer_pointer(struct adc_context *ctx, bool repeat_sampling)
{
	struct adc_alif_data *data = CONTAINER_OF(ctx, struct adc_alif_data, ctx);

	if (repeat_sampling) {
		data->buffer = data->repeat_buffer;
	}
}

static int adc_alif_start_read(const struct device *dev, const struct adc_sequence *sequence)
{
	struct adc_alif_data *data = dev->data;
	size_t needed;
	int ret;

	if (sequence->channels == 0U || (sequence->channels & ~(uint32_t)data->configured) != 0U) {
		LOG_ERR("Invalid or unconfigured channels 0x%x", sequence->channels);
		return -EINVAL;
	}

	if (sequence->calibrate) {
		LOG_ERR("Calibration not supported");
		return -ENOTSUP;
	}

	/* The converter is idle between reads */
	ret = adc_alif_set_format(dev, sequence);
	if (ret < 0) {
		return ret;
	}

	data->sample_size = (sequence->resolution <= 16U) ? sizeof(uint16_t) : sizeof(uint32_t);

	needed = POPCOUNT(sequence->channels) * data->sample_size;
	if (sequence->options != NULL) {
		needed *= 1U + sequence->options->extra_samplings;
	}

	if (sequence->buffer_size < needed) {
		LOG_ERR("Buffer too small (%zu < %zu)", sequence->buffer_size, needed);
		return -ENOMEM;
	}

	data->buffer = sequence->buffer;

	adc_context_start_read(&data->ctx, sequence);

	return adc_context_wait_for_completion(&data->ctx);
}

static int adc_alif_read(const struct device *dev, const struct adc_sequence *sequence)
{
	struct adc_alif_data *data = dev->data;
	int ret;

	adc_context_lock(&data->ctx, false, NULL);
	ret = adc_alif_start_read(dev, sequence);
	adc_context_release(&data->ctx, ret);

	return ret;
}

#ifdef CONFIG_ADC_ASYNC
static int adc_alif_read_async(const struct device *dev, const struct adc_sequence *sequence,
			       struct k_poll_signal *async)
{
	struct adc_alif_data *data = dev->data;
	int ret;

	adc_context_lock(&data->ctx, true, async);
	ret = adc_alif_start_read(dev, sequence);
	adc_context_release(&data->ctx, ret);

	return ret;
}
#endif

/* Mask the interrupts, stop the converter and wait for the result in progress */
static int adc_alif_halt(mm_reg_t regs)
{
	sys_write32(ADC_INTR_ALL, regs + ADC_INTERRUPT_MASK);
	adc_alif_stop(regs);
	if (!WAIT_FOR((sys_read32(regs + ADC_CONTROL) & ADC_CONTROL_ACTIVE) == 0U,
		      ADC_ALIF_STOP_TIMEOUT_US, k_busy_wait(10))) {
		LOG_ERR("Converter did not stop");
		return -ETIMEDOUT;
	}

	return 0;
}

static int adc_alif_hw_init(const struct device *dev)
{
	const struct adc_alif_config *cfg = dev->config;
	mm_reg_t regs = adc_alif_regs(dev);
	int ret;

	/*
	 * PERIPH_CLK must run before an ADC clock gate is enabled.
	 */
	for (size_t i = 0; i < cfg->num_clocks; i++) {
		ret = clock_control_on(cfg->clock_dev, cfg->clock_ids[i]);
		if (ret < 0) {
			return ret;
		}
	}

	/*
	 * The converter is not reset with the CPU core: a previous image can
	 * leave it converting with its interrupts unmasked. Stop it before it
	 * is reconfigured; the result in progress is still loaded.
	 */
	ret = adc_alif_halt(regs);
	if (ret < 0) {
		return ret;
	}

	/* Comparator mode and SAMPLE_INT_CLEAR back to their reset values */
	sys_write32(0U, regs + ADC_CONTROL);

	/* Trims of the analog supply and bandgap, shared with the other analog blocks. */
	ret = alif_cmp_trim_ldo_bandgap(cfg->cmp0);
	if (ret < 0) {
		return ret;
	}

	if (cfg->adc24) {
		adc_alif_update(regs + ADC_PERIPH, ADC24_EN | ADC24_OUTPUT_RATE_MSK,
				ADC24_EN | FIELD_PREP(ADC24_OUTPUT_RATE_MSK, cfg->output_rate));
		sys_write32(ADC24_SAMPLE_HOLD_EN, regs + ADC_SAMPLE_WIDTH);
	} else {
		adc_alif_update(regs + ADC_REG1,
				ADC12_COMPARATOR_EN | ADC12_COMP_BIAS_MSK | ADC12_VCM_DIV,
				ADC12_COMPARATOR_EN | ADC12_VCM_DIV |
					FIELD_PREP(ADC12_COMP_BIAS_MSK, cfg->comparator_bias));
	}

	/* The averaging and shift are programmed for each read */
	sys_write32(cfg->clock_div, regs + ADC_CLK_DIVISOR);

	sys_write32(ADC_INTR_ALL, regs + ADC_INTERRUPT);

	return 0;
}

static int adc_alif_pm_action(const struct device *dev, enum pm_device_action action)
{
	const struct adc_alif_config *cfg = dev->config;
	int ret;

	switch (action) {
	case PM_DEVICE_ACTION_RESUME:
		ret = pinctrl_apply_state(cfg->pcfg, PINCTRL_STATE_DEFAULT);
		if (ret < 0 && ret != -ENOENT) {
			return ret;
		}
		return adc_alif_hw_init(dev);
	case PM_DEVICE_ACTION_SUSPEND:
		ret = adc_alif_halt(adc_alif_regs(dev));
		if (ret < 0) {
			return ret;
		}
		ret = pinctrl_apply_state(cfg->pcfg, PINCTRL_STATE_SLEEP);
		if (ret < 0 && ret != -ENOENT) {
			return ret;
		}
		/*
		 * Only the instance gate is turned off. PERIPH_CLK is shared by all
		 * ADCs, and may only be gated after every ADC gate is disabled.
		 */
		return clock_control_off(cfg->clock_dev, cfg->pclk_id);
	case PM_DEVICE_ACTION_TURN_ON:
	case PM_DEVICE_ACTION_TURN_OFF:
		return 0;
	default:
		return -ENOTSUP;
	}
}

static int adc_alif_init(const struct device *dev)
{
	const struct adc_alif_config *cfg = dev->config;
	struct adc_alif_data *data = dev->data;
	int ret;

	DEVICE_MMIO_MAP(dev, K_MEM_CACHE_NONE);

	data->dev = dev;

	if (!device_is_ready(cfg->clock_dev) || !device_is_ready(cfg->vdd_ana) ||
	    !device_is_ready(cfg->bandgap) || !device_is_ready(cfg->vref) ||
	    !device_is_ready(cfg->cmp0)) {
		return -ENODEV;
	}

	/*
	 * The analog supply, the bandgap and the reference buffer are held for
	 * the life of the device
	 */
	ret = regulator_enable(cfg->vdd_ana);
	if (ret < 0) {
		return ret;
	}

	ret = regulator_enable(cfg->bandgap);
	if (ret < 0) {
		return ret;
	}

	ret = regulator_enable(cfg->vref);
	if (ret < 0) {
		return ret;
	}

	adc_context_init(&data->ctx);

	/* The interrupts are enabled once hw_init() has stopped the converter */
	ret = pm_device_driver_init(dev, adc_alif_pm_action);
	if (ret < 0) {
		return ret;
	}

	cfg->irq_config_func();

	adc_context_unlock_unconditionally(&data->ctx);

	return 0;
}

#define ADC_ALIF_API(name, vref_mv)                                                                \
	static DEVICE_API(adc, name) = {                                                           \
		.channel_setup = adc_alif_channel_setup,                                           \
		.read = adc_alif_read,                                                             \
		IF_ENABLED(CONFIG_ADC_ASYNC, (.read_async = adc_alif_read_async,))                 \
		.ref_internal = (vref_mv),                                                         \
	}

ADC_ALIF_API(adc_alif12_api, ADC12_REF_INTERNAL_MV);
/* The ADC24 reference voltage is not characterized, so no value is reported */
ADC_ALIF_API(adc_alif24_api, 0U);

#define ADC_ALIF_IRQ_CONNECT(n, name)                                                              \
	do {                                                                                       \
		IRQ_CONNECT(DT_INST_IRQ_BY_NAME(n, name, irq),                                     \
			    DT_INST_IRQ_BY_NAME(n, name, priority), adc_alif_##name##_isr,         \
			    DEVICE_DT_INST_GET(n), 0);                                             \
		irq_enable(DT_INST_IRQ_BY_NAME(n, name, irq));                                     \
	} while (false)

#define ADC_ALIF_CLOCK_ID(node_id, prop, idx)                                                      \
	(clock_control_subsys_t)DT_CLOCKS_CELL_BY_IDX(node_id, idx, clkid),

#define ADC_ALIF_INIT(n, type, api, sample_width_val, comp_bias_val, rate_val, has_tsens_val)      \
	PINCTRL_DT_INST_DEFINE(n);                                                                 \
                                                                                                   \
	static const clock_control_subsys_t adc_alif_clocks_##type##_##n[] = {                     \
		DT_INST_FOREACH_PROP_ELEM(n, clocks, ADC_ALIF_CLOCK_ID)};                          \
                                                                                                   \
	static void adc_alif_irq_config_##type##_##n(void)                                         \
	{                                                                                          \
		ADC_ALIF_IRQ_CONNECT(n, done0);                                                    \
		ADC_ALIF_IRQ_CONNECT(n, done1);                                                    \
	}                                                                                          \
                                                                                                   \
	static const struct adc_alif_config adc_alif_config_##type##_##n = {                       \
		DEVICE_MMIO_ROM_INIT(DT_DRV_INST(n)),                                              \
		.vdd_ana = DEVICE_DT_GET(DT_INST_PHANDLE(n, vdd_ana_supply)),                      \
		.bandgap = DEVICE_DT_GET(DT_INST_PHANDLE(n, bandgap_supply)),                      \
		.vref = DEVICE_DT_GET(DT_INST_PHANDLE(n, vref_supply)),                            \
		.cmp0 = DEVICE_DT_GET(DT_INST_PHANDLE(n, alif_cmp0)),                              \
		.clock_dev = DEVICE_DT_GET(DT_INST_CLOCKS_CTLR(n)),                                \
		.clock_ids = adc_alif_clocks_##type##_##n,                                         \
		.num_clocks = ARRAY_SIZE(adc_alif_clocks_##type##_##n),                            \
		.pclk_id = (clock_control_subsys_t)DT_INST_CLOCKS_CELL_BY_NAME(n, pclk, clkid),    \
		.adc_clk_id =                                                                      \
			(clock_control_subsys_t)DT_INST_CLOCKS_CELL_BY_NAME(n, adc_clk, clkid),    \
		.pcfg = PINCTRL_DT_INST_DEV_CONFIG_GET(n),                                         \
		.irq_config_func = adc_alif_irq_config_##type##_##n,                               \
		.clock_div = DT_INST_PROP(n, clock_div),                                           \
		.sample_width = (sample_width_val),                                                \
		.comparator_bias = (comp_bias_val),                                                \
		.output_rate = (rate_val),                                                         \
		.adc24 = (type == 24),                                                             \
		.has_tsens = (has_tsens_val),                                                      \
	};                                                                                         \
                                                                                                   \
	static struct adc_alif_data adc_alif_data_##type##_##n = {                                 \
		ADC_CONTEXT_INIT_TIMER(adc_alif_data_##type##_##n, ctx),                           \
		ADC_CONTEXT_INIT_LOCK(adc_alif_data_##type##_##n, ctx),                            \
		ADC_CONTEXT_INIT_SYNC(adc_alif_data_##type##_##n, ctx),                            \
	};                                                                                         \
                                                                                                   \
	PM_DEVICE_DT_INST_DEFINE(n, adc_alif_pm_action);                                           \
                                                                                                   \
	DEVICE_DT_INST_DEFINE(n, adc_alif_init, PM_DEVICE_DT_INST_GET(n),                          \
			      &adc_alif_data_##type##_##n, &adc_alif_config_##type##_##n,          \
			      POST_KERNEL, CONFIG_ADC_INIT_PRIORITY, &api);

#define DT_DRV_COMPAT alif_ensemble_adc12

#define ADC_ALIF12_INIT(n)                                                                         \
	ADC_ALIF_INIT(n, 12, adc_alif12_api, DT_INST_PROP(n, sample_width),                        \
		      DT_INST_PROP(n, comparator_bias), 0U, DT_INST_PROP(n, temperature_sensor))

DT_INST_FOREACH_STATUS_OKAY(ADC_ALIF12_INIT)

#undef DT_DRV_COMPAT
#define DT_DRV_COMPAT alif_ensemble_adc24

/* The output rate register value is the index of the rate in the binding enum */
#define ADC_ALIF24_INIT(n)                                                                         \
	ADC_ALIF_INIT(n, 24, adc_alif24_api, 0U, 0U, DT_INST_ENUM_IDX(n, output_rate), false)

DT_INST_FOREACH_STATUS_OKAY(ADC_ALIF24_INIT)
