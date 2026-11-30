/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 Analog Devices, Inc.
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * Instance table and helpers shared by the Alif ADC test suites.
 *
 * The suites print their data as CSV lines on the console, for
 * scripts/adc_alif_log.py:
 *   ADCREG,<tag>,<adc>,<register>,<offset>,<value>
 *   ADCSAMPLE,<tag>,<adc>,<channel>,<pin>,<differential>,<gain>,<resolution>,<raw>,<mV>
 *   ADCRATE,<tag>,<adc>,<mode>,<channels>,<results>,<elapsed_us>,<results_per_s>
 */

#include <string.h>

#include <zephyr/devicetree.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/printk.h>
#include <zephyr/sys/util.h>

#include "adc_alif_test.h"

/*
 * On the RTSS-HE, the console is UART2 on P1_0 and P1_1: ADC121 inputs 2 and
 * 3, and its differential pair 1, are not converted.
 */
#if DT_SAME_NODE(DT_CHOSEN(zephyr_console), DT_NODELABEL(uart2))
#define ADC121_SKIP_SE   (BIT(2) | BIT(3))
#define ADC121_SKIP_DIFF BIT(1)
#else
#define ADC121_SKIP_SE   0U
#define ADC121_SKIP_DIFF 0U
#endif

#define ALIF_ADC_ENTRY(label, adc_name, steady, steady_diff, pair, skip_se_val, skip_diff_val)     \
	IF_ENABLED(DT_NODE_HAS_STATUS_OKAY(DT_NODELABEL(label)), ({                                \
		.name = adc_name,                                                                  \
		.dev = DEVICE_DT_GET(DT_NODELABEL(label)),                                         \
		.base = DT_REG_ADDR(DT_NODELABEL(label)),                                          \
		.clock_dev = DEVICE_DT_GET(DT_CLOCKS_CTLR_BY_NAME(DT_NODELABEL(label), pclk)),     \
		.pclk_id = (clock_control_subsys_t)DT_CLOCKS_CELL_BY_NAME(DT_NODELABEL(label),     \
									  pclk, clkid),            \
		.adc_clk_id = (clock_control_subsys_t)DT_CLOCKS_CELL_BY_NAME(DT_NODELABEL(label),  \
									     adc_clk, clkid),      \
		.adc24 = DT_NODE_HAS_COMPAT(DT_NODELABEL(label), alif_ensemble_adc24),             \
		.tsens = DT_PROP_OR(DT_NODELABEL(label), temperature_sensor, false),               \
		.clock_div = DT_PROP(DT_NODELABEL(label), clock_div),                              \
		.sample_width = DT_PROP_OR(DT_NODELABEL(label), sample_width, 0),                  \
		.comp_bias = DT_PROP_OR(DT_NODELABEL(label), comparator_bias, 0),                  \
		.rate_idx = DT_ENUM_IDX_OR(DT_NODELABEL(label), output_rate, 0),                   \
		.steady_channel = (steady),                                                        \
		.steady_differential = (steady_diff),                                              \
		.steady_pair = (pair),                                                             \
		.skip_se = (skip_se_val),                                                          \
		.skip_diff = (skip_diff_val),                                                      \
	},))

const struct alif_adc alif_adcs[] = {
	ALIF_ADC_ENTRY(adc0, "ADC120", 6, false, -1, 0U, 0U)
	ALIF_ADC_ENTRY(adc1, "ADC121", 1, false, 0, ADC121_SKIP_SE, ADC121_SKIP_DIFF)
	ALIF_ADC_ENTRY(adc2, "ADC122", 6, false, -1, 0U, 0U)
	ALIF_ADC_ENTRY(adc24, "ADC24", 3, true, -1, 0U, 0U)
};

const size_t alif_adc_count = ARRAY_SIZE(alif_adcs);

BUILD_ASSERT(ARRAY_SIZE(alif_adcs) > 0, "No Alif ADC enabled");

/* Every instance references the same ANA, CMP0 and ADC_VREF nodes */
#define SHARED_NODE DT_COMPAT_GET_ANY_STATUS_OKAY(alif_ensemble_adc12)

static const struct {
	const char *name;
	uintptr_t addr;
} shared_regs[] = {
	{"ADC_VREF", DT_REG_ADDR(DT_PHANDLE(SHARED_NODE, vref_supply)) + ADC_VREF_REG},
	{"CMP_REG2", DT_REG_ADDR(DT_PHANDLE(SHARED_NODE, alif_cmp0)) + CMP0_CMP_COMP_REG2},
	{"VBAT_ANA_REG2",
	 DT_REG_ADDR(DT_PARENT(DT_PHANDLE(SHARED_NODE, vdd_ana_supply))) + ANA_VBAT_ANA_REG2},
};

static const struct {
	const char *name;
	uint32_t offset;
} instance_regs[] = {
	{"START_SRC", REG_START_SRC},
	{"COMP_THRESH_A", REG_COMP_THRESH_A},
	{"COMP_THRESH_B", REG_COMP_THRESH_B},
	{"CLK_DIVISOR", REG_CLK_DIVISOR},
	{"INTERRUPT", REG_INTERRUPT},
	{"INTERRUPT_MASK", REG_INTERRUPT_MASK},
	{"SAMPLE_WIDTH", REG_SAMPLE_WIDTH},
	{"AVG_NUM", REG_AVG_NUM},
	{"SHIFT_CONTROL", REG_SHIFT_CONTROL},
	{"CONTROL", REG_CONTROL},
	{"SEQUENCER_CTRL", REG_SEQUENCER_CTRL},
	{"REG1", REG_REG1},
	{"ADC_SEL", REG_ADC_SEL},
	{"PERIPH", REG_PERIPH},
	{"SAMPLE_REG_0", REG_SAMPLE_REG(0)},
	{"SAMPLE_REG_1", REG_SAMPLE_REG(1)},
	{"SAMPLE_REG_2", REG_SAMPLE_REG(2)},
	{"SAMPLE_REG_3", REG_SAMPLE_REG(3)},
	{"SAMPLE_REG_4", REG_SAMPLE_REG(4)},
	{"SAMPLE_REG_5", REG_SAMPLE_REG(5)},
	{"SAMPLE_REG_6", REG_SAMPLE_REG(6)},
	{"SAMPLE_REG_7", REG_SAMPLE_REG(7)},
	{"SAMPLE_REG_8", REG_SAMPLE_REG(8)},
};

/* Ensemble E8 DevKit pins (ANA_S0 to ANA_S17) */
static const char *const adc12_pins[3][6] = {
	{"P0_0", "P0_1", "P0_2", "P0_3", "P0_4", "P0_5"},
	{"P0_6", "P0_7", "P1_0", "P1_1", "P1_2", "P1_3"},
	{"P1_4", "P1_5", "P1_6", "P1_7", "P2_0", "P2_1"},
};

static const char *const adc12_diff_pins[3][3] = {
	{"P0_0-P0_1", "P0_2-P0_3", "P0_4-P0_5"},
	{"P0_6-P0_7", "P1_0-P1_1", "P1_2-P1_3"},
	{"P1_4-P1_5", "P1_6-P1_7", "P2_0-P2_1"},
};

static const char *const adc24_pins[4] = {"P0_0-P0_4", "P0_1-P0_5", "P0_2-P0_6", "P0_3-P0_7"};

const char *alif_adc_pin(const struct alif_adc *adc, uint8_t ch, bool differential)
{
	int idx = adc->name[5] - '0';

	if (adc->adc24) {
		return (ch < ARRAY_SIZE(adc24_pins)) ? adc24_pins[ch] : "-";
	}

	if (idx < 0 || idx > 2) {
		return "-";
	}

	if (differential) {
		return (ch < 3U) ? adc12_diff_pins[idx][ch] : "-";
	}

	if (ch == 6U) {
		return "TSENS";
	}

	return (ch < 6U) ? adc12_pins[idx][ch] : "-";
}

uint8_t alif_adc_num_channels(const struct alif_adc *adc, bool differential)
{
	if (adc->adc24) {
		return 4U;
	}

	if (differential) {
		return 3U;
	}

	return adc->tsens ? 7U : 6U;
}

uint32_t alif_adc_channels(const struct alif_adc *adc, bool differential)
{
	return BIT_MASK(alif_adc_num_channels(adc, differential)) &
	       ~(differential ? adc->skip_diff : adc->skip_se);
}

uint32_t alif_adc_first_channels(uint32_t channels, size_t n)
{
	uint32_t first = 0U;

	while (channels != 0U && n > 0U) {
		uint32_t lowest = BIT(find_lsb_set(channels) - 1U);

		first |= lowest;
		channels &= ~lowest;
		n--;
	}

	return first;
}

uint8_t alif_adc_width(const struct alif_adc *adc)
{
	return adc->adc24 ? 24U : 12U;
}

uint8_t alif_adc_resolution(const struct alif_adc *adc)
{
	return alif_adc_width(adc) + TEST_EXTRA_BITS;
}

int32_t alif_adc_range_min(uint8_t resolution, bool differential)
{
	return differential ? -(int32_t)(BIT64(resolution - 1U)) : 0;
}

int32_t alif_adc_range_max(uint8_t resolution, bool differential)
{
	return (int32_t)((differential ? BIT64(resolution - 1U) : BIT64(resolution)) - 1U);
}

int32_t alif_adc_min(const struct alif_adc *adc, bool differential)
{
	return alif_adc_range_min(alif_adc_resolution(adc), differential);
}

int32_t alif_adc_max(const struct alif_adc *adc, bool differential)
{
	return alif_adc_range_max(alif_adc_resolution(adc), differential);
}

void alif_adc_expected_format(const struct alif_adc *adc, uint8_t resolution,
			      uint8_t oversampling, uint32_t *avg_num, uint32_t *shift_control)
{
	uint8_t avg_log2 = adc->adc24 ? oversampling : MAX(oversampling, 1U);
	uint8_t shift = alif_adc_width(adc) + avg_log2 - resolution;

	*avg_num = BIT(avg_log2);
	*shift_control = MIN(shift, 8U) | SHIFT_RIGHT;
}

int alif_adc_expected_pga(const struct alif_adc *adc, enum adc_gain gain)
{
	static const enum adc_gain adc24_gains[] = {
		ADC_GAIN_2,  ADC_GAIN_4,  ADC_GAIN_8,   ADC_GAIN_16,
		ADC_GAIN_32, ADC_GAIN_64, ADC_GAIN_128,
	};

	if (gain == ADC_GAIN_1) {
		return 0;
	}

	if (!adc->adc24) {
		/* Code 4 is 12 dB */
		return (gain == ADC_GAIN_4) ? (int)(BIT(0) | (4U << 1)) : -1;
	}

	for (size_t i = 0; i < ARRAY_SIZE(adc24_gains); i++) {
		if (adc24_gains[i] == gain) {
			return (int)(BIT(0) | ((i + 1U) << 1));
		}
	}

	return -1;
}

uint32_t alif_adc_reg(const struct alif_adc *adc, uint32_t offset)
{
	return sys_read32(adc->base + offset);
}

void alif_adc_reg_write(const struct alif_adc *adc, uint32_t offset, uint32_t value)
{
	sys_write32(value, adc->base + offset);
}

uint32_t alif_adc_shared_reg(const char *name)
{
	for (size_t i = 0; i < ARRAY_SIZE(shared_regs); i++) {
		if (strcmp(shared_regs[i].name, name) == 0) {
			return sys_read32(shared_regs[i].addr);
		}
	}

	return 0U;
}

void alif_adc_dump(const struct alif_adc *adc, const char *tag)
{
	for (size_t i = 0; i < ARRAY_SIZE(instance_regs); i++) {
		printk("ADCREG,%s,%s,%s,0x%02x,0x%08x\n", tag, adc->name, instance_regs[i].name,
		       instance_regs[i].offset, alif_adc_reg(adc, instance_regs[i].offset));
	}
}

void alif_adc_dump_shared(const char *tag)
{
	for (size_t i = 0; i < ARRAY_SIZE(shared_regs); i++) {
		printk("ADCREG,%s,SHARED,%s,0x%08lx,0x%08x\n", tag, shared_regs[i].name,
		       (unsigned long)shared_regs[i].addr, sys_read32(shared_regs[i].addr));
	}
}

#define SAMPLE_REG_MARK 0xFFFFFFFFU

bool alif_adc_mark_sample_regs(const struct alif_adc *adc)
{
	bool kept = true;

	for (uint32_t n = 0; n < SEQ_INPUTS; n++) {
		alif_adc_reg_write(adc, REG_SAMPLE_REG(n), SAMPLE_REG_MARK);
		kept = kept && (alif_adc_reg(adc, REG_SAMPLE_REG(n)) == SAMPLE_REG_MARK);
	}

	return kept;
}

uint32_t alif_adc_loaded_sample_regs(const struct alif_adc *adc)
{
	uint32_t loaded = 0U;

	for (uint32_t n = 0; n < SEQ_INPUTS; n++) {
		if (alif_adc_reg(adc, REG_SAMPLE_REG(n)) != SAMPLE_REG_MARK) {
			loaded |= BIT(n);
		}
	}

	return loaded;
}

int alif_adc_setup(const struct alif_adc *adc, uint8_t ch, bool differential,
		   enum adc_gain gain, uint16_t acq_time)
{
	struct adc_channel_cfg cfg = {
		.gain = gain,
		.reference = ADC_REF_INTERNAL,
		.acquisition_time = acq_time,
		.channel_id = ch,
		.differential = differential,
	};

	return adc_channel_setup(adc->dev, &cfg);
}

int alif_adc_setup_all(const struct alif_adc *adc, uint32_t *channels)
{
	uint32_t rest = alif_adc_channels(adc, adc->adc24);
	int ret;

	*channels = 0U;

	while (rest != 0U) {
		uint8_t ch = find_lsb_set(rest) - 1U;

		ret = alif_adc_setup(adc, ch, adc->adc24, ADC_GAIN_1, ADC_ACQ_TIME_DEFAULT);
		if (ret < 0) {
			return ret;
		}
		*channels |= BIT(ch);
		rest &= ~BIT(ch);
	}

	return 0;
}

#define READ_BUF_WORDS 64U
#define READ_BUF_MARK  0xA5U

static uint32_t read_buf[READ_BUF_WORDS];

static int read_sequence(const struct alif_adc *adc, uint32_t channels, uint32_t diff,
			 uint8_t resolution, uint8_t oversampling, uint16_t extra_samplings,
			 uint32_t interval_us, int32_t *out, size_t out_len, size_t *count)
{
	size_t size = (resolution <= 16U) ? sizeof(uint16_t) : sizeof(uint32_t);
	size_t per_sampling = POPCOUNT(channels);
	size_t n = per_sampling * (1U + extra_samplings);
	struct adc_sequence_options options = {
		.extra_samplings = extra_samplings,
		.interval_us = interval_us,
	};
	struct adc_sequence seq = {
		.channels = channels,
		.buffer = read_buf,
		.buffer_size = n * size,
		.resolution = resolution,
		.oversampling = oversampling,
		.options = (extra_samplings != 0U) ? &options : NULL,
	};
	int ret;

	/* Leave room behind the results to catch overruns */
	if (n > out_len || (n + 1U) * size > sizeof(read_buf)) {
		return -E2BIG;
	}

	memset(read_buf, READ_BUF_MARK, sizeof(read_buf));

	ret = adc_read(adc->dev, &seq);
	if (ret < 0) {
		return ret;
	}

	if (count != NULL) {
		size_t total = sizeof(read_buf) / size;
		size_t written = 0U;

		for (size_t i = 0; i < total; i++) {
			bool marked = (size == sizeof(uint16_t))
					      ? (((uint16_t *)read_buf)[i] == 0xA5A5U)
					      : (read_buf[i] == 0xA5A5A5A5U);

			if (!marked) {
				written = i + 1U;
			}
		}
		*count = written;
	}

	for (size_t i = 0; i < n; i++) {
		/* Results are stored lowest channel first in each sampling */
		uint32_t rest = channels;
		uint8_t ch = 0U;

		for (size_t k = 0; k <= i % per_sampling; k++) {
			ch = find_lsb_set(rest) - 1U;
			rest &= ~BIT(ch);
		}

		if (size == sizeof(uint16_t)) {
			uint16_t raw = ((uint16_t *)read_buf)[i];

			out[i] = ((diff & BIT(ch)) != 0U) ? (int32_t)(int16_t)raw : (int32_t)raw;
		} else {
			out[i] = (int32_t)read_buf[i];
		}
	}

	return 0;
}

int alif_adc_read(const struct alif_adc *adc, uint32_t channels, uint32_t diff,
		  uint16_t extra_samplings, uint32_t interval_us, int32_t *out, size_t out_len,
		  size_t *count)
{
	return read_sequence(adc, channels, diff, alif_adc_resolution(adc), TEST_OVERSAMPLING,
			     extra_samplings, interval_us, out, out_len, count);
}

int alif_adc_read_one(const struct alif_adc *adc, uint8_t ch, bool differential,
		      int32_t *value)
{
	return alif_adc_read(adc, BIT(ch), differential ? BIT(ch) : 0U, 0U, 0U, value, 1U, NULL);
}

int alif_adc_read_format(const struct alif_adc *adc, uint8_t ch, bool differential,
			 uint8_t resolution, uint8_t oversampling, int32_t *value)
{
	return read_sequence(adc, BIT(ch), differential ? BIT(ch) : 0U, resolution, oversampling,
			     0U, 0U, value, 1U, NULL);
}

bool alif_adc_is_tsens(const struct alif_adc *adc, uint8_t ch, bool differential)
{
	return adc->tsens && !differential && ch == TSENS_CHANNEL;
}

/*
 * Whether an input is a high-impedance source: the temperature sensor, or an
 * input of the ADC12 steady pair, whose positive pin is held by the pad
 * pull-down only.
 */
static bool needs_settling(const struct alif_adc *adc, uint8_t ch, bool differential)
{
	uint8_t pair = (uint8_t)adc->steady_pair;

	if (alif_adc_is_tsens(adc, ch, differential)) {
		return true;
	}

	if (adc->adc24 || adc->steady_pair < 0) {
		return false;
	}

	return differential ? (ch == pair) : ((ch / 2U) == pair);
}

int alif_adc_settle(const struct alif_adc *adc, uint8_t ch, bool differential)
{
	int32_t value;
	int ret;

	if (!needs_settling(adc, ch, differential)) {
		return 0;
	}

	for (uint32_t i = 0U; i < TSENS_SETTLE_READS; i++) {
		ret = alif_adc_read_one(adc, ch, differential, &value);
		if (ret < 0) {
			return ret;
		}
	}

	return 0;
}

const char *alif_adc_gain_name(enum adc_gain gain)
{
	switch (gain) {
	case ADC_GAIN_1:
		return "1";
	case ADC_GAIN_2:
		return "2";
	case ADC_GAIN_4:
		return "4";
	case ADC_GAIN_8:
		return "8";
	case ADC_GAIN_16:
		return "16";
	case ADC_GAIN_32:
		return "32";
	case ADC_GAIN_64:
		return "64";
	case ADC_GAIN_128:
		return "128";
	default:
		return "?";
	}
}

void alif_adc_print_sample_res(const struct alif_adc *adc, const char *tag, uint8_t ch,
			       bool differential, enum adc_gain gain, uint8_t resolution,
			       int32_t value)
{
	int32_t mv = value;
	uint16_t ref = adc_ref_internal(adc->dev);

	printk("ADCSAMPLE,%s,%s,%u,%s,%u,%s,%u,%d,", tag, adc->name, ch,
	       alif_adc_pin(adc, ch, differential), differential ? 1U : 0U,
	       alif_adc_gain_name(gain), resolution, value);

	/* No reference voltage is reported for the ADC24 */
	if (ref != 0U && adc_raw_to_millivolts(ref, gain,
					       differential ? resolution - 1U : resolution,
					       &mv) == 0) {
		printk("%d\n", mv);
	} else {
		printk("\n");
	}
}

void alif_adc_print_sample(const struct alif_adc *adc, const char *tag, uint8_t ch,
			   bool differential, enum adc_gain gain, int32_t value)
{
	alif_adc_print_sample_res(adc, tag, ch, differential, gain, alif_adc_resolution(adc),
				  value);
}

int alif_adc_wait_idle(const struct alif_adc *adc, uint32_t timeout_ms)
{
	int64_t end = k_uptime_get() + timeout_ms;

	while ((alif_adc_reg(adc, REG_CONTROL) & CONTROL_ACTIVE) != 0U) {
		if (k_uptime_get() > end) {
			return -ETIMEDOUT;
		}
		k_msleep(1);
	}

	return 0;
}

uint32_t alif_adc_read_time_ms(const struct alif_adc *adc, uint8_t ch, bool differential)
{
	int64_t start = k_uptime_get();
	int32_t value;

	(void)alif_adc_read_one(adc, ch, differential, &value);

	return MAX((uint32_t)(k_uptime_get() - start), 1U);
}
