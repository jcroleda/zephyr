/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 Analog Devices, Inc.
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * Register map: the fields the driver programs from the devicetree, the
 * channel configuration, the averaging and shift of a read and a scan are
 * read back and compared with the expected values. Each step is also dumped
 * as ADCREG lines.
 */

#include <stdio.h>
#include <stdlib.h>

#include <zephyr/kernel.h>
#include <zephyr/pm/device.h>
#include <zephyr/ztest.h>

#include "adc_alif_test.h"

#define IDLE_TIMEOUT_MS 2000U

static void check_static_fields(const struct alif_adc *adc)
{
	uint32_t reg1 = alif_adc_reg(adc, REG_REG1);
	uint32_t periph = alif_adc_reg(adc, REG_PERIPH);

	zassert_equal(alif_adc_reg(adc, REG_CLK_DIVISOR), adc->clock_div, "%s CLK_DIVISOR",
		      adc->name);

	if (adc->adc24) {
		zassert_true((periph & PERIPH_ADC24_EN) != 0U, "%s ADC24_EN", adc->name);
		zassert_equal(PERIPH_ADC24_RATE(periph), adc->rate_idx, "%s ADC24_OUTPUT_RATE",
			      adc->name);
		zassert_equal(alif_adc_reg(adc, REG_SAMPLE_WIDTH), SAMPLE_WIDTH_ADC24_HOLD,
			      "%s SAMPLE_HOLD", adc->name);
	} else {
		zassert_true((reg1 & REG1_COMP_EN) != 0U, "%s COMPARATOR_EN", adc->name);
		zassert_equal(REG1_COMP_BIAS(reg1), adc->comp_bias, "%s COMPARATOR_BIAS",
			      adc->name);
		zassert_true((reg1 & REG1_VCM_DIV) != 0U, "%s VCM_RDIV_EN", adc->name);
	}
}

/* Averaging and shift of the last read */
static void check_format_fields(const struct alif_adc *adc, uint8_t resolution,
				uint8_t oversampling)
{
	uint32_t avg_num;
	uint32_t shift_control;

	alif_adc_expected_format(adc, resolution, oversampling, &avg_num, &shift_control);

	zassert_equal(alif_adc_reg(adc, REG_AVG_NUM), avg_num, "%s AVG_NUM for %u bits, %u",
		      adc->name, resolution, oversampling);
	zassert_equal(alif_adc_reg(adc, REG_SHIFT_CONTROL), shift_control,
		      "%s SHIFT_CONTROL for %u bits, %u", adc->name, resolution, oversampling);
}

/* Converter stopped, interrupts masked, sequencer fixed on ch */
static void check_idle_fixed(const struct alif_adc *adc, uint8_t ch)
{
	uint32_t seq = alif_adc_reg(adc, REG_SEQUENCER_CTRL);

	zassert_equal(alif_adc_reg(adc, REG_START_SRC), 0U, "%s START_SRC", adc->name);
	zassert_equal(alif_adc_reg(adc, REG_INTERRUPT_MASK), INTR_ALL, "%s INTERRUPT_MASK",
		      adc->name);
	zassert_equal(SEQ_FIXED(seq), 1U, "%s sequencer MODE", adc->name);
	zassert_equal(SEQ_INIT(seq), ch, "%s SEQUENCER_INIT", adc->name);
	zassert_equal(SEQ_MASKED(seq), ~BIT(ch) & 0x1FFU, "%s MASKED", adc->name);
}

/*
 * After initialization, the shared analog registers hold what the ADCs
 * need: the reference buffer enabled in ADC_VREF, the LDO and bandgap trims
 * in CMP0 REG2, and the analog LDO and bandgap enabled in VBAT_ANA_REG2.
 */
ZTEST(adc_alif_regs, test_shared_registers)
{
	uint32_t cmp_reg2 = alif_adc_shared_reg("CMP_REG2");

	alif_adc_dump_shared("init");

	zassert_true((alif_adc_shared_reg("ADC_VREF") & VREF_BUF_EN) != 0U, "VREF buffer off");
	zassert_equal(CMP_REG2_LDO(cmp_reg2), CMP_REG2_TRIM, "LDO trim");
	zassert_equal(CMP_REG2_BG(cmp_reg2), CMP_REG2_TRIM, "bandgap trim");
	zassert_equal(alif_adc_shared_reg("VBAT_ANA_REG2") & VBAT_ANA_REG2_EN, VBAT_ANA_REG2_EN,
		      "analog LDO and bandgap off");
}

/*
 * Each ADC is ready after initialization, with its devicetree configuration
 * programmed: the clock divider, and the comparator and common-mode
 * settings of the ADC12 or the enable, output rate, bias and sample and
 * hold of the ADC24. The converter is stopped with its interrupts masked.
 */
ZTEST(adc_alif_regs, test_init_fields)
{
	FOR_EACH_ADC(adc) {
		zassert_true(device_is_ready(adc->dev), "%s not ready", adc->name);
		alif_adc_dump(adc, "init");
		check_static_fields(adc);
		zassert_equal(alif_adc_reg(adc, REG_START_SRC), 0U, "%s START_SRC", adc->name);
		zassert_equal(alif_adc_reg(adc, REG_INTERRUPT_MASK), INTR_ALL,
			      "%s INTERRUPT_MASK", adc->name);
	}
}

/*
 * Set up, read and check one channel configuration. A negative
 * expected_width, an unsupported gain or the PGA on a single-ended channel
 * must be rejected instead.
 */
static void check_channel(const struct alif_adc *adc, uint8_t ch, bool differential,
			  enum adc_gain gain, uint16_t acq_time, int32_t expected_width)
{
	char tag[32];
	int pga = alif_adc_expected_pga(adc, gain);
	bool valid = pga >= 0 && (pga == 0 || differential) && expected_width >= 0;
	int32_t value;
	uint32_t loaded;
	bool marked;
	int ret;

	ret = alif_adc_setup(adc, ch, differential, gain, acq_time);
	if (!valid) {
		zassert_equal(ret, -EINVAL, "%s ch%u gain %s accepted", adc->name, ch,
			      alif_adc_gain_name(gain));
		return;
	}
	zassert_ok(ret, "%s ch%u setup", adc->name, ch);

	marked = alif_adc_mark_sample_regs(adc);
	zassert_ok(alif_adc_read_one(adc, ch, differential, &value), "%s ch%u read", adc->name,
		   ch);

	snprintf(tag, sizeof(tag), "ch%u_%s_g%s_w%d", ch, differential ? "diff" : "se",
		 alif_adc_gain_name(gain), (int)expected_width);
	alif_adc_dump(adc, tag);
	alif_adc_print_sample(adc, tag, ch, differential, gain, value);

	zassert_between_inclusive(value, alif_adc_min(adc, differential),
				  alif_adc_max(adc, differential), "%s ch%u result %d", adc->name,
				  ch, value);
	check_idle_fixed(adc, ch);
	check_static_fields(adc);
	check_format_fields(adc, alif_adc_resolution(adc), TEST_OVERSAMPLING);

	zassert_equal(PERIPH_PGA(alif_adc_reg(adc, REG_PERIPH)), (uint32_t)pga, "%s PGA",
		      adc->name);

	if (!adc->adc24) {
		zassert_equal((alif_adc_reg(adc, REG_REG1) & REG1_DIFFERENTIAL) != 0U,
			      differential, "%s DIFFERENTIAL_EN", adc->name);
		zassert_equal(alif_adc_reg(adc, REG_SAMPLE_WIDTH) & 0xFFFFU,
			      (uint32_t)expected_width, "%s SAMPLE_WIDTH", adc->name);
	}

	/* The result must land in the sample register of the channel */
	if (marked) {
		loaded = alif_adc_loaded_sample_regs(adc);
		printk("ADCREG,%s,%s,LOADED_SAMPLE_REGS,-,0x%03x\n", tag, adc->name, loaded);
		zassert_equal(loaded, BIT(ch), "%s ch%u loaded sample registers 0x%03x",
			      adc->name, ch, loaded);
	} else {
		TC_PRINT("%s: sample registers do not keep a written value\n", adc->name);
	}
}

/* Minimum sample width for the clock configuration, -1 if not available */
static int32_t min_sample_width(const struct alif_adc *adc, uint32_t *pclk)
{
	uint32_t adc_clk;

	if (clock_control_get_rate(adc->clock_dev, adc->pclk_id, pclk) < 0 ||
	    clock_control_get_rate(adc->clock_dev, adc->adc_clk_id, &adc_clk) < 0 ||
	    adc_clk == 0U) {
		return -1;
	}

	return MAX((int32_t)DIV_ROUND_UP(3ULL * adc->clock_div * *pclk, 2ULL * adc_clk), 2);
}

static int32_t width_or_invalid(int64_t cycles, int32_t min)
{
	return (cycles >= min && cycles <= 32) ? (int32_t)cycles : -1;
}

/*
 * Each channel setup is programmed as configured: every single-ended input
 * and differential pair, the PGA gains (on the ADC12 only in differential
 * mode, unsupported ones rejected), and acquisition times in ticks,
 * nanoseconds and microseconds at and beyond their limits. After each read
 * the converter is idle and fixed on the channel, and the result is in the
 * sample register of the channel.
 */
ZTEST(adc_alif_regs, test_channel_fields)
{
	static const enum adc_gain gains[] = {
		ADC_GAIN_1,  ADC_GAIN_2,  ADC_GAIN_4,  ADC_GAIN_8,   ADC_GAIN_16,
		ADC_GAIN_32, ADC_GAIN_64, ADC_GAIN_128, ADC_GAIN_1_2,
	};

	FOR_EACH_ADC(adc) {
		uint32_t pclk = 0U;
		int32_t min = adc->adc24 ? 0 : min_sample_width(adc, &pclk);
		int32_t dflt = adc->adc24 ? 0 : width_or_invalid(adc->sample_width, min);

		TC_PRINT("%s: %u-bit results, minimum sample width %d PCLK cycles\n",
			 adc->name, alif_adc_resolution(adc), min);

		if (adc->adc24) {
			for (uint8_t ch = 0; ch < 4U; ch++) {
				check_channel(adc, ch, true, ADC_GAIN_1, ADC_ACQ_TIME_DEFAULT, 0);
			}
			for (size_t g = 0; g < ARRAY_SIZE(gains); g++) {
				check_channel(adc, 0, true, gains[g], ADC_ACQ_TIME_DEFAULT, 0);
			}
			continue;
		}

		zassert_true(min > 0, "%s clock rates not available", adc->name);

		for (uint8_t ch = 0; ch < alif_adc_num_channels(adc, false); ch++) {
			if ((alif_adc_channels(adc, false) & BIT(ch)) != 0U) {
				check_channel(adc, ch, false, ADC_GAIN_1, ADC_ACQ_TIME_DEFAULT,
					      dflt);
			}
		}

		for (uint8_t ch = 0; ch < alif_adc_num_channels(adc, true); ch++) {
			if ((alif_adc_channels(adc, true) & BIT(ch)) != 0U) {
				check_channel(adc, ch, true, ADC_GAIN_1, ADC_ACQ_TIME_DEFAULT,
					      dflt);
				check_channel(adc, ch, true, ADC_GAIN_4, ADC_ACQ_TIME_DEFAULT,
					      dflt);
			}
		}

		/* The ADC12 PGA requires differential mode */
		check_channel(adc, 0, false, ADC_GAIN_4, ADC_ACQ_TIME_DEFAULT, dflt);
		check_channel(adc, 0, true, ADC_GAIN_2, ADC_ACQ_TIME_DEFAULT, dflt);

		/* Acquisition times in every unit, at and outside the limits */
		check_channel(adc, 0, false, ADC_GAIN_1, ADC_ACQ_TIME(ADC_ACQ_TIME_TICKS, 32),
			      width_or_invalid(32, min));
		check_channel(adc, 0, false, ADC_GAIN_1, ADC_ACQ_TIME(ADC_ACQ_TIME_TICKS, min),
			      width_or_invalid(min, min));
		check_channel(adc, 0, false, ADC_GAIN_1,
			      ADC_ACQ_TIME(ADC_ACQ_TIME_TICKS, min - 1),
			      width_or_invalid(min - 1, min));
		check_channel(adc, 0, false, ADC_GAIN_1, ADC_ACQ_TIME(ADC_ACQ_TIME_TICKS, 33),
			      -1);
		check_channel(adc, 0, false, ADC_GAIN_1,
			      ADC_ACQ_TIME(ADC_ACQ_TIME_NANOSECONDS, 200),
			      width_or_invalid(DIV_ROUND_UP(200ULL * pclk, NSEC_PER_SEC), min));
		check_channel(adc, 0, false, ADC_GAIN_1,
			      ADC_ACQ_TIME(ADC_ACQ_TIME_MICROSECONDS, 1),
			      width_or_invalid(DIV_ROUND_UP(1ULL * pclk, USEC_PER_SEC), min));

		/* Leave channel 0 in its default configuration */
		check_channel(adc, 0, false, ADC_GAIN_1, ADC_ACQ_TIME_DEFAULT, dflt);
	}
}

static void dump_format(const struct alif_adc *adc, const char *tag)
{
	printk("ADCREG,%s,%s,AVG_NUM,0x%02x,0x%08x\n", tag, adc->name, REG_AVG_NUM,
	       alif_adc_reg(adc, REG_AVG_NUM));
	printk("ADCREG,%s,%s,SHIFT_CONTROL,0x%02x,0x%08x\n", tag, adc->name, REG_SHIFT_CONTROL,
	       alif_adc_reg(adc, REG_SHIFT_CONTROL));
}

/* A result at a resolution, scaled to the conversion width */
static int64_t to_width(int32_t value, uint8_t resolution, uint8_t width)
{
	if (resolution >= width) {
		return arithmetic_shift_right(value, resolution - width);
	}

	return (int64_t)value * (int64_t)BIT64(width - resolution);
}

/*
 * Each oversampling with resolutions above, at and below the conversion
 * width. Half the width needs more shift than the hardware does, for the
 * ADC24 and for the ADC12 with oversampling. Scaled to the conversion width,
 * every result must match a plain read of the steady input within its noise
 * and the step of the resolution: a wrong shift is off by a factor of two.
 * The temperature sensor is read with the longest sample pulse and settled
 * before the plain read, see TSENS_ACQ_TIME and TSENS_SETTLE_READS.
 */
ZTEST(adc_alif_regs, test_format_fields)
{
	static const uint8_t oversamplings[] = {0U, 1U, 4U, 8U};

	FOR_EACH_ADC(adc) {
		uint8_t ch = adc->steady_channel;
		bool diff = adc->steady_differential;
		uint8_t width = alif_adc_width(adc);
		int64_t noise = (int64_t)BIT64(width) / 64;
		uint16_t acq_time = alif_adc_is_tsens(adc, ch, diff) ? TSENS_ACQ_TIME
								     : ADC_ACQ_TIME_DEFAULT;
		int32_t ref;

		zassert_ok(alif_adc_setup(adc, ch, diff, ADC_GAIN_1, acq_time));
		zassert_ok(alif_adc_settle(adc, ch, diff), "%s settle", adc->name);
		zassert_ok(alif_adc_read_format(adc, ch, diff, width, 0U, &ref), "%s read",
			   adc->name);
		alif_adc_print_sample_res(adc, "format_ref", ch, diff, ADC_GAIN_1, width, ref);

		for (size_t i = 0; i < ARRAY_SIZE(oversamplings); i++) {
			uint8_t os = oversamplings[i];
			const uint8_t resolutions[] = {width + os, width, width / 2U};

			for (size_t r = 0; r < ARRAY_SIZE(resolutions); r++) {
				uint8_t res = resolutions[r];
				int64_t step = (int64_t)BIT64(width - MIN(res, width));
				int64_t scaled;
				int32_t value;
				char tag[24];

				zassert_ok(alif_adc_read_format(adc, ch, diff, res, os, &value),
					   "%s read at %u bits, oversampling %u", adc->name, res,
					   os);

				snprintf(tag, sizeof(tag), "format_o%u_r%u", os, res);
				dump_format(adc, tag);
				alif_adc_print_sample_res(adc, tag, ch, diff, ADC_GAIN_1, res,
							  value);

				check_format_fields(adc, res, os);
				zassert_between_inclusive(
					value, alif_adc_range_min(res, diff),
					alif_adc_range_max(res, diff), "%s %d at %u bits",
					adc->name, value, res);

				scaled = to_width(value, res, width);
				zassert_true(llabs(scaled - ref) <= noise + step,
					     "%s %d at %u bits, oversampling %u: %lld at %u bits, "
					     "plain read %d",
					     adc->name, value, res, os, (long long)scaled, width,
					     ref);
			}
		}
	}
}

/*
 * A sequence of the first three inputs: with CONFIG_ADC_ALIF_SEQUENCER_SCAN
 * one scan from the lowest channel with the others masked, otherwise one
 * channel at a time, ending fixed on the last. The averaging and shift are
 * programmed, the converter is left idle, and each result is in the sample
 * register of its channel.
 */
ZTEST(adc_alif_regs, test_sequence_fields)
{
	FOR_EACH_ADC(adc) {
		uint32_t channels = alif_adc_first_channels(alif_adc_channels(adc, adc->adc24), 3U);
		uint32_t diff = adc->adc24 ? channels : 0U;
		uint32_t rest = channels;
		int32_t values[3];
		uint32_t seq;
		bool marked;

		while (rest != 0U) {
			uint8_t ch = find_lsb_set(rest) - 1U;

			zassert_ok(alif_adc_setup(adc, ch, adc->adc24, ADC_GAIN_1,
						  ADC_ACQ_TIME_DEFAULT));
			rest &= ~BIT(ch);
		}

		marked = alif_adc_mark_sample_regs(adc);
		zassert_ok(alif_adc_read(adc, channels, diff, 0U, 0U, values, ARRAY_SIZE(values),
					 NULL));
		alif_adc_dump(adc, IS_ENABLED(CONFIG_ADC_ALIF_SEQUENCER_SCAN) ? "scan" : "fixed");

		seq = alif_adc_reg(adc, REG_SEQUENCER_CTRL);
		zassert_equal(alif_adc_reg(adc, REG_START_SRC), 0U, "%s START_SRC", adc->name);
		zassert_equal(alif_adc_reg(adc, REG_INTERRUPT_MASK), INTR_ALL,
			      "%s INTERRUPT_MASK", adc->name);

		check_format_fields(adc, alif_adc_resolution(adc), TEST_OVERSAMPLING);

		if (IS_ENABLED(CONFIG_ADC_ALIF_SEQUENCER_SCAN)) {
			/* All channels share their settings: one scan from the lowest */
			zassert_equal(SEQ_FIXED(seq), 0U, "%s scan MODE", adc->name);
			zassert_equal(SEQ_INIT(seq), find_lsb_set(channels) - 1U,
				      "%s SEQUENCER_INIT", adc->name);
			zassert_equal(SEQ_MASKED(seq), ~channels & 0x1FFU, "%s MASKED",
				      adc->name);
		} else {
			/* Fixed on the last channel converted */
			zassert_equal(SEQ_FIXED(seq), 1U, "%s fixed MODE", adc->name);
			zassert_equal(SEQ_INIT(seq), find_msb_set(channels) - 1U,
				      "%s SEQUENCER_INIT", adc->name);
		}

		if (marked) {
			uint32_t loaded = alif_adc_loaded_sample_regs(adc);

			printk("ADCREG,sequence,%s,LOADED_SAMPLE_REGS,-,0x%03x\n", adc->name,
			       loaded);
			zassert_equal(loaded, channels, "%s loaded sample registers 0x%03x",
				      adc->name, loaded);
		}
	}
}

/*
 * Device suspend and resume: suspend turns the instance gate off and leaves
 * the converter stopped with its interrupts masked. Resume programs the
 * devicetree configuration again over values written while suspended, and
 * the next read programs the averaging and shift. Runs with CONFIG_PM_DEVICE
 * only.
 */
ZTEST(adc_alif_regs, test_pm_restore)
{
	Z_TEST_SKIP_IFNDEF(CONFIG_PM_DEVICE);

	FOR_EACH_ADC(adc) {
		bool diff = adc->steady_differential;
		uint32_t scribble = (adc->clock_div == 16U) ? 15U : 16U;
		int32_t value;

		zassert_ok(alif_adc_setup(adc, adc->steady_channel, diff, ADC_GAIN_1,
					  ADC_ACQ_TIME_DEFAULT));

		/*
		 * Suspending turns the instance gate off and leaves the converter
		 * stopped with its interrupts masked. The registers are read with
		 * the gate on again; they keep their contents while it is off.
		 */
		zassert_ok(pm_device_action_run(adc->dev, PM_DEVICE_ACTION_SUSPEND));
		zassert_equal(clock_control_get_status(adc->clock_dev, adc->pclk_id),
			      CLOCK_CONTROL_STATUS_OFF, "%s gate left on", adc->name);
		zassert_ok(clock_control_on(adc->clock_dev, adc->pclk_id));
		alif_adc_dump(adc, "suspended");
		zassert_equal(alif_adc_reg(adc, REG_START_SRC), 0U, "%s START_SRC", adc->name);
		zassert_equal(alif_adc_reg(adc, REG_INTERRUPT_MASK), INTR_ALL,
			      "%s INTERRUPT_MASK", adc->name);
		zassert_ok(alif_adc_wait_idle(adc, IDLE_TIMEOUT_MS));

		/* Resuming programs the configuration again, and a read the format */
		alif_adc_reg_write(adc, REG_CLK_DIVISOR, scribble);
		alif_adc_reg_write(adc, REG_AVG_NUM, 0U);
		zassert_ok(pm_device_action_run(adc->dev, PM_DEVICE_ACTION_RESUME));
		alif_adc_dump(adc, "resumed");
		check_static_fields(adc);

		zassert_ok(alif_adc_read_one(adc, adc->steady_channel, diff, &value));
		check_format_fields(adc, alif_adc_resolution(adc), TEST_OVERSAMPLING);
		alif_adc_print_sample(adc, "resumed", adc->steady_channel, diff, ADC_GAIN_1,
				      value);
	}
}

ZTEST_SUITE(adc_alif_regs, NULL, NULL, NULL, NULL, NULL);
