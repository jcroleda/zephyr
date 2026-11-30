/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 Analog Devices, Inc.
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * Input and output: every channel of every ADC is read and printed as
 * ADCSAMPLE lines, and invalid configurations and read requests are
 * rejected with the documented error codes.
 */

#include <zephyr/devicetree.h>
#include <zephyr/drivers/pinctrl.h>
#include <zephyr/kernel.h>
#include <zephyr/ztest.h>

#include "adc_alif_test.h"

#define SAMPLES_PER_CHANNEL 4U

/* States of the zephyr,user node that pull P0_3 down and back up */
#define PINCTRL_STATE_P0_3_PULL_DOWN PINCTRL_STATE_PRIV_START
#define PINCTRL_STATE_P0_3_PULL_UP   (PINCTRL_STATE_PRIV_START + 1U)

PINCTRL_DT_DEFINE(DT_PATH(zephyr_user));

/* ADC24 pair with P0_3 as its positive input, against the potentiometer on P0_7 */
#define ADC24_SIGN_PAIR 3U

/* Results discarded after a pull change, so that the compared one follows the new input */
#define ADC24_SIGN_SETTLE_READS 2U

/*
 * Tolerance of a 12-bit differential result against the single-ended
 * results of its pins, in steps: above the offsets of the two modes, far
 * below the half-range error of a wrong sign encoding.
 */
#define DIFF_TOLERANCE 64

static void read_and_print(const struct alif_adc *adc, const char *tag, uint8_t ch,
			   bool differential, enum adc_gain gain)
{
	for (uint32_t i = 0; i < SAMPLES_PER_CHANNEL; i++) {
		int32_t value;

		zassert_ok(alif_adc_read_one(adc, ch, differential, &value), "%s ch%u read",
			   adc->name, ch);
		alif_adc_print_sample(adc, tag, ch, differential, gain, value);
		zassert_between_inclusive(value, alif_adc_min(adc, differential),
					  alif_adc_max(adc, differential), "%s ch%u result %d",
					  adc->name, ch, value);
	}
}

/*
 * Each single-ended input of the ADC12 instances, read SAMPLES_PER_CHANNEL
 * times at gain 1: every result is within the range of the resolution.
 * Inputs whose pins serve the board otherwise are skipped.
 */
ZTEST(adc_alif_io, test_read_single_ended)
{
	FOR_EACH_ADC(adc) {
		if (adc->adc24) {
			continue;
		}

		for (uint8_t ch = 0; ch < alif_adc_num_channels(adc, false); ch++) {
			if ((alif_adc_channels(adc, false) & BIT(ch)) == 0U) {
				continue;
			}
			zassert_ok(alif_adc_setup(adc, ch, false, ADC_GAIN_1,
						  ADC_ACQ_TIME_DEFAULT));
			read_and_print(adc, "io_se", ch, false, ADC_GAIN_1);
		}
	}
}

/*
 * Each differential pair of every ADC, read SAMPLES_PER_CHANNEL times at
 * gain 1: every result is within the signed range of the resolution.
 */
ZTEST(adc_alif_io, test_read_differential)
{
	FOR_EACH_ADC(adc) {
		for (uint8_t ch = 0; ch < alif_adc_num_channels(adc, true); ch++) {
			if ((alif_adc_channels(adc, true) & BIT(ch)) == 0U) {
				continue;
			}
			zassert_ok(alif_adc_setup(adc, ch, true, ADC_GAIN_1,
						  ADC_ACQ_TIME_DEFAULT));
			read_and_print(adc, "io_diff", ch, true, ADC_GAIN_1);
		}
	}
}

/* Result of a channel at 12 bits, once the input has settled */
static int32_t read_settled(const struct alif_adc *adc, uint8_t ch, bool differential)
{
	int32_t value;

	zassert_ok(alif_adc_setup(adc, ch, differential, ADC_GAIN_1, ADC_ACQ_TIME_DEFAULT));
	zassert_ok(alif_adc_settle(adc, ch, differential), "%s ch%u settle", adc->name, ch);
	zassert_ok(alif_adc_read_format(adc, ch, differential, 12U, 0U, &value), "%s ch%u read",
		   adc->name, ch);

	return value;
}

/*
 * An ADC12 differential pair with defined inputs reads half the difference
 * of the single-ended results of its pins: a differential step is two
 * single-ended steps.
 */
ZTEST(adc_alif_io, test_differential_sign)
{
	FOR_EACH_ADC(adc) {
		uint8_t pair;
		int32_t pos;
		int32_t neg;
		int32_t diff;

		if (adc->adc24 || adc->steady_pair < 0) {
			continue;
		}

		pair = (uint8_t)adc->steady_pair;
		pos = read_settled(adc, 2U * pair, false);
		neg = read_settled(adc, (2U * pair) + 1U, false);
		diff = read_settled(adc, pair, true);
		TC_PRINT("%s pair %u: %d, single-ended %d and %d\n", adc->name, pair, diff, pos,
			 neg);

		zassert_within(diff, (pos - neg) / 2, DIFF_TOLERANCE,
			       "%s pair %u reads %d, inputs %d and %d", adc->name, pair, diff, pos,
			       neg);
	}
}

/* Read the ADC24 sign pair after a change of its input, discarding the first results */
static int read_adc24_sign_pair(const struct alif_adc *adc, int32_t *value)
{
	int ret = 0;

	for (uint32_t i = 0U; (ret == 0) && (i <= ADC24_SIGN_SETTLE_READS); i++) {
		ret = alif_adc_read_one(adc, ADC24_SIGN_PAIR, true, value);
	}

	return ret;
}

/*
 * ADC24 pair 3 reads below zero with P0_3 pulled down, and below its result
 * with P0_3 pulled up: a negative result is decoded as two's complement at
 * the resolution and oversampling of the suites, and P0_3 is the positive
 * input. P0_3 is pulled up again before the results are checked.
 */
ZTEST(adc_alif_io, test_adc24_sign)
{
	const struct pinctrl_dev_config *pcfg = PINCTRL_DT_DEV_CONFIG_GET(DT_PATH(zephyr_user));

	FOR_EACH_ADC(adc) {
		int32_t up;
		int32_t down = 0;
		int ret;
		int restore;

		if (!adc->adc24) {
			continue;
		}

		zassert_ok(alif_adc_setup(adc, ADC24_SIGN_PAIR, true, ADC_GAIN_1,
					  ADC_ACQ_TIME_DEFAULT));
		zassert_ok(read_adc24_sign_pair(adc, &up), "%s pair %u read", adc->name,
			   ADC24_SIGN_PAIR);

		ret = pinctrl_apply_state(pcfg, PINCTRL_STATE_P0_3_PULL_DOWN);
		if (ret == 0) {
			ret = read_adc24_sign_pair(adc, &down);
		}
		restore = pinctrl_apply_state(pcfg, PINCTRL_STATE_P0_3_PULL_UP);

		zassert_ok(ret, "%s pair %u read with P0_3 pulled down", adc->name,
			   ADC24_SIGN_PAIR);
		zassert_ok(restore, "P0_3 not pulled up again");
		TC_PRINT("%s pair %u: %d with P0_3 pulled up, %d pulled down\n", adc->name,
			 ADC24_SIGN_PAIR, up, down);

		zassert_true(down < 0, "%s pair %u reads %d with P0_3 pulled down", adc->name,
			     ADC24_SIGN_PAIR, down);
		zassert_true(down < up, "%s pair %u reads %d pulled down, %d pulled up", adc->name,
			     ADC24_SIGN_PAIR, down, up);
	}
}

/*
 * Differential pair 0 with each supported PGA gain, 12 dB (ADC_GAIN_4) on
 * the ADC12 and 1 to 128 on the ADC24: the setup is accepted and the
 * results are within range.
 */
ZTEST(adc_alif_io, test_read_gains)
{
	FOR_EACH_ADC(adc) {
		enum adc_gain gains[] = {ADC_GAIN_1, ADC_GAIN_2,  ADC_GAIN_4,  ADC_GAIN_8,
					 ADC_GAIN_16, ADC_GAIN_32, ADC_GAIN_64, ADC_GAIN_128};
		size_t num = adc->adc24 ? ARRAY_SIZE(gains) : 1U;

		/* ADC12: 12 dB only */
		if (!adc->adc24) {
			gains[0] = ADC_GAIN_4;
		}

		for (size_t g = 0; g < num; g++) {
			zassert_ok(alif_adc_setup(adc, 0, true, gains[g], ADC_ACQ_TIME_DEFAULT),
				   "%s gain %s", adc->name, alif_adc_gain_name(gains[g]));
			read_and_print(adc, "io_gain", 0, true, gains[g]);
		}
	}
}

/*
 * Channel 6: the temperature sensor on ADC120 and ADC122 reads within
 * range, and ADC121, which has no sensor, rejects it with -EINVAL.
 */
ZTEST(adc_alif_io, test_temperature_sensor)
{
	FOR_EACH_ADC(adc) {
		int ret;

		if (adc->adc24) {
			continue;
		}

		ret = alif_adc_setup(adc, 6, false, ADC_GAIN_1, ADC_ACQ_TIME_DEFAULT);
		if (!adc->tsens) {
			zassert_equal(ret, -EINVAL, "%s channel 6 accepted", adc->name);
			continue;
		}

		zassert_ok(ret, "%s temperature sensor", adc->name);
		read_and_print(adc, "io_tsens", 6, false, ADC_GAIN_1);
	}
}

/*
 * Channel setups the hardware cannot do fail with -EINVAL: an external
 * reference, a channel beyond the last input and gain 1/2 on every ADC; a
 * gain on a single-ended input, gain 8 and sample widths of 1 and 33 PCLK
 * cycles on the ADC12; a single-ended input and an acquisition time other
 * than the default on the ADC24.
 */
ZTEST(adc_alif_io, test_setup_errors)
{
	FOR_EACH_ADC(adc) {
		struct adc_channel_cfg cfg = {
			.gain = ADC_GAIN_1,
			.reference = ADC_REF_VDD_1,
			.acquisition_time = ADC_ACQ_TIME_DEFAULT,
			.channel_id = 0,
			.differential = adc->adc24,
		};
		uint8_t se = alif_adc_num_channels(adc, false);
		uint8_t diff = alif_adc_num_channels(adc, true);

		zassert_equal(adc_channel_setup(adc->dev, &cfg), -EINVAL, "%s reference",
			      adc->name);

		zassert_equal(alif_adc_setup(adc, diff, true, ADC_GAIN_1, ADC_ACQ_TIME_DEFAULT),
			      -EINVAL, "%s differential channel %u", adc->name, diff);
		zassert_equal(alif_adc_setup(adc, 0, true, ADC_GAIN_1_2, ADC_ACQ_TIME_DEFAULT),
			      -EINVAL, "%s gain 1/2", adc->name);

		if (adc->adc24) {
			zassert_equal(alif_adc_setup(adc, 0, false, ADC_GAIN_1,
						     ADC_ACQ_TIME_DEFAULT),
				      -EINVAL, "%s single-ended", adc->name);
			zassert_equal(alif_adc_setup(adc, 0, true, ADC_GAIN_1,
						     ADC_ACQ_TIME(ADC_ACQ_TIME_TICKS, 16)),
				      -EINVAL, "%s acquisition time", adc->name);
		} else {
			zassert_equal(alif_adc_setup(adc, se, false, ADC_GAIN_1,
						     ADC_ACQ_TIME_DEFAULT),
				      -EINVAL, "%s channel %u", adc->name, se);
			zassert_equal(alif_adc_setup(adc, 0, false, ADC_GAIN_4,
						     ADC_ACQ_TIME_DEFAULT),
				      -EINVAL, "%s single-ended gain", adc->name);
			zassert_equal(alif_adc_setup(adc, 0, true, ADC_GAIN_8,
						     ADC_ACQ_TIME_DEFAULT),
				      -EINVAL, "%s gain 8", adc->name);
			zassert_equal(alif_adc_setup(adc, 0, false, ADC_GAIN_1,
						     ADC_ACQ_TIME(ADC_ACQ_TIME_TICKS, 1)),
				      -EINVAL, "%s 1 tick", adc->name);
			zassert_equal(alif_adc_setup(adc, 0, false, ADC_GAIN_1,
						     ADC_ACQ_TIME(ADC_ACQ_TIME_TICKS, 33)),
				      -EINVAL, "%s 33 ticks", adc->name);
		}
	}
}

/*
 * Read requests the driver cannot do are rejected: no channel, a channel
 * not set up, a resolution of 0 or above the conversion width plus the
 * oversampling, and oversampling 9 with -EINVAL; calibration with -ENOTSUP;
 * a buffer too small with -ENOMEM. Below oversampling 8, the resolution
 * that is one bit too high is accepted with one more bit of oversampling.
 */
ZTEST(adc_alif_io, test_read_errors)
{
	FOR_EACH_ADC(adc) {
		uint8_t width = alif_adc_width(adc);
		uint32_t buf[4];
		struct adc_sequence seq = {
			.channels = BIT(0),
			.buffer = buf,
			.buffer_size = sizeof(buf),
			.resolution = alif_adc_resolution(adc),
			.oversampling = TEST_OVERSAMPLING,
		};
		struct adc_sequence bad;

		zassert_ok(alif_adc_setup(adc, 0, adc->adc24, ADC_GAIN_1, ADC_ACQ_TIME_DEFAULT));
		zassert_ok(adc_read(adc->dev, &seq), "%s valid read", adc->name);

		bad = seq;
		bad.channels = 0U;
		zassert_equal(adc_read(adc->dev, &bad), -EINVAL, "%s no channel", adc->name);

		/* Inputs 7 and 8 can never be set up */
		bad = seq;
		bad.channels = BIT(0) | BIT(8);
		zassert_equal(adc_read(adc->dev, &bad), -EINVAL, "%s unconfigured", adc->name);

		bad = seq;
		bad.resolution = 0U;
		zassert_equal(adc_read(adc->dev, &bad), -EINVAL, "%s resolution 0", adc->name);

		/* The oversampling adds the bits beyond the conversion width */
		bad = seq;
		bad.resolution = width + seq.oversampling + 1U;
		zassert_equal(adc_read(adc->dev, &bad), -EINVAL, "%s resolution %u", adc->name,
			      bad.resolution);
		if (seq.oversampling < 8U) {
			bad.oversampling = seq.oversampling + 1U;
			zassert_ok(adc_read(adc->dev, &bad), "%s resolution %u, oversampling %u",
				   adc->name, bad.resolution, bad.oversampling);
		}

		bad = seq;
		bad.oversampling = 9U;
		zassert_equal(adc_read(adc->dev, &bad), -EINVAL, "%s oversampling 9", adc->name);

		bad = seq;
		bad.calibrate = true;
		zassert_equal(adc_read(adc->dev, &bad), -ENOTSUP, "%s calibrate", adc->name);

		bad = seq;
		bad.buffer_size = 1U;
		zassert_equal(adc_read(adc->dev, &bad), -ENOMEM, "%s buffer", adc->name);
	}
}

/*
 * Repeated samplings of the steady input through the sequence options: four
 * extra samplings at twice the read time give five results, with no overrun.
 */
ZTEST(adc_alif_io, test_repeated_samplings)
{
	FOR_EACH_ADC(adc) {
		uint8_t ch = adc->steady_channel;
		bool diff = adc->steady_differential;
		int32_t values[5];
		size_t count;
		uint32_t interval_us;
		int ret;

		zassert_ok(alif_adc_setup(adc, ch, diff, ADC_GAIN_1, ADC_ACQ_TIME_DEFAULT));

		/* A sampling still converting when the next one is due is an overrun */
		interval_us = 2U * alif_adc_read_time_ms(adc, ch, diff) * USEC_PER_MSEC;
		ret = alif_adc_read(adc, BIT(ch), diff ? BIT(ch) : 0U, 4U, interval_us, values,
				    ARRAY_SIZE(values), &count);
		zassert_ok(ret, "%s read with a %u us interval: %d", adc->name, interval_us, ret);
		zassert_equal(count, ARRAY_SIZE(values), "%s wrote %zu results", adc->name,
			      count);

		for (size_t i = 0; i < ARRAY_SIZE(values); i++) {
			alif_adc_print_sample(adc, "io_repeat", ch, diff, ADC_GAIN_1, values[i]);
		}
	}
}

/*
 * An asynchronous read of the steady input raises its poll signal with
 * result 0 before the timeout. Runs with CONFIG_ADC_ASYNC only.
 */
ZTEST(adc_alif_io, test_read_async)
{
	Z_TEST_SKIP_IFNDEF(CONFIG_ADC_ASYNC);

#ifdef CONFIG_ADC_ASYNC
	FOR_EACH_ADC(adc) {
		uint8_t ch = adc->steady_channel;
		bool diff = adc->steady_differential;
		uint32_t timeout;
		uint32_t buf[2];
		struct adc_sequence seq = {
			.channels = BIT(ch),
			.buffer = buf,
			.buffer_size = sizeof(buf),
			.resolution = alif_adc_resolution(adc),
			.oversampling = TEST_OVERSAMPLING,
		};
		struct k_poll_signal sig;
		struct k_poll_event event =
			K_POLL_EVENT_INITIALIZER(K_POLL_TYPE_SIGNAL, K_POLL_MODE_NOTIFY_ONLY, &sig);
		unsigned int signaled;
		int result;

		zassert_ok(alif_adc_setup(adc, ch, diff, ADC_GAIN_1, ADC_ACQ_TIME_DEFAULT));
		timeout = 10U * alif_adc_read_time_ms(adc, ch, diff) + 100U;

		k_poll_signal_init(&sig);
		zassert_ok(adc_read_async(adc->dev, &seq, &sig), "%s async", adc->name);
		zassert_ok(k_poll(&event, 1, K_MSEC(timeout)), "%s timed out", adc->name);

		k_poll_signal_check(&sig, &signaled, &result);
		zassert_true(signaled != 0U, "%s not signaled", adc->name);
		zassert_ok(result, "%s result", adc->name);
	}
#endif
}

ZTEST_SUITE(adc_alif_io, NULL, NULL, NULL, NULL, NULL);
