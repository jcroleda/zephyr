/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 Analog Devices, Inc.
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * Multiple inputs: sequences of several channels of one ADC, converted one
 * channel at a time or, with CONFIG_ADC_ALIF_SEQUENCER_SCAN, in one scan of
 * the hardware sequencer, and all ADCs converting at the same time.
 */

#include <stdlib.h>

#include <zephyr/kernel.h>
#include <zephyr/ztest.h>

#include "adc_alif_test.h"

#define MAX_RESULTS 32U

/* Results of the steady channel in a sequence and alone may differ by this */
#define STEADY_TOLERANCE_DIV 16

static void check_results(const struct alif_adc *adc, const char *tag, uint32_t channels,
			  uint32_t diff, const int32_t *values, size_t n)
{
	uint32_t per_sampling = POPCOUNT(channels);

	for (size_t i = 0; i < n; i++) {
		uint32_t rest = channels;
		uint8_t ch = 0U;

		for (size_t k = 0; k <= i % per_sampling; k++) {
			ch = find_lsb_set(rest) - 1U;
			rest &= ~BIT(ch);
		}

		alif_adc_print_sample(adc, tag, ch, (diff & BIT(ch)) != 0U, ADC_GAIN_1, values[i]);
		zassert_between_inclusive(values[i], alif_adc_min(adc, (diff & BIT(ch)) != 0U),
					  alif_adc_max(adc, (diff & BIT(ch)) != 0U),
					  "%s ch%u result %d", adc->name, ch, values[i]);
	}
}

/* After a sequence, the sequencer shows which path converted it */
static void check_sequencer(const struct alif_adc *adc, uint32_t channels, bool scan)
{
	uint32_t seq = alif_adc_reg(adc, REG_SEQUENCER_CTRL);

	if (scan) {
		zassert_equal(SEQ_FIXED(seq), 0U, "%s not scanned", adc->name);
		zassert_equal(SEQ_INIT(seq), find_lsb_set(channels) - 1U, "%s SEQUENCER_INIT",
			      adc->name);
		zassert_equal(SEQ_MASKED(seq), ~channels & 0x1FFU, "%s MASKED", adc->name);
	} else {
		zassert_equal(SEQ_FIXED(seq), 1U, "%s scanned", adc->name);
		zassert_equal(SEQ_INIT(seq), find_msb_set(channels) - 1U, "%s SEQUENCER_INIT",
			      adc->name);
	}
}

/*
 * All inputs of an ADC in one sequence, single-ended on the ADC12 and
 * differential on the ADC24: one result per channel, each within range. The
 * sequencer shows a scan with CONFIG_ADC_ALIF_SEQUENCER_SCAN, and otherwise
 * stays fixed on the last channel converted.
 */
ZTEST(adc_alif_multi, test_all_inputs)
{
	FOR_EACH_ADC(adc) {
		uint32_t channels;
		uint32_t diff;
		int32_t values[MAX_RESULTS];
		size_t count;

		zassert_ok(alif_adc_setup_all(adc, &channels), "%s setup", adc->name);
		diff = adc->adc24 ? channels : 0U;

		zassert_ok(alif_adc_read(adc, channels, diff, 0U, 0U, values, ARRAY_SIZE(values),
					 &count),
			   "%s read", adc->name);
		zassert_equal(count, POPCOUNT(channels), "%s wrote %zu results", adc->name,
			      count);
		alif_adc_dump(adc, "multi_all");
		check_results(adc, "multi_all", channels, diff, values, count);
		check_sequencer(adc, channels, IS_ENABLED(CONFIG_ADC_ALIF_SEQUENCER_SCAN));
	}
}

/*
 * The steady input converted within a sequence of all inputs matches a read
 * of it alone, within 1/STEADY_TOLERANCE_DIV of the result range.
 */
ZTEST(adc_alif_multi, test_sequence_matches_single)
{
	FOR_EACH_ADC(adc) {
		uint32_t channels;
		uint32_t diff;
		uint8_t ch = adc->steady_channel;
		/* A 32-bit differential range does not fit in an int32_t */
		int64_t span = (int64_t)alif_adc_max(adc, adc->steady_differential) -
			       alif_adc_min(adc, adc->steady_differential);
		int32_t values[MAX_RESULTS];
		int32_t single;
		int32_t in_seq;

		zassert_ok(alif_adc_setup_all(adc, &channels));
		diff = adc->adc24 ? channels : 0U;
		zassert_true((channels & BIT(ch)) != 0U, "%s steady channel missing", adc->name);

		zassert_ok(alif_adc_read_one(adc, ch, adc->steady_differential, &single));
		zassert_ok(alif_adc_read(adc, channels, diff, 0U, 0U, values, ARRAY_SIZE(values),
					 NULL));
		in_seq = values[POPCOUNT(channels & BIT_MASK(ch))];

		alif_adc_print_sample(adc, "multi_single", ch, adc->steady_differential,
				      ADC_GAIN_1, single);
		alif_adc_print_sample(adc, "multi_in_seq", ch, adc->steady_differential,
				      ADC_GAIN_1, in_seq);

		zassert_true(llabs((int64_t)in_seq - single) <= span / STEADY_TOLERANCE_DIV,
			     "%s ch%u: %d in a sequence, %d alone", adc->name, ch, in_seq, single);
	}
}

/*
 * Channels with different analog settings are never scanned: differential
 * pair 0 with two single-ended inputs on the ADC12, and three pairs with
 * different gains on the ADC24. The read gives three results within range,
 * converted one channel at a time.
 */
ZTEST(adc_alif_multi, test_mixed_settings)
{
	FOR_EACH_ADC(adc) {
		uint32_t channels = BIT(0) | BIT(1) | BIT(2);
		uint32_t diff;
		int32_t values[3];
		size_t count;

		if (adc->adc24) {
			/* Different gains */
			for (uint8_t ch = 0; ch < 3U; ch++) {
				zassert_ok(alif_adc_setup(adc, ch, true,
							  (ch == 1U) ? ADC_GAIN_2 : ADC_GAIN_1,
							  ADC_ACQ_TIME_DEFAULT));
			}
			diff = channels;
		} else {
			/* Differential pair 0 (inputs 0 and 1) and two single-ended inputs */
			uint32_t se = alif_adc_first_channels(alif_adc_channels(adc, false) &
								      ~(BIT(0) | BIT(1)),
							      2U);

			zassert_ok(alif_adc_setup(adc, 0, true, ADC_GAIN_1, ADC_ACQ_TIME_DEFAULT));
			for (uint8_t ch = 2U; ch < 6U; ch++) {
				if ((se & BIT(ch)) != 0U) {
					zassert_ok(alif_adc_setup(adc, ch, false, ADC_GAIN_1,
								  ADC_ACQ_TIME_DEFAULT));
				}
			}
			channels = BIT(0) | se;
			diff = BIT(0);
		}

		zassert_ok(alif_adc_read(adc, channels, diff, 0U, 0U, values, ARRAY_SIZE(values),
					 &count));
		zassert_equal(count, 3U, "%s wrote %zu results", adc->name, count);
		alif_adc_dump(adc, "multi_mixed");
		check_results(adc, "multi_mixed", channels, diff, values, count);
		check_sequencer(adc, channels, false);
	}
}

/*
 * A sequence of the first four inputs with two extra samplings: three
 * samplings of four results each, all within range.
 */
ZTEST(adc_alif_multi, test_sequence_repeated)
{
	FOR_EACH_ADC(adc) {
		uint32_t channels = alif_adc_first_channels(alif_adc_channels(adc, adc->adc24), 4U);
		uint32_t diff = adc->adc24 ? channels : 0U;
		int32_t values[12];
		size_t count;

		for (uint8_t ch = 0; ch < 6U; ch++) {
			if ((channels & BIT(ch)) != 0U) {
				zassert_ok(alif_adc_setup(adc, ch, adc->adc24, ADC_GAIN_1,
							  ADC_ACQ_TIME_DEFAULT));
			}
		}

		zassert_ok(alif_adc_read(adc, channels, diff, 2U, 0U, values, ARRAY_SIZE(values),
					 &count));
		zassert_equal(count, ARRAY_SIZE(values), "%s wrote %zu results", adc->name,
			      count);
		check_results(adc, "multi_repeat", channels, diff, values, count);
	}
}

/*
 * All ADCs convert at the same time: an asynchronous read of all inputs is
 * started on every ADC, then each is awaited and completes with result 0
 * before the timeout. Runs with CONFIG_ADC_ASYNC only.
 */
ZTEST(adc_alif_multi, test_all_adcs_at_once)
{
	Z_TEST_SKIP_IFNDEF(CONFIG_ADC_ASYNC);

#ifdef CONFIG_ADC_ASYNC
	static uint32_t bufs[4][8];
	struct k_poll_signal signals[4];
	struct k_poll_event events[4];
	struct adc_sequence seqs[4];
	uint32_t timeout = 100U;
	size_t n = 0U;

	zassert_true(alif_adc_count <= ARRAY_SIZE(seqs));

	FOR_EACH_ADC(adc) {
		uint32_t channels;

		zassert_ok(alif_adc_setup_all(adc, &channels));
		timeout += 10U * alif_adc_read_time_ms(adc, 0, adc->adc24) * POPCOUNT(channels);

		seqs[n] = (struct adc_sequence){
			.channels = channels,
			.buffer = bufs[n],
			.buffer_size = sizeof(bufs[n]),
			.resolution = alif_adc_resolution(adc),
			.oversampling = TEST_OVERSAMPLING,
		};
		k_poll_signal_init(&signals[n]);
		k_poll_event_init(&events[n], K_POLL_TYPE_SIGNAL, K_POLL_MODE_NOTIFY_ONLY,
				  &signals[n]);
		n++;
	}

	n = 0U;
	FOR_EACH_ADC(adc) {
		zassert_ok(adc_read_async(adc->dev, &seqs[n], &signals[n]), "%s async",
			   adc->name);
		n++;
	}

	n = 0U;
	FOR_EACH_ADC(adc) {
		unsigned int signaled;
		int result;

		zassert_ok(k_poll(&events[n], 1, K_MSEC(timeout)), "%s timed out", adc->name);
		k_poll_signal_check(&signals[n], &signaled, &result);
		zassert_ok(result, "%s result", adc->name);
		n++;
	}
#endif
}

ZTEST_SUITE(adc_alif_multi, NULL, NULL, NULL, NULL, NULL);
