/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 Analog Devices, Inc.
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * Throughput: results per second of single-channel reads and of sequences
 * of all channels, and the conversions per second they take: each result
 * sums 2^oversampling conversions, two at least on the ADC12. Printed as
 * ADCRATE lines.
 */

#include <zephyr/kernel.h>
#include <zephyr/ztest.h>

#include "adc_alif_test.h"

#define DURATION_MS CONFIG_TEST_ADC_ALIF_THROUGHPUT_MS

static void report(const struct alif_adc *adc, const char *mode, uint32_t channels,
		   uint32_t results, uint64_t elapsed_us)
{
	uint32_t rate = (elapsed_us != 0U) ? (uint32_t)((results * 1000000ULL) / elapsed_us) : 0U;

	printk("ADCRATE,throughput,%s,%s,0x%03x,%u,%u,%u\n", adc->name, mode, channels, results,
	       (uint32_t)elapsed_us, rate);
}

/* Read a sequence until the duration has passed */
static void measure_reads(const struct alif_adc *adc, const char *mode, uint32_t channels)
{
	uint32_t diff = adc->adc24 ? channels : 0U;
	int32_t values[16];
	uint32_t results = 0U;
	uint64_t start = k_ticks_to_us_floor64(k_uptime_ticks());
	uint64_t now;

	do {
		zassert_ok(alif_adc_read(adc, channels, diff, 0U, 0U, values, ARRAY_SIZE(values),
					 NULL),
			   "%s read", adc->name);
		results += POPCOUNT(channels);
		now = k_ticks_to_us_floor64(k_uptime_ticks());
	} while (now - start < DURATION_MS * 1000ULL);

	report(adc, mode, channels, results, now - start);
	report(adc, "conversions", channels,
	       results * BIT(adc->adc24 ? TEST_OVERSAMPLING : MAX(TEST_OVERSAMPLING, 1)),
	       now - start);
	zassert_true(results > 0U);
}

/*
 * Rate of single-channel reads of input 0, single-ended on the ADC12 and
 * differential on the ADC24, over CONFIG_TEST_ADC_ALIF_THROUGHPUT_MS.
 */
ZTEST(adc_alif_throughput, test_single_channel)
{
	FOR_EACH_ADC(adc) {
		zassert_ok(alif_adc_setup(adc, 0, adc->adc24, ADC_GAIN_1, ADC_ACQ_TIME_DEFAULT));
		measure_reads(adc, "read_single", BIT(0));
	}
}

/*
 * Rate of reads of a sequence of all inputs over the same duration, scanned
 * with CONFIG_ADC_ALIF_SEQUENCER_SCAN and otherwise one channel at a time.
 */
ZTEST(adc_alif_throughput, test_all_channels)
{
	FOR_EACH_ADC(adc) {
		uint32_t channels;

		zassert_ok(alif_adc_setup_all(adc, &channels));
		measure_reads(adc,
			      IS_ENABLED(CONFIG_ADC_ALIF_SEQUENCER_SCAN) ? "read_scan"
									  : "read_fixed",
			      channels);
	}
}

ZTEST_SUITE(adc_alif_throughput, NULL, NULL, NULL, NULL, NULL);
