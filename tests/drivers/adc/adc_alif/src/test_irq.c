/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 Analog Devices, Inc.
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * Interrupts: DONE1 completes every read and DONE0 every result of a
 * sequencer scan. Once a read is complete, the converter is stopped, the
 * interrupts are masked again and no interrupt is left pending.
 */

#include <zephyr/kernel.h>
#include <zephyr/ztest.h>

#include "adc_alif_test.h"

static void check_idle(const struct alif_adc *adc)
{
	zassert_equal(alif_adc_reg(adc, REG_START_SRC), 0U, "%s still started", adc->name);
	zassert_equal(alif_adc_reg(adc, REG_INTERRUPT_MASK), INTR_ALL, "%s left unmasked",
		      adc->name);
	zassert_equal(alif_adc_reg(adc, REG_INTERRUPT) & (INTR_DONE0 | INTR_DONE1), 0U,
		      "%s DONE0 or DONE1 not cleared", adc->name);
}

/*
 * A single-channel read of the steady input completes on DONE1. After it,
 * the converter is stopped, every interrupt is masked, and neither DONE0 nor
 * DONE1 is left set. The read time is printed.
 */
ZTEST(adc_alif_irq, test_done1)
{
	FOR_EACH_ADC(adc) {
		int32_t value;
		int64_t start;

		zassert_ok(alif_adc_setup(adc, adc->steady_channel, adc->steady_differential,
					  ADC_GAIN_1, ADC_ACQ_TIME_DEFAULT));

		/* A read waits for DONE1, and does not complete without it */
		start = k_uptime_get();
		zassert_ok(alif_adc_read_one(adc, adc->steady_channel, adc->steady_differential,
					     &value),
			   "%s read", adc->name);
		TC_PRINT("%s: read in %lld ms\n", adc->name, k_uptime_get() - start);

		check_idle(adc);
	}
}

/*
 * A sequencer scan of the first three inputs loads one result per channel on
 * DONE0, is converted as a scan, and leaves the converter idle as in
 * test_done1. Runs with CONFIG_ADC_ALIF_SEQUENCER_SCAN only.
 */
ZTEST(adc_alif_irq, test_done0)
{
	Z_TEST_SKIP_IFNDEF(CONFIG_ADC_ALIF_SEQUENCER_SCAN);

	FOR_EACH_ADC(adc) {
		uint32_t channels = alif_adc_first_channels(alif_adc_channels(adc, adc->adc24), 3U);
		uint32_t diff = adc->adc24 ? channels : 0U;
		int32_t values[3];
		size_t count;

		for (uint8_t ch = 0; ch < 6U; ch++) {
			if ((channels & BIT(ch)) != 0U) {
				zassert_ok(alif_adc_setup(adc, ch, adc->adc24, ADC_GAIN_1,
							  ADC_ACQ_TIME_DEFAULT));
			}
		}

		/* The channels share their settings, so one scan loads all results */
		zassert_ok(alif_adc_read(adc, channels, diff, 0U, 0U, values, ARRAY_SIZE(values),
					 &count),
			   "%s scan", adc->name);
		zassert_equal(count, POPCOUNT(channels), "%s wrote %zu results", adc->name,
			      count);
		zassert_equal(SEQ_FIXED(alif_adc_reg(adc, REG_SEQUENCER_CTRL)), 0U,
			      "%s not scanned", adc->name);

		check_idle(adc);
	}
}

ZTEST_SUITE(adc_alif_irq, NULL, NULL, NULL, NULL, NULL);
