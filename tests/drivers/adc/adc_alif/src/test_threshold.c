/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 Analog Devices, Inc.
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * Threshold comparators (adc_alif_threshold.h). Each ADC compares its steady
 * input, and ADC121 also its differential pair 0, with thresholds placed
 * around the value of a read, so that the condition of one comparator holds
 * and the other does not.
 */

#include <zephyr/drivers/adc/adc_alif_threshold.h>
#include <zephyr/kernel.h>
#include <zephyr/pm/device.h>
#include <zephyr/ztest.h>

#include "adc_alif_test.h"

/* Oversampling of the compared results, so that the sum encoding is visible */
#define THR_OVERSAMPLING 2U

struct thr_event {
	struct k_work work;
	struct k_sem sem;
};

static struct thr_event events[ADC_ALIF_THRESHOLD_COUNT];

/* A compared input: a channel of an ADC, single-ended or differential */
struct thr_input {
	const struct alif_adc *adc;
	uint8_t ch;
	bool diff;
};

static struct thr_input steady(const struct alif_adc *adc)
{
	return (struct thr_input){adc, adc->steady_channel, adc->steady_differential};
}

static void event_handler(struct k_work *work)
{
	struct thr_event *ev = CONTAINER_OF(work, struct thr_event, work);

	k_sem_give(&ev->sem);
}

static int set_param(const struct alif_adc *adc, uint8_t th,
		     enum adc_alif_threshold_param_type type, int32_t val)
{
	struct adc_alif_threshold_param param = {.type = type, .val = val};

	return adc_alif_threshold_ctrl_set_param(adc->dev, th, &param);
}

static int set_work(const struct alif_adc *adc, uint8_t th, struct k_work *work)
{
	struct adc_alif_threshold_param param = {
		.type = ADC_ALIF_THRESHOLD_PARAM_WORK,
		.work = work,
	};

	return adc_alif_threshold_ctrl_set_param(adc->dev, th, &param);
}

static void setup_input(const struct thr_input *in)
{
	zassert_ok(alif_adc_setup(in->adc, in->ch, in->diff, ADC_GAIN_1,
				  alif_adc_is_tsens(in->adc, in->ch, in->diff)
					  ? TSENS_ACQ_TIME
					  : ADC_ACQ_TIME_DEFAULT));
}

/*
 * Read an input at the conversion width, the format of a threshold. The
 * margin separates the thresholds from the value and from each other. On the
 * ADC24 it also keeps them on the side of zero of the value, as its
 * comparators order two's complement results as unsigned codes. Returns
 * false if the value is too close to the ends of its range.
 */
static bool input_value(const struct thr_input *in, int32_t *value, int32_t *margin)
{
	const struct alif_adc *adc = in->adc;
	uint8_t width = alif_adc_width(adc);
	int32_t lo = alif_adc_range_min(width, in->diff);
	int32_t hi = alif_adc_range_max(width, in->diff);

	setup_input(in);
	zassert_ok(alif_adc_settle(adc, in->ch, in->diff));
	zassert_ok(alif_adc_read_format(adc, in->ch, in->diff, width, 0U, value), "%s read",
		   adc->name);

	if (adc->adc24) {
		if (*value < 0) {
			hi = -1;
		} else {
			lo = 0;
		}
	}

	/*
	 * The margin must stay well above the noise of a result: a few steps on
	 * the ADC12, about a thousand on the ADC24.
	 */
	*margin = MIN((int32_t)BIT(width - 4U), MIN((*value - lo) / 3, (hi - *value) / 3));
	if (*margin < (adc->adc24 ? 16384 : 16)) {
		TC_PRINT("%s ch%u: input %d too close to the ends of its range, skipped\n",
			 adc->name, in->ch, *value);
		return false;
	}

	return true;
}

/* Time for the comparators to see a number of results */
static k_timeout_t event_timeout(const struct thr_input *in)
{
	uint32_t read_ms = alif_adc_read_time_ms(in->adc, in->ch, in->diff);

	return K_MSEC(50U + (20U * read_ms));
}

static void configure(const struct thr_input *in, enum adc_alif_threshold_mode mode, int32_t a,
		      int32_t b)
{
	const struct alif_adc *adc = in->adc;

	zassert_ok(set_param(adc, ADC_ALIF_THRESHOLD_A, ADC_ALIF_THRESHOLD_PARAM_CHNSEL, in->ch));
	zassert_ok(set_param(adc, ADC_ALIF_THRESHOLD_A, ADC_ALIF_THRESHOLD_PARAM_MODE, mode));
	zassert_ok(set_param(adc, ADC_ALIF_THRESHOLD_A, ADC_ALIF_THRESHOLD_PARAM_OVERSAMPLING,
			     THR_OVERSAMPLING));
	zassert_ok(set_param(adc, ADC_ALIF_THRESHOLD_A, ADC_ALIF_THRESHOLD_PARAM_THVAL, a));
	zassert_ok(set_param(adc, ADC_ALIF_THRESHOLD_B, ADC_ALIF_THRESHOLD_PARAM_THVAL, b));

	for (uint8_t th = 0U; th < ADC_ALIF_THRESHOLD_COUNT; th++) {
		zassert_ok(set_work(adc, th, &events[th].work));
		k_sem_reset(&events[th].sem);
	}
}

/*
 * Register value of a threshold: the sum of 2^avg_log2 results, offset
 * binary on an ADC12 differential channel.
 */
static uint32_t threshold_reg(const struct thr_input *in, uint8_t avg_log2, int32_t threshold)
{
	uint8_t width = alif_adc_width(in->adc);
	uint8_t sum_bits = width + avg_log2;
	uint32_t code = (uint32_t)threshold;

	if (in->diff && !in->adc->adc24) {
		code += BIT(width - 1U);
	}

	code <<= avg_log2;

	return (sum_bits < 32U) ? (code & BIT_MASK(sum_bits)) : code;
}

/*
 * Interrupt bits of a set of comparators: in an ADC24 window across zero,
 * comparator A raises CMPB and B raises CMPA.
 */
static uint32_t cmp_bits(const struct thr_input *in, enum adc_alif_threshold_mode mode,
			 int32_t a, int32_t b, uint32_t comparators)
{
	if (in->adc->adc24 && mode == ADC_ALIF_THRESHOLD_MODE_WINDOW && ((a < 0) != (b < 0))) {
		comparators = ((comparators & BIT(0)) << 1) | ((comparators & BIT(1)) >> 1);
	}

	return INTR_CMP(comparators);
}

/*
 * The channel converts continuously with the averaging and thresholds of
 * the comparators, and the events of the armed comparators are unmasked.
 */
static void check_running(const struct thr_input *in, enum adc_alif_threshold_mode mode,
			  int32_t a, int32_t b, uint32_t armed)
{
	const struct alif_adc *adc = in->adc;
	uint8_t avg_log2 = adc->adc24 ? THR_OVERSAMPLING : MAX(THR_OVERSAMPLING, 1U);
	uint32_t seq = alif_adc_reg(adc, REG_SEQUENCER_CTRL);

	zassert_equal(alif_adc_reg(adc, REG_START_SRC), START_SRC_CONTINUOUS,
		      "%s not converting continuously", adc->name);
	zassert_equal(SEQ_FIXED(seq), 1U, "%s sequencer not fixed", adc->name);
	zassert_equal(SEQ_INIT(seq), in->ch, "%s converts input %u", adc->name, SEQ_INIT(seq));
	zassert_equal(alif_adc_reg(adc, REG_AVG_NUM), BIT(avg_log2), "%s AVG_NUM", adc->name);
	zassert_equal(alif_adc_reg(adc, REG_COMP_THRESH_A), threshold_reg(in, avg_log2, a),
		      "%s threshold A", adc->name);
	zassert_equal(alif_adc_reg(adc, REG_COMP_THRESH_B), threshold_reg(in, avg_log2, b),
		      "%s threshold B", adc->name);
	zassert_equal(CONTROL_INT_CTRL(alif_adc_reg(adc, REG_CONTROL)), (uint32_t)mode,
		      "%s comparator mode", adc->name);
	zassert_equal(alif_adc_reg(adc, REG_INTERRUPT_MASK),
		      INTR_ALL & ~cmp_bits(in, mode, a, b, armed), "%s interrupt mask", adc->name);
}

/* With no comparator enabled, the converter is stopped with every interrupt masked */
static void check_stopped(const struct alif_adc *adc)
{
	zassert_equal(alif_adc_reg(adc, REG_START_SRC), 0U, "%s still started", adc->name);
	zassert_equal(alif_adc_reg(adc, REG_CONTROL) & CONTROL_ACTIVE, 0U, "%s still active",
		      adc->name);
	zassert_equal(alif_adc_reg(adc, REG_INTERRUPT_MASK), INTR_ALL, "%s left unmasked",
		      adc->name);
}

static void enable_both(const struct alif_adc *adc, bool enable)
{
	for (uint8_t th = 0U; th < ADC_ALIF_THRESHOLD_COUNT; th++) {
		zassert_ok(adc_alif_threshold_ctrl_enable(adc->dev, th, enable),
			   "%s comparator %u", adc->name, th);
	}
}

/* Comparator ev raises an event and the other comparator does not */
static void check_event(const struct thr_input *in, enum adc_alif_threshold_mode mode,
			int32_t a, int32_t b, uint8_t ev, k_timeout_t timeout)
{
	const struct alif_adc *adc = in->adc;
	uint8_t other = ADC_ALIF_THRESHOLD_COUNT - 1U - ev;

	configure(in, mode, a, b);
	enable_both(adc, true);

	zassert_ok(k_sem_take(&events[ev].sem, timeout), "%s mode %d (%d, %d): no event %u",
		   adc->name, mode, a, b, ev);
	zassert_equal(k_sem_take(&events[other].sem, timeout), -EAGAIN,
		      "%s mode %d (%d, %d): event %u", adc->name, mode, a, b, other);

	/* The comparator with the event raises no other until enabled again */
	check_running(in, mode, a, b, BIT(other));

	enable_both(adc, false);
	check_stopped(adc);
}

/*
 * In each mode, with thresholds a margin away from the input, only the
 * comparator whose condition holds raises an event. A window takes its
 * thresholds in either order, and keeps the order of differential results
 * across zero.
 */
static void check_modes(const struct thr_input *in)
{
	const struct alif_adc *adc = in->adc;
	k_timeout_t timeout;
	int32_t v;
	int32_t m;

	if (!input_value(in, &v, &m)) {
		return;
	}

	timeout = event_timeout(in);
	TC_PRINT("%s %s ch%u: input %d, thresholds %d away\n", adc->name,
		 in->diff ? "differential" : "single-ended", in->ch, v, m);

	check_event(in, ADC_ALIF_THRESHOLD_MODE_ABOVE, v - m, v + m, ADC_ALIF_THRESHOLD_A,
		    timeout);
	check_event(in, ADC_ALIF_THRESHOLD_MODE_ABOVE, v + m, v - m, ADC_ALIF_THRESHOLD_B,
		    timeout);
	check_event(in, ADC_ALIF_THRESHOLD_MODE_BELOW, v + m, v - m, ADC_ALIF_THRESHOLD_A,
		    timeout);
	check_event(in, ADC_ALIF_THRESHOLD_MODE_BELOW, v - m, v + m, ADC_ALIF_THRESHOLD_B,
		    timeout);
	/* Between the thresholds, then outside them */
	check_event(in, ADC_ALIF_THRESHOLD_MODE_WINDOW, v - m, v + m, ADC_ALIF_THRESHOLD_A,
		    timeout);
	check_event(in, ADC_ALIF_THRESHOLD_MODE_WINDOW, v + m, v + (2 * m), ADC_ALIF_THRESHOLD_B,
		    timeout);
	check_event(in, ADC_ALIF_THRESHOLD_MODE_WINDOW, v + m, v - m, ADC_ALIF_THRESHOLD_A,
		    timeout);

	if (!in->diff) {
		return;
	}

	check_event(in, ADC_ALIF_THRESHOLD_MODE_WINDOW, MIN(v, 0) - m, MAX(v, 0) + m,
		    ADC_ALIF_THRESHOLD_A, timeout);
	if (v < -m) {
		check_event(in, ADC_ALIF_THRESHOLD_MODE_WINDOW, v + m, m, ADC_ALIF_THRESHOLD_B,
			    timeout);
	} else if (v > m) {
		check_event(in, ADC_ALIF_THRESHOLD_MODE_WINDOW, -m, v - m, ADC_ALIF_THRESHOLD_B,
			    timeout);
	}
}

ZTEST(adc_alif_threshold, test_modes)
{
	FOR_EACH_ADC(adc) {
		struct thr_input in = steady(adc);

		check_modes(&in);

		if (adc->steady_pair >= 0) {
			in = (struct thr_input){adc, (uint8_t)adc->steady_pair, true};
			check_modes(&in);
		}
	}
}

/*
 * A comparator raises one event while its condition holds, and another once
 * it is enabled again.
 */
ZTEST(adc_alif_threshold, test_rearm)
{
	FOR_EACH_ADC(adc) {
		struct thr_input in = steady(adc);
		k_timeout_t timeout;
		int32_t v;
		int32_t m;

		if (!input_value(&in, &v, &m)) {
			continue;
		}

		timeout = event_timeout(&in);
		configure(&in, ADC_ALIF_THRESHOLD_MODE_ABOVE, v - m, v + m);
		zassert_ok(adc_alif_threshold_ctrl_enable(adc->dev, ADC_ALIF_THRESHOLD_A, true));

		zassert_ok(k_sem_take(&events[ADC_ALIF_THRESHOLD_A].sem, timeout),
			   "%s no event", adc->name);
		zassert_equal(k_sem_take(&events[ADC_ALIF_THRESHOLD_A].sem, timeout), -EAGAIN,
			      "%s second event before re-enabling", adc->name);

		zassert_ok(adc_alif_threshold_ctrl_enable(adc->dev, ADC_ALIF_THRESHOLD_A, true));
		zassert_ok(k_sem_take(&events[ADC_ALIF_THRESHOLD_A].sem, timeout),
			   "%s no event after re-enabling", adc->name);

		zassert_ok(adc_alif_threshold_ctrl_enable(adc->dev, ADC_ALIF_THRESHOLD_A, false));
		zassert_equal(adc_alif_threshold_ctrl_enable(adc->dev, ADC_ALIF_THRESHOLD_A, false),
			      -EALREADY, "%s disabled twice", adc->name);
		check_stopped(adc);
	}
}

/*
 * A read while the comparators are enabled returns the input, and the
 * comparators resume with their settings, raising no event for the results
 * of the read.
 */
ZTEST(adc_alif_threshold, test_read_pauses)
{
	FOR_EACH_ADC(adc) {
		struct thr_input in = steady(adc);
		k_timeout_t timeout;
		int32_t value;
		int32_t v;
		int32_t m;

		if (!input_value(&in, &v, &m)) {
			continue;
		}

		timeout = event_timeout(&in);
		configure(&in, ADC_ALIF_THRESHOLD_MODE_ABOVE, v - m, v + m);
		enable_both(adc, true);
		zassert_ok(k_sem_take(&events[ADC_ALIF_THRESHOLD_A].sem, timeout),
			   "%s no event", adc->name);

		/* The read averages fewer conversions than the comparators */
		zassert_ok(alif_adc_read_format(adc, adc->steady_channel,
						adc->steady_differential, alif_adc_width(adc), 0U,
						&value),
			   "%s read", adc->name);
		zassert_true(value > v - m && value < v + m, "%s read %d, input %d", adc->name,
			     value, v);

		check_running(&in, ADC_ALIF_THRESHOLD_MODE_ABOVE, v - m, v + m,
			      BIT(ADC_ALIF_THRESHOLD_B));
		zassert_equal(k_sem_take(&events[ADC_ALIF_THRESHOLD_B].sem, timeout), -EAGAIN,
			      "%s event B after the read", adc->name);

		/* The converter runs again after the read */
		zassert_ok(adc_alif_threshold_ctrl_enable(adc->dev, ADC_ALIF_THRESHOLD_A, true));
		zassert_ok(k_sem_take(&events[ADC_ALIF_THRESHOLD_A].sem, timeout),
			   "%s no event after the read", adc->name);

		enable_both(adc, false);
		check_stopped(adc);
	}
}

/*
 * While a comparator is enabled, its parameters, the setup of its channel
 * and a device suspend are refused.
 */
ZTEST(adc_alif_threshold, test_busy)
{
	FOR_EACH_ADC(adc) {
		struct thr_input in = steady(adc);
		int32_t v;
		int32_t m;

		if (!input_value(&in, &v, &m)) {
			continue;
		}

		/* No event: the input stays below threshold A */
		configure(&in, ADC_ALIF_THRESHOLD_MODE_ABOVE, v + m, v + (2 * m));
		zassert_ok(adc_alif_threshold_ctrl_enable(adc->dev, ADC_ALIF_THRESHOLD_A, true));

		zassert_equal(set_param(adc, ADC_ALIF_THRESHOLD_B, ADC_ALIF_THRESHOLD_PARAM_THVAL,
					v),
			      -EBUSY, "%s parameter set while enabled", adc->name);
		zassert_equal(alif_adc_setup(adc, adc->steady_channel, adc->steady_differential,
					     ADC_GAIN_1, ADC_ACQ_TIME_DEFAULT),
			      -EBUSY, "%s channel set up while compared", adc->name);
		if (IS_ENABLED(CONFIG_PM_DEVICE)) {
			zassert_equal(pm_device_action_run(adc->dev, PM_DEVICE_ACTION_SUSPEND),
				      -EBUSY, "%s suspended while compared", adc->name);
		}

		zassert_ok(adc_alif_threshold_ctrl_enable(adc->dev, ADC_ALIF_THRESHOLD_A, false));
		check_stopped(adc);
		zassert_ok(set_param(adc, ADC_ALIF_THRESHOLD_B, ADC_ALIF_THRESHOLD_PARAM_THVAL, v));
	}
}

/* Invalid parameters, thresholds outside the range of the channel, and voltages */
ZTEST(adc_alif_threshold, test_params)
{
	FOR_EACH_ADC(adc) {
		struct adc_alif_threshold_param param = {.type = ADC_ALIF_THRESHOLD_PARAM_MODE};
		struct thr_input in = steady(adc);
		bool diff = adc->steady_differential;
		uint8_t width = alif_adc_width(adc);
		int32_t thrval;

		zassert_equal(adc_alif_threshold_ctrl_set_param(adc->dev, ADC_ALIF_THRESHOLD_COUNT,
								&param),
			      -EINVAL);
		zassert_equal(adc_alif_threshold_ctrl_set_param(adc->dev, ADC_ALIF_THRESHOLD_A,
								NULL),
			      -EINVAL);
		zassert_equal(adc_alif_threshold_ctrl_enable(adc->dev, ADC_ALIF_THRESHOLD_COUNT,
							     true),
			      -EINVAL);
		zassert_equal(set_param(adc, ADC_ALIF_THRESHOLD_A, ADC_ALIF_THRESHOLD_PARAM_CHNSEL,
					-1),
			      -EINVAL);
		zassert_equal(set_param(adc, ADC_ALIF_THRESHOLD_A, ADC_ALIF_THRESHOLD_PARAM_CHNSEL,
					adc->adc24 ? 4 : 7),
			      -EINVAL);
		if (!adc->adc24 && !adc->tsens) {
			zassert_equal(set_param(adc, ADC_ALIF_THRESHOLD_A,
						ADC_ALIF_THRESHOLD_PARAM_CHNSEL, TSENS_CHANNEL),
				      -EINVAL, "%s channel 6 has no input", adc->name);
		}
		zassert_equal(set_param(adc, ADC_ALIF_THRESHOLD_A, ADC_ALIF_THRESHOLD_PARAM_MODE,
					3),
			      -EINVAL);
		zassert_equal(set_param(adc, ADC_ALIF_THRESHOLD_A,
					ADC_ALIF_THRESHOLD_PARAM_OVERSAMPLING, 9),
			      -EINVAL);
		zassert_equal(set_work(adc, ADC_ALIF_THRESHOLD_A, NULL), -EINVAL);
		zassert_equal(adc_alif_threshold_ctrl_enable(adc->dev, ADC_ALIF_THRESHOLD_A, false),
			      -EALREADY);

		setup_input(&in);

		configure(&in, ADC_ALIF_THRESHOLD_MODE_ABOVE, alif_adc_range_max(width, diff) + 1,
			  0);
		zassert_equal(adc_alif_threshold_ctrl_enable(adc->dev, ADC_ALIF_THRESHOLD_A, true),
			      -ERANGE, "%s threshold above the range", adc->name);
		configure(&in, ADC_ALIF_THRESHOLD_MODE_ABOVE, alif_adc_range_min(width, diff) - 1,
			  0);
		zassert_equal(adc_alif_threshold_ctrl_enable(adc->dev, ADC_ALIF_THRESHOLD_A, true),
			      -ERANGE, "%s threshold below the range", adc->name);
		check_stopped(adc);

		/* The ADC24 reference voltage is not characterized */
		if (adc->adc24) {
			zassert_equal(adc_alif_threshold_mv_to_thrval(adc->dev, 0, &thrval),
				      -ENOTSUP);
			continue;
		}

		/* A single-ended channel with no gain, against the 1.8 V reference */
		zassert_ok(adc_alif_threshold_mv_to_thrval(adc->dev, 900, &thrval));
		zassert_equal(thrval, 2048, "%s 900 mV is %d", adc->name, thrval);
		zassert_equal(adc_alif_threshold_mv_to_thrval(adc->dev, -1, &thrval), -ERANGE);
		zassert_equal(adc_alif_threshold_mv_to_thrval(adc->dev, 1800, &thrval), -ERANGE);
	}
}

static void *threshold_setup(void)
{
	for (uint8_t th = 0U; th < ADC_ALIF_THRESHOLD_COUNT; th++) {
		k_work_init(&events[th].work, event_handler);
		k_sem_init(&events[th].sem, 0, 1);
	}

	return NULL;
}

/* Leave no comparator enabled and no event pending for the next test */
static void threshold_after(void *fixture)
{
	struct k_work_sync sync;

	ARG_UNUSED(fixture);

	FOR_EACH_ADC(adc) {
		for (uint8_t th = 0U; th < ADC_ALIF_THRESHOLD_COUNT; th++) {
			(void)adc_alif_threshold_ctrl_enable(adc->dev, th, false);
		}
	}

	for (uint8_t th = 0U; th < ADC_ALIF_THRESHOLD_COUNT; th++) {
		(void)k_work_flush(&events[th].work, &sync);
		k_sem_reset(&events[th].sem);
	}
}

ZTEST_SUITE(adc_alif_threshold, NULL, threshold_setup, NULL, threshold_after, NULL);
