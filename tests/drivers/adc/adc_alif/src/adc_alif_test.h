/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 Analog Devices, Inc.
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef ADC_ALIF_TEST_H_
#define ADC_ALIF_TEST_H_

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include <zephyr/device.h>
#include <zephyr/drivers/adc.h>
#include <zephyr/drivers/clock_control.h>

/* ADC instance registers, as in the HRM */
#define REG_START_SRC      0x00U
#define REG_COMP_THRESH_A  0x04U
#define REG_COMP_THRESH_B  0x08U
#define REG_CLK_DIVISOR    0x0CU
#define REG_INTERRUPT      0x10U
#define REG_INTERRUPT_MASK 0x14U
#define REG_SAMPLE_WIDTH   0x18U
#define REG_AVG_NUM        0x20U
#define REG_SHIFT_CONTROL  0x24U
#define REG_CONTROL        0x30U
#define REG_SEQUENCER_CTRL 0x34U
#define REG_REG1           0x38U
#define REG_ADC_SEL        0x3CU
#define REG_PERIPH         0x40U
#define REG_SAMPLE_REG(n)  (0x50U + (4U * (uint32_t)(n)))

#define START_SRC_CONTINUOUS BIT(6)
#define START_SRC_ENA        BIT(7)

#define CONTROL_ACTIVE      BIT(1)
#define CONTROL_INT_CTRL(v) (((v) >> 16) & 0x3U)

#define INTR_DONE0 BIT(0)
#define INTR_DONE1 BIT(1)
#define INTR_ALL   0xFU

/* CMPA and CMPB bits of a mask of comparators, A in bit 0 */
#define INTR_CMP(mask) ((uint32_t)(mask) << 2)

#define SAMPLE_WIDTH_ADC24_HOLD BIT(16)
#define SHIFT_RIGHT             BIT(16)

#define SEQ_MASKED(v) ((v) & 0x1FFU)
#define SEQ_INIT(v)   (((v) >> 12) & 0xFU)
#define SEQ_FIXED(v)  (((v) >> 16) & 0x1U)
#define SEQ_INPUTS    9U

#define REG1_DIFFERENTIAL BIT(1)
#define REG1_COMP_EN      BIT(2)
#define REG1_COMP_BIAS(v) (((v) >> 3) & 0x3U)
#define REG1_VCM_DIV      BIT(5)

#define PERIPH_PGA(v)        ((v) & 0xFU)
#define PERIPH_ADC24_EN      BIT(12)
#define PERIPH_ADC24_RATE(v) (((v) >> 13) & 0x7U)

/* Shared analog registers, at their offsets in the ANA, CMP0 and ADC_VREF blocks */
#define ANA_VBAT_ANA_REG2  0x3CU
#define CMP0_CMP_COMP_REG2 0x04U
#define ADC_VREF_REG       0x00U
#define VREF_BUF_EN        BIT(15)
#define CMP_REG2_LDO(v)    (((v) >> 6) & 0xFU)
#define CMP_REG2_BG(v)     (((v) >> 1) & 0xFU)
#define CMP_REG2_TRIM      0xAU
#define VBAT_ANA_REG2_EN   (BIT(22) | BIT(23))

/* Oversampling and resolution of the reads of the suites, see the Kconfig options */
#define TEST_OVERSAMPLING CONFIG_TEST_ADC_ALIF_OVERSAMPLING
#define TEST_EXTRA_BITS   CONFIG_TEST_ADC_ALIF_EXTRA_BITS

/* An ADC under test, with its devicetree configuration */
struct alif_adc {
	const char *name;
	const struct device *dev;
	uintptr_t base;
	const struct device *clock_dev;
	clock_control_subsys_t pclk_id;
	clock_control_subsys_t adc_clk_id;
	bool adc24;
	bool tsens;
	uint32_t clock_div;
	uint32_t sample_width;
	uint32_t comp_bias;
	uint32_t rate_idx;
	/*
	 * Channel with a steady input, used where a test needs a result away
	 * from the rails: the temperature sensor on ADC120 and ADC122, the
	 * potentiometer of the DevKit on ADC121.
	 */
	uint8_t steady_channel;
	bool steady_differential;
	/*
	 * ADC12 differential pair with defined inputs on both pins, or -1: pair
	 * 0 of ADC121, P0_6 pulled down against the potentiometer on P0_7.
	 */
	int8_t steady_pair;
	/* Single-ended and differential channels whose pins serve the board otherwise */
	uint32_t skip_se;
	uint32_t skip_diff;
};

extern const struct alif_adc alif_adcs[];
extern const size_t alif_adc_count;

#define FOR_EACH_ADC(adc) for (const struct alif_adc *adc = alif_adcs;                      \
			      (adc) < &alif_adcs[alif_adc_count]; (adc)++)

/* Pin of a channel on the Ensemble E8 DevKit, for the logs */
const char *alif_adc_pin(const struct alif_adc *adc, uint8_t ch, bool differential);

/* Number of channels that can be set up in the given mode */
uint8_t alif_adc_num_channels(const struct alif_adc *adc, bool differential);

/* Channels the suites convert in the given mode, without the skipped ones */
uint32_t alif_adc_channels(const struct alif_adc *adc, bool differential);

/* The lowest n channels of a channel mask */
uint32_t alif_adc_first_channels(uint32_t channels, size_t n);

/* Width of one conversion: 12 or 24 bits */
uint8_t alif_adc_width(const struct alif_adc *adc);

/* Resolution of the reads of the suites */
uint8_t alif_adc_resolution(const struct alif_adc *adc);

/* Range of a result at a resolution */
int32_t alif_adc_range_min(uint8_t resolution, bool differential);
int32_t alif_adc_range_max(uint8_t resolution, bool differential);

/* Range of a result at the resolution of the suites */
int32_t alif_adc_min(const struct alif_adc *adc, bool differential);
int32_t alif_adc_max(const struct alif_adc *adc, bool differential);

/*
 * ADC_AVG_NUM and ADC_SHIFT_CONTROL values for a read: 2^oversampling
 * conversions, two at least on the ADC12, and a right shift to the
 * resolution of at most 8 bits, the rest being done by the driver.
 */
void alif_adc_expected_format(const struct alif_adc *adc, uint8_t resolution,
			      uint8_t oversampling, uint32_t *avg_num, uint32_t *shift_control);

/* Expected ADC_PERIPH PGA bits for a gain, or -1 if the gain is not supported */
int alif_adc_expected_pga(const struct alif_adc *adc, enum adc_gain gain);

uint32_t alif_adc_reg(const struct alif_adc *adc, uint32_t offset);
void alif_adc_reg_write(const struct alif_adc *adc, uint32_t offset, uint32_t value);
uint32_t alif_adc_shared_reg(const char *name);

/* Print all registers as ADCREG CSV lines */
void alif_adc_dump(const struct alif_adc *adc, const char *tag);
void alif_adc_dump_shared(const char *tag);

/*
 * Fill all sample registers with a marker, to find which ones the next
 * conversion loads. Returns false if the registers do not keep the marker.
 */
bool alif_adc_mark_sample_regs(const struct alif_adc *adc);
/* Bit mask of the sample registers loaded since alif_adc_mark_sample_regs() */
uint32_t alif_adc_loaded_sample_regs(const struct alif_adc *adc);

int alif_adc_setup(const struct alif_adc *adc, uint8_t ch, bool differential,
		   enum adc_gain gain, uint16_t acq_time);

/* Set up all channels of an ADC: single-ended on ADC12, differential on ADC24 */
int alif_adc_setup_all(const struct alif_adc *adc, uint32_t *channels);

/*
 * Read a sequence into out[] as signed values, at the resolution and
 * oversampling of the suites. Differential channels are listed in diff so
 * that their results are sign-extended. With count non-NULL, the number of
 * buffer elements the driver wrote is stored.
 */
int alif_adc_read(const struct alif_adc *adc, uint32_t channels, uint32_t diff,
		  uint16_t extra_samplings, uint32_t interval_us, int32_t *out, size_t out_len,
		  size_t *count);

/* Read one channel */
int alif_adc_read_one(const struct alif_adc *adc, uint8_t ch, bool differential,
		      int32_t *value);

/* Read one channel at a given resolution and oversampling */
int alif_adc_read_format(const struct alif_adc *adc, uint8_t ch, bool differential,
			 uint8_t resolution, uint8_t oversampling, int32_t *value);

/* Input of the temperature sensor on ADC120 and ADC122 */
#define TSENS_CHANNEL 6U

/*
 * TSENS is a high-impedance source: the sample and hold does not charge fully
 * from it during the sample pulse. Tests that compare its results therefore
 * read it with the longest pulse and settle it first.
 */

/*
 * Reads of the temperature sensor discarded after switching to it. The first
 * results after a channel switch still carry part of the previous channel's
 * voltage, so a read taken then is no reference for the reads after it.
 * Measured on the E8 DevKit, ADC122 at 12 bits after a 0 V input: 934, 1074,
 * 1112, 1123 with a 16 PCLK sample width, settling at about 1120, and 722,
 * 927, 983, 1001, 1033 with 2 PCLK cycles. After the same switch, the
 * potentiometer input of ADC121 is within 2 LSB on its first result.
 */
#define TSENS_SETTLE_READS 4U

/*
 * Acquisition time of the temperature sensor where its results are compared:
 * the longest sample pulse. With a short pulse, a result also depends on the
 * number of conversions run back to back. Measured on the E8 DevKit, ADC122 at
 * 12 bits, oversampling 8 against a plain read: +90 LSB with a 4 PCLK sample
 * width, +44 with 16, and +6 with 32 at a clock divider of 16.
 */
#define TSENS_ACQ_TIME ADC_ACQ_TIME(ADC_ACQ_TIME_TICKS, 32)

/* Whether a channel is the temperature sensor input */
bool alif_adc_is_tsens(const struct alif_adc *adc, uint8_t ch, bool differential);

/*
 * Read a high-impedance input TSENS_SETTLE_READS times: the temperature sensor
 * or an input of the ADC12 steady pair. Other inputs need no settling.
 */
int alif_adc_settle(const struct alif_adc *adc, uint8_t ch, bool differential);

/* Print an ADCSAMPLE CSV line, at the resolution of the suites or at a given one */
void alif_adc_print_sample(const struct alif_adc *adc, const char *tag, uint8_t ch,
			   bool differential, enum adc_gain gain, int32_t value);
void alif_adc_print_sample_res(const struct alif_adc *adc, const char *tag, uint8_t ch,
			       bool differential, enum adc_gain gain, uint8_t resolution,
			       int32_t value);

/* Wait for the converter to finish the result in progress */
int alif_adc_wait_idle(const struct alif_adc *adc, uint32_t timeout_ms);

/* Time to complete one single-channel read, in milliseconds (at least 1) */
uint32_t alif_adc_read_time_ms(const struct alif_adc *adc, uint8_t ch, bool differential);

const char *alif_adc_gain_name(enum adc_gain gain);

#endif /* ADC_ALIF_TEST_H_ */
