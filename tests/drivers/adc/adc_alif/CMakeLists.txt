# SPDX-FileCopyrightText: Copyright (c) 2026 Analog Devices, Inc.
# SPDX-License-Identifier: Apache-2.0

cmake_minimum_required(VERSION 3.20.0)

find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(adc_alif)

target_sources(app PRIVATE src/common.c)
target_sources_ifdef(CONFIG_TEST_ADC_ALIF_REGS app PRIVATE src/test_regs.c)
target_sources_ifdef(CONFIG_TEST_ADC_ALIF_IO app PRIVATE src/test_io.c)
target_sources_ifdef(CONFIG_TEST_ADC_ALIF_MULTI app PRIVATE src/test_multi.c)
target_sources_ifdef(CONFIG_TEST_ADC_ALIF_IRQ app PRIVATE src/test_irq.c)
target_sources_ifdef(CONFIG_TEST_ADC_ALIF_THROUGHPUT app PRIVATE src/test_throughput.c)
target_sources_ifdef(CONFIG_ADC_ALIF_THRESHOLD app PRIVATE src/test_threshold.c)
