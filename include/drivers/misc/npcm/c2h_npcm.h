/*
 * Copyright (c) 2024 Nuvoton Technology Corporation.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef ZEPHYR_INCLUDE_DRIVERS_MISC_C2H_NPCM_H_
#define ZEPHYR_INCLUDE_DRIVERS_MISC_C2H_NPCM_H_

#include <soc.h>

void c2h_write_io_cfg_reg(const struct device *dev, uint8_t reg_index, uint8_t reg_data);
uint8_t c2h_read_io_cfg_reg(const struct device *dev, uint8_t reg_index);
void rtc_write_offset(const struct device *dev, SIB_RTC_OFFSET_Enum offset, uint8_t value);
uint8_t rtc_read_offset(const struct device *dev, SIB_RTC_OFFSET_Enum offset);

/**
 * @brief Read one byte from a Host sub-module register via the
 * Core-to-Host (C2H/SIB) indirect interface, using the correct addressing
 * scheme (index/data vs. direct offset) for the given SIB device, and
 * handling the host-access lock/CRSMAE enable bit for that device.
 *
 * @param dev C2H controller device.
 * @param sib_dev SIB device whose register window is being accessed.
 * @param offset Register offset within that device's register window.
 * @return Byte read.
 */
uint8_t sib_read_offset(const struct device *dev, SIB_DEVICE_T sib_dev, uint8_t offset);

/**
 * @brief Write one byte to a Host sub-module register via the
 * Core-to-Host (C2H/SIB) indirect interface, using the correct addressing
 * scheme (index/data vs. direct offset) for the given SIB device, and
 * handling the host-access lock/CRSMAE enable bit for that device.
 *
 * @param dev C2H controller device.
 * @param sib_dev SIB device whose register window is being accessed.
 * @param offset Register offset within that device's register window.
 * @param value Byte to write.
 */
void sib_write_offset(const struct device *dev, SIB_DEVICE_T sib_dev, uint8_t offset,
		       uint8_t value);

#endif
