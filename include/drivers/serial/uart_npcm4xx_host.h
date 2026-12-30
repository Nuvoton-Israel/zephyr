/*
 * Copyright (c) 2025 Nuvoton Technology Corporation.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef ZEPHYR_INCLUDE_DRIVERS_SERIAL_UART_NPCM4XX_HOST_H_
#define ZEPHYR_INCLUDE_DRIVERS_SERIAL_UART_NPCM4XX_HOST_H_

#include <device.h>

/**
 * @brief Select and activate this host UART's SuperIO Logical Device Number.
 *
 * Performs the CR07 (LDN select) / CR29 (SIO_CLK enable) / CRF8 (bank
 * select) / CRF0 (clock source select) / CR30 (Activate) sequence described
 * in uart_npcm4xx_host.c, if the node has an "ldn" devicetree property. No-op
 * (returns 0) otherwise.
 *
 * @param dev Host UART device instance (nuvoton,npcm4xx-host-uart).
 * @return 0 on success, negative errno on failure.
 */
int uart_npcm4xx_host_activate_ldn(const struct device *dev);

#endif /* ZEPHYR_INCLUDE_DRIVERS_SERIAL_UART_NPCM4XX_HOST_H_ */
