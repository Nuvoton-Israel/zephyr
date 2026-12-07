/*
 * Copyright (c) 2025 Nuvoton Technology Corporation.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#define DT_DRV_COMPAT nuvoton_npcm4xx_host_uart

/*
 * Driver for the Nuvoton NPCM4XX legacy "host UART" logical devices
 * (UART A/B/C/D/E/F). Unlike the EC-side "nuvoton,npcm4xx-uart" blocks
 * (uart_npcm4xx.c), these live on the Host's SuperIO/LPC side and have no
 * direct MMIO window: every register access goes through the
 * Core-to-Host (C2H, a.k.a. SIB) indirect index/data interface.
 *
 * The register layout itself is 8250/NS16550-compatible (RBR/THR @0,
 * IER @1, IIR/FCR @2, LCR @3, MCR @4, LSR @5, MSR @6).
 *
 * This logical device must be selected (CR07) and activated (CR30) in the
 * Host's SuperIO configuration space before it responds - see
 * uart_npcm4xx_host_activate_ldn(), which is invoked once per enabled
 * instance from npcm4xx_host_init_subs_host_domain() after PLT_RST is
 * de-asserted.
 */

#include <errno.h>
#include <drivers/uart.h>
#include <drivers/misc/npcm/c2h_npcm.h>
#include <kernel.h>
#include <soc.h>

#include <logging/log.h>
LOG_MODULE_REGISTER(uart_npcm4xx_host, LOG_LEVEL_ERR);

#define NPCM4XX_SIOCFG_CR_LDN               0x07
#define NPCM4XX_SIOCFG_CR_SIOCF9            0x29
#define NPCM4XX_SIOCFG_SIOCF9_CKEN          BIT(2)
#define NPCM4XX_SIOCFG_CR_ACTIVATE          0x30
#define NPCM4XX_SIOCFG_ACTIVATE_EN          0x01
#define NPCM4XX_SIOCFG_CR_SP_CFG            0xF0
#define NPCM4XX_SIOCFG_SP_CFG_CLKSL_MASK    (BIT(1) | BIT(0))
#define NPCM4XX_SIOCFG_SP_CFG_CLKSL_14769K  (BIT(1) | BIT(0))
#define NPCM4XX_SIOCFG_CR_SP_EXT             0xF8
#define NPCM4XX_SIOCFG_SP_EXT_FIFO128_EN     BIT(0)

/*
 * NPCM4XX_DEVALT_OFFSET(n) = 0x10 + n, so n = 0x22 yields
 * the absolute SCFG offset 0x32.
 */
#define NPCM4XX_DEVALT32_OFFSET             0x22
#define NPCM4XX_DEVALT32_UARTA_IRQ2CORE_EN  BIT(5)
#define NPCM4XX_DEVALT32_UARTB_IRQ2CORE_EN  BIT(4)
#define NPCM4XX_DEVALT32_UARTC_IRQ2CORE_EN  BIT(3)
#define NPCM4XX_DEVALT32_UARTD_IRQ2CORE_EN  BIT(2)
#define NPCM4XX_DEVALT32_UARTE_IRQ2CORE_EN  BIT(1)
#define NPCM4XX_DEVALT32_UARTF_IRQ2CORE_EN  BIT(0)

/* 8250/NS16550-compatible host UART register offsets, accessed indirectly
 * through sib_read_offset()/sib_write_offset().
 */
#define REG_THR  0x00 /* Transmit Holding Register (write) */
#define REG_RBR  0x00 /* Receive Buffer Register (read) */
#define REG_BRDL 0x00 /* Baud Rate Divisor Latch LSB, if LCR.DLAB=1 */
#define REG_BRDH 0x01 /* Baud Rate Divisor Latch MSB, if LCR.DLAB=1 */
#define REG_IER  0x01 /* Interrupt Enable Register */
#define REG_IIR  0x02 /* Interrupt Identification Register (read) */
#define REG_FCR  0x02 /* FIFO Control Register (write) */
#define REG_LCR  0x03 /* Line Control Register */
#define REG_MCR  0x04 /* Modem Control Register */
#define REG_LSR  0x05 /* Line Status Register */
#define REG_MSR  0x06 /* Modem Status Register */

#define IER_ERBFI BIT(0) /* Enable Received Data Available Interrupt */
#define IER_ETBEI BIT(1) /* Enable Transmit Holding Reg. Empty Interrupt */
#define IER_ELSI  BIT(2) /* Enable Receiver Line Status Interrupt */

#define IIR_NIP BIT(0) /* No Interrupt Pending (1 = no interrupt) */

#define FCR_FIFO_EN  BIT(0)
#define FCR_RCVRCLR  BIT(1)
#define FCR_XMITCLR  BIT(2)
#define FCR_FIFO_8   0x80

#define LCR_CS5  0x00
#define LCR_CS6  0x01
#define LCR_CS7  0x02
#define LCR_CS8  0x03
#define LCR_STOP BIT(2)
#define LCR_PEN  BIT(3)
#define LCR_EPS  BIT(4)
#define LCR_DLAB BIT(7)

#define MCR_DTR  BIT(0)
#define MCR_RTS  BIT(1)
#define MCR_OUT2 BIT(3)

#define LSR_RXRDY BIT(0)
#define LSR_OE    BIT(1)
#define LSR_PE    BIT(2)
#define LSR_FE    BIT(3)
#define LSR_THRE  BIT(5)
#define LSR_TEMT  BIT(6)

/* Bounded busy-wait for a Tx-ready condition; this is a polling-only
 * register interface (each access is itself an indirect handshake with
 * its own timeout in the C2H driver), so there is no interrupt to block on
 * here.
 */
#define NPCM4XX_HOST_UART_POLL_OUT_TIMEOUT_US 1000

struct uart_npcm4xx_host_config {
	const struct device *c2h_dev;
	SIB_DEVICE_T sib_dev;
	uint32_t clock_frequency;
	bool has_ldn;
	uint8_t ldn;
};

struct uart_npcm4xx_host_data {
	struct uart_config uart_config;
#ifdef CONFIG_UART_INTERRUPT_DRIVEN
	uart_irq_callback_user_data_t user_cb;
	void *user_data;
	/*
	 * IER as requested by the irq_*_enable/disable calls. The registers are
	 * not reachable before the LDN is activated, so a write made earlier
	 * (for example by a user that enables RX at boot) is lost;
	 * uart_npcm4xx_host_activate_ldn() writes this value back.
	 */
	uint8_t ier;
#endif
};

static inline uint8_t host_uart_reg_read(const struct device *dev, uint8_t offset)
{
	const struct uart_npcm4xx_host_config *config = dev->config;

	return sib_read_offset(config->c2h_dev, config->sib_dev, offset);
}

static inline void host_uart_reg_write(const struct device *dev, uint8_t offset, uint8_t value)
{
	const struct uart_npcm4xx_host_config *config = dev->config;

	sib_write_offset(config->c2h_dev, config->sib_dev, offset, value);
}

static int uart_npcm4xx_host_poll_in(const struct device *dev, unsigned char *c)
{
	if (!(host_uart_reg_read(dev, REG_LSR) & LSR_RXRDY)) {
		return -1;
	}

	*c = host_uart_reg_read(dev, REG_RBR);

	return 0;
}

static void uart_npcm4xx_host_poll_out(const struct device *dev, unsigned char c)
{
	for (int i = 0; i < NPCM4XX_HOST_UART_POLL_OUT_TIMEOUT_US; i++) {
		if (host_uart_reg_read(dev, REG_LSR) & LSR_THRE) {
			break;
		}
		k_busy_wait(1);
	}

	host_uart_reg_write(dev, REG_THR, c);
}

static int uart_npcm4xx_host_err_check(const struct device *dev)
{
	uint8_t lsr = host_uart_reg_read(dev, REG_LSR);
	int err = 0;

	if (lsr & LSR_OE) {
		err |= UART_ERROR_OVERRUN;
	}
	if (lsr & LSR_PE) {
		err |= UART_ERROR_PARITY;
	}
	if (lsr & LSR_FE) {
		err |= UART_ERROR_FRAMING;
	}

	return err;
}

static int uart_npcm4xx_host_configure(const struct device *dev, const struct uart_config *cfg)
{
	const struct uart_npcm4xx_host_config *config = dev->config;
	struct uart_npcm4xx_host_data *data = dev->data;
	uint32_t divisor;
	uint8_t lcr;

	if (config->clock_frequency == 0 || cfg->baudrate == 0) {
		return -EINVAL;
	}

	switch (cfg->data_bits) {
	case UART_CFG_DATA_BITS_5:
		lcr = LCR_CS5;
		break;
	case UART_CFG_DATA_BITS_6:
		lcr = LCR_CS6;
		break;
	case UART_CFG_DATA_BITS_7:
		lcr = LCR_CS7;
		break;
	case UART_CFG_DATA_BITS_8:
		lcr = LCR_CS8;
		break;
	default:
		return -ENOTSUP;
	}

	if (cfg->stop_bits == UART_CFG_STOP_BITS_2) {
		lcr |= LCR_STOP;
	} else if (cfg->stop_bits != UART_CFG_STOP_BITS_1) {
		return -ENOTSUP;
	}

	switch (cfg->parity) {
	case UART_CFG_PARITY_NONE:
		break;
	case UART_CFG_PARITY_ODD:
		lcr |= LCR_PEN;
		break;
	case UART_CFG_PARITY_EVEN:
		lcr |= LCR_PEN | LCR_EPS;
		break;
	default:
		return -ENOTSUP;
	}

	if (cfg->flow_ctrl != UART_CFG_FLOW_CTRL_NONE) {
		return -ENOTSUP;
	}

	divisor = config->clock_frequency / (16 * cfg->baudrate);
	if (divisor == 0 || divisor > 0xffff) {
		return -EINVAL;
	}

	host_uart_reg_write(dev, REG_LCR, LCR_DLAB);
	host_uart_reg_write(dev, REG_BRDL, divisor & 0xff);
	host_uart_reg_write(dev, REG_BRDH, (divisor >> 8) & 0xff);
	host_uart_reg_write(dev, REG_LCR, lcr);
	host_uart_reg_write(dev, REG_MCR, MCR_DTR | MCR_RTS | MCR_OUT2);
	host_uart_reg_write(dev, REG_FCR, FCR_FIFO_8 | FCR_FIFO_EN | FCR_RCVRCLR | FCR_XMITCLR);

	data->uart_config = *cfg;

	return 0;
}

static int uart_npcm4xx_host_config_get(const struct device *dev, struct uart_config *cfg)
{
	struct uart_npcm4xx_host_data *data = dev->data;

	*cfg = data->uart_config;

	return 0;
}

#ifdef CONFIG_UART_INTERRUPT_DRIVEN
static int uart_npcm4xx_host_fifo_fill(const struct device *dev, const uint8_t *tx_data, int len)
{
	int n = 0;

	while (n < len && (host_uart_reg_read(dev, REG_LSR) & LSR_THRE)) {
		host_uart_reg_write(dev, REG_THR, tx_data[n++]);
	}

	return n;
}

static int uart_npcm4xx_host_fifo_read(const struct device *dev, uint8_t *rx_data, const int size)
{
	int n = 0;
	uint8_t lsr;

	while (n < size && ((lsr = host_uart_reg_read(dev, REG_LSR)) & LSR_RXRDY)) {
		if (lsr & LSR_OE) {
			LOG_WRN("Host UART RX FIFO overrun");
		}
		rx_data[n++] = host_uart_reg_read(dev, REG_RBR);
	}

	return n;
}

/* Set and clear IER bits in the cached copy and in the register */
static void host_uart_ier_update(const struct device *dev, uint8_t set, uint8_t clear)
{
	struct uart_npcm4xx_host_data *data = dev->data;
	unsigned int key = irq_lock();

	data->ier = (data->ier & ~clear) | set;
	host_uart_reg_write(dev, REG_IER, data->ier);
	irq_unlock(key);
}

static void uart_npcm4xx_host_irq_tx_enable(const struct device *dev)
{
	host_uart_ier_update(dev, IER_ETBEI, 0);
}

static void uart_npcm4xx_host_irq_tx_disable(const struct device *dev)
{
	host_uart_ier_update(dev, 0, IER_ETBEI);
}

static int uart_npcm4xx_host_irq_tx_ready(const struct device *dev)
{
	struct uart_npcm4xx_host_data *data = dev->data;

	return (data->ier & IER_ETBEI) &&
	       (host_uart_reg_read(dev, REG_LSR) & LSR_THRE);
}

static int uart_npcm4xx_host_irq_tx_complete(const struct device *dev)
{
	return !!(host_uart_reg_read(dev, REG_LSR) & LSR_TEMT);
}

static void uart_npcm4xx_host_irq_rx_enable(const struct device *dev)
{
	host_uart_ier_update(dev, IER_ERBFI, 0);
}

static void uart_npcm4xx_host_irq_rx_disable(const struct device *dev)
{
	host_uart_ier_update(dev, 0, IER_ERBFI);
}

static int uart_npcm4xx_host_irq_rx_ready(const struct device *dev)
{
	return !!(host_uart_reg_read(dev, REG_LSR) & LSR_RXRDY);
}

static void uart_npcm4xx_host_irq_err_enable(const struct device *dev)
{
	host_uart_ier_update(dev, IER_ELSI, 0);
}

static void uart_npcm4xx_host_irq_err_disable(const struct device *dev)
{
	host_uart_ier_update(dev, 0, IER_ELSI);
}

static int uart_npcm4xx_host_irq_is_pending(const struct device *dev)
{
	return !(host_uart_reg_read(dev, REG_IIR) & IIR_NIP);
}

static int uart_npcm4xx_host_irq_update(const struct device *dev)
{
	ARG_UNUSED(dev);

	return 1;
}

static void uart_npcm4xx_host_irq_callback_set(const struct device *dev,
					     uart_irq_callback_user_data_t cb, void *user_data)
{
	struct uart_npcm4xx_host_data *data = dev->data;

	data->user_cb = cb;
	data->user_data = user_data;
}

static void uart_npcm4xx_host_irq2core_enable(const struct device *dev)
{
	const struct uart_npcm4xx_host_config *config = dev->config;
	uint8_t bit;

	switch (config->sib_dev) {
	case SIB_DEV_UARTA:
		bit = NPCM4XX_DEVALT32_UARTA_IRQ2CORE_EN;
		break;
	case SIB_DEV_UARTB:
		bit = NPCM4XX_DEVALT32_UARTB_IRQ2CORE_EN;
		break;
	case SIB_DEV_UARTC:
		bit = NPCM4XX_DEVALT32_UARTC_IRQ2CORE_EN;
		break;
	case SIB_DEV_UARTD:
		bit = NPCM4XX_DEVALT32_UARTD_IRQ2CORE_EN;
		break;
	case SIB_DEV_UARTE:
		bit = NPCM4XX_DEVALT32_UARTE_IRQ2CORE_EN;
		break;
	case SIB_DEV_UARTF:
		bit = NPCM4XX_DEVALT32_UARTF_IRQ2CORE_EN;
		break;
	default:
		LOG_ERR("No DEVALT32 IRQ2Core_EN bit known for sib_dev %d", config->sib_dev);
		return;
	}

	NPCM4XX_DEVALT(SCFG_BASE_ADDR, NPCM4XX_DEVALT32_OFFSET) |= bit;
}

/*
 * Every enabled host UART instance shares a single NVIC line (per the
 * datasheet: "UART A/B/C/D/E/F Module Interrupt"), so unlike most Zephyr UART
 * drivers this ISR is IRQ_CONNECT()'d exactly once - not once per instance
 * - and dispatches to every registered instance's callback in turn (see
 * uart_npcm4xx_host_init()).
 */
static const struct device *uart_npcm4xx_host_devices[DT_NUM_INST_STATUS_OKAY(DT_DRV_COMPAT)];
static uint8_t uart_npcm4xx_host_device_count;

static void uart_npcm4xx_host_isr(const void *arg)
{
	ARG_UNUSED(arg);

	for (uint8_t i = 0; i < uart_npcm4xx_host_device_count; i++) {
		const struct device *dev = uart_npcm4xx_host_devices[i];
		struct uart_npcm4xx_host_data *data = dev->data;

		if (data->user_cb) {
			data->user_cb(dev, data->user_data);
		}
	}
}
#endif /* CONFIG_UART_INTERRUPT_DRIVEN */

int uart_npcm4xx_host_activate_ldn(const struct device *dev)
{
	const struct uart_npcm4xx_host_config *config = dev->config;
	struct uart_npcm4xx_host_data *data = dev->data;
	uint8_t siocf9, sp_ext, sp_cfg;
	int ret;

	if (!config->has_ldn) {
		return 0;
	}

	if (!device_is_ready(config->c2h_dev)) {
		LOG_ERR("C2H device is not ready");
		return -ENODEV;
	}

	/* Select the LDN bank first: CR29/CRF0/CRF8 below belong to it. */
	c2h_write_io_cfg_reg(config->c2h_dev, NPCM4XX_SIOCFG_CR_LDN, config->ldn);

	/* Enable SIO_CLK */
	siocf9 = c2h_read_io_cfg_reg(config->c2h_dev, NPCM4XX_SIOCFG_CR_SIOCF9);
	c2h_write_io_cfg_reg(config->c2h_dev, NPCM4XX_SIOCFG_CR_SIOCF9,
			      siocf9 | NPCM4XX_SIOCFG_SIOCF9_CKEN);

	c2h_write_io_cfg_reg(config->c2h_dev, NPCM4XX_SIOCFG_CR_ACTIVATE, NPCM4XX_SIOCFG_ACTIVATE_EN);

	/* Enable 128-byte FIFOs (CRF8 bit 0) */
	sp_ext = c2h_read_io_cfg_reg(config->c2h_dev, NPCM4XX_SIOCFG_CR_SP_EXT);
	c2h_write_io_cfg_reg(config->c2h_dev, NPCM4XX_SIOCFG_CR_SP_EXT,
			      sp_ext | NPCM4XX_SIOCFG_SP_EXT_FIFO128_EN);

	/* Select this UART's base clock: 14.769 MHz */
	sp_cfg = c2h_read_io_cfg_reg(config->c2h_dev, NPCM4XX_SIOCFG_CR_SP_CFG);
	sp_cfg &= ~NPCM4XX_SIOCFG_SP_CFG_CLKSL_MASK;
	sp_cfg |= NPCM4XX_SIOCFG_SP_CFG_CLKSL_14769K;
	c2h_write_io_cfg_reg(config->c2h_dev, NPCM4XX_SIOCFG_CR_SP_CFG, sp_cfg);

	ret = uart_npcm4xx_host_configure(dev, &data->uart_config);

#ifdef CONFIG_UART_INTERRUPT_DRIVEN
	/* Interrupts enabled before the LDN was reachable take effect now */
	host_uart_reg_write(dev, REG_IER, data->ier);
	/*
	 * Only let the line reach the core once the registers are reachable;
	 * before that it can sit pending and the ISR storms.
	 */
	uart_npcm4xx_host_irq2core_enable(dev);
#endif
	return ret;
}

static int uart_npcm4xx_host_init(const struct device *dev)
{
	const struct uart_npcm4xx_host_config *config = dev->config;

	if (!device_is_ready(config->c2h_dev)) {
		LOG_ERR("C2H device is not ready");
		return -ENODEV;
	}

#ifdef CONFIG_UART_INTERRUPT_DRIVEN
	/* Publish the device before any IRQ can reach the ISR. */
	uart_npcm4xx_host_devices[uart_npcm4xx_host_device_count] = dev;
	if (uart_npcm4xx_host_device_count == 0) {
		IRQ_CONNECT(DT_INST_IRQN(0), DT_INST_IRQ(0, priority), uart_npcm4xx_host_isr, NULL,
			    0);
		irq_enable(DT_INST_IRQN(0));
	}
	uart_npcm4xx_host_device_count++;
#endif

	/*
	 * Registers are not actually reachable until this LDN is selected
	 * and activated - which only happens later, from
	 * uart_npcm4xx_host_activate_ldn() via npcm4xx_host_init_subs_host_domain()
	 * once PLT_RST is de-asserted. Just remember the requested config here.
	 */
	return 0;
}

static const struct uart_driver_api uart_npcm4xx_host_driver_api = {
	.poll_in = uart_npcm4xx_host_poll_in,
	.poll_out = uart_npcm4xx_host_poll_out,
	.err_check = uart_npcm4xx_host_err_check,
	.configure = uart_npcm4xx_host_configure,
	.config_get = uart_npcm4xx_host_config_get,
#ifdef CONFIG_UART_INTERRUPT_DRIVEN
	.fifo_fill = uart_npcm4xx_host_fifo_fill,
	.fifo_read = uart_npcm4xx_host_fifo_read,
	.irq_tx_enable = uart_npcm4xx_host_irq_tx_enable,
	.irq_tx_disable = uart_npcm4xx_host_irq_tx_disable,
	.irq_tx_ready = uart_npcm4xx_host_irq_tx_ready,
	.irq_tx_complete = uart_npcm4xx_host_irq_tx_complete,
	.irq_rx_enable = uart_npcm4xx_host_irq_rx_enable,
	.irq_rx_disable = uart_npcm4xx_host_irq_rx_disable,
	.irq_rx_ready = uart_npcm4xx_host_irq_rx_ready,
	.irq_err_enable = uart_npcm4xx_host_irq_err_enable,
	.irq_err_disable = uart_npcm4xx_host_irq_err_disable,
	.irq_is_pending = uart_npcm4xx_host_irq_is_pending,
	.irq_update = uart_npcm4xx_host_irq_update,
	.irq_callback_set = uart_npcm4xx_host_irq_callback_set,
#endif
};

#define NPCM4XX_HOST_UART_INIT(inst)                                                                \
	static const struct uart_npcm4xx_host_config uart_npcm4xx_host_config_##inst = {                \
		.c2h_dev = DEVICE_DT_GET(DT_INST_PHANDLE(inst, c2h)),                             \
		.sib_dev = (SIB_DEVICE_T)DT_INST_PROP(inst, sib_dev),                             \
		.clock_frequency = DT_INST_PROP_OR(inst, clock_frequency, 0),                     \
		.has_ldn = DT_INST_NODE_HAS_PROP(inst, ldn),                                      \
		.ldn = DT_INST_PROP_OR(inst, ldn, 0),                                             \
	};                                                                                         \
												    \
	static struct uart_npcm4xx_host_data uart_npcm4xx_host_data_##inst = {                          \
		.uart_config =                                                                    \
			{                                                                          \
				.baudrate = DT_INST_PROP_OR(inst, current_speed, 115200),         \
				.parity = UART_CFG_PARITY_NONE,                                   \
				.stop_bits = UART_CFG_STOP_BITS_1,                                \
				.data_bits = UART_CFG_DATA_BITS_8,                                \
				.flow_ctrl = UART_CFG_FLOW_CTRL_NONE,                             \
			},                                                                         \
	};                                                                                         \
												    \
	DEVICE_DT_INST_DEFINE(inst, uart_npcm4xx_host_init, NULL, &uart_npcm4xx_host_data_##inst,       \
			      &uart_npcm4xx_host_config_##inst, POST_KERNEL,                         \
			      CONFIG_KERNEL_INIT_PRIORITY_DEVICE, &uart_npcm4xx_host_driver_api);

DT_INST_FOREACH_STATUS_OKAY(NPCM4XX_HOST_UART_INIT)
