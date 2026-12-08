/*
 * Copyright (c) 2024 Nuvoton Technology Corporation.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#define DT_DRV_COMPAT nuvoton_npcm4xx_c2h

/*
 * NPCM4XX series enables the Core to access the Host module registers
 * (i.e., Host Configuration, UART, Keyboard/Mouse interface, Power Management
 * Channels 1, 2, 3 and 4, SHM and MSWC), using the Host Modules Internal
 * Bus (HMIB = SIB).
 *
 * The terms "C2H" and "SIB" will be used interchangeably in this driver.
 */

#include <assert.h>
#include <drivers/espi.h>
#include <drivers/gpio.h>
#include <drivers/clock_control.h>
#include <drivers/misc/npcm/c2h_npcm.h>
#include <kernel.h>
#include <soc.h>
#include "soc_host.h"
#include "soc_espi.h"
#include "soc_miwu.h"

#include <logging/log.h>
LOG_MODULE_REGISTER(c2h_npcm, CONFIG_LOG_DEFAULT_LEVEL);

#define NPCM4XX_C2H_TRANSACTION_TIMEOUT_US 200

struct c2h_npcm_config {
	struct c2h_reg *const inst_c2h;
};

/* host core-to-host interface local functions */
/*
 * Wait for a C2H transaction bit to clear. Every host module register access
 * runs through here several times with interrupts locked, so the common case
 * (bit already clear) returns without reading the cycle counter, and the
 * timeout is checked only every C2H_POLLS_PER_TIMEOUT_CHECK polls.
 */
#define C2H_POLLS_PER_TIMEOUT_CHECK 32

static void host_c2h_wait_bit_clear(const struct device *dev, uint8_t bit, const char *what)
{
	const struct c2h_npcm_config *cfg = (const struct c2h_npcm_config *)dev->config;
	struct c2h_reg *const inst_c2h = cfg->inst_c2h;
	uint32_t start_cycles;
	uint32_t max_wait_cycles;

	if (!IS_BIT_SET(inst_c2h->SIBCTRL, bit)) {
		return;
	}

	start_cycles = k_cycle_get_32();
	max_wait_cycles = k_us_to_cyc_ceil32(NPCM4XX_C2H_TRANSACTION_TIMEOUT_US);

	while (true) {
		for (int i = 0; i < C2H_POLLS_PER_TIMEOUT_CHECK; i++) {
			if (!IS_BIT_SET(inst_c2h->SIBCTRL, bit)) {
				return;
			}
		}
		if (k_cycle_get_32() - start_cycles > max_wait_cycles) {
			LOG_ERR("c2h %s transaction expired!", what);
			return;
		}
	}
}

static void host_c2h_wait_write_done(const struct device *dev)
{
	host_c2h_wait_bit_clear(dev, NPCM4XX_SIBCTRL_CSWR, "write");
}

static void host_c2h_wait_read_done(const struct device *dev)
{
	host_c2h_wait_bit_clear(dev, NPCM4XX_SIBCTRL_CSRD, "read");
}

void __c2h_config_reg_access(const struct device *dev, SIB_DEVICE_T device,
                uint16_t offset)
{
	const struct c2h_npcm_config *cfg = (const struct c2h_npcm_config *)dev->config;
	struct c2h_reg *const inst_c2h = cfg->inst_c2h;

	/* Enable Core-to-Host access module */
	inst_c2h->CRSMAE |= device;

	/* Verify core-to-host modules is not in progress */
	host_c2h_wait_read_done(dev);
	host_c2h_wait_write_done(dev);

	/*
	 * Specifying the in-direct IO address which A0 = offset indicates the
	 * index register is accessed. Then write index address directly and
	 * it starts a write transaction to host sub-module on LPC/eSPI bus.
	 */
	inst_c2h->IHIOA = offset;
}

void __c2h_write_reg(const struct device *dev, SIB_DEVICE_T device,
                uint16_t offset, uint8_t value)
{
	const struct c2h_npcm_config *cfg = (const struct c2h_npcm_config *)dev->config;
	struct c2h_reg *const inst_c2h = cfg->inst_c2h;

	__c2h_config_reg_access(dev, device, offset);

	/*
	 * Specifying the in-direct IO address which A0 = 1 indicates the data
	 * register is accessed. Then write data directly and it starts a write
	 * transaction to host sub-module on LPC/eSPI bus.
	 */
	inst_c2h->IHD = value;
	host_c2h_wait_write_done(dev);
}

uint8_t __c2h_read_reg(const struct device *dev, SIB_DEVICE_T device,
                uint16_t offset)
{
	const struct c2h_npcm_config *cfg = (const struct c2h_npcm_config *)dev->config;
	struct c2h_reg *const inst_c2h = cfg->inst_c2h;
	uint8_t data_val;

	__c2h_config_reg_access(dev, device, offset);

	/*
	 * Specifying the in-direct IO address which A0 = 1 indicates the data
	 * register is accessed. Then write data directly and it starts a write
	 * transaction to host sub-module on LPC/eSPI bus.
	 */
	inst_c2h->SIBCTRL |= BIT(NPCM4XX_SIBCTRL_CSRD);
	host_c2h_wait_read_done(dev);
	data_val = inst_c2h->IHD;

	return data_val;
}

void c2h_write_io_cfg_reg(const struct device *dev, uint8_t reg_index, uint8_t reg_data)
{
	const struct c2h_npcm_config *cfg = (const struct c2h_npcm_config *)dev->config;
	struct c2h_reg *const inst_c2h = cfg->inst_c2h;

	/* Disable interrupts */
	int key = irq_lock();

	/* Lock host access EC configuration registers (0x4E/0x4F) */
	inst_c2h->LKSIOHA |= BIT(NPCM4XX_LKSIOHA_LKCFG);
	/* Enable Core-to-Host access CFG module */
	inst_c2h->CRSMAE |= BIT(NPCM4XX_CRSMAE_CFGAE);

	/* Verify core-to-host modules is not in progress */
	host_c2h_wait_read_done(dev);
	host_c2h_wait_write_done(dev);

	/*
	 * Specifying the in-direct IO address which A0 = 0 indicates the index
	 * register is accessed. Then write index address directly and it starts
	 * a write transaction to host sub-module on LPC/eSPI bus.
	 */
	inst_c2h->IHIOA = 0;
	inst_c2h->IHD = reg_index;
	host_c2h_wait_write_done(dev);

	/*
	 * Specifying the in-direct IO address which A0 = 1 indicates the data
	 * register is accessed. Then write data directly and it starts a write
	 * transaction to host sub-module on LPC/eSPI bus.
	 */
	inst_c2h->IHIOA = 1;
	inst_c2h->IHD = reg_data;
	host_c2h_wait_write_done(dev);

	/* Disable Core-to-Host access CFG module */
	inst_c2h->CRSMAE &= ~BIT(NPCM4XX_CRSMAE_CFGAE);
	/* Unlock host access EC configuration registers (0x4E/0x4F) */
	inst_c2h->LKSIOHA &= ~BIT(NPCM4XX_LKSIOHA_LKCFG);

	/* Enable interrupts */
	irq_unlock(key);
}

uint8_t c2h_read_io_cfg_reg(const struct device *dev, uint8_t reg_index)
{
	const struct c2h_npcm_config *cfg = (const struct c2h_npcm_config *)dev->config;
	struct c2h_reg *const inst_c2h = cfg->inst_c2h;
	uint8_t data_val;

	/* Disable interrupts */
	int key = irq_lock();

	/* Lock host access EC configuration registers (0x4E/0x4F) */
	inst_c2h->LKSIOHA |= BIT(NPCM4XX_LKSIOHA_LKCFG);
	/* Enable Core-to-Host access CFG module */
	inst_c2h->CRSMAE |= BIT(NPCM4XX_CRSMAE_CFGAE);

	/* Verify core-to-host modules is not in progress */
	host_c2h_wait_read_done(dev);
	host_c2h_wait_write_done(dev);

	/*
	 * Specifying the in-direct IO address which A0 = 0 indicates the index
	 * register is accessed. Then write index address directly and it starts
	 * a write transaction to host sub-module on LPC/eSPI bus.
	 */
	inst_c2h->IHIOA = 0;
	inst_c2h->IHD = reg_index;
	host_c2h_wait_write_done(dev);

	/*
	 * Specifying the in-direct IO address which A0 = 1 indicates the data
	 * register is accessed. Then write CSRD bit in SIBCTRL to issue a read
	 * transaction to host sub-module on LPC/eSPI bus. Once it was done,
	 * read data out from IHD.
	 */
	inst_c2h->IHIOA = 1;
	inst_c2h->SIBCTRL |= BIT(NPCM4XX_SIBCTRL_CSRD);
	host_c2h_wait_read_done(dev);
	data_val = inst_c2h->IHD;

	/* Disable Core-to-Host access CFG module */
	inst_c2h->CRSMAE &= ~BIT(NPCM4XX_CRSMAE_CFGAE);
	/* Unlock host access EC configuration registers (0x4E/0x4F) */
	inst_c2h->LKSIOHA &= ~BIT(NPCM4XX_LKSIOHA_LKCFG);

	/* Enable interrupts */
	irq_unlock(key);

	return data_val;
}

void rtc_write_offset(const struct device *dev, SIB_RTC_OFFSET_Enum offset,
		      uint8_t value)
{
	const struct c2h_npcm_config *cfg = (const struct c2h_npcm_config *)dev->config;
	struct c2h_reg *const inst_c2h = cfg->inst_c2h;

	/* Disable interrupts */
	int key = irq_lock();

	/* Lock host access EC configuration registers (0x4E/0x4F) */
	inst_c2h->LKSIOHA |= BIT(NPCM4XX_LKSIOHA_LKCFG);
	__c2h_write_reg(dev, SIB_DEV_RTC, RTC_INDEX, offset);
	__c2h_write_reg(dev, SIB_DEV_RTC, RTC_DATA, value);

	/* Disable Core-to-Host access 'reg' module */
	inst_c2h->CRSMAE &= (SIB_DEVICE_T)~SIB_DEV_RTC;
	/* Unlock host access EC configuration registers (0x4E/0x4F) */
	inst_c2h->LKSIOHA &= ~BIT(NPCM4XX_LKSIOHA_LKCFG);

	/* Enable interrupts */
	irq_unlock(key);
}

uint8_t rtc_read_offset(const struct device *dev, SIB_RTC_OFFSET_Enum offset)
{
	const struct c2h_npcm_config *cfg = (const struct c2h_npcm_config *)dev->config;
	struct c2h_reg *const inst_c2h = cfg->inst_c2h;
	uint8_t value;

	/* Disable interrupts */
	int key = irq_lock();

	/* Lock host access EC configuration registers (0x4E/0x4F) */
	inst_c2h->LKSIOHA |= BIT(NPCM4XX_LKSIOHA_LKCFG);
	__c2h_write_reg(dev, SIB_DEV_RTC, RTC_INDEX, offset);
	value = __c2h_read_reg(dev, SIB_DEV_RTC, RTC_DATA);

	/* Disable Core-to-Host access 'reg' module */
	inst_c2h->CRSMAE &= (SIB_DEVICE_T)~SIB_DEV_RTC;
	/* Unlock host access EC configuration registers (0x4E/0x4F) */
	inst_c2h->LKSIOHA &= ~BIT(NPCM4XX_LKSIOHA_LKCFG);

	/* Enable interrupts */
	irq_unlock(key);

	return value;
}

/* How the Core addresses the register window of a SIB device */
enum sib_access_mode {
	SIB_ACCESS_INVALID,
	SIB_ACCESS_INDEXED, /* offset 0: index register, offset 1: data register */
	SIB_ACCESS_DIRECT,  /* offset is the register offset itself */
};

/* Per-device access mode and host-lock bit, resolved by a single table lookup */
struct sib_dev_info {
	uint8_t mode;    /* enum sib_access_mode, 0 (INVALID) for unlisted devices */
	uint8_t lk2 : 1; /* 1: lock bit lives in LKSIOHA2, 0: in LKSIOHA */
	uint8_t lk_bit : 7;
};

#define SIB_INFO(_dev, _mode) \
	[_dev] = { .mode = (_mode), .lk2 = 0, .lk_bit = (_dev) - SIB_DEV_CFG }
/* UART C~F lock bits are located in LKSIOHA2 bit0~3 */
#define SIB_INFO_LK2(_dev) \
	[_dev] = { .mode = SIB_ACCESS_DIRECT, .lk2 = 1, .lk_bit = (_dev) - SIB_DEV_UARTC }

static const struct sib_dev_info sib_dev_table[] = {
	SIB_INFO(SIB_DEV_CFG, SIB_ACCESS_INDEXED),
	SIB_INFO(SIB_DEV_RTC, SIB_ACCESS_INDEXED),
	SIB_INFO(SIB_DEV_MAILBOX, SIB_ACCESS_INDEXED),
	SIB_INFO(SIB_DEV_SHM, SIB_ACCESS_DIRECT),
	SIB_INFO(SIB_DEV_KBC, SIB_ACCESS_DIRECT),
	SIB_INFO(SIB_DEV_PMCHAN1, SIB_ACCESS_DIRECT),
	SIB_INFO(SIB_DEV_PMCHAN2, SIB_ACCESS_DIRECT),
	SIB_INFO(SIB_DEV_PMCHAN3, SIB_ACCESS_DIRECT),
	SIB_INFO(SIB_DEV_PMCHAN4, SIB_ACCESS_DIRECT),
	SIB_INFO(SIB_DEV_UARTA, SIB_ACCESS_DIRECT),
	SIB_INFO(SIB_DEV_UARTB, SIB_ACCESS_DIRECT),
	SIB_INFO_LK2(SIB_DEV_UARTC),
	SIB_INFO_LK2(SIB_DEV_UARTD),
	SIB_INFO_LK2(SIB_DEV_UARTE),
	SIB_INFO_LK2(SIB_DEV_UARTF),
};

static const struct sib_dev_info *sib_get_info(SIB_DEVICE_T sib_dev)
{
	if ((unsigned int)sib_dev >= ARRAY_SIZE(sib_dev_table)) {
		return NULL;
	}

	return &sib_dev_table[sib_dev];
}

static void sib_set_host_lock(struct c2h_reg *const inst_c2h,
			      const struct sib_dev_info *info, bool lock)
{
	volatile uint16_t *lk_reg = info->lk2 ? &inst_c2h->LKSIOHA2 : &inst_c2h->LKSIOHA;

	if (lock) {
		*lk_reg |= BIT(info->lk_bit);
	} else {
		*lk_reg &= ~BIT(info->lk_bit);
	}
}

void sib_write_offset(const struct device *dev, SIB_DEVICE_T sib_dev,
		      uint8_t offset, uint8_t value)
{
	const struct c2h_npcm_config *cfg = (const struct c2h_npcm_config *)dev->config;
	struct c2h_reg *const inst_c2h = cfg->inst_c2h;
	const struct sib_dev_info *info = sib_get_info(sib_dev);

	if (info == NULL || info->mode == SIB_ACCESS_INVALID) {
		LOG_ERR("SIB device %d not supported", sib_dev);
		return;
	}

	/* Disable interrupts */
	int key = irq_lock();

	/* Lock host access to this device while the Core is using it */
	sib_set_host_lock(inst_c2h, info, true);
	if (info->mode == SIB_ACCESS_INDEXED) {
		__c2h_write_reg(dev, sib_dev, 0x0, offset);
		__c2h_write_reg(dev, sib_dev, 0x1, value);
	} else {
		__c2h_write_reg(dev, sib_dev, offset, value);
	}

	/* Disable Core-to-Host access 'reg' module */
	inst_c2h->CRSMAE &= (SIB_DEVICE_T)~sib_dev;
	/* Unlock host access EC configuration registers (0x4E/0x4F) */
	sib_set_host_lock(inst_c2h, info, false);

	/* Enable interrupts */
	irq_unlock(key);
}

int sib_read_offset_burst(const struct device *dev, SIB_DEVICE_T sib_dev, uint8_t offset,
			  uint8_t *buf, size_t len)
{
	const struct c2h_npcm_config *cfg = (const struct c2h_npcm_config *)dev->config;
	struct c2h_reg *const inst_c2h = cfg->inst_c2h;
	const struct sib_dev_info *info = sib_get_info(sib_dev);
	int key;

	if (info == NULL || info->mode != SIB_ACCESS_DIRECT) {
		return -EINVAL;
	}

	key = irq_lock();
	sib_set_host_lock(inst_c2h, info, true);
	irq_unlock(key);

	/*
	 * Interrupts are locked for one transaction at a time only, so a
	 * burst does not delay other interrupts (16-byte UART FIFOs) by more
	 * than a single access. __c2h_read_reg() sets CRSMAE and IHIOA again
	 * for every byte, so a C2H access from an interrupt in between does
	 * not disturb the burst.
	 */
	for (size_t i = 0; i < len; i++) {
		key = irq_lock();
		buf[i] = __c2h_read_reg(dev, sib_dev, offset);
		irq_unlock(key);
	}

	key = irq_lock();
	inst_c2h->CRSMAE &= (SIB_DEVICE_T)~sib_dev;
	sib_set_host_lock(inst_c2h, info, false);
	irq_unlock(key);

	return 0;
}

uint8_t sib_read_offset(const struct device *dev,
			SIB_DEVICE_T sib_dev, uint8_t offset)
{
	const struct c2h_npcm_config *cfg = (const struct c2h_npcm_config *)dev->config;
	struct c2h_reg *const inst_c2h = cfg->inst_c2h;
	const struct sib_dev_info *info = sib_get_info(sib_dev);
	uint8_t value = 0xFF;

	if (info == NULL || info->mode == SIB_ACCESS_INVALID) {
		LOG_ERR("SIB device %d not supported", sib_dev);
		return value;
	}

	/* Disable interrupts */
	int key = irq_lock();

	/* Lock host access to this device while the Core is using it */
	sib_set_host_lock(inst_c2h, info, true);
	if (info->mode == SIB_ACCESS_INDEXED) {
		__c2h_write_reg(dev, sib_dev, 0x0, offset);
		value = __c2h_read_reg(dev, sib_dev, 0x1);
	} else {
		value = __c2h_read_reg(dev, sib_dev, offset);
	}

	/* Disable Core-to-Host access 'reg' module */
	inst_c2h->CRSMAE &= (SIB_DEVICE_T)~sib_dev;
	/* Unlock host access EC configuration registers (0x4E/0x4F) */
	sib_set_host_lock(inst_c2h, info, false);

	/* Enable interrupts */
	irq_unlock(key);

	return value;
}

/* C2H driver registration */
#define NPCM4XX_C2H_INIT_FUNC(inst) _CONCAT(c2h_init, inst)
#define NPCM4XX_C2H_INIT_FUNC_DECL(inst) \
	static int c2h_init##inst(const struct device *dev)

/* C2H init function implementation */
#define NPCM4XX_C2H_INIT_FUNC_IMPL(inst)				              \
	static int c2h_init##inst(const struct device *dev)	                      \
	{								              \
		const struct c2h_npcm_config *cfg = (const struct c2h_npcm_config *)dev->config;  \
		struct c2h_reg *const inst_c2h = cfg->inst_c2h;		              \
									              \
		/* Enable Core-to-Host access module */			              \
		inst_c2h->SIBCTRL |= BIT(NPCM4XX_SIBCTRL_CSAE);		              \
									              \
		return 0;						              \
	}								              \

#define NPCM4XX_C2H_INIT(inst)						                        \
	NPCM4XX_C2H_INIT_FUNC_DECL(inst);				                        \
									                        \
	static const struct c2h_npcm_config c2h_npcm_config_##inst = {	                        \
		.inst_c2h = (struct c2h_reg *)DT_INST_REG_ADDR(inst),                           \
	};								                        \
									                        \
	DEVICE_DT_INST_DEFINE(inst,					                        \
			      NPCM4XX_C2H_INIT_FUNC(inst),		                        \
			      NULL,					                        \
			      NULL, &c2h_npcm_config_##inst,		                        \
			      PRE_KERNEL_1,				                        \
			      CONFIG_KERNEL_INIT_PRIORITY_DEVICE, NULL);                        \
									                        \
									                        \
	NPCM4XX_C2H_INIT_FUNC_IMPL(inst)

DT_INST_FOREACH_STATUS_OKAY(NPCM4XX_C2H_INIT)
