/*
 * Copyright (c) 2026 NUVACORE, Inc.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#define DT_DRV_COMPAT arm_armv7_system_counter

#include <zephyr/arch/cpu.h>
#include <zephyr/device.h>
#include <zephyr/drivers/clock_control.h>
#include <zephyr/sys/device_mmio.h>
#include <zephyr/sys/sys_io.h>

/* CNTControlBase */
#define CNTCR		0x000U
#define CNTCR_EN	BIT(0)

struct arm_system_counter_config {
	DEVICE_MMIO_ROM;
	const struct device *clock_dev;
	clock_control_subsys_t clock_subsys;
};

struct arm_system_counter_data {
	DEVICE_MMIO_RAM;
};

/*
 * Turn the input clock on, then start the counter, before any frame driver
 * reads it. Nothing stops either again.
 */
static int arm_system_counter_init(const struct device *dev)
{
	const struct arm_system_counter_config *cfg = dev->config;
	mm_reg_t base;
	uint32_t cntcr;

	if (cfg->clock_dev != NULL) {
		int err;

		if (!device_is_ready(cfg->clock_dev)) {
			return -ENODEV;
		}

		err = clock_control_on(cfg->clock_dev, cfg->clock_subsys);
		if ((err < 0) && (err != -EALREADY)) {
			return err;
		}
	}

	DEVICE_MMIO_MAP(dev, K_MEM_CACHE_NONE);
	base = DEVICE_MMIO_GET(dev);

	cntcr = sys_read32(base + CNTCR);
	if ((cntcr & CNTCR_EN) == 0U) {
		sys_write32(cntcr | CNTCR_EN, base + CNTCR);
	}

	return 0;
}

#define ARM_SYSTEM_COUNTER_CLOCK_SUBSYS(n)						\
	COND_CODE_1(DT_INST_PHA_HAS_CELL(n, clocks, clkid),				\
		    ((clock_control_subsys_t)DT_INST_CLOCKS_CELL(n, clkid)), (NULL))

#define ARM_SYSTEM_COUNTER_INIT(n)							\
	IF_ENABLED(DT_INST_NODE_HAS_PROP(n, clocks),					\
		   (BUILD_ASSERT(CONFIG_ARM_SYSTEM_COUNTER_INIT_PRIORITY >		\
				 CONFIG_CLOCK_CONTROL_INIT_PRIORITY,			\
				 "the system counter must start after its clock");))	\
	static struct arm_system_counter_data arm_system_counter_data_##n;		\
	static const struct arm_system_counter_config arm_system_counter_config_##n = {	\
		DEVICE_MMIO_ROM_INIT(DT_DRV_INST(n)),					\
		COND_CODE_1(DT_INST_NODE_HAS_PROP(n, clocks),				\
			    (.clock_dev = DEVICE_DT_GET(DT_INST_CLOCKS_CTLR(n)),		\
			     .clock_subsys = ARM_SYSTEM_COUNTER_CLOCK_SUBSYS(n),),		\
			    (.clock_dev = NULL,))						\
	};										\
	DEVICE_DT_INST_DEFINE(n, arm_system_counter_init, NULL,				\
			      &arm_system_counter_data_##n,				\
			      &arm_system_counter_config_##n, PRE_KERNEL_1,		\
			      CONFIG_ARM_SYSTEM_COUNTER_INIT_PRIORITY, NULL);

DT_INST_FOREACH_STATUS_OKAY(ARM_SYSTEM_COUNTER_INIT)
