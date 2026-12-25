/*
 * Copyright (c) 2026 NUVACORE, Inc.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * The system timer on an Arm generic timer frame, CNTBaseN (Arm ARM DDI 0487,
 * chapter I2), chosen as zephyr,system-timer. The frame counts the system
 * counter, and its physical compare fires once the count reaches it: a
 * COMPARE_ORDERED backend. The frame stays enabled and unmasked, and the ISR
 * moves the compare out of reach to drop its level interrupt.
 *
 * With CONFIG_ARM_TIMER_MEM_ATOMIC64, the count and the compare take one
 * 64-bit access each. Otherwise the core counts the low word, one 32-bit read,
 * and a compare is armed by its distance from that count through CNTP_TVAL:
 * one read and one write, never CNTP_CVAL in two halves.
 */

#include <zephyr/devicetree.h>
#include <zephyr/drivers/timer/arm_timer_mem.h>
#include <zephyr/drivers/timer/system_timer.h>
#include <zephyr/init.h>
#include <zephyr/irq.h>
#include <zephyr/sys/barrier.h>
#include <zephyr/sys/clock.h>
#include <zephyr/sys/device_mmio.h>

#define FRAME_NODE  DT_CHOSEN(zephyr_system_timer)
#define BLOCK_NODE  DT_PARENT(FRAME_NODE)
#define SYSCNT_NODE DT_COMPAT_GET_ANY_STATUS_OKAY(arm_armv7_system_counter)
#define TIMER_IRQ   DT_IRQN(FRAME_NODE)

BUILD_ASSERT(DT_NODE_HAS_COMPAT(FRAME_NODE, arm_armv7_timer_mem_frame),
	     "zephyr,system-timer must be an arm,armv7-timer-mem-frame node");
BUILD_ASSERT(!DT_REG_HAS_NAME(BLOCK_NODE, ctl) || DT_NODE_HAS_PROP(FRAME_NODE, frame_number),
	     "a frame of a block with CNTCTLBase needs frame-number");
BUILD_ASSERT(!IS_ENABLED(CONFIG_CORTEX_M_SYSTICK) && !IS_ENABLED(CONFIG_ARM_ARCH_TIMER),
	     "the frame is the system timer: disable the CPU's timer node");

DEVICE_MMIO_TOPLEVEL_STATIC(frame, FRAME_NODE);
#if DT_REG_HAS_NAME(BLOCK_NODE, ctl)
DEVICE_MMIO_TOPLEVEL_STATIC(ctl, BLOCK_NODE);
#endif

#define FRAME DEVICE_MMIO_TOPLEVEL_GET(frame)

#define TIMER_CORE_BACKEND_COMPARE_ORDERED

#ifdef CONFIG_ARM_TIMER_MEM_ATOMIC64
#define TIMER_CORE_COUNTER_WIDTH 64

static inline uint64_t timer_driver_cycle_get(void)
{
	return arm_timer_mem_frame_count(FRAME);
}

static inline void timer_driver_set_compare(uint64_t cycles)
{
	arm_timer_mem_frame_set_cval(FRAME, cycles);
}
#else
#define TIMER_CORE_COUNTER_WIDTH 32
#define TIMER_CORE_ALARM_MAX_CYCLES INT32_MAX
/* The frame's own 64-bit count, rather than the core's extension of the low word */
#define TIMER_CORE_HAVE_CYCLE_GET_64

static inline uint32_t timer_driver_cycle_get(void)
{
	return arm_timer_mem_frame_count32(FRAME);
}

/*
 * The core arms at most INT32_MAX cycles ahead, and a compare it has already
 * passed is a negative distance, which fires at once.
 */
static inline void timer_driver_set_compare(uint32_t cycles)
{
	mm_reg_t frame = FRAME;

	arm_timer_mem_frame_set_tval(frame, (int32_t)(cycles - arm_timer_mem_frame_count32(frame)));
}
#endif

#include "system_timer_generic.h"

#ifndef CONFIG_ARM_TIMER_MEM_ATOMIC64
uint64_t sys_clock_cycle_get_64(void)
{
	return arm_timer_mem_frame_count(FRAME);
}
#endif

#if defined(CONFIG_TEST)
const int32_t z_sys_timer_irq_for_test = TIMER_IRQ;
#endif

static void arm_timer_mem_timer_isr(const void *arg)
{
	ARG_UNUSED(arg);

	/*
	 * The interrupt is the compare's level, so move the compare out of
	 * reach, and let the write reach the frame before the announce arms
	 * the next one.
	 */
	arm_timer_mem_frame_set_tval(FRAME, INT32_MAX);
	barrier_dsync_fence_full();

	timer_core_announce();
}

static int sys_clock_driver_init(void)
{
	uint32_t rate;

	DEVICE_MMIO_TOPLEVEL_MAP(frame, K_MEM_CACHE_NONE);

#if DT_REG_HAS_NAME(BLOCK_NODE, ctl)
	DEVICE_MMIO_TOPLEVEL_MAP(ctl, K_MEM_CACHE_NONE);
	if ((arm_timer_mem_grant(DEVICE_MMIO_TOPLEVEL_GET(ctl), DT_PROP(FRAME_NODE, frame_number)) &
	     (ARM_TIMER_MEM_CNTACR_RPCT | ARM_TIMER_MEM_CNTACR_RWPT)) !=
	    (ARM_TIMER_MEM_CNTACR_RPCT | ARM_TIMER_MEM_CNTACR_RWPT)) {
		return -EACCES;
	}
#endif

	/* CNTFRQ, set by the hardware or earlier firmware, else the system counter's node */
	rate = sys_read32(FRAME + ARM_TIMER_MEM_CNTFRQ);
	if (rate == 0U) {
		rate = DT_PROP_OR(SYSCNT_NODE, clock_frequency, 0);
	}
	__ASSERT(rate != 0U, "no system counter rate: CNTFRQ reads 0");
	if (rate == 0U) {
		return -EINVAL;
	}
	z_sys_clock_hw_cycles_per_sec_set(rate);

	IRQ_CONNECT(TIMER_IRQ, DT_IRQ(FRAME_NODE, priority), arm_timer_mem_timer_isr, NULL,
		    COND_CODE_1(DT_IRQ_HAS_CELL(FRAME_NODE, flags), (DT_IRQ(FRAME_NODE, flags)),
				(0)));

	/* Out of reach until the core arms it; enabled and unmasked from here on */
	arm_timer_mem_frame_set_tval(FRAME, INT32_MAX);
	sys_write32(ARM_TIMER_MEM_CNTP_CTL_ENABLE, FRAME + ARM_TIMER_MEM_CNTP_CTL);
	timer_core_init();
	irq_enable(TIMER_IRQ);

	return 0;
}

SYS_INIT(sys_clock_driver_init, PRE_KERNEL_2, CONFIG_SYSTEM_CLOCK_INIT_PRIORITY);
