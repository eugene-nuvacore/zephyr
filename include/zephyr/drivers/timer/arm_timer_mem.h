/*
 * Copyright (c) 2026 NUVACORE, Inc.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief Arm generic timer frame registers and accessors
 *
 * A memory-mapped timer frame, CNTBaseN, counts the system counter and has a
 * physical compare (Arm ARM DDI 0487, chapter I2). Its block's CNTCTLBase,
 * where there is one, grants access to each frame. Shared by the drivers that
 * use a frame.
 */

#ifndef ZEPHYR_INCLUDE_DRIVERS_TIMER_ARM_TIMER_MEM_H_
#define ZEPHYR_INCLUDE_DRIVERS_TIMER_ARM_TIMER_MEM_H_

#include <stdint.h>
#include <zephyr/arch/cpu.h>
#include <zephyr/sys/sys_io.h>
#include <zephyr/sys/util.h>

/* CNTCTLBase */
#define ARM_TIMER_MEM_CNTACR(n)		(0x040U + (4U * (n)))
#define ARM_TIMER_MEM_CNTACR_RPCT	BIT(0)
#define ARM_TIMER_MEM_CNTACR_RFRQ	BIT(2)
#define ARM_TIMER_MEM_CNTACR_RWPT	BIT(5)
/* What a driver of the frame's physical timer needs */
#define ARM_TIMER_MEM_CNTACR_PHYS						\
	(ARM_TIMER_MEM_CNTACR_RPCT | ARM_TIMER_MEM_CNTACR_RFRQ | ARM_TIMER_MEM_CNTACR_RWPT)

/* CNTBaseN */
#define ARM_TIMER_MEM_CNTPCT		0x000U
#define ARM_TIMER_MEM_CNTFRQ		0x010U
#define ARM_TIMER_MEM_CNTP_CVAL		0x020U
#define ARM_TIMER_MEM_CNTP_TVAL		0x028U
#define ARM_TIMER_MEM_CNTP_CTL		0x02CU
#define ARM_TIMER_MEM_CNTP_CTL_ENABLE	BIT(0)
#define ARM_TIMER_MEM_CNTP_CTL_IMASK	BIT(1)
#define ARM_TIMER_MEM_CNTP_CTL_ISTATUS	BIT(2)

/**
 * @brief Grant frame @p n's count, frequency and physical timer in CNTACR<n>.
 *
 * @param ctl The block's CNTCTLBase.
 * @param n The frame number.
 * @return The CNTACR<n> that results: CNTCTLBase can refuse some bits.
 */
static inline uint32_t arm_timer_mem_grant(mm_reg_t ctl, uint8_t n)
{
	mm_reg_t cntacr = ctl + ARM_TIMER_MEM_CNTACR(n);

	sys_write32(sys_read32(cntacr) | ARM_TIMER_MEM_CNTACR_PHYS, cntacr);

	return sys_read32(cntacr);
}

/** @brief Read the frame's 64-bit count, CNTPCT. */
static inline uint64_t arm_timer_mem_frame_count(mm_reg_t frame)
{
	uint32_t hi;
	uint32_t lo;

	do {
		hi = sys_read32(frame + ARM_TIMER_MEM_CNTPCT + 4U);
		lo = sys_read32(frame + ARM_TIMER_MEM_CNTPCT);
	} while (hi != sys_read32(frame + ARM_TIMER_MEM_CNTPCT + 4U));

	return ((uint64_t)hi << 32U) | lo;
}

/** @brief Read the frame's compare value, CNTP_CVAL. */
static inline uint64_t arm_timer_mem_frame_cval(mm_reg_t frame)
{
	uint32_t hi = sys_read32(frame + ARM_TIMER_MEM_CNTP_CVAL + 4U);
	uint32_t lo = sys_read32(frame + ARM_TIMER_MEM_CNTP_CVAL);

	return ((uint64_t)hi << 32U) | lo;
}

/** @brief Write the frame's compare value, CNTP_CVAL. */
static inline void arm_timer_mem_frame_set_cval(mm_reg_t frame, uint64_t cval)
{
	sys_write32((uint32_t)cval, frame + ARM_TIMER_MEM_CNTP_CVAL);
	sys_write32((uint32_t)(cval >> 32U), frame + ARM_TIMER_MEM_CNTP_CVAL + 4U);
}

#endif /* ZEPHYR_INCLUDE_DRIVERS_TIMER_ARM_TIMER_MEM_H_ */
