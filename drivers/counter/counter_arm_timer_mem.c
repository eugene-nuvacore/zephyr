/*
 * SPDX-FileCopyrightText: Copyright Analog Devices, Inc.
 * SPDX-License-Identifier: Apache-2.0
 */

#define DT_DRV_COMPAT arm_armv7_timer_mem_frame

#include <zephyr/kernel.h>
#include <zephyr/drivers/counter.h>
#include <zephyr/drivers/clock_control.h>
#include <zephyr/drivers/timer/arm_timer_mem.h>
#include <zephyr/logging/log.h>
#include <zephyr/irq.h>
#include <zephyr/sys/device_mmio.h>
#include <zephyr/sys/math_extras.h>
#include <zephyr/sys/sys_io.h>

LOG_MODULE_REGISTER(counter_arm_timer_mem, CONFIG_COUNTER_LOG_LEVEL);

#define ARM_TIMER_MEM_MAX_VALUE	UINT32_MAX

/* The system counter's rate, for frames whose CNTFRQ reads 0. */
#define SYSCNT_NODE		DT_COMPAT_GET_ANY_STATUS_OKAY(arm_armv7_system_counter)
#define SYSCNT_CLOCK_SUBSYS							\
	COND_CODE_1(DT_PHA_HAS_CELL(SYSCNT_NODE, clocks, clkid),			\
		    ((clock_control_subsys_t)DT_CLOCKS_CELL(SYSCNT_NODE, clkid)), (NULL))

/* The frame chosen as zephyr,system-timer belongs to drivers/timer. */
#define ARM_TIMER_MEM_IS_SYSTEM_TIMER(n)						\
	COND_CODE_1(DT_HAS_CHOSEN(zephyr_system_timer),					\
		    (DT_SAME_NODE(DT_DRV_INST(n), DT_CHOSEN(zephyr_system_timer))), (0))
#define ARM_TIMER_MEM_COUNT_USABLE(n) + !ARM_TIMER_MEM_IS_SYSTEM_TIMER(n)

#if (0 DT_INST_FOREACH_STATUS_OKAY(ARM_TIMER_MEM_COUNT_USABLE)) > 0

#define DEV_CFG(dev)		((const struct arm_timer_mem_config *)(dev)->config)
#define DEV_DATA(dev)		((struct arm_timer_mem_data *)(dev)->data)

struct arm_timer_mem_data {
	DEVICE_MMIO_NAMED_RAM(base);
	DEVICE_MMIO_NAMED_RAM(ctl);
	struct k_spinlock lock;
	counter_alarm_callback_t callback;
#ifdef CONFIG_COUNTER_64BITS_TICKS
	counter_alarm_callback_64_t callback_64;
#endif
	uint64_t start_offset;
	void *user_data;
	uint32_t freq;
	/* The tick to report, when the driver wrote the compare rather than CNTP_TVAL. */
	uint64_t alarm_ticks;
	uint32_t guard_period;
	bool alarm_active;
	bool alarm_ticks_known;
	bool started;
};

struct arm_timer_mem_config {
	struct counter_config_info info;
	DEVICE_MMIO_NAMED_ROM(base);
	DEVICE_MMIO_NAMED_ROM(ctl);
	uint8_t frame;
	bool has_ctl;
	void (*irq_config)(void);
};

/* The frame stays enabled; masking its interrupt is what disarms it. */
static void arm_timer_mem_disarm(mm_reg_t base)
{
	sys_write32(ARM_TIMER_MEM_CNTP_CTL_ENABLE | ARM_TIMER_MEM_CNTP_CTL_IMASK,
		    base + ARM_TIMER_MEM_CNTP_CTL);
}

static void arm_timer_mem_alarm_drop(struct arm_timer_mem_data *data)
{
	data->callback = NULL;
#ifdef CONFIG_COUNTER_64BITS_TICKS
	data->callback_64 = NULL;
#endif
	data->user_data = NULL;
	data->alarm_active = false;
}

/* A sum past the counter's range clamps to it: a compare there never fires. */
static uint64_t arm_timer_mem_cval_add(uint64_t a, uint64_t b)
{
	uint64_t sum;

	return u64_add_overflow(a, b, &sum) ? UINT64_MAX : sum;
}

/* Hardware count minus this frame's zero. Valid while started is true. */
static uint64_t arm_timer_mem_frame_ticks(const struct arm_timer_mem_data *data, uint64_t hw)
{
	return hw - data->start_offset;
}

/*
 * The interrupt is asserted: ISTATUS, which is UNKNOWN while ENABLE is clear,
 * and IMASK clear.
 */
static bool arm_timer_mem_compare_due(uint32_t ctl)
{
	return (ctl & (ARM_TIMER_MEM_CNTP_CTL_ENABLE | ARM_TIMER_MEM_CNTP_CTL_IMASK |
		       ARM_TIMER_MEM_CNTP_CTL_ISTATUS)) ==
	       (ARM_TIMER_MEM_CNTP_CTL_ENABLE | ARM_TIMER_MEM_CNTP_CTL_ISTATUS);
}

/*
 * Arming. The frame is masked whenever no alarm is active, so a compare
 * written in two halves can't fire early. A compare at or below the count
 * fires as soon as it is unmasked: the hardware handles a late alarm. The
 * compare is written while the frame is enabled, since some implementations
 * test it only when it is written, not when ENABLE is set.
 */
static void arm_timer_mem_arm_cval(const struct device *dev, uint64_t cval)
{
	struct arm_timer_mem_data *data = dev->data;
	mm_reg_t base = DEVICE_MMIO_NAMED_GET(dev, base);

	arm_timer_mem_frame_set_cval(base, cval);
	sys_write32(ARM_TIMER_MEM_CNTP_CTL_ENABLE, base + ARM_TIMER_MEM_CNTP_CTL);
	data->alarm_ticks = arm_timer_mem_frame_ticks(data, cval);
	data->alarm_ticks_known = true;
}

/* Fire @p ticks from now, with no count read. The ISR reads back the compare. */
static void arm_timer_mem_arm_tval(const struct device *dev, int32_t ticks)
{
	struct arm_timer_mem_data *data = dev->data;
	mm_reg_t base = DEVICE_MMIO_NAMED_GET(dev, base);

	arm_timer_mem_frame_set_tval(base, ticks);
	sys_write32(ARM_TIMER_MEM_CNTP_CTL_ENABLE, base + ARM_TIMER_MEM_CNTP_CTL);
	data->alarm_ticks_known = false;
}


static int arm_timer_mem_start(const struct device *dev)
{
	struct arm_timer_mem_data *data = dev->data;
	k_spinlock_key_t key;

	key = k_spin_lock(&data->lock);

	if (data->started) {
		k_spin_unlock(&data->lock, key);
		return 0;
	}

	data->start_offset = arm_timer_mem_frame_count(DEVICE_MMIO_NAMED_GET(dev, base));
	data->started = true;

	k_spin_unlock(&data->lock, key);

	return 0;
}

static int arm_timer_mem_stop(const struct device *dev)
{
	struct arm_timer_mem_data *data = dev->data;
	mm_reg_t base = DEVICE_MMIO_NAMED_GET(dev, base);
	k_spinlock_key_t key;

	key = k_spin_lock(&data->lock);

	if (!data->started) {
		k_spin_unlock(&data->lock, key);
		return 0;
	}

	/*
	 * The system counter feeds every frame, so it keeps running. This
	 * frame stops by disarming its compare. Its reported count stays at 0
	 * until the next start, which takes a new start_offset.
	 */
	arm_timer_mem_disarm(base);
	arm_timer_mem_alarm_drop(data);

	data->started = false;

	k_spin_unlock(&data->lock, key);

	return 0;
}

static int arm_timer_mem_get_value(const struct device *dev, uint32_t *ticks)
{
	struct arm_timer_mem_data *data = dev->data;
	mm_reg_t base = DEVICE_MMIO_NAMED_GET(dev, base);
	k_spinlock_key_t key;

	/* The low 32 bits of the frame ticks depend only on the low words. */
	key = k_spin_lock(&data->lock);
	*ticks = data->started ?
		 (arm_timer_mem_frame_count32(base) - (uint32_t)data->start_offset) : 0U;
	k_spin_unlock(&data->lock, key);

	return 0;
}

#ifdef CONFIG_COUNTER_64BITS_TICKS
/*
 * Caller holds data->lock. A stopped frame reports 0. The next start
 * captures a new start_offset, so the count is not the raw CNTPCT.
 */
static uint64_t arm_timer_mem_get_ticks(const struct device *dev)
{
	struct arm_timer_mem_data *data = dev->data;
	mm_reg_t base = DEVICE_MMIO_NAMED_GET(dev, base);

	if (!data->started) {
		return 0ULL;
	}

	return arm_timer_mem_frame_ticks(data, arm_timer_mem_frame_count(base));
}

static int arm_timer_mem_get_value_64(const struct device *dev, uint64_t *ticks)
{
	struct arm_timer_mem_data *data = dev->data;
	k_spinlock_key_t key;

	key = k_spin_lock(&data->lock);
	*ticks = arm_timer_mem_get_ticks(dev);
	k_spin_unlock(&data->lock, key);

	return 0;
}
#endif

/* Arm a relative alarm. Up to INT32_MAX ticks, the frame needs no count read. */
static void arm_timer_mem_arm_relative(const struct device *dev, uint64_t ticks)
{
	mm_reg_t base = DEVICE_MMIO_NAMED_GET(dev, base);

	if (ticks <= (uint64_t)INT32_MAX) {
		arm_timer_mem_arm_tval(dev, (int32_t)ticks);
	} else {
		uint64_t now = arm_timer_mem_frame_count(base);

		arm_timer_mem_arm_cval(dev, arm_timer_mem_cval_add(now, ticks));
	}
}

static int arm_timer_mem_alarm_begin(struct arm_timer_mem_data *data, void *user_data)
{
	if (!data->started) {
		return -EINVAL;
	}

	if (data->alarm_active) {
		return -EBUSY;
	}

	arm_timer_mem_alarm_drop(data);
	data->user_data = user_data;
	data->alarm_active = true;

	return 0;
}

static int arm_timer_mem_set_alarm(const struct device *dev, uint8_t chan_id,
				   const struct counter_alarm_cfg *alarm_cfg)
{
	struct arm_timer_mem_data *data = dev->data;
	uint32_t ticks = alarm_cfg->ticks;
	uint32_t flags = alarm_cfg->flags;
	uint64_t now64;
	uint64_t target64;
	bool late;
	k_spinlock_key_t key;
	int err;

	ARG_UNUSED(chan_id);

	key = k_spin_lock(&data->lock);

	err = arm_timer_mem_alarm_begin(data, alarm_cfg->user_data);
	if (err != 0) {
		k_spin_unlock(&data->lock, key);
		return err;
	}

	data->callback = alarm_cfg->callback;

	if ((flags & COUNTER_ALARM_CFG_ABSOLUTE) == 0U) {
		arm_timer_mem_arm_relative(dev, ticks);
		k_spin_unlock(&data->lock, key);
		return 0;
	}

	/*
	 * An absolute 32-bit target is the next tick whose low word is ticks.
	 * The alarm is late when the counter passed it by fewer than
	 * guard_period ticks. A guard of 0 accepts every target, and a passed
	 * one waits for the wrap.
	 */
	now64 = arm_timer_mem_frame_count(DEVICE_MMIO_NAMED_GET(dev, base));
	now64 = arm_timer_mem_frame_ticks(data, now64);
	target64 = (now64 & ~((uint64_t)ARM_TIMER_MEM_MAX_VALUE)) | ticks;
	if (target64 <= now64) {
		target64 += ((uint64_t)ARM_TIMER_MEM_MAX_VALUE) + 1U;
	}

	late = ((uint32_t)now64 - ticks) < data->guard_period;
	if (!late) {
		arm_timer_mem_arm_cval(dev, target64 + data->start_offset);
	} else if ((flags & COUNTER_ALARM_CFG_EXPIRE_WHEN_LATE) != 0U) {
		/* Arm at the count just read, which is due, and report the target. */
		arm_timer_mem_arm_cval(dev, now64 + data->start_offset);
		data->alarm_ticks = target64;
	} else {
		arm_timer_mem_alarm_drop(data);
	}

	k_spin_unlock(&data->lock, key);

	return late ? -ETIME : 0;
}

#ifdef CONFIG_COUNTER_64BITS_TICKS
static int arm_timer_mem_set_alarm_64(const struct device *dev, uint8_t chan_id,
				      const struct counter_alarm_cfg_64 *alarm_cfg)
{
	struct arm_timer_mem_data *data = dev->data;
	uint32_t flags = alarm_cfg->flags;
	uint64_t now64;
	bool late;
	k_spinlock_key_t key;
	int err;

	ARG_UNUSED(chan_id);

	key = k_spin_lock(&data->lock);

	err = arm_timer_mem_alarm_begin(data, alarm_cfg->user_data);
	if (err != 0) {
		k_spin_unlock(&data->lock, key);
		return err;
	}

	data->callback_64 = alarm_cfg->callback;

	if ((flags & COUNTER_ALARM_CFG_ABSOLUTE) == 0U) {
		arm_timer_mem_arm_relative(dev, alarm_cfg->ticks);
		k_spin_unlock(&data->lock, key);
		return 0;
	}

	/*
	 * The compare is met when CNTPCT >= CVAL, so a passed target fires at
	 * once instead of waiting for a 64-bit wrap. It is late whatever the
	 * guard period, and a late alarm not asked to fire is never armed.
	 */
	now64 = arm_timer_mem_frame_count(DEVICE_MMIO_NAMED_GET(dev, base));
	late = alarm_cfg->ticks <= arm_timer_mem_frame_ticks(data, now64);
	if (!late || ((flags & COUNTER_ALARM_CFG_EXPIRE_WHEN_LATE) != 0U)) {
		arm_timer_mem_arm_cval(dev, arm_timer_mem_cval_add(alarm_cfg->ticks,
								   data->start_offset));
	} else {
		arm_timer_mem_alarm_drop(data);
	}

	k_spin_unlock(&data->lock, key);

	return late ? -ETIME : 0;
}
#endif

static int arm_timer_mem_cancel_alarm(const struct device *dev, uint8_t chan_id)
{
	struct arm_timer_mem_data *data = dev->data;
	k_spinlock_key_t key;

	ARG_UNUSED(chan_id);

	key = k_spin_lock(&data->lock);
	arm_timer_mem_disarm(DEVICE_MMIO_NAMED_GET(dev, base));
	arm_timer_mem_alarm_drop(data);
	k_spin_unlock(&data->lock, key);

	return 0;
}

static int arm_timer_mem_set_top_value(const struct device *dev,
				       const struct counter_top_cfg *top_cfg)
{
	ARG_UNUSED(dev);
	ARG_UNUSED(top_cfg);

	return -ENOTSUP;
}

#ifdef CONFIG_COUNTER_64BITS_TICKS
static int arm_timer_mem_set_top_value_64(const struct device *dev,
					  const struct counter_top_cfg_64 *top_cfg)
{
	ARG_UNUSED(dev);
	ARG_UNUSED(top_cfg);

	return -ENOTSUP;
}
#endif

static uint32_t arm_timer_mem_get_pending_int(const struct device *dev)
{
	mm_reg_t base = DEVICE_MMIO_NAMED_GET(dev, base);

	return arm_timer_mem_compare_due(sys_read32(base + ARM_TIMER_MEM_CNTP_CTL)) ? 1U : 0U;
}

static uint32_t arm_timer_mem_get_top_value(const struct device *dev)
{
	const struct arm_timer_mem_config *cfg = dev->config;

	return cfg->info.max_top_value;
}

#ifdef CONFIG_COUNTER_64BITS_TICKS
static uint64_t arm_timer_mem_get_top_value_64(const struct device *dev)
{
	const struct arm_timer_mem_config *cfg = dev->config;

	return cfg->info.max_top_value_64;
}
#endif

static int arm_timer_mem_set_guard_period(const struct device *dev, uint32_t ticks,
					  uint32_t flags)
{
	struct arm_timer_mem_data *data = dev->data;

	if ((flags & ~COUNTER_GUARD_PERIOD_LATE_TO_SET) != 0U) {
		return -ENOSYS;
	}

	if (ticks >= ARM_TIMER_MEM_MAX_VALUE) {
		return -EINVAL;
	}

	data->guard_period = ticks;

	return 0;
}

static uint32_t arm_timer_mem_get_guard_period(const struct device *dev, uint32_t flags)
{
	struct arm_timer_mem_data *data = dev->data;

	ARG_UNUSED(flags);

	return data->guard_period;
}

static int arm_timer_mem_freq_store(const struct device *dev)
{
	struct arm_timer_mem_data *data = dev->data;
	uint32_t rate;

	/*
	 * CNTFRQ is the frame's copy of the system counter frequency. When it
	 * reads zero, the system counter's clock-frequency or clock has the rate.
	 */
	rate = sys_read32(DEVICE_MMIO_NAMED_GET(dev, base) + ARM_TIMER_MEM_CNTFRQ);
	if (rate == 0U) {
		rate = DT_PROP_OR(SYSCNT_NODE, clock_frequency, 0);
	}

#if DT_NODE_HAS_PROP(SYSCNT_NODE, clocks)
	if (rate == 0U) {
		int err = clock_control_get_rate(DEVICE_DT_GET(DT_CLOCKS_CTLR(SYSCNT_NODE)),
						 SYSCNT_CLOCK_SUBSYS, &rate);

		if (err != 0) {
			return err;
		}
	}
#endif

	if (rate == 0U) {
		return -EINVAL;
	}

	data->freq = rate;

	return 0;
}

static uint32_t arm_timer_mem_get_freq(const struct device *dev)
{
	struct arm_timer_mem_data *data = dev->data;

	return data->freq;
}

static void arm_timer_mem_isr(const struct device *dev)
{
	struct arm_timer_mem_data *data = dev->data;
	mm_reg_t base = DEVICE_MMIO_NAMED_GET(dev, base);
	counter_alarm_callback_t cb;
	void *user_data;
#ifdef CONFIG_COUNTER_64BITS_TICKS
	counter_alarm_callback_64_t cb64;
#endif
	uint32_t ctl;
	uint64_t ticks;
	k_spinlock_key_t key;

	key = k_spin_lock(&data->lock);

	/*
	 * A pending interrupt can outlive cancel_alarm(). Deliver only an
	 * alarm that is still active and whose compare is due.
	 */
	ctl = sys_read32(base + ARM_TIMER_MEM_CNTP_CTL);
	if (!data->alarm_active || !arm_timer_mem_compare_due(ctl)) {
		k_spin_unlock(&data->lock, key);
		return;
	}

	arm_timer_mem_disarm(base);
	ticks = data->alarm_ticks_known ?
		data->alarm_ticks : arm_timer_mem_frame_ticks(data, arm_timer_mem_frame_cval(base));

	cb = data->callback;
#ifdef CONFIG_COUNTER_64BITS_TICKS
	cb64 = data->callback_64;
#endif
	user_data = data->user_data;
	arm_timer_mem_alarm_drop(data);

	k_spin_unlock(&data->lock, key);

#ifdef CONFIG_COUNTER_64BITS_TICKS
	if (cb64 != NULL) {
		cb64(dev, 0U, ticks, user_data);
		return;
	}
#endif

	if (cb != NULL) {
		cb(dev, 0U, (uint32_t)ticks, user_data);
	}
}

static int arm_timer_mem_init(const struct device *dev)
{
	const struct arm_timer_mem_config *cfg = dev->config;
	int err;

	DEVICE_MMIO_NAMED_MAP(dev, base, K_MEM_CACHE_NONE);

	/* Without CNTCTLBase, the system has already granted access to the frame. */
	if (cfg->has_ctl) {
		DEVICE_MMIO_NAMED_MAP(dev, ctl, K_MEM_CACHE_NONE);
		uint32_t cntacr = arm_timer_mem_grant(DEVICE_MMIO_NAMED_GET(dev, ctl), cfg->frame);

		if ((cntacr & (ARM_TIMER_MEM_CNTACR_RPCT | ARM_TIMER_MEM_CNTACR_RWPT)) !=
		    (ARM_TIMER_MEM_CNTACR_RPCT | ARM_TIMER_MEM_CNTACR_RWPT)) {
			LOG_ERR("CNTACR%u physical access not granted (0x%x)", cfg->frame,
				cntacr);
			return -EACCES;
		}
	}

	err = arm_timer_mem_freq_store(dev);
	if (err != 0) {
		LOG_ERR("Failed to get counter frequency");
		return err;
	}

	arm_timer_mem_disarm(DEVICE_MMIO_NAMED_GET(dev, base));
	cfg->irq_config();

	return 0;
}

static DEVICE_API(counter, arm_timer_mem_api) = {
	.start = arm_timer_mem_start,
	.stop = arm_timer_mem_stop,
	.get_value = arm_timer_mem_get_value,
	.set_alarm = arm_timer_mem_set_alarm,
	.cancel_alarm = arm_timer_mem_cancel_alarm,
	.set_top_value = arm_timer_mem_set_top_value,
	.get_pending_int = arm_timer_mem_get_pending_int,
	.get_top_value = arm_timer_mem_get_top_value,
	.get_guard_period = arm_timer_mem_get_guard_period,
	.set_guard_period = arm_timer_mem_set_guard_period,
	.get_freq = arm_timer_mem_get_freq,
#ifdef CONFIG_COUNTER_64BITS_TICKS
	.get_value_64 = arm_timer_mem_get_value_64,
	.set_alarm_64 = arm_timer_mem_set_alarm_64,
	.get_top_value_64 = arm_timer_mem_get_top_value_64,
	.set_top_value_64 = arm_timer_mem_set_top_value_64,
#endif
};

#define ARM_TIMER_MEM_DEFINE(n)							\
	static void arm_timer_mem_irq_config_##n(void)				\
	{									\
		IRQ_CONNECT(DT_INST_IRQN(n), DT_INST_IRQ(n, priority),		\
			    arm_timer_mem_isr, DEVICE_DT_INST_GET(n),		\
			    COND_CODE_1(DT_INST_IRQ_HAS_CELL(n, flags),		\
					(DT_INST_IRQ(n, flags)), (0U)));	\
		irq_enable(DT_INST_IRQN(n));					\
	}									\
										\
	BUILD_ASSERT(!DT_REG_HAS_NAME(DT_INST_PARENT(n), ctl) ||		\
		     DT_INST_NODE_HAS_PROP(n, frame_number),			\
		     "a frame of a block with CNTCTLBase needs frame-number");	\
										\
	static struct arm_timer_mem_data arm_timer_mem_data_##n;		\
										\
	static const struct arm_timer_mem_config arm_timer_mem_config_##n = {	\
		.info = {							\
			COND_CODE_1(CONFIG_COUNTER_64BITS_TICKS,		\
				(.max_top_value_64 = UINT64_MAX,),		\
				(.max_top_value = ARM_TIMER_MEM_MAX_VALUE,))	\
			.flags = COUNTER_CONFIG_INFO_COUNT_UP,			\
			.channels = 1U,						\
		},								\
		DEVICE_MMIO_NAMED_ROM_INIT(base, DT_DRV_INST(n)),		\
		COND_CODE_1(DT_REG_HAS_NAME(DT_INST_PARENT(n), ctl),		\
			(DEVICE_MMIO_NAMED_ROM_INIT_BY_NAME(ctl, DT_INST_PARENT(n)),), \
			(.ctl = {0},))						\
		.frame = DT_INST_PROP_OR(n, frame_number, 0),			\
		.has_ctl = DT_REG_HAS_NAME(DT_INST_PARENT(n), ctl),		\
		.irq_config = arm_timer_mem_irq_config_##n,			\
	};									\
										\
	DEVICE_DT_INST_DEFINE(n,						\
			      arm_timer_mem_init,				\
			      NULL,						\
			      &arm_timer_mem_data_##n,				\
			      &arm_timer_mem_config_##n,			\
			      POST_KERNEL,					\
			      CONFIG_COUNTER_INIT_PRIORITY,			\
			      &arm_timer_mem_api);

#define ARM_TIMER_MEM_INIT(n)							\
	COND_CODE_0(ARM_TIMER_MEM_IS_SYSTEM_TIMER(n), (ARM_TIMER_MEM_DEFINE(n)), ())

DT_INST_FOREACH_STATUS_OKAY(ARM_TIMER_MEM_INIT)

#endif /* a frame that is not the system timer */
