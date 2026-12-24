// SPDX-License-Identifier: GPL-2.0-only
/*
 * Samsung Exynos Modem 5300/5400 link and power management
 *
 * Copyright (c) 2025 Steffen Deusch <steffen@deusch.me>
 * Copyright (c) 2025-2026 Trijal Saha <trijalsaha2012@gmail.com>
 *
 * The modem doesn't use ASPM L1. While it is idle, the PCIe link is taken down,
 * with PERST# asserted, and both sides use a GPIO to ask for it.
 */

#include <linux/bitfield.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/gpio/consumer.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/irq.h>
#include <linux/jiffies.h>
#include <linux/pci.h>
#include <linux/pm.h>
#include <linux/pm_wakeirq.h>
#include <linux/reset.h>
#include <linux/suspend.h>
#include <linux/timekeeping.h>

#include "s5xxx.h"

/* Time for the modem to change its mind before the link goes down */
#define LINK_SETTLE_MS		30

/* Keep the link that long after traffic that usually isn't the last */
#define LINK_BUSY_MS		500

#define LINK_RETRY_MS		100
#define LINK_MAX_ERRORS		10

/* The modem usually has something to say when user space prepares to sleep */
#define SLEEP_TIMEOUT_US	(2 * USEC_PER_SEC)

int s5xxx_link_down(struct s5xxx_modem *sm)
{
	gpiod_set_value_cansleep(sm->ap2cp_wakeup, 0);
	fsleep(5000);

	return reset_control_assert(sm->link_reset);
}

/* Both ends lose their config space when the link goes down */
static void s5xxx_restore_config(struct s5xxx_modem *sm)
{
	pci_load_saved_state(sm->bridge, sm->bridge_cfg);
	pci_restore_state(sm->bridge);

	pci_set_power_state(sm->pdev, PCI_D0);
	pci_load_saved_state(sm->pdev, sm->pdev_cfg);
	pci_restore_state(sm->pdev);
}

int s5xxx_link_up(struct s5xxx_modem *sm)
{
	int ret;

	gpiod_set_value_cansleep(sm->ap2cp_wakeup, 1);

	ret = reset_control_deassert(sm->link_reset);
	if (ret)
		return ret;

	s5xxx_restore_config(sm);

	return 0;
}

/* Power cycle the modem, which leaves it in its boot ROM */
int s5xxx_reset(struct s5xxx_modem *sm)
{
	int ret;

	ret = s5xxx_link_down(sm);
	if (ret)
		return ret;

	ret = reset_control_reset(sm->modem_reset);
	if (ret)
		return ret;

	return s5xxx_link_up(sm);
}

/* The modem needs a moment after the link came up until it answers */
int s5xxx_ring_doorbell(struct s5xxx_modem *sm, u32 val)
{
	int i;

	for (i = 0; i < 10; i++) {
		writel(val, sm->doorbell);
		if (!PCI_POSSIBLE_ERROR(readl(sm->doorbell)))
			return 0;
		if (!pci_device_is_present(sm->pdev))
			break;
		udelay(100);
	}

	return -ENOTCONN;
}

/*
 * Send a message, or ask the modem for the link if it is down. The modem agrees
 * through its own GPIO, before that the link can't come up.
 */
void s5xxx_send_msg(struct s5xxx_modem *sm, u32 msg)
{
	spin_lock_bh(&sm->db_lock);

	writel(msg, sm->ipc + S5XXX_IPC_AP2CP_MSG);

	if (!sm->link_up || s5xxx_ring_doorbell(sm, S5XXX_DB_MSG)) {
		sm->link_up = false;
		sm->db_pending = true;
		gpiod_set_value(sm->ap2cp_wakeup, 1);
		mod_delayed_work(sm->pm_wq, &sm->pm_work, 0);
	}

	spin_unlock_bh(&sm->db_lock);
}

void s5xxx_mark_busy(struct s5xxx_modem *sm)
{
	WRITE_ONCE(sm->busy_until, jiffies + msecs_to_jiffies(LINK_BUSY_MS));
}

/*
 * The modem only starts to read the rings when the link comes back for the
 * first time, so until then nothing may keep the link up.
 */
static bool s5xxx_link_is_busy(struct s5xxx_modem *sm)
{
	int i;

	if (!sm->link_armed)
		return false;

	for (i = 0; i < S5XXX_NUM_RINGS; i++)
		if (s5xxx_ring_pending(&sm->rings[i]))
			return true;

	return sm->db_pending || time_before(jiffies, READ_ONCE(sm->busy_until));
}

static int s5xxx_link_sleep(struct s5xxx_modem *sm)
{
	bool busy;
	int ret;

	guard(mutex)(&sm->link_lock);

	if (!sm->link_up)
		return 0;

	msleep(LINK_SETTLE_MS);
	if (gpiod_get_value_cansleep(sm->cp2ap_wakeup))
		return -EBUSY;

	spin_lock_bh(&sm->db_lock);
	busy = s5xxx_link_is_busy(sm);
	if (!busy)
		sm->link_up = false;
	spin_unlock_bh(&sm->db_lock);
	if (busy)
		return -EBUSY;

	ret = s5xxx_link_down(sm);

	/* A message may have come in the meantime */
	spin_lock_bh(&sm->db_lock);
	if (sm->db_pending)
		gpiod_set_value(sm->ap2cp_wakeup, 1);
	spin_unlock_bh(&sm->db_lock);

	return ret;
}

static int s5xxx_link_wake(struct s5xxx_modem *sm)
{
	int ret;

	guard(mutex)(&sm->link_lock);

	if (!sm->link_up) {
		ret = s5xxx_link_up(sm);
		if (ret)
			return ret;

		spin_lock_bh(&sm->db_lock);
		/* Without this the modem keeps what it wanted to send */
		ret = s5xxx_ring_doorbell(sm, S5XXX_DB_LINK_ACK);
		if (!ret) {
			sm->link_up = true;
			sm->link_armed = true;
		}
		spin_unlock_bh(&sm->db_lock);
		if (ret)
			return ret;
	}

	spin_lock_bh(&sm->db_lock);
	ret = 0;
	if (sm->db_pending) {
		ret = s5xxx_ring_doorbell(sm, S5XXX_DB_MSG);
		if (ret)
			sm->link_up = false;
		else
			sm->db_pending = false;
	}
	spin_unlock_bh(&sm->db_lock);

	return ret;
}

static void s5xxx_pm_work(struct work_struct *work)
{
	struct s5xxx_modem *sm = container_of(to_delayed_work(work),
					      struct s5xxx_modem, pm_work);
	int ret;

	if (!s5xxx_is_ready(sm))
		return;

	if (!gpiod_get_value_cansleep(sm->cp2ap_wakeup)) {
		/*
		 * Try again if it is busy. The modem does not sleep as long as
		 * it has the link, and nothing else may come from it.
		 */
		if (s5xxx_link_sleep(sm))
			mod_delayed_work(sm->pm_wq, &sm->pm_work,
					 msecs_to_jiffies(LINK_BUSY_MS));
		return;
	}

	ret = s5xxx_link_wake(sm);
	if (!ret) {
		sm->relink_errors = 0;
		return;
	}

	if (++sm->relink_errors < LINK_MAX_ERRORS) {
		mod_delayed_work(sm->pm_wq, &sm->pm_work,
				 msecs_to_jiffies(LINK_RETRY_MS));
		return;
	}

	dev_err(sm->dev, "failed to get the link back: %d\n", ret);
	s5xxx_crashed(sm);
}

/*
 * This is a level interrupt whose polarity always is the level that the GPIO
 * does not have. With an edge interrupt, a request of the modem from before the
 * interrupt was enabled would be lost, and it does not repeat it.
 */
static void s5xxx_wakeup_irq_set_type(struct s5xxx_modem *sm)
{
	irq_set_irq_type(sm->wakeup_irq, gpiod_get_value(sm->cp2ap_wakeup) ?
			 IRQ_TYPE_LEVEL_LOW : IRQ_TYPE_LEVEL_HIGH);
}

static irqreturn_t s5xxx_wakeup_irq(int irq, void *data)
{
	struct s5xxx_modem *sm = data;

	disable_irq_nosync(irq);
	s5xxx_wakeup_irq_set_type(sm);
	enable_irq(irq);

	mod_delayed_work(sm->pm_wq, &sm->pm_work, 0);

	return IRQ_HANDLED;
}

/* From here on the modem can take the link down */
void s5xxx_pm_start(struct s5xxx_modem *sm)
{
	s5xxx_wakeup_irq_set_type(sm);
	enable_irq(sm->wakeup_irq);
	mod_delayed_work(sm->pm_wq, &sm->pm_work, 0);
}

/* Called when s5xxx_is_ready() is no longer true, which stops the work */
void s5xxx_pm_stop(struct s5xxx_modem *sm)
{
	disable_irq(sm->wakeup_irq);
	cancel_delayed_work_sync(&sm->pm_work);
}

/*
 * Called before the modem boots, with the link up. A message that could not be
 * sent to the modem that ran before must not keep this one from getting any.
 */
void s5xxx_pm_reset(struct s5xxx_modem *sm)
{
	spin_lock_bh(&sm->db_lock);
	sm->link_up = true;
	sm->link_armed = false;
	sm->db_pending = false;
	spin_unlock_bh(&sm->db_lock);

	sm->relink_errors = 0;
}

int s5xxx_pm_init(struct s5xxx_modem *sm)
{
	struct device *dev = sm->dev;
	int ret;

	mutex_init(&sm->link_lock);
	spin_lock_init(&sm->db_lock);
	INIT_DELAYED_WORK(&sm->pm_work, s5xxx_pm_work);

	/*
	 * Freezable because the interrupt can come before the memory that the
	 * modem would access has been resumed.
	 */
	sm->pm_wq = devm_alloc_ordered_workqueue(dev, "s5xxx-pm", WQ_FREEZABLE);
	if (!sm->pm_wq)
		return -ENOMEM;

	sm->wakeup_irq = gpiod_to_irq(sm->cp2ap_wakeup);
	if (sm->wakeup_irq < 0)
		return dev_err_probe(dev, sm->wakeup_irq,
				     "failed to get wakeup interrupt\n");

	ret = devm_request_irq(dev, sm->wakeup_irq, s5xxx_wakeup_irq,
			       IRQF_TRIGGER_HIGH | IRQF_NO_AUTOEN,
			       "s5xxx-wakeup", sm);
	if (ret)
		return dev_err_probe(dev, ret,
				     "failed to request wakeup interrupt\n");

	ret = devm_device_init_wakeup(dev);
	if (ret)
		return ret;

	return devm_pm_set_wake_irq(dev, sm->wakeup_irq);
}

/*
 * If the root port took the link down during a transfer, the modem would ask
 * for it again at once and wake up the system. So wait until it is idle, and
 * otherwise do not sleep. That has to be done here because a failure of a later
 * callback comes after most devices have been suspended.
 */
static int s5xxx_pm_prepare(struct device *dev)
{
	struct s5xxx_modem *sm = dev_get_drvdata(dev);
	int ret;

	switch (READ_ONCE(sm->state)) {
	case S5XXX_STATE_OFF:
		return 0;
	case S5XXX_STATE_ONLINE:
		read_poll_timeout(s5xxx_link_sleep, ret,
				  !ret || pm_wakeup_pending(), 20000,
				  SLEEP_TIMEOUT_US, false, sm);
		/* It can have asked for a link that already was down */
		if (!ret && gpiod_get_value_cansleep(sm->cp2ap_wakeup))
			ret = -EBUSY;
		break;
	default:
		ret = -EBUSY;
		break;
	}

	if (ret) {
		dev_dbg(dev, "not ready to sleep: %d\n", ret);
		pm_wakeup_event(dev, 0);
	}

	return ret;
}

/* The modem uses this to match the times in its log to the system's */
static void s5xxx_publish_time(struct s5xxx_modem *sm)
{
	struct timespec64 ts;

	ktime_get_ts64(&ts);
	writel(FIELD_PREP(S5XXX_TIME_SEC, (u32)ts.tv_sec % 3600) |
	       FIELD_PREP(S5XXX_TIME_USEC, ts.tv_nsec / NSEC_PER_USEC),
	       sm->ipc + S5XXX_IPC_AP2CP_TIME);
}

static int s5xxx_pm_suspend_noirq(struct device *dev)
{
	struct s5xxx_modem *sm = dev_get_drvdata(dev);

	/*
	 * The work has been frozen since before s5xxx_pm_prepare(), and the
	 * interrupt now waits for the modem to let go of the link again. So a
	 * request from in between would only be seen after the sleep.
	 */
	if (READ_ONCE(sm->state) == S5XXX_STATE_ONLINE &&
	    gpiod_get_value(sm->cp2ap_wakeup))
		return -EBUSY;

	s5xxx_publish_time(sm);
	gpiod_set_value(sm->ap2cp_active, 0);

	/* The link is down, so the PCI core must not save the state itself */
	return pci_load_saved_state(sm->pdev, sm->pdev_cfg);
}

static int s5xxx_pm_resume_noirq(struct device *dev)
{
	struct s5xxx_modem *sm = dev_get_drvdata(dev);

	s5xxx_publish_time(sm);
	gpiod_set_value(sm->ap2cp_active, 1);

	return 0;
}

const struct dev_pm_ops s5xxx_pm_ops = {
	.prepare = pm_sleep_ptr(s5xxx_pm_prepare),
	NOIRQ_SYSTEM_SLEEP_PM_OPS(s5xxx_pm_suspend_noirq, s5xxx_pm_resume_noirq)
};
