// SPDX-License-Identifier: GPL-2.0-only
/*
 * Samsung Exynos 7420 ARMv8 PMU Memory Latency (memlat) bus-mif PM QoS voter
 *
 * Samples per-CPU ARMv8 PMU counters (instructions retired, CPU cycles, and
 * bus accesses) on busy cores and votes a DEV_PM_QOS_MIN_FREQUENCY floor on
 * bus-mif when a core is memory-bound (low instructions per bus access).
 *
 * Design invariants:
 * - Runs on its own single-threaded WQ_FREEZABLE workqueue, never inside
 *   cpufreq, devfreq ->target(), or interconnect ->set() (zero lock inversion).
 * - Never sends IPIs to idle CPUs (available_idle_cpu() check preserves C2
 *   and Atlas Cluster Power Down residency); switches to deferrable work when
 *   all other CPUs are idle and no floor is held.
 * - Safe across CPU hotplug and S2R CPU offline/online cycles: perf events are
 *   recreated lazily on the worker thread outside cpus_read_lock() and cpuhp.
 * - Raises the bus-mif floor immediately and holds down-steps for hold_ms to
 *   avoid DRAM DVFS thrashing.
 */

#define pr_fmt(fmt) "exynos7420-memlat: " fmt

#include <linux/atomic.h>
#include <linux/cpu.h>
#include <linux/cpuhotplug.h>
#include <linux/cpumask.h>
#include <linux/debugfs.h>
#include <linux/device.h>
#include <linux/jiffies.h>
#include <linux/ktime.h>
#include <linux/limits.h>
#include <linux/math64.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/perf/arm_pmuv3.h>
#include <linux/perf_event.h>
#include <linux/platform_device.h>
#include <linux/pm_qos.h>
#include <linux/sched.h>
#include <linux/seq_file.h>
#include <linux/slab.h>
#include <linux/smp.h>
#include <linux/soc/samsung/exynos7420-bus-qos.h>
#include <linux/suspend.h>
#include <linux/sysfs.h>
#include <linux/workqueue.h>

#define MEMLAT_MAX_CLUSTERS		2
#define MEMLAT_MAX_FLOORS		16
#define MEMLAT_PMU_RETRY_MAX		30

enum {
	ML_INST = 0,
	ML_CYC,
	ML_BUS,
	ML_NR_EV,
};

struct memlat_cluster {
	u32 floor[MEMLAT_MAX_FLOORS][2]; /* { cpu_busy_khz, mif_khz }, ascending */
	int nr_floor;
};

struct memlat_cpu {
	struct perf_event *ev[ML_NR_EV];
	u64 now[ML_NR_EV];
	u64 last[ML_NR_EV];
	u64 last_ns;
	unsigned long next_retry_jiffies;
	int cluster;		/* -1 if not mapped to a memlat cluster */
	int create_tries;
	atomic_t need_recreate;
	bool read_err;
	bool dead_ev;
	u32 khz;		/* busy cycles / elapsed wall time (kHz) */
	u32 ipb;		/* instructions per bus access */
	u32 vote;		/* requested bus-mif floor (kHz) */
};

struct exynos7420_memlat {
	struct device *dev;
	struct device *bus_dev;
	struct dev_pm_qos_request qos_req;

	struct memlat_cluster clusters[MEMLAT_MAX_CLUSTERS];
	int nr_clusters;
	struct memlat_cpu *cpus;

	struct workqueue_struct *wq;
	struct delayed_work work;
	struct delayed_work idle_work;

	struct notifier_block pm_nb;
	enum cpuhp_state hp_state;
	struct dentry *debugfs_dir;

	u32 want_khz;
	u32 applied_khz;
	u64 down_since_ns;
	int pmu_tries;
	int ready_cpus;
	bool running;
	bool stop;
	bool suspended;
};

static struct exynos7420_memlat *memlat_inst;

/* /sys/module/exynos7420_memlat/parameters/enabled */
static bool memlat_enabled = true;
module_param_named(enabled, memlat_enabled, bool, 0644);
MODULE_PARM_DESC(enabled, "Enable per-CPU ARM PMU memlat bus-mif voting (default 1)");

/*
 * /sys/module/exynos7420_memlat/parameters/ipb_ceiling:
 * A busy core below this many instructions per bus access waits on or streams
 * to DRAM and votes its cluster table floor; 0 votes every busy core by busy
 * clock alone. Bus accesses (0x19) catch both L2 read misses and streaming
 * stores/writebacks.
 */
static unsigned int memlat_ipb_ceiling = 100;
module_param_named(ipb_ceiling, memlat_ipb_ceiling, uint, 0644);
MODULE_PARM_DESC(ipb_ceiling, "Memory-bound below this instructions-per-bus-access threshold (0: all busy cores)");

static unsigned int memlat_sample_ms = 10;
module_param_named(sample_ms, memlat_sample_ms, uint, 0644);
MODULE_PARM_DESC(sample_ms, "Active sampling interval in milliseconds (5..200, default 10)");

static unsigned int memlat_hold_ms = 50;
module_param_named(hold_ms, memlat_hold_ms, uint, 0644);
MODULE_PARM_DESC(hold_ms, "Down-step hold hysteresis in milliseconds (0..500, default 50)");

static u32 memlat_lookup_floor(const struct memlat_cluster *cl, u32 khz)
{
	u32 mif = 0;
	int i;

	for (i = 0; i < cl->nr_floor; i++) {
		if (khz >= cl->floor[i][0])
			mif = cl->floor[i][1];
		else
			break;
	}
	return mif;
}

static void memlat_release_cpu_events(struct memlat_cpu *c)
{
	int i;

	for (i = 0; i < ML_NR_EV; i++) {
		struct perf_event *ev = READ_ONCE(c->ev[i]);

		WRITE_ONCE(c->ev[i], NULL);
		if (!IS_ERR_OR_NULL(ev))
			perf_event_release_kernel(ev);
		c->now[i] = 0;
		c->last[i] = 0;
	}
	c->last_ns = 0;
	WRITE_ONCE(c->khz, 0);
	WRITE_ONCE(c->ipb, U32_MAX);
	WRITE_ONCE(c->vote, 0);
}

static void memlat_release_all_events(struct exynos7420_memlat *ml)
{
	int cpu;

	for_each_possible_cpu(cpu)
		memlat_release_cpu_events(&ml->cpus[cpu]);
}

static int memlat_create_cpu_events(struct exynos7420_memlat *ml, int cpu)
{
	static const u64 config[ML_NR_EV] = {
		[ML_INST] = ARMV8_PMUV3_PERFCTR_INST_RETIRED,
		[ML_CYC]  = ARMV8_PMUV3_PERFCTR_CPU_CYCLES,
		[ML_BUS]  = ARMV8_PMUV3_PERFCTR_BUS_ACCESS,
	};
	struct memlat_cpu *c = &ml->cpus[cpu];
	struct perf_event_attr attr = {
		.type = PERF_TYPE_RAW,
		.size = sizeof(attr),
		.pinned = 1,
	};
	int i;

	memlat_release_cpu_events(c);

	for (i = 0; i < ML_NR_EV; i++) {
		struct perf_event *ev;

		attr.config = config[i];
		ev = perf_event_create_kernel_counter(&attr, cpu,
						      NULL, NULL, NULL);
		if (IS_ERR(ev)) {
			int ret = PTR_ERR(ev);

			memlat_release_cpu_events(c);
			return ret;
		}
		WRITE_ONCE(c->ev[i], ev);
	}

	/* First non-idle sample seeds last[] and last_ns cleanly. */
	c->last_ns = 0;
	c->create_tries = 0;
	c->next_retry_jiffies = 0;
	return 0;
}

/*
 * Synchronize per-CPU perf events with online CPU state.
 * Must only be called from ml->wq outside cpus_read_lock() and cpuhp callbacks.
 * Returns the number of online cluster CPUs with active counters.
 */
static int memlat_sync_events(struct exynos7420_memlat *ml, int *last_err)
{
	int cpu, ready = 0, err = 0;

	for_each_possible_cpu(cpu) {
		struct memlat_cpu *c = &ml->cpus[cpu];
		bool recreate;

		if (c->cluster < 0)
			continue;

		if (!cpu_online(cpu)) {
			if (READ_ONCE(c->ev[0]))
				memlat_release_cpu_events(c);
			continue;
		}

		recreate = atomic_xchg(&c->need_recreate, 0) != 0;
		if (recreate) {
			c->create_tries = 0;
			c->next_retry_jiffies = 0;
		}

		if (!READ_ONCE(c->ev[0]) || recreate) {
			int ret;

			if (!recreate && c->create_tries >= MEMLAT_PMU_RETRY_MAX)
				continue;
			if (!recreate && c->create_tries &&
			    time_before(jiffies, c->next_retry_jiffies))
				continue;

			ret = memlat_create_cpu_events(ml, cpu);
			if (ret) {
				err = ret;
				c->create_tries++;
				c->next_retry_jiffies = jiffies + HZ;
				if (c->create_tries == MEMLAT_PMU_RETRY_MAX)
					dev_warn(ml->dev,
						 "cpu%d PMU counters unavailable (%d); skipping until online\n",
						 cpu, ret);
				continue;
			}
		}

		if (READ_ONCE(c->ev[0]))
			ready++;
	}

	if (last_err)
		*last_err = err;
	return ready;
}

/* Executed on the target CPU with local IRQs disabled via smp_call_function_single(). */
static void memlat_read_local_cb(void *info)
{
	struct memlat_cpu *c = info;
	int i;

	c->read_err = false;
	c->dead_ev = false;

	for (i = 0; i < ML_NR_EV; i++) {
		struct perf_event *ev = READ_ONCE(c->ev[i]);

		if (!ev) {
			c->read_err = true;
			return;
		}
		if (READ_ONCE(ev->state) <= PERF_EVENT_STATE_EXIT) {
			c->read_err = true;
			c->dead_ev = true;
			return;
		}
		if (perf_event_read_local(ev, &c->now[i], NULL, NULL)) {
			c->read_err = true;
			return;
		}
	}
}

static void memlat_apply_qos(struct exynos7420_memlat *ml, u32 freq_khz)
{
	if (freq_khz == READ_ONCE(ml->applied_khz))
		return;

	if (exynos_bus_qos_update_request(&ml->qos_req, freq_khz) >= 0)
		WRITE_ONCE(ml->applied_khz, freq_khz);
}

static void memlat_sample(struct exynos7420_memlat *ml)
{
	unsigned int period_ms = clamp(READ_ONCE(memlat_sample_ms), 5U, 200U);
	unsigned int ceil = READ_ONCE(memlat_ipb_ceiling);
	u32 want = 0, applied, target;
	bool busy = false;
	u64 now_ns;
	int cpu, i, ready, last_err = 0;

	if (READ_ONCE(ml->stop) || READ_ONCE(ml->suspended))
		return;

	if (!READ_ONCE(memlat_enabled)) {
		for_each_possible_cpu(cpu)
			WRITE_ONCE(ml->cpus[cpu].vote, 0);
		WRITE_ONCE(ml->want_khz, 0);
		ml->down_since_ns = 0;
		memlat_apply_qos(ml, 0);
		queue_delayed_work(ml->wq, &ml->idle_work,
				   msecs_to_jiffies(10 * period_ms));
		return;
	}

	ready = memlat_sync_events(ml, &last_err);
	if (!ready) {
		WRITE_ONCE(ml->running, false);
		if (++ml->pmu_tries < MEMLAT_PMU_RETRY_MAX) {
			queue_delayed_work(ml->wq, &ml->work, HZ);
		} else {
			dev_warn(ml->dev,
				 "ARM PMU counters unavailable (%d); memlat inactive\n",
				 last_err);
		}
		return;
	}

	if (!READ_ONCE(ml->running) || ready > ml->ready_cpus) {
		WRITE_ONCE(ml->running, true);
		ml->pmu_tries = 0;
		ml->ready_cpus = ready;
		dev_info(ml->dev,
			 "sampling active (%d CPUs, period=%u ms, ipb_ceiling=%u, hold=%u ms)\n",
			 ready, period_ms, ceil,
			 clamp(READ_ONCE(memlat_hold_ms), 0U, 500U));
	} else if (ready < ml->ready_cpus) {
		ml->ready_cpus = ready;
	}

	/*
	 * Snapshot busy CPUs under cpus_read_lock(), then drop cpus_read_lock()
	 * before updating bus-mif PM QoS to keep lock ordering completely clean.
	 */
	cpus_read_lock();
	for_each_online_cpu(cpu) {
		struct memlat_cpu *c = &ml->cpus[cpu];
		u64 sample_ns, dt_ns, d[ML_NR_EV];
		u32 khz, ipb, vote;

		if (c->cluster < 0 || !READ_ONCE(c->ev[0]))
			continue;

		if (available_idle_cpu(cpu)) {
			WRITE_ONCE(c->vote, 0);
			continue;
		}

		if (cpu != raw_smp_processor_id())
			busy = true;

		if (smp_call_function_single(cpu, memlat_read_local_cb, c, 1))
			continue;

		if (c->read_err) {
			if (c->dead_ev)
				atomic_set(&c->need_recreate, 1);
			WRITE_ONCE(c->vote, 0);
			continue;
		}

		sample_ns = ktime_get_ns();
		if (!c->last_ns || sample_ns <= c->last_ns) {
			for (i = 0; i < ML_NR_EV; i++)
				c->last[i] = c->now[i];
			c->last_ns = sample_ns;
			WRITE_ONCE(c->vote, 0);
			continue;
		}

		dt_ns = sample_ns - c->last_ns;
		c->last_ns = sample_ns;
		for (i = 0; i < ML_NR_EV; i++) {
			d[i] = (c->now[i] >= c->last[i]) ?
			       (c->now[i] - c->last[i]) : 0;
			c->last[i] = c->now[i];
		}

		khz = min_t(u64, mul_u64_u64_div_u64(d[ML_CYC], USEC_PER_SEC, dt_ns),
			    U32_MAX);
		ipb = d[ML_BUS] ?
		      min_t(u64, div64_u64(d[ML_INST], d[ML_BUS]), U32_MAX) :
		      U32_MAX;
		vote = (!ceil || ipb < ceil) ?
		       memlat_lookup_floor(&ml->clusters[c->cluster], khz) : 0;

		WRITE_ONCE(c->khz, khz);
		WRITE_ONCE(c->ipb, ipb);
		WRITE_ONCE(c->vote, vote);
		want = max(want, vote);
	}
	cpus_read_unlock();

	WRITE_ONCE(ml->want_khz, want);
	applied = READ_ONCE(ml->applied_khz);
	now_ns = ktime_get_ns();

	if (want >= applied) {
		ml->down_since_ns = 0;
		target = want;
	} else {
		u64 hold_ns = (u64)clamp(READ_ONCE(memlat_hold_ms), 0U, 500U) *
			      NSEC_PER_MSEC;

		if (!hold_ns) {
			ml->down_since_ns = 0;
			target = want;
		} else if (!ml->down_since_ns) {
			ml->down_since_ns = now_ns;
			target = applied;
		} else if (now_ns - ml->down_since_ns >= hold_ns) {
			ml->down_since_ns = 0;
			target = want;
		} else {
			target = applied;
		}
	}

	memlat_apply_qos(ml, target);

	if (READ_ONCE(ml->stop) || READ_ONCE(ml->suspended))
		return;

	if (busy || want || READ_ONCE(ml->applied_khz))
		queue_delayed_work(ml->wq, &ml->work,
				   msecs_to_jiffies(period_ms));
	else
		queue_delayed_work(ml->wq, &ml->idle_work,
				   msecs_to_jiffies(period_ms));
}

static void memlat_work_fn(struct work_struct *work)
{
	memlat_sample(container_of(to_delayed_work(work),
				   struct exynos7420_memlat, work));
}

static void memlat_idle_work_fn(struct work_struct *work)
{
	memlat_sample(container_of(to_delayed_work(work),
				   struct exynos7420_memlat, idle_work));
}

static void memlat_cancel_works(struct exynos7420_memlat *ml)
{
	do {
		cancel_delayed_work_sync(&ml->work);
		cancel_delayed_work_sync(&ml->idle_work);
	} while (delayed_work_pending(&ml->work) ||
		 delayed_work_pending(&ml->idle_work));
}

static int memlat_cpu_online(unsigned int cpu)
{
	struct exynos7420_memlat *ml = READ_ONCE(memlat_inst);

	if (!ml || READ_ONCE(ml->stop))
		return 0;

	if (ml->cpus[cpu].cluster >= 0) {
		atomic_set(&ml->cpus[cpu].need_recreate, 1);
		if (!READ_ONCE(ml->suspended))
			mod_delayed_work(ml->wq, &ml->work, 0);
	}
	return 0;
}

static int memlat_cpu_offline(unsigned int cpu)
{
	struct exynos7420_memlat *ml = READ_ONCE(memlat_inst);

	if (!ml)
		return 0;

	if (ml->cpus[cpu].cluster >= 0) {
		atomic_set(&ml->cpus[cpu].need_recreate, 1);
		WRITE_ONCE(ml->cpus[cpu].vote, 0);
	}
	return 0;
}

static int memlat_pm_notify(struct notifier_block *nb, unsigned long event,
			    void *data)
{
	struct exynos7420_memlat *ml =
		container_of(nb, struct exynos7420_memlat, pm_nb);
	int cpu;

	switch (event) {
	case PM_SUSPEND_PREPARE:
		WRITE_ONCE(ml->suspended, true);
		memlat_cancel_works(ml);
		ml->down_since_ns = 0;
		WRITE_ONCE(ml->want_khz, 0);
		memlat_apply_qos(ml, 0);
		return NOTIFY_OK;
	case PM_POST_SUSPEND:
	case PM_POST_RESTORE:
		for_each_possible_cpu(cpu) {
			if (ml->cpus[cpu].cluster >= 0)
				atomic_set(&ml->cpus[cpu].need_recreate, 1);
		}
		WRITE_ONCE(ml->suspended, false);
		if (!READ_ONCE(ml->stop))
			queue_delayed_work(ml->wq, &ml->work,
					   msecs_to_jiffies(clamp(READ_ONCE(memlat_sample_ms),
								  5U, 200U)));
		return NOTIFY_OK;
	}
	return NOTIFY_DONE;
}

static ssize_t memlat_format_status(struct exynos7420_memlat *ml, char *buf,
				    size_t size)
{
	ssize_t len = 0;
	int cpu;

	len += scnprintf(buf + len, size - len,
			 "running=%d enabled=%d ipb_ceiling=%u sample_ms=%u hold_ms=%u want_khz=%u applied_khz=%u\n",
			 READ_ONCE(ml->running), READ_ONCE(memlat_enabled),
			 READ_ONCE(memlat_ipb_ceiling),
			 clamp(READ_ONCE(memlat_sample_ms), 5U, 200U),
			 clamp(READ_ONCE(memlat_hold_ms), 0U, 500U),
			 READ_ONCE(ml->want_khz), READ_ONCE(ml->applied_khz));

	for_each_possible_cpu(cpu) {
		struct memlat_cpu *c = &ml->cpus[cpu];

		if (c->cluster < 0)
			continue;
		len += scnprintf(buf + len, size - len,
				 "cpu%d cluster=%d online=%d ev=%d khz=%u ipb=%u vote=%u\n",
				 cpu, c->cluster, cpu_online(cpu),
				 READ_ONCE(c->ev[0]) != NULL,
				 READ_ONCE(c->khz), READ_ONCE(c->ipb),
				 READ_ONCE(c->vote));
	}

	return len;
}

static ssize_t status_show(struct device *dev, struct device_attribute *attr,
			   char *buf)
{
	return memlat_format_status(dev_get_drvdata(dev), buf, PAGE_SIZE);
}
static DEVICE_ATTR_RO(status);

static struct attribute *exynos7420_memlat_attrs[] = {
	&dev_attr_status.attr,
	NULL,
};
ATTRIBUTE_GROUPS(exynos7420_memlat);

static int memlat_debugfs_show(struct seq_file *s, void *unused)
{
	struct exynos7420_memlat *ml = s->private;
	int cpu;

	seq_printf(s, "running=%d enabled=%d ipb_ceiling=%u sample_ms=%u hold_ms=%u want_khz=%u applied_khz=%u\n",
		   READ_ONCE(ml->running), READ_ONCE(memlat_enabled),
		   READ_ONCE(memlat_ipb_ceiling),
		   clamp(READ_ONCE(memlat_sample_ms), 5U, 200U),
		   clamp(READ_ONCE(memlat_hold_ms), 0U, 500U),
		   READ_ONCE(ml->want_khz), READ_ONCE(ml->applied_khz));

	for_each_possible_cpu(cpu) {
		struct memlat_cpu *c = &ml->cpus[cpu];

		if (c->cluster < 0)
			continue;
		seq_printf(s, "cpu%d cluster=%d online=%d ev=%d khz=%u ipb=%u vote=%u\n",
			   cpu, c->cluster, cpu_online(cpu),
			   READ_ONCE(c->ev[0]) != NULL,
			   READ_ONCE(c->khz), READ_ONCE(c->ipb),
			   READ_ONCE(c->vote));
	}
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(memlat_debugfs);

static int exynos7420_memlat_parse_dt(struct exynos7420_memlat *ml)
{
	struct device *dev = ml->dev;
	struct device_node *child;
	int cpu;

	ml->cpus = devm_kcalloc(dev, nr_cpu_ids, sizeof(*ml->cpus), GFP_KERNEL);
	if (!ml->cpus)
		return -ENOMEM;

	for_each_possible_cpu(cpu) {
		ml->cpus[cpu].cluster = -1;
		ml->cpus[cpu].ipb = U32_MAX;
	}

	for_each_available_child_of_node(dev->of_node, child) {
		struct memlat_cluster *cl;
		struct of_phandle_iterator it;
		int n, i, ret, mapped = 0;

		if (!of_node_name_prefix(child, "memlat"))
			continue;

		if (ml->nr_clusters >= MEMLAT_MAX_CLUSTERS) {
			of_node_put(child);
			return dev_err_probe(dev, -EINVAL, "too many memlat clusters\n");
		}

		cl = &ml->clusters[ml->nr_clusters];
		n = of_property_count_u32_elems(child, "samsung,mif-floors");
		if (n <= 0 || (n % 2) || (n / 2) > MEMLAT_MAX_FLOORS) {
			of_node_put(child);
			return dev_err_probe(dev, -EINVAL,
					     "invalid samsung,mif-floors in %pOF\n",
					     child);
		}

		ret = of_property_read_u32_array(child, "samsung,mif-floors",
						 &cl->floor[0][0], n);
		if (ret) {
			of_node_put(child);
			return dev_err_probe(dev, ret,
					     "failed to read samsung,mif-floors in %pOF\n",
					     child);
		}
		cl->nr_floor = n / 2;

		for (i = 1; i < cl->nr_floor; i++) {
			if (cl->floor[i][0] <= cl->floor[i - 1][0]) {
				of_node_put(child);
				return dev_err_probe(dev, -EINVAL,
						     "non-ascending thresholds in %pOF\n",
						     child);
			}
		}

		of_for_each_phandle(&it, ret, child, "cpus", NULL, 0) {
			cpu = of_cpu_node_to_id(it.node);
			if (cpu >= 0 && cpu < nr_cpu_ids) {
				ml->cpus[cpu].cluster = ml->nr_clusters;
				mapped++;
			}
		}
		if (!mapped) {
			of_node_put(child);
			return dev_err_probe(dev, -EINVAL,
					     "no valid CPUs in %pOF\n", child);
		}
		ml->nr_clusters++;
	}

	if (!ml->nr_clusters)
		return dev_err_probe(dev, -EINVAL, "no memlat cluster child nodes\n");

	return 0;
}

static int exynos7420_memlat_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct device_node *bus_np;
	struct exynos7420_memlat *ml;
	int ret;

	if (memlat_inst)
		return -EBUSY;

	ml = devm_kzalloc(dev, sizeof(*ml), GFP_KERNEL);
	if (!ml)
		return -ENOMEM;
	ml->dev = dev;

	bus_np = of_parse_phandle(dev->of_node, "samsung,bus", 0);
	if (bus_np) {
		struct platform_device *bus_pdev = of_find_device_by_node(bus_np);
		struct device *probed_bus;

		of_node_put(bus_np);
		if (!bus_pdev)
			return -EPROBE_DEFER;
		probed_bus = exynos_bus_get_dev("bus-mif");
		if (probed_bus != &bus_pdev->dev) {
			put_device(&bus_pdev->dev);
			return -EPROBE_DEFER;
		}
		if (!device_link_add(dev, &bus_pdev->dev,
				     DL_FLAG_AUTOREMOVE_CONSUMER)) {
			put_device(&bus_pdev->dev);
			return -EINVAL;
		}
		ml->bus_dev = &bus_pdev->dev;
		put_device(&bus_pdev->dev);
	}
	if (!ml->bus_dev)
		ml->bus_dev = exynos_bus_get_dev("bus-mif");
	if (!ml->bus_dev)
		return -EPROBE_DEFER;

	ret = exynos7420_memlat_parse_dt(ml);
	if (ret)
		return ret;

	ml->wq = alloc_workqueue("exynos7420-memlat",
				 WQ_HIGHPRI | WQ_UNBOUND | WQ_FREEZABLE, 1);
	if (!ml->wq)
		return -ENOMEM;

	INIT_DELAYED_WORK(&ml->work, memlat_work_fn);
	INIT_DEFERRABLE_WORK(&ml->idle_work, memlat_idle_work_fn);

	ret = exynos_bus_qos_add_request(ml->bus_dev, &ml->qos_req, 0);
	if (ret < 0) {
		destroy_workqueue(ml->wq);
		return dev_err_probe(dev, ret, "failed to add bus-mif PM QoS request\n");
	}

	platform_set_drvdata(pdev, ml);
	WRITE_ONCE(memlat_inst, ml);

	ret = cpuhp_setup_state_nocalls(CPUHP_AP_ONLINE_DYN,
					"devfreq/exynos7420-memlat:online",
					memlat_cpu_online, memlat_cpu_offline);
	if (ret < 0) {
		WRITE_ONCE(memlat_inst, NULL);
		exynos_bus_qos_remove_request(&ml->qos_req);
		destroy_workqueue(ml->wq);
		return dev_err_probe(dev, ret, "failed to register cpuhp state\n");
	}
	ml->hp_state = ret;

	ml->pm_nb.notifier_call = memlat_pm_notify;
	ret = register_pm_notifier(&ml->pm_nb);
	if (ret) {
		ml->pm_nb.notifier_call = NULL;
		dev_warn(dev, "failed to register PM notifier (%d)\n", ret);
	}

	ml->debugfs_dir = debugfs_create_dir("exynos7420-memlat", NULL);
	debugfs_create_file("status", 0444, ml->debugfs_dir, ml,
			    &memlat_debugfs_fops);

	queue_delayed_work(ml->wq, &ml->work, 0);

	dev_info(dev, "registered bus-mif PM QoS memlat voter (%d clusters)\n",
		 ml->nr_clusters);
	return 0;
}

static void exynos7420_memlat_stop(struct exynos7420_memlat *ml)
{
	if (!ml || !ml->wq)
		return;

	WRITE_ONCE(ml->stop, true);
	if (ml->pm_nb.notifier_call) {
		unregister_pm_notifier(&ml->pm_nb);
		ml->pm_nb.notifier_call = NULL;
	}
	if (ml->hp_state) {
		cpuhp_remove_state_nocalls(ml->hp_state);
		ml->hp_state = 0;
	}
	memlat_cancel_works(ml);
	destroy_workqueue(ml->wq);
	ml->wq = NULL;

	memlat_release_all_events(ml);
	WRITE_ONCE(ml->running, false);
	exynos_bus_qos_remove_request(&ml->qos_req);
	WRITE_ONCE(ml->applied_khz, 0);
	WRITE_ONCE(memlat_inst, NULL);
}

static int exynos7420_memlat_remove(struct platform_device *pdev)
{
	struct exynos7420_memlat *ml = platform_get_drvdata(pdev);

	debugfs_remove_recursive(ml->debugfs_dir);
	ml->debugfs_dir = NULL;
	exynos7420_memlat_stop(ml);
	return 0;
}

static void exynos7420_memlat_shutdown(struct platform_device *pdev)
{
	exynos7420_memlat_stop(platform_get_drvdata(pdev));
}

static const struct of_device_id exynos7420_memlat_of_match[] = {
	{ .compatible = "samsung,exynos7420-memlat" },
	{ /* sentinel */ },
};
MODULE_DEVICE_TABLE(of, exynos7420_memlat_of_match);

static struct platform_driver exynos7420_memlat_driver = {
	.probe = exynos7420_memlat_probe,
	.remove = exynos7420_memlat_remove,
	.shutdown = exynos7420_memlat_shutdown,
	.driver = {
		.name = "exynos7420-memlat",
		.of_match_table = exynos7420_memlat_of_match,
		.dev_groups = exynos7420_memlat_groups,
	},
};
module_platform_driver(exynos7420_memlat_driver);

MODULE_DESCRIPTION("Exynos 7420 ARMv8 PMU Memory Latency (memlat) bus-mif PM QoS voter");
MODULE_LICENSE("GPL");
