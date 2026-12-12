// SPDX-License-Identifier: GPL-2.0-only
/*
 * Exynos generic interconnect provider driver
 *
 * Copyright (c) 2020 Samsung Electronics Co., Ltd.
 *
 * Authors: Artur Świgoń <a.swigon@samsung.com>
 *          Sylwester Nawrocki <s.nawrocki@samsung.com>
 */
#include <linux/atomic.h>
#include <linux/device.h>
#include <linux/interconnect-provider.h>
#include <linux/limits.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_qos.h>
#include <linux/slab.h>
#include <linux/workqueue.h>

#define EXYNOS_ICC_DEFAULT_BUS_CLK_RATIO	8

static struct workqueue_struct *exynos_icc_wq;

struct exynos_icc_priv {
	struct device *dev;

	/* One interconnect node per provider */
	struct icc_provider provider;
	struct icc_node *node;

	struct dev_pm_qos_request qos_req;
	struct work_struct qos_work;
	atomic_t target_freq;
	u32 bus_clk_ratio;
};

static struct icc_node *exynos_icc_get_parent(struct device_node *np)
{
	struct of_phandle_args args;
	struct icc_node_data *icc_node_data;
	struct icc_node *icc_node;
	int num, ret;

	num = of_count_phandle_with_args(np, "interconnects",
					 "#interconnect-cells");
	if (num < 1)
		return NULL; /* parent nodes are optional */

	/* Get the interconnect target node */
	ret = of_parse_phandle_with_args(np, "interconnects",
					"#interconnect-cells", 0, &args);
	if (ret < 0)
		return ERR_PTR(ret);

	icc_node_data = of_icc_get_from_provider(&args);
	of_node_put(args.np);

	if (IS_ERR(icc_node_data))
		return ERR_CAST(icc_node_data);

	icc_node = icc_node_data->node;
	kfree(icc_node_data);

	return icc_node;
}

static s32 exynos_icc_calc_freq(struct icc_node *node,
				struct exynos_icc_priv *priv)
{
	u32 bw = max(node->avg_bw, node->peak_bw);
	u32 freq = bw / priv->bus_clk_ratio;

	return min_t(u32, freq, S32_MAX);
}

static void exynos_icc_qos_work(struct work_struct *work)
{
	struct exynos_icc_priv *priv =
		container_of(work, struct exynos_icc_priv, qos_work);
	s32 freq = atomic_read(&priv->target_freq);
	int ret;

	ret = dev_pm_qos_update_request(&priv->qos_req, freq);
	if (ret < 0)
		dev_err(priv->dev, "failed to update PM QoS of %s to %d kHz (%d)\n",
			priv->node->name, freq, ret);
}

static void exynos_icc_queue_qos(struct exynos_icc_priv *priv, s32 freq)
{
	atomic_set(&priv->target_freq, freq);
	queue_work(exynos_icc_wq, &priv->qos_work);
}

/*
 * Apply PM QoS updates asynchronously on an ordered high-priority workqueue
 * rather than synchronously under icc_bw_lock. A devfreq consumer such as
 * Panfrost calls icc_set_bw() from its ->target() while holding its own
 * devfreq->lock (and, when triggered by thermal/sysfs QoS, its frequency QoS
 * notifier rwsem). Invoking dev_pm_qos_update_request() on the bus provider
 * synchronously here creates three lockdep violations:
 *   1. AB-BA between dev_pm_qos_mtx (taken under add/remove_notifier before
 *      freq_notifiers.rwsem) and freq_notifiers.rwsem -> devfreq->lock ->
 *      icc_bw_lock -> dev_pm_qos_mtx.
 *   2. Recursive down_read() on the shared min_freq_notifiers.rwsem class.
 *   3. Recursive acquisition of the shared &devfreq->lock class (depth 0 -> 0).
 * Deferring to exynos_icc_wq breaks all three chains while keeping bus-mif
 * ordered before bus-int on ramp-up and after bus-int on ramp-down.
 */
static int exynos_generic_icc_set(struct icc_node *src, struct icc_node *dst)
{
	struct exynos_icc_priv *src_priv = src->data, *dst_priv = dst->data;
	s32 src_freq = exynos_icc_calc_freq(src, src_priv);
	s32 dst_freq = exynos_icc_calc_freq(dst, dst_priv);

	if (dst_priv == src_priv) {
		exynos_icc_queue_qos(src_priv, src_freq);
		return 0;
	}

	if (dst_freq > atomic_read(&dst_priv->target_freq)) {
		exynos_icc_queue_qos(dst_priv, dst_freq);
		exynos_icc_queue_qos(src_priv, src_freq);
	} else {
		exynos_icc_queue_qos(src_priv, src_freq);
		exynos_icc_queue_qos(dst_priv, dst_freq);
	}

	return 0;
}

static struct icc_node *exynos_generic_icc_xlate(struct of_phandle_args *spec,
						 void *data)
{
	struct exynos_icc_priv *priv = data;

	if (spec->np != priv->dev->parent->of_node)
		return ERR_PTR(-EINVAL);

	return priv->node;
}

static int exynos_generic_icc_remove(struct platform_device *pdev)
{
	struct exynos_icc_priv *priv = platform_get_drvdata(pdev);

	icc_provider_deregister(&priv->provider);
	icc_nodes_remove(&priv->provider);
	cancel_work_sync(&priv->qos_work);
	dev_pm_qos_remove_request(&priv->qos_req);

	return 0;
}

static int exynos_generic_icc_probe(struct platform_device *pdev)
{
	struct device *bus_dev = pdev->dev.parent;
	struct exynos_icc_priv *priv;
	struct icc_provider *provider;
	struct icc_node *icc_node, *icc_parent_node;
	int ret;

	priv = devm_kzalloc(&pdev->dev, sizeof(*priv), GFP_KERNEL);
	if (!priv)
		return -ENOMEM;

	priv->dev = &pdev->dev;
	INIT_WORK(&priv->qos_work, exynos_icc_qos_work);
	atomic_set(&priv->target_freq, 0);
	platform_set_drvdata(pdev, priv);

	provider = &priv->provider;

	provider->set = exynos_generic_icc_set;
	provider->aggregate = icc_std_aggregate;
	provider->xlate = exynos_generic_icc_xlate;
	provider->dev = bus_dev;
	provider->inter_set = true;
	provider->data = priv;

	icc_provider_init(provider);

	icc_node = icc_node_create(pdev->id);
	if (IS_ERR(icc_node))
		return PTR_ERR(icc_node);

	priv->node = icc_node;
	icc_node->name = devm_kasprintf(&pdev->dev, GFP_KERNEL, "%pOFn",
					bus_dev->of_node);
	if (of_property_read_u32(bus_dev->of_node, "samsung,data-clock-ratio",
				 &priv->bus_clk_ratio) || !priv->bus_clk_ratio)
		priv->bus_clk_ratio = EXYNOS_ICC_DEFAULT_BUS_CLK_RATIO;

	icc_node->data = priv;

	/*
	 * Register the PM QoS request before icc_node_add(): node addition
	 * aggregates the initial bandwidth and invokes ->set(), which must not
	 * run against an unknown dev_pm_qos_request.
	 */
	ret = dev_pm_qos_add_request(bus_dev, &priv->qos_req,
				     DEV_PM_QOS_MIN_FREQUENCY, 0);
	if (ret < 0) {
		/* Not on provider->nodes yet, so icc_nodes_remove() misses it. */
		icc_node_destroy(icc_node->id);
		return ret;
	}

	icc_node_add(icc_node, provider);

	icc_parent_node = exynos_icc_get_parent(bus_dev->of_node);
	if (IS_ERR(icc_parent_node)) {
		ret = PTR_ERR(icc_parent_node);
		goto err_pmqos_del;
	}
	if (icc_parent_node) {
		ret = icc_link_create(icc_node, icc_parent_node->id);
		if (ret < 0)
			goto err_pmqos_del;
	}

	ret = icc_provider_register(provider);
	if (ret < 0)
		goto err_pmqos_del;

	return 0;

err_pmqos_del:
	icc_nodes_remove(provider);
	cancel_work_sync(&priv->qos_work);
	dev_pm_qos_remove_request(&priv->qos_req);

	return ret;
}

static struct platform_driver exynos_generic_icc_driver = {
	.driver = {
		.name = "exynos-generic-icc",
		.sync_state = icc_sync_state,
	},
	.probe = exynos_generic_icc_probe,
	.remove = exynos_generic_icc_remove,
};

static int __init exynos_generic_icc_init(void)
{
	int ret;

	exynos_icc_wq = alloc_ordered_workqueue("exynos-icc",
						WQ_HIGHPRI | WQ_MEM_RECLAIM);
	if (!exynos_icc_wq)
		return -ENOMEM;

	ret = platform_driver_register(&exynos_generic_icc_driver);
	if (ret) {
		destroy_workqueue(exynos_icc_wq);
		exynos_icc_wq = NULL;
	}

	return ret;
}

static void __exit exynos_generic_icc_exit(void)
{
	platform_driver_unregister(&exynos_generic_icc_driver);
	destroy_workqueue(exynos_icc_wq);
	exynos_icc_wq = NULL;
}

module_init(exynos_generic_icc_init);
module_exit(exynos_generic_icc_exit);

MODULE_DESCRIPTION("Exynos generic interconnect driver");
MODULE_AUTHOR("Artur Świgoń <a.swigon@samsung.com>");
MODULE_AUTHOR("Sylwester Nawrocki <s.nawrocki@samsung.com>");
MODULE_LICENSE("GPL v2");
MODULE_ALIAS("platform:exynos-generic-icc");
