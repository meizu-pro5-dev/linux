/* SPDX-License-Identifier: GPL-2.0 */
#ifndef __SOC_SAMSUNG_EXYNOS_PM_DOMAINS_H
#define __SOC_SAMSUNG_EXYNOS_PM_DOMAINS_H

#ifdef CONFIG_EXYNOS_PM_DOMAINS
int exynos7420_pd_sleep_suspend(void);
void exynos7420_pd_sleep_resume(void);
#else
static inline int exynos7420_pd_sleep_suspend(void)
{
	return 0;
}

static inline void exynos7420_pd_sleep_resume(void)
{
}
#endif

#endif /* __SOC_SAMSUNG_EXYNOS_PM_DOMAINS_H */
