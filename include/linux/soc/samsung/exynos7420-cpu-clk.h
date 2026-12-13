/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __LINUX_SOC_SAMSUNG_EXYNOS7420_CPU_CLK_H
#define __LINUX_SOC_SAMSUNG_EXYNOS7420_CPU_CLK_H

#ifdef CONFIG_M86_CPU_CLOCKS
void exynos7420_cpu_clk_invalidate(void);
#else
static inline void exynos7420_cpu_clk_invalidate(void) { }
#endif

#endif /* __LINUX_SOC_SAMSUNG_EXYNOS7420_CPU_CLK_H */
