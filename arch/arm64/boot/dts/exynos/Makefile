# SPDX-License-Identifier: GPL-2.0
dtb-$(CONFIG_ARCH_EXYNOS) += \
	exynos5433-tm2.dtb		\
	exynos5433-tm2e.dtb		\
	exynos7420-m86.dtb		\
	exynos7-espresso.dtb		\
	exynos7885-jackpotlte.dtb	\
	exynos850-e850-96.dtb		\
	exynosautov9-sadk.dtb

# Keep 2 KiB FDT padding so m86-initrd.c can expand /chosen/bootargs at early boot.
DTC_FLAGS_exynos7420-m86 += -p 2048
