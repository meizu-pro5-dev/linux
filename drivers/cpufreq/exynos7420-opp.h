/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Measured v15/group8 full candidate ranges; validated DT ceilings gate higher OPPs.
 *
 * bus_qos holds only the Exynos 7420 hardware safe MIF envelope (cf. SM_G92X
 * ce0350f06 and vendor exynos7420-{atlas,apollo}-cpufreq bus tables):
 * - Atlas 800 MHz and Apollo 400..600 MHz vote 0 so idle/low-clock lets
 *   bus-mif drop to the PRO 5 stock safe baseline floor (276 MHz, LV9).
 * - Atlas >= 900 MHz and Apollo >= 700 MHz enforce the 543 MHz safe floor
 *   synchronously before CPU clocks rise, preventing LV9 under-clocking hangs
 *   under fast clusters while avoiding redundant MIF/PMIC switches in sugov.
 * - Dynamic higher MIF steps (348..1552 MHz) are driven by exynos7420-memlat
 *   only when busy CPU cores are memory-bound.
 */
static const struct m86_opp atlas_opp[] = {
	{ 800000U, 700000U, 0U },
	{ 900000U, 718750U, 543000U },
	{ 1000000U, 737500U, 543000U },
	{ 1100000U, 762500U, 543000U },
	{ 1200000U, 787500U, 543000U },
	{ 1300000U, 806250U, 543000U },
	{ 1400000U, 831250U, 543000U },
	{ 1500000U, 856250U, 543000U },
	{ 1600000U, 887500U, 543000U },
	{ 1704000U, 918750U, 543000U },
	{ 1800000U, 950000U, 543000U },
	{ 1896000U, 987500U, 543000U },
	{ 2000000U, 1025000U, 543000U },
	{ 2100000U, 1062500U, 543000U },
};
static const struct m86_opp apollo_opp[] = {
	{ 400000U, 668750U, 0U },
	{ 500000U, 693750U, 0U },
	{ 600000U, 718750U, 0U },
	{ 700000U, 743750U, 543000U },
	{ 800000U, 775000U, 543000U },
	{ 900000U, 812500U, 543000U },
	{ 1000000U, 850000U, 543000U },
	{ 1104000U, 887500U, 543000U },
	{ 1200000U, 925000U, 543000U },
	{ 1296000U, 962500U, 543000U },
	{ 1400000U, 1012500U, 543000U },
	{ 1500000U, 1062500U, 543000U },
};
