/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _LINUX_PHY_SAMSUNG_UFS_H_
#define _LINUX_PHY_SAMSUNG_UFS_H_

#include <linux/phy/phy.h>

#if IS_ENABLED(CONFIG_PHY_SAMSUNG_UFS)
int samsung_ufs_phy_clks_ctrl(struct phy *phy, bool enable);
#else
static inline int samsung_ufs_phy_clks_ctrl(struct phy *phy, bool enable)
{
	return 0;
}
#endif

#endif /* _LINUX_PHY_SAMSUNG_UFS_H_ */
