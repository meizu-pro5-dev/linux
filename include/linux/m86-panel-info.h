/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _LINUX_M86_PANEL_INFO_H
#define _LINUX_M86_PANEL_INFO_H

#include <linux/errno.h>
#include <linux/kconfig.h>

#if IS_REACHABLE(CONFIG_DRM_PANEL_M86_S6E3FA3)
int m86_panel_is_white_glass(void);
#else
static inline int m86_panel_is_white_glass(void)
{
	return -ENODEV;
}
#endif

#endif /* _LINUX_M86_PANEL_INFO_H */
