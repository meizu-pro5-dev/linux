/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _LINUX_M86_PANEL_INFO_H
#define _LINUX_M86_PANEL_INFO_H

#include <linux/errno.h>
#include <linux/kconfig.h>
#include <linux/notifier.h>

#define M86_PANEL_EVENT_EARLY_PREPARE	1
#define M86_PANEL_EVENT_PREPARE_ABORT	2

#if IS_REACHABLE(CONFIG_DRM_PANEL_M86_S6E3FA3)
int m86_panel_is_white_glass(void);
int m86_panel_register_notifier(struct notifier_block *nb);
int m86_panel_unregister_notifier(struct notifier_block *nb);
#else
static inline int m86_panel_is_white_glass(void)
{
	return -ENODEV;
}

static inline int m86_panel_register_notifier(struct notifier_block *nb)
{
	return -ENODEV;
}

static inline int m86_panel_unregister_notifier(struct notifier_block *nb)
{
	return -ENODEV;
}
#endif

#endif /* _LINUX_M86_PANEL_INFO_H */
