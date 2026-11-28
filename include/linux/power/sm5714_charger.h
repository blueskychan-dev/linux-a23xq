/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __LINUX_POWER_SM5714_CHARGER_H
#define __LINUX_POWER_SM5714_CHARGER_H

#include <linux/types.h>

struct device;

int sm5714_charger_set_torch_boost(struct device *dev, bool on);

#endif /* __LINUX_POWER_SM5714_CHARGER_H */
