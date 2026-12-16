/* SPDX-License-Identifier: GPL-2.0 */
#ifndef __PHY_QCOM_QMP_USBC_H_
#define __PHY_QCOM_QMP_USBC_H_

#include <linux/errno.h>
#include <linux/kconfig.h>

struct notifier_block;
struct phy;

/* The USB3 side of a USB3/DP PHY is about to stop, or is running again */
#define QCOM_QMP_USBC_USB3_OFF	0
#define QCOM_QMP_USBC_USB3_ON	1

#if IS_REACHABLE(CONFIG_PHY_QCOM_QMP_COMBO)
int qcom_qmp_usbc_register_usb3_notifier(struct phy *phy,
					 struct notifier_block *nb);
void qcom_qmp_usbc_unregister_usb3_notifier(struct phy *phy,
					    struct notifier_block *nb);
#else
static inline int
qcom_qmp_usbc_register_usb3_notifier(struct phy *phy, struct notifier_block *nb)
{
	return -ENODEV;
}

static inline void
qcom_qmp_usbc_unregister_usb3_notifier(struct phy *phy,
				       struct notifier_block *nb)
{
}
#endif

#endif /* __PHY_QCOM_QMP_USBC_H_ */
