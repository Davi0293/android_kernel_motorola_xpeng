// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) 2019, 2021 The Linux Foundation. All rights reserved.
 * Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
 */

#include <linux/err.h>
#include <linux/init.h>
#include <linux/kernel.h>
#include <linux/io.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/module.h>
#include <linux/reboot.h>
#include <linux/pm.h>
#include <linux/of_address.h>
#include <linux/nvmem-consumer.h>
#include <linux/input/qpnp-power-on.h>
#include <linux/panic_notifier.h>

/*
 * Moto extra_restart_reason (xpeng, from the 5.10 port: Moto commits
 * 3c32202e3b53 "record SW_BOOT flag in dvdd register" and 3b192b691e4b
 * "record SW_REBOOT flag during restart"). A second PMIC SDAM byte (DT:
 * nvmem-cell-names "extra_restart_reason", pmk8350 SDAM2 restart@a0 on
 * lahaina) that the Moto bootloader reads next to the standard restart
 * reason: SW boot (set at probe), SW reboot, reboot-to-bootloader, panic.
 * The cell is optional here: without it the driver behaves as the stock
 * QTI one.
 */
#define RESET_EXTRA_SW_BOOT_REASON	BIT(7)
#define RESET_EXTRA_PANIC_REASON	BIT(3)
#define RESET_EXTRA_REBOOT_BL_REASON	BIT(2)
#define RESET_EXTRA_SW_REBOOT_REASON	BIT(0)

/* qcom_reboot_reason.moto_panic_flag=0 skips the SDAM write in panic context */
static bool moto_panic_flag = true;
module_param(moto_panic_flag, bool, 0644);
MODULE_PARM_DESC(moto_panic_flag,
	"write the Moto panic bit to extra_restart_reason on panic (default 1)");

struct qcom_reboot_reason {
	struct device *dev;
	struct notifier_block reboot_nb;
	struct nvmem_cell *nvmem_cell;
	/* Moto extra_restart_reason (optional) */
	struct nvmem_cell *nvmem_oem_cell;
	struct notifier_block restart_nb;
	struct notifier_block panic_nb;
	int reboot_notify_status;
};

struct poweroff_reason {
	const char *cmd;
	unsigned char pon_reason;
};

static struct poweroff_reason reasons[] = {
	{ "recovery",			0x01 },
	{ "bootloader",			0x02 },
	{ "rtc",			0x03 },
	{ "dm-verity device corrupted",	0x04 },
	{ "dm-verity enforcing",	0x05 },
	{ "keys clear",			0x06 },
	{}
};

static struct poweroff_reason extra_reasons[] = {
	{ "bootloader",			RESET_EXTRA_REBOOT_BL_REASON },
	{}
};

static void moto_write_extra(struct qcom_reboot_reason *reboot,
			     unsigned char val)
{
	if (reboot->nvmem_oem_cell)
		nvmem_cell_write(reboot->nvmem_oem_cell, &val, sizeof(val));
}

static int moto_reboot_reason_panic(struct notifier_block *this,
				    unsigned long event, void *ptr)
{
	struct qcom_reboot_reason *reboot = container_of(this,
		struct qcom_reboot_reason, panic_nb);

	if (moto_panic_flag)
		moto_write_extra(reboot, RESET_EXTRA_PANIC_REASON);

	return NOTIFY_OK;
}

static int qcom_reboot_reason_restart(struct notifier_block *this,
				      unsigned long event, void *ptr)
{
	struct qcom_reboot_reason *reboot = container_of(this,
		struct qcom_reboot_reason, restart_nb);

	/* emergency_restart() and friends skip the reboot notifiers */
	if (reboot->reboot_notify_status)
		return NOTIFY_DONE;

	moto_write_extra(reboot, RESET_EXTRA_SW_REBOOT_REASON);
	pr_warn("record sw reboot flag during restart\n");

	return NOTIFY_DONE;
}

static int qcom_reboot_reason_reboot(struct notifier_block *this,
				     unsigned long event, void *ptr)
{
	char *cmd = ptr;
	struct qcom_reboot_reason *reboot = container_of(this,
		struct qcom_reboot_reason, reboot_nb);
	struct poweroff_reason *reason;

	moto_write_extra(reboot, RESET_EXTRA_SW_REBOOT_REASON);
	reboot->reboot_notify_status = 1;

	if (!cmd)
		return NOTIFY_OK;
	for (reason = reasons; reason->cmd; reason++) {
		if (!strcmp(cmd, reason->cmd)) {
			if (reboot->nvmem_cell)
				nvmem_cell_write(reboot->nvmem_cell,
						 &reason->pon_reason,
						 sizeof(reason->pon_reason));
			else
				qpnp_pon_set_restart_reason(
						(enum pon_restart_reason)reason->pon_reason);
			break;
		}
	}

	for (reason = extra_reasons; reason->cmd; reason++) {
		if (!strcmp(cmd, reason->cmd)) {
			moto_write_extra(reboot, reason->pon_reason);
			break;
		}
	}

	return NOTIFY_OK;
}

static int qcom_reboot_reason_probe(struct platform_device *pdev)
{
	struct qcom_reboot_reason *reboot;

	reboot = devm_kzalloc(&pdev->dev, sizeof(*reboot), GFP_KERNEL);
	if (!reboot)
		return -ENOMEM;

	reboot->dev = &pdev->dev;

	if (of_property_read_bool(pdev->dev.of_node, "qcom,no-nvmem-cell-support"))
		reboot->nvmem_cell = NULL;
	else {
		reboot->nvmem_cell = nvmem_cell_get(reboot->dev, "restart_reason");
		if (IS_ERR(reboot->nvmem_cell))
			return PTR_ERR(reboot->nvmem_cell);
	}

	reboot->nvmem_oem_cell = devm_nvmem_cell_get(reboot->dev,
						     "extra_restart_reason");
	if (IS_ERR(reboot->nvmem_oem_cell)) {
		if (PTR_ERR(reboot->nvmem_oem_cell) == -EPROBE_DEFER) {
			if (reboot->nvmem_cell)
				nvmem_cell_put(reboot->nvmem_cell);
			return -EPROBE_DEFER;
		}
		reboot->nvmem_oem_cell = NULL;
	}

	reboot->reboot_nb.notifier_call = qcom_reboot_reason_reboot;
	reboot->reboot_nb.priority = 255;
	register_reboot_notifier(&reboot->reboot_nb);

	if (reboot->nvmem_oem_cell) {
		int ret;

		reboot->panic_nb.notifier_call = moto_reboot_reason_panic;
		reboot->panic_nb.priority = INT_MAX;
		atomic_notifier_chain_register(&panic_notifier_list,
					       &reboot->panic_nb);

		/* before the PSCI handler (priority 129) */
		reboot->restart_nb.notifier_call = qcom_reboot_reason_restart;
		reboot->restart_nb.priority = 255;
		register_restart_handler(&reboot->restart_nb);

		ret = nvmem_cell_write(reboot->nvmem_oem_cell,
				       &(unsigned char){RESET_EXTRA_SW_BOOT_REASON},
				       1);
		dev_info(reboot->dev, "extra_restart_reason: sw boot flag set, ret %d\n",
			 ret);
	}

	platform_set_drvdata(pdev, reboot);

	return 0;
}

static int qcom_reboot_reason_remove(struct platform_device *pdev)
{
	struct qcom_reboot_reason *reboot = platform_get_drvdata(pdev);

	if (reboot->nvmem_oem_cell) {
		unregister_restart_handler(&reboot->restart_nb);
		atomic_notifier_chain_unregister(&panic_notifier_list,
						 &reboot->panic_nb);
	}
	unregister_reboot_notifier(&reboot->reboot_nb);
	if (reboot->nvmem_cell)
		nvmem_cell_put(reboot->nvmem_cell);

	return 0;
}

static const struct of_device_id of_qcom_reboot_reason_match[] = {
	{ .compatible = "qcom,reboot-reason", },
	{},
};
MODULE_DEVICE_TABLE(of, of_qcom_reboot_reason_match);

static struct platform_driver qcom_reboot_reason_driver = {
	.probe = qcom_reboot_reason_probe,
	.remove = qcom_reboot_reason_remove,
	.driver = {
		.name = "qcom-reboot-reason",
		.of_match_table = of_match_ptr(of_qcom_reboot_reason_match),
	},
};

module_platform_driver(qcom_reboot_reason_driver);

MODULE_DESCRIPTION("MSM Reboot Reason Driver");
MODULE_LICENSE("GPL");
