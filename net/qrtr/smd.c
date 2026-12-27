// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) 2015, Sony Mobile Communications Inc.
 * Copyright (c) 2013, The Linux Foundation. All rights reserved.
 */

#include <linux/device.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/skbuff.h>
#include <linux/suspend.h>
#include <linux/unaligned.h>
#include <linux/rpmsg.h>

#include "qrtr.h"

struct qrtr_smd_dev {
	struct qrtr_endpoint ep;
	struct rpmsg_endpoint *channel;
	struct device *dev;
	bool wake;
};

/* Time given to user space to act on a message and take its own wakeup source */
#define QRTR_SMD_WAKE_MS	1000

#define QRTR_SMD_TYPE_DATA	1
#define QMI_FLAG_RESPONSE	2
#define QMI_FLAG_INDICATION	4
#define QMI_NAS_SIGNAL_INFO	0x51

/*
 * Calls, SMS and requests of the modem all arrive as QMI messages. Wake up for
 * them, but not for flow control, for answers nobody is awake to wait for, nor
 * for signal strength reports.
 */
static void qcom_smd_qrtr_wake(struct qrtr_smd_dev *qdev, const u8 *data, int len)
{
	unsigned int hdrlen, type, flags, msg;

	if (len < 16)
		return;

	if (data[0] == 1) {
		type = get_unaligned_le32(data + 4);
		hdrlen = 32;
	} else if (data[0] == 3) {
		type = data[1];
		hdrlen = 16 + data[3];
	} else {
		return;
	}

	if (type != QRTR_SMD_TYPE_DATA || len < hdrlen + 7)
		return;

	flags = data[hdrlen];
	msg = get_unaligned_le16(data + hdrlen + 3);
	if (flags == QMI_FLAG_RESPONSE ||
	    (flags == QMI_FLAG_INDICATION && msg == QMI_NAS_SIGNAL_INFO))
		return;

	if (pm_suspend_target_state != PM_SUSPEND_ON)
		dev_info(qdev->dev, "wakeup: QMI type %u message 0x%04x\n", flags, msg);

	pm_wakeup_dev_event(qdev->dev, QRTR_SMD_WAKE_MS, true);
}

/* from smd to qrtr */
static int qcom_smd_qrtr_callback(struct rpmsg_device *rpdev,
				  void *data, int len, void *priv, u32 addr)
{
	struct qrtr_smd_dev *qdev = dev_get_drvdata(&rpdev->dev);
	int rc;

	if (!qdev)
		return -EAGAIN;

	if (qdev->wake)
		qcom_smd_qrtr_wake(qdev, data, len);

	rc = qrtr_endpoint_post(&qdev->ep, data, len);
	if (rc == -EINVAL) {
		dev_err(qdev->dev, "invalid ipcrouter packet\n");
		/* return 0 to let smd drop the packet */
		rc = 0;
	}

	return rc;
}

/* from qrtr to smd */
static int qcom_smd_qrtr_send(struct qrtr_endpoint *ep, struct sk_buff *skb)
{
	struct qrtr_smd_dev *qdev = container_of(ep, struct qrtr_smd_dev, ep);
	int rc;

	rc = skb_linearize(skb);
	if (rc)
		goto out;

	rc = rpmsg_send(qdev->channel, skb->data, skb->len);

out:
	if (rc)
		kfree_skb(skb);
	else
		consume_skb(skb);
	return rc;
}

static int qcom_smd_qrtr_probe(struct rpmsg_device *rpdev)
{
	struct device *edge = rpdev->dev.parent;
	struct qrtr_smd_dev *qdev;
	const char *label;
	int rc;

	qdev = devm_kzalloc(&rpdev->dev, sizeof(*qdev), GFP_KERNEL);
	if (!qdev)
		return -ENOMEM;

	qdev->channel = rpdev->ept;
	qdev->dev = &rpdev->dev;
	qdev->ep.xmit = qcom_smd_qrtr_send;

	if (edge && !of_property_read_string(edge->of_node, "label", &label) &&
	    !strcmp(label, "modem"))
		qdev->wake = !device_init_wakeup(&rpdev->dev, true);

	rc = qrtr_endpoint_register(&qdev->ep, QRTR_EP_NID_AUTO);
	if (rc) {
		device_init_wakeup(&rpdev->dev, false);
		return rc;
	}

	dev_set_drvdata(&rpdev->dev, qdev);

	dev_dbg(&rpdev->dev, "Qualcomm SMD QRTR driver probed\n");

	return 0;
}

static void qcom_smd_qrtr_remove(struct rpmsg_device *rpdev)
{
	struct qrtr_smd_dev *qdev = dev_get_drvdata(&rpdev->dev);

	qrtr_endpoint_unregister(&qdev->ep);
	device_init_wakeup(&rpdev->dev, false);

	dev_set_drvdata(&rpdev->dev, NULL);
}

static const struct rpmsg_device_id qcom_smd_qrtr_smd_match[] = {
	{ "IPCRTR" },
	{}
};

static struct rpmsg_driver qcom_smd_qrtr_driver = {
	.probe = qcom_smd_qrtr_probe,
	.remove = qcom_smd_qrtr_remove,
	.callback = qcom_smd_qrtr_callback,
	.id_table = qcom_smd_qrtr_smd_match,
	.drv = {
		.name = "qcom_smd_qrtr",
	},
};

module_rpmsg_driver(qcom_smd_qrtr_driver);

MODULE_ALIAS("rpmsg:IPCRTR");
MODULE_DESCRIPTION("Qualcomm IPC-Router SMD interface driver");
MODULE_LICENSE("GPL v2");
