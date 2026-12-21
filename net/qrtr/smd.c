// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) 2015, Sony Mobile Communications Inc.
 * Copyright (c) 2013, The Linux Foundation. All rights reserved.
 */

#include <linux/module.h>
#include <linux/skbuff.h>
#include <linux/rpmsg.h>
#include <linux/slab.h>
#include <linux/spinlock.h>

#include "qrtr.h"

struct qrtr_smd_dev {
	struct qrtr_endpoint ep;
	struct rpmsg_endpoint *channel;
	struct device *dev;
};

/*
 * The rpmsg core creates the channel's endpoint, with our callback, before it
 * calls probe, so the remote can deliver packets before probe has registered
 * the qrtr endpoint. GLINK ignores the callback's return value and frees the
 * buffer, so returning -EAGAIN loses the packet. The first packet a remote
 * sends is its HELLO; losing it leaves the link silent for good (ns only says
 * hello in reply, and the node id is learnt from the first packet). Seen on
 * the OnePlus 7T's ADSP: no audio PD services, no sound card.
 *
 * Keep packets that arrive before probe completes and post them, in order,
 * once the endpoint is registered. qrtr_smd_lock also serialises delivery
 * against that drain so a later packet cannot overtake a pending one.
 */
#define QRTR_SMD_MAX_PENDING	16

struct qrtr_smd_pending {
	struct list_head node;
	struct rpmsg_device *rpdev;
	int len;
	u8 data[];
};

/* drvdata after remove or a failed probe: drop, don't stash, until the endpoint is destroyed */
#define QRTR_SMD_GONE		ERR_PTR(-ENODEV)

static DEFINE_SPINLOCK(qrtr_smd_lock);
static LIST_HEAD(qrtr_smd_pending_list);
static unsigned int qrtr_smd_npending;

static int qcom_smd_qrtr_post(struct qrtr_smd_dev *qdev, void *data, int len)
{
	int rc;

	rc = qrtr_endpoint_post(&qdev->ep, data, len);
	if (rc == -EINVAL) {
		dev_err(qdev->dev, "invalid ipcrouter packet\n");
		/* return 0 to let smd drop the packet */
		rc = 0;
	}

	return rc;
}

/* Caller holds qrtr_smd_lock. Posts (qdev) or frees (!qdev) rpdev's packets. */
static void qcom_smd_qrtr_flush_pending(struct rpmsg_device *rpdev,
					struct qrtr_smd_dev *qdev)
{
	struct qrtr_smd_pending *p, *tmp;

	list_for_each_entry_safe(p, tmp, &qrtr_smd_pending_list, node) {
		if (p->rpdev != rpdev)
			continue;
		list_del(&p->node);
		qrtr_smd_npending--;
		if (qdev) {
			dev_dbg(qdev->dev, "posting %d byte packet received during probe\n",
				p->len);
			qcom_smd_qrtr_post(qdev, p->data, p->len);
		}
		kfree(p);
	}
}

static void qcom_smd_qrtr_close(struct rpmsg_device *rpdev)
{
	unsigned long flags;

	spin_lock_irqsave(&qrtr_smd_lock, flags);
	dev_set_drvdata(&rpdev->dev, QRTR_SMD_GONE);
	qcom_smd_qrtr_flush_pending(rpdev, NULL);
	spin_unlock_irqrestore(&qrtr_smd_lock, flags);
}

/* from smd to qrtr */
static int qcom_smd_qrtr_callback(struct rpmsg_device *rpdev,
				  void *data, int len, void *priv, u32 addr)
{
	struct qrtr_smd_dev *qdev;
	struct qrtr_smd_pending *p;
	unsigned long flags;
	int rc = 0;

	spin_lock_irqsave(&qrtr_smd_lock, flags);
	qdev = dev_get_drvdata(&rpdev->dev);
	if (IS_ERR(qdev)) {
		rc = 0;		/* going away */
	} else if (qdev) {
		rc = qcom_smd_qrtr_post(qdev, data, len);
	} else if (qrtr_smd_npending < QRTR_SMD_MAX_PENDING &&
		   (p = kmalloc(struct_size(p, data, len), GFP_ATOMIC))) {
		p->rpdev = rpdev;
		p->len = len;
		memcpy(p->data, data, len);
		list_add_tail(&p->node, &qrtr_smd_pending_list);
		qrtr_smd_npending++;
	} else {
		dev_warn_ratelimited(&rpdev->dev,
				     "dropping %d byte packet received during probe\n", len);
		rc = -EAGAIN;
	}
	spin_unlock_irqrestore(&qrtr_smd_lock, flags);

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
	struct qrtr_smd_dev *qdev;
	unsigned long flags;
	int rc;

	qdev = devm_kzalloc(&rpdev->dev, sizeof(*qdev), GFP_KERNEL);
	if (!qdev) {
		qcom_smd_qrtr_close(rpdev);
		return -ENOMEM;
	}

	qdev->channel = rpdev->ept;
	qdev->dev = &rpdev->dev;
	qdev->ep.xmit = qcom_smd_qrtr_send;

	rc = qrtr_endpoint_register(&qdev->ep, QRTR_EP_NID_AUTO);
	if (rc) {
		qcom_smd_qrtr_close(rpdev);
		return rc;
	}

	spin_lock_irqsave(&qrtr_smd_lock, flags);
	dev_set_drvdata(&rpdev->dev, qdev);
	qcom_smd_qrtr_flush_pending(rpdev, qdev);
	spin_unlock_irqrestore(&qrtr_smd_lock, flags);

	dev_dbg(&rpdev->dev, "Qualcomm SMD QRTR driver probed\n");

	return 0;
}

static void qcom_smd_qrtr_remove(struct rpmsg_device *rpdev)
{
	struct qrtr_smd_dev *qdev = dev_get_drvdata(&rpdev->dev);

	qcom_smd_qrtr_close(rpdev);
	qrtr_endpoint_unregister(&qdev->ep);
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
