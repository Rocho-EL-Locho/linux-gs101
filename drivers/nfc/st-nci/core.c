// SPDX-License-Identifier: GPL-2.0-only
/*
 * NCI based Driver for STMicroelectronics NFC Chip
 *
 * Copyright (C) 2014-2015  STMicroelectronics SAS. All rights reserved.
 */

#include <linux/clk.h>
#include <linux/module.h>
#include <linux/nfc.h>
#include <linux/rfkill.h>
#include <net/nfc/nci.h>
#include <net/nfc/nci_core.h>

#include "st-nci.h"

#define DRIVER_DESC "NCI NFC driver for ST_NCI"

#define ST_NCI_MODE_TIMEOUT	500	/* ms, as in Android's HAL */
#define ST_NCI_CREDITS_TIMEOUT	200	/* ms */

#define ST_NCI1_X_PROPRIETARY_ISO15693 0x83
/*
 * Proprietary RF protocol the controller reports for MIFARE Classic.
 * Not an NFC Forum protocol, so it must be mapped here or
 * nci_add_new_protocol drops the tag.
 */
#define ST_NCI1_X_PROPRIETARY_MIFARE 0x90

static int st_nci_init(struct nci_dev *ndev)
{
	struct st_nci_info *info = nci_get_drvdata(ndev);
	struct nci_mode_set_cmd cmd;

	/* ST21NFCD takes SET_NFC_MODE only once initialised, see post_setup */
	if (info->ndlc->raw_nci)
		return 0;

	cmd.cmd_type = ST_NCI_SET_NFC_MODE;
	cmd.mode = 1;

	return nci_prop_cmd(ndev, ST_NCI_CORE_PROP,
			sizeof(struct nci_mode_set_cmd), (__u8 *)&cmd);
}

/*
 * Closing leaves the chip with its NFC mode off (see ndlc_close_raw()), where
 * it hibernates. Like Android's HAL, switch the mode on after the first
 * CORE_INIT; the chip then resets itself and has to be initialised again.
 * The HAL sends the command once the chip has reported its credits, which
 * follows the answer to CORE_INIT.
 * This is the two byte command only: with other payloads the same opcode
 * starts a firmware update, which this driver never does.
 */
static int st_nci_mode_on(struct nci_dev *ndev)
{
	static const struct nci_core_init_v2_cmd init = {
		.feature1 = NCI_FEATURE_DISABLE,
		.feature2 = NCI_FEATURE_DISABLE,
	};
	static const struct nci_mode_set_cmd cmd = {
		.cmd_type = ST_NCI_SET_NFC_MODE,
		.mode = 1,
	};
	struct st_nci_info *info = nci_get_drvdata(ndev);
	int r;

	if (!wait_for_completion_timeout(&info->init_done,
					 msecs_to_jiffies(ST_NCI_CREDITS_TIMEOUT)))
		dev_dbg(info->ndlc->dev, "no credits after init\n");

	reinit_completion(&info->mode_done);
	r = nci_prop_cmd(ndev, ST_NCI_RAW_PROP, sizeof(cmd), (const u8 *)&cmd);
	if (r) {
		dev_warn(info->ndlc->dev, "NFC mode not set: %d\n", r);
		return 0;
	}

	if (!wait_for_completion_timeout(&info->mode_done,
					 msecs_to_jiffies(ST_NCI_MODE_TIMEOUT))) {
		/*
		 * The HAL only sends CORE_INIT here. The chip may refuse a
		 * second one without a reset, so ask for the reset, too.
		 */
		dev_dbg(info->ndlc->dev, "no reset after setting the mode\n");
		r = nci_core_reset(ndev);
		if (r)
			return r;
	}

	if (!(ndev->nci_ver & NCI_VER_2_MASK))
		return nci_core_init(ndev);

	return nci_core_cmd(ndev, NCI_OP_CORE_INIT_CMD, sizeof(init),
			    (const u8 *)&init);
}

/*
 * As on Android, the reset and the initialisation run without the reference
 * clock; it is on from here until the chip is closed.
 */
static int st_nci_post_setup(struct nci_dev *ndev)
{
	struct st_nci_info *info = nci_get_drvdata(ndev);
	int r;

	if (!info->ndlc->raw_nci || info->clk_on)
		return 0;

	r = st_nci_mode_on(ndev);
	if (r)
		return r;

	r = clk_prepare_enable(info->clk);
	if (r) {
		dev_err(info->ndlc->dev, "failed to enable clock: %d\n", r);
		return r;
	}
	info->clk_on = true;

	return 0;
}

static int st_nci_open(struct nci_dev *ndev)
{
	struct st_nci_info *info = nci_get_drvdata(ndev);
	int r;

	if (test_and_set_bit(ST_NCI_RUNNING, &info->flags))
		return 0;

	reinit_completion(&info->init_done);
	r = ndlc_open(info->ndlc);
	if (r)
		clear_bit(ST_NCI_RUNNING, &info->flags);

	return r;
}

static int st_nci_close(struct nci_dev *ndev)
{
	struct st_nci_info *info = nci_get_drvdata(ndev);

	if (!test_bit(ST_NCI_RUNNING, &info->flags))
		return 0;

	ndlc_close(info->ndlc);

	if (info->clk_on) {
		clk_disable_unprepare(info->clk);
		info->clk_on = false;
	}

	clear_bit(ST_NCI_RUNNING, &info->flags);

	return 0;
}

static int st_nci_send(struct nci_dev *ndev, struct sk_buff *skb)
{
	struct st_nci_info *info = nci_get_drvdata(ndev);

	skb->dev = (void *)ndev;

	if (!test_bit(ST_NCI_RUNNING, &info->flags))
		return -EBUSY;

	return ndlc_send(info->ndlc, skb);
}

static __u32 st_nci_get_rfprotocol(struct nci_dev *ndev,
					 __u8 rf_protocol)
{
	switch (rf_protocol) {
	case ST_NCI1_X_PROPRIETARY_ISO15693:
		return NFC_PROTO_ISO15693_MASK;
	case ST_NCI1_X_PROPRIETARY_MIFARE:
		return NFC_PROTO_MIFARE_MASK;
	default:
		return 0;
	}
}

static int st_nci_prop_rsp_packet(struct nci_dev *ndev,
					struct sk_buff *skb)
{
	__u8 status = skb->data[0];

	nci_req_complete(ndev, status);
	return 0;
}

/*
 * ST21NFCD emits proprietary NCI NTFs (GID 0xf, OID 0x02) on CORE_RESET
 * and during each RF poll loop. The payload is an RF trace; tags are
 * still reported with the standard RF_INTF_ACTIVATED_NTF. Consume the
 * packet so nci_ntf_packet does not log "unsupported ntf opcode 0xf02".
 */
static int st_nci_prop_rf_ntf_packet(struct nci_dev *ndev,
				     struct sk_buff *skb)
{
	return 0;
}

static int st_nci_core_reset_ntf_packet(struct nci_dev *ndev,
					struct sk_buff *skb)
{
	struct st_nci_info *info = nci_get_drvdata(ndev);

	complete(&info->mode_done);
	return 0;
}

static int st_nci_core_credits_ntf_packet(struct nci_dev *ndev,
					  struct sk_buff *skb)
{
	struct st_nci_info *info = nci_get_drvdata(ndev);

	complete(&info->init_done);
	return 0;
}

static const struct nci_driver_ops st_nci_core_ops[] = {
	{
		.opcode = NCI_OP_CORE_RESET_NTF,
		.ntf = st_nci_core_reset_ntf_packet,
	},
	{
		.opcode = NCI_OP_CORE_CONN_CREDITS_NTF,
		.ntf = st_nci_core_credits_ntf_packet,
	},
};

static const struct nci_driver_ops st_nci_prop_ops[] = {
	{
		.opcode = nci_opcode_pack(NCI_GID_PROPRIETARY,
					  ST_NCI_CORE_PROP),
		.rsp = st_nci_prop_rsp_packet,
	},
	{
		.opcode = nci_opcode_pack(NCI_GID_PROPRIETARY,
					  ST_NCI_PROP_RF_NTF),
		.rsp = st_nci_prop_rsp_packet,
		.ntf = st_nci_prop_rf_ntf_packet,
	},
};

static const struct nci_ops st_nci_ops = {
	.init = st_nci_init,
	.post_setup = st_nci_post_setup,
	.open = st_nci_open,
	.close = st_nci_close,
	.send = st_nci_send,
	.get_rfprotocol = st_nci_get_rfprotocol,
	.discover_se = st_nci_discover_se,
	.enable_se = st_nci_enable_se,
	.disable_se = st_nci_disable_se,
	.se_io = st_nci_se_io,
	.hci_load_session = st_nci_hci_load_session,
	.hci_event_received = st_nci_hci_event_received,
	.hci_cmd_received = st_nci_hci_cmd_received,
	.core_ops = st_nci_core_ops,
	.n_core_ops = ARRAY_SIZE(st_nci_core_ops),
	.prop_ops = st_nci_prop_ops,
	.n_prop_ops = ARRAY_SIZE(st_nci_prop_ops),
};

/*
 * Without the secure elements: the driver does not serve them for ST21NFCD,
 * and the NCI core would ask for them each time the chip is switched on. It
 * expects a single answer to that. With a second one, it takes every answer
 * after it for the one to the request before.
 */
static const struct nci_ops st_nci_raw_ops = {
	.init = st_nci_init,
	.post_setup = st_nci_post_setup,
	.open = st_nci_open,
	.close = st_nci_close,
	.send = st_nci_send,
	.get_rfprotocol = st_nci_get_rfprotocol,
	.core_ops = st_nci_core_ops,
	.n_core_ops = ARRAY_SIZE(st_nci_core_ops),
	.prop_ops = st_nci_prop_ops,
	.n_prop_ops = ARRAY_SIZE(st_nci_prop_ops),
};

/*
 * Setting the chip up again takes some 100 ms. Do not hold up the wakeup of
 * the system for that.
 */
static void st_nci_resume_work(struct work_struct *work)
{
	struct st_nci_info *info = container_of(work, struct st_nci_info,
						resume_work);
	struct nci_dev *ndev = info->ndlc->ndev;
	struct nfc_dev *nfc = ndev->nfc_dev;
	int r;

	guard(device)(&nfc->dev);

	if (!info->resume_up)
		return;
	info->resume_up = false;

	/* switched off in the meantime, or off and on */
	if (nfc->shutting_down || !nfc->dev_up || test_bit(NCI_UP, &ndev->flags))
		return;

	/*
	 * The radio is blocked by now. The core does not switch off a device
	 * that polls, so this is where it stays off, as after nfc_dev_down().
	 */
	if (nfc->rfkill && rfkill_blocked(nfc->rfkill)) {
		nfc->polling = false;
		nfc->dev_up = false;
		return;
	}

	r = nfc->ops->dev_up(nfc);
	if (!r && nfc->polling)
		r = nfc->ops->start_poll(nfc, ndev->poll_prots, 0);
	if (r)
		dev_err(info->ndlc->dev, "failed to resume: %d\n", r);
}

/* The field and the reference clock are off in system sleep. */
void st_nci_suspend(struct nci_dev *ndev)
{
	struct st_nci_info *info = nci_get_drvdata(ndev);
	struct nfc_dev *nfc = ndev->nfc_dev;

	cancel_work_sync(&info->resume_work);

	scoped_guard(device, &nfc->dev) {
		if (!test_bit(NCI_UP, &ndev->flags))
			return;

		info->resume_up = true;
		WRITE_ONCE(nfc->stopping, true);
		nfc->ops->dev_down(nfc);
		WRITE_ONCE(nfc->stopping, false);

		ndev->target_active_prot = 0;
	}

	/*
	 * A tag does not survive this, user space has to poll again. The chip
	 * is off and user space frozen, nothing else changes the list.
	 */
	while (nfc->n_targets)
		nfc_target_lost(nfc, nfc->targets[0].idx);
}
EXPORT_SYMBOL_GPL(st_nci_suspend);

void st_nci_resume(struct nci_dev *ndev)
{
	struct st_nci_info *info = nci_get_drvdata(ndev);

	if (info->resume_up)
		queue_work(system_freezable_wq, &info->resume_work);
}
EXPORT_SYMBOL_GPL(st_nci_resume);

int st_nci_probe(struct llt_ndlc *ndlc, int phy_headroom,
		 int phy_tailroom, struct st_nci_se_status *se_status)
{
	struct st_nci_info *info;
	int r;
	u32 protocols;

	info = devm_kzalloc(ndlc->dev,
			sizeof(struct st_nci_info), GFP_KERNEL);
	if (!info)
		return -ENOMEM;

	if (ndlc->raw_nci) {
		info->clk = devm_clk_get_optional(ndlc->dev, NULL);
		if (IS_ERR(info->clk))
			return dev_err_probe(ndlc->dev, PTR_ERR(info->clk),
					     "failed to get clock\n");
	}

	protocols = NFC_PROTO_JEWEL_MASK
		| NFC_PROTO_MIFARE_MASK
		| NFC_PROTO_FELICA_MASK
		| NFC_PROTO_ISO14443_MASK
		| NFC_PROTO_ISO14443_B_MASK
		| NFC_PROTO_ISO15693_MASK
		| NFC_PROTO_NFC_DEP_MASK;

	BUILD_BUG_ON(ARRAY_SIZE(st_nci_prop_ops) > NCI_MAX_PROPRIETARY_CMD);
	ndlc->ndev = nci_allocate_device(ndlc->raw_nci ? &st_nci_raw_ops :
							  &st_nci_ops, protocols,
					phy_headroom, phy_tailroom);
	if (!ndlc->ndev) {
		pr_err("Cannot allocate nfc ndev\n");
		return -ENOMEM;
	}
	info->ndlc = ndlc;
	init_completion(&info->init_done);
	init_completion(&info->mode_done);
	INIT_WORK(&info->resume_work, st_nci_resume_work);

	nci_set_drvdata(ndlc->ndev, info);

	/*
	 * The vendor commands are for the HCI gates of the NDLC chips, among
	 * them loading a firmware. Do not offer them for a raw NCI chip.
	 */
	r = ndlc->raw_nci ? 0 : st_nci_vendor_cmds_init(ndlc->ndev);
	if (r) {
		pr_err("Cannot register proprietary vendor cmds\n");
		goto err_reg_dev;
	}

	r = nci_register_device(ndlc->ndev);
	if (r) {
		pr_err("Cannot register nfc device to nci core\n");
		goto err_reg_dev;
	}

	return st_nci_se_init(ndlc->ndev, se_status);

err_reg_dev:
	nci_free_device(ndlc->ndev);
	return r;
}
EXPORT_SYMBOL_GPL(st_nci_probe);

void st_nci_remove(struct nci_dev *ndev)
{
	struct st_nci_info *info = nci_get_drvdata(ndev);

	cancel_work_sync(&info->resume_work);

	/* a raw NCI chip still has to answer when the core closes it */
	if (!info->ndlc->raw_nci)
		ndlc_close(info->ndlc);

	nci_unregister_device(ndev);
	nci_free_device(ndev);
}
EXPORT_SYMBOL_GPL(st_nci_remove);

MODULE_LICENSE("GPL");
MODULE_DESCRIPTION(DRIVER_DESC);
