// SPDX-License-Identifier: GPL-2.0
/*
 * Slim GSA shim for the AoC on the Pixel 6 (gs101), postmarketOS.
 *
 * Google's real GSA driver (soc/gs .../gsa) pulls in pkvm-s2mpu, gsc, tzprot etc.
 * For the AoC, gm-aoc needs only three functions from <linux/gsa/gsa_aoc.h>:
 *   gsa_load_aoc_fw_image()  - verify/load the signed aoc.bin (GSA mailbox, cmd 90)
 *   gsa_send_aoc_cmd()       - start/reset the AoC (Trusty IPC to hwmgr.aoc)
 *   gsa_unload_aoc_fw_image() - unload the AoC firmware (Trusty IPC)
 * Both were proven on the device in the spike (tools/aoc-spike/aoc_start2.c).
 *
 * This driver binds to the DT node "google,gs101-gsa-v1" so that gm-aoc finds it
 * via the gsa-device phandle, and provides the API as EXPORT_SYMBOL_GPL.
 * tipc logic after GPL gsa_tz.c; message format after hwmgr-ipc.h.
 *
 * It also provides /dev/gsc0 like Google's gsa_gsc.c: the Titan M2 security
 * chip (GSC) is reached through the GSA mailbox (GSA_MB_CMD_GSC_NOS_CALL) with
 * a DMA bounce buffer; Android's libnos_datagram_citadel uses the same ioctl
 * (GSC_IOC_GSA_NOS_CALL). Unlike Android, only calls that are needed here are
 * passed through (Nugget version/device id and the Weaver app); reset, TPM
 * datagrams, firmware update, AVB/oemlock and KeyMint are refused unless
 * gsc_unrestricted=1. The ctdl_ap_irq event line (poll) is not used.
 */
#include <linux/completion.h>
#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/fs.h>
#include <linux/io.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/trusty/trusty_ipc.h>
#include <linux/uaccess.h>
#include <linux/gsa/gsa_aoc.h>
#include <uapi/linux/gsc.h>

#define GSA_MBOX	0x17c90000
#define INTCR0		0x24
#define INTMR0		0x28
#define INTSR0		0x2c
#define INTGR1		0x40
#define SR(n)		(0x80 + (n) * 4)
#define GSA_MB_CMD_GSC_NOS_CALL		65
#define GSA_MB_CMD_LOAD_AOC_FW_IMG	90
#define MBOX_SR_NUM			16

/* Nugget OS app ids and parameters (AOSP external/nos/host/generic) */
#define APP_ID_NUGGET			0x00
#define APP_ID_WEAVER			0x03
#define APP_ID_WEAVER2			0x83
#define NUGGET_PARAM_VERSION		0x0000
#define NUGGET_PARAM_DEVICE_ID		0x0006
#define NUGGET_PARAM_LONG_VERSION	0x0007
#define WEAVER_LAST_METHOD		5	/* GetConfig ... GetTimeout */
#define GSC_NOS_TIMEOUT_MS		10000

static bool gsc_unrestricted;
module_param(gsc_unrestricted, bool, 0600);
MODULE_PARM_DESC(gsc_unrestricted, "pass every GSC NOS call (default: only version and Weaver)");

#define HWMGR_PORT		"com.android.trusty.gsa.hwmgr.aoc"
#define HWMGR_CMD_RESP		(1U << 31)
#define HWMGR_CMD_STATE_CMD	1
#define HWMGR_CMD_UNLOAD_IMG	2

struct gsa_aoc_dev {
	struct device *dev;
	void __iomem *mb;
	struct mutex mb_lock;		/* serialises GSA mailbox commands */
	/* GSC (Titan M2) */
	struct miscdevice gsc_misc;
	struct mutex gsc_lock;		/* protects the bounce buffer */
	void *bbuf;
	dma_addr_t bbuf_da;
	size_t bbuf_sz;
	/* Trusty-hwmgr-Kanal */
	struct tipc_chan *chan;
	struct mutex req_lock;		/* serialisiert hwmgr-Anfragen */
	struct mutex rsp_lock;		/* protects the response buffer */
	struct completion comp;
	void *rsp_buf;
	size_t rsp_size;
	int rsp_res;
};

static struct gsa_aoc_dev *the_gsa;	/* genau eine AoC-GSA-Instanz */

static struct gsa_aoc_dev *to_gad(struct device *gsa)
{
	return gsa ? dev_get_drvdata(gsa) : the_gsa;
}

/* ---- GSA-Mailbox (LOAD) ---------------------------------------------- */
/*
 * Polled GSA mailbox command like gsa_mbox.c (exec_mbox_cmd_sync_locked):
 * SR0 = cmd, SR1 = argc, SR2.. = args; response SR0 = cmd | BIT(31),
 * SR1 = error, SR2 = argc, SR3.. = values. Returns the number of response
 * values copied to rsp, or a negative error.
 */
static int gsa_mbox_xfer(struct gsa_aoc_dev *g, u32 cmd, const u32 *args, u32 argc,
			 u32 *rsp, u32 rsp_max, unsigned int ms)
{
	unsigned long ende;
	u32 i, rcmd, err, n;
	int ret;

	if (argc + 2 > MBOX_SR_NUM)
		return -EINVAL;

	mutex_lock(&g->mb_lock);
	writel(0xffff, g->mb + INTMR0);
	writel(cmd, g->mb + SR(0));
	writel(argc, g->mb + SR(1));
	for (i = 0; i < argc; i++)
		writel(args[i], g->mb + SR(i + 2));
	writel(1, g->mb + INTCR0);
	writel(readl(g->mb + INTMR0) & ~1u, g->mb + INTMR0);
	writel(1, g->mb + INTGR1);

	ende = jiffies + msecs_to_jiffies(ms);
	while (!(readl(g->mb + INTSR0) & 1)) {
		if (time_after(jiffies, ende)) {
			writel(readl(g->mb + INTMR0) | 1, g->mb + INTMR0);
			ret = -ETIMEDOUT;
			goto out;
		}
		usleep_range(200, 400);
	}
	rcmd = readl(g->mb + SR(0));
	err = readl(g->mb + SR(1));
	n = readl(g->mb + SR(2));
	if (n + 3 > MBOX_SR_NUM)
		n = 0;
	if (n > rsp_max)
		n = rsp_max;
	for (i = 0; i < n; i++)
		rsp[i] = readl(g->mb + SR(i + 3));
	writel(1, g->mb + INTCR0);
	writel(readl(g->mb + INTMR0) | 1, g->mb + INTMR0);
	if (rcmd != (cmd | BIT(31)))
		ret = -EIO;
	else if (err)
		ret = -(int)err;
	else
		ret = n;
out:
	mutex_unlock(&g->mb_lock);
	return ret;
}

static int gsa_mbox_cmd(struct gsa_aoc_dev *g, u32 cmd, const u32 *args, u32 argc,
			unsigned int ms)
{
	int ret = gsa_mbox_xfer(g, cmd, args, argc, NULL, 0, ms);

	return ret < 0 ? ret : 0;
}

/* ---- Trusty-hwmgr-Kanal (nach gsa_tz.c) ------------------------------ */
static struct tipc_msg_buf *gad_handle_msg(void *data, struct tipc_msg_buf *rx)
{
	struct gsa_aoc_dev *g = data;
	size_t len = mb_avail_data(rx);

	mutex_lock(&g->rsp_lock);
	if (g->rsp_buf && len <= g->rsp_size) {
		memcpy(g->rsp_buf, mb_get_data(rx, len), len);
		g->rsp_res = len;
	} else {
		g->rsp_res = -EMSGSIZE;
	}
	mutex_unlock(&g->rsp_lock);
	complete(&g->comp);
	return rx;
}

static void gad_handle_event(void *data, int event)
{
	complete(&((struct gsa_aoc_dev *)data)->comp);
}

static const struct tipc_chan_ops gad_ops = {
	.handle_msg = gad_handle_msg,
	.handle_event = gad_handle_event,
};

static int gad_connect(struct gsa_aoc_dev *g)
{
	int rc;

	g->chan = tipc_create_channel(NULL, &gad_ops, g);
	if (IS_ERR(g->chan))
		return PTR_ERR(g->chan);
	reinit_completion(&g->comp);
	rc = tipc_chan_connect(g->chan, HWMGR_PORT);
	if (rc < 0)
		goto err;
	rc = wait_for_completion_timeout(&g->comp, msecs_to_jiffies(5000));
	if (rc <= 0) {
		rc = rc ? rc : -ETIMEDOUT;
		goto err;
	}
	return 0;
err:
	tipc_chan_shutdown(g->chan);
	tipc_chan_destroy(g->chan);
	g->chan = NULL;
	return rc;
}

static int gad_xchg(struct gsa_aoc_dev *g, const void *req, size_t rl,
		    void *rsp, size_t rs)
{
	struct tipc_msg_buf *tx;
	int rc;

	mutex_lock(&g->req_lock);
	if (!g->chan) {
		rc = gad_connect(g);
		if (rc < 0)
			goto out_unlock;
	}
	tx = tipc_chan_get_txbuf_timeout(g->chan, 10000);
	if (IS_ERR(tx)) {
		rc = PTR_ERR(tx);
		goto out_unlock;
	}
	memcpy(mb_put_data(tx, rl), req, rl);
	mutex_lock(&g->rsp_lock);
	g->rsp_buf = rsp; g->rsp_size = rs; g->rsp_res = -ENOMSG;
	mutex_unlock(&g->rsp_lock);
	reinit_completion(&g->comp);
	rc = tipc_chan_queue_msg(g->chan, tx);
	if (rc < 0) {
		tipc_chan_put_txbuf(g->chan, tx);
		goto out_detach;
	}
	rc = wait_for_completion_timeout(&g->comp, msecs_to_jiffies(10000));
	rc = (rc <= 0) ? (rc ? rc : -ETIMEDOUT) : g->rsp_res;
out_detach:
	mutex_lock(&g->rsp_lock);
	g->rsp_buf = NULL; g->rsp_size = 0;
	mutex_unlock(&g->rsp_lock);
out_unlock:
	mutex_unlock(&g->req_lock);
	return rc;
}

/* ---- API aus <linux/gsa/gsa_aoc.h> ----------------------------------- */
int gsa_load_aoc_fw_image(struct device *gsa, dma_addr_t img_meta, phys_addr_t img_body)
{
	struct gsa_aoc_dev *g = to_gad(gsa);
	u32 args[4];

	if (!g)
		return -ENODEV;
	args[0] = lower_32_bits(img_meta);
	args[1] = upper_32_bits(img_meta);
	args[2] = lower_32_bits(img_body);
	args[3] = upper_32_bits(img_body);
	return gsa_mbox_cmd(g, GSA_MB_CMD_LOAD_AOC_FW_IMG, args, 4, 20000);
}
EXPORT_SYMBOL_GPL(gsa_load_aoc_fw_image);

/* hwmgr STATE_CMD / UNLOAD_IMG */
static int hwmgr_cmd(struct gsa_aoc_dev *g, u32 hdr_cmd, u32 state_cmd, bool want_state)
{
	u32 req[2];
	u32 rsp[3] = { 0 };
	size_t rl;
	int rc;

	req[0] = hdr_cmd;
	req[1] = state_cmd;
	rl = want_state ? sizeof(req) : sizeof(req[0]);
	rc = gad_xchg(g, req, rl, rsp, sizeof(rsp));
	if (rc < 0)
		return rc;
	if (rsp[0] != (hdr_cmd | HWMGR_CMD_RESP))
		return -EIO;
	if (rsp[1])
		return -EIO;
	return want_state ? (int)rsp[2] : 0;
}

int gsa_send_aoc_cmd(struct device *gsa, enum gsa_aoc_cmd cmd)
{
	struct gsa_aoc_dev *g = to_gad(gsa);

	if (!g)
		return -ENODEV;
	return hwmgr_cmd(g, HWMGR_CMD_STATE_CMD, cmd, true);
}
EXPORT_SYMBOL_GPL(gsa_send_aoc_cmd);

int gsa_unload_aoc_fw_image(struct device *gsa)
{
	struct gsa_aoc_dev *g = to_gad(gsa);

	if (!g)
		return -ENODEV;
	return hwmgr_cmd(g, HWMGR_CMD_UNLOAD_IMG, 0, false);
}
EXPORT_SYMBOL_GPL(gsa_unload_aoc_fw_image);

/* ---- GSC (Titan M2) through the GSA, /dev/gsc0 ------------------------ */
static bool gsc_call_allowed(u8 app, u16 params)
{
	if (gsc_unrestricted)
		return true;
	if (app == APP_ID_NUGGET)
		return params == NUGGET_PARAM_VERSION ||
		       params == NUGGET_PARAM_DEVICE_ID ||
		       params == NUGGET_PARAM_LONG_VERSION;
	if (app == APP_ID_WEAVER)
		return params <= WEAVER_LAST_METHOD;
	return app == APP_ID_WEAVER2;
}

/* like gsc_nos_call() in Google's gsa_gsc.c */
static long gsc_nos_call(struct gsa_aoc_dev *g, unsigned long arg)
{
	struct gsc_ioc_nos_call_req nos_req;
	u32 req[8], rsp[2];
	long ret;

	if (copy_from_user(&nos_req, (const void __user *)arg, sizeof(nos_req)))
		return -EFAULT;
	if (nos_req.reserved != 0)
		return -EINVAL;
	if (nos_req.arg_len > g->bbuf_sz || nos_req.reply_len > g->bbuf_sz)
		return -E2BIG;
	if (!gsc_call_allowed(nos_req.app_id, nos_req.params)) {
		dev_warn_ratelimited(g->dev, "GSC call app 0x%02x params 0x%04x refused\n",
				     nos_req.app_id, nos_req.params);
		return -EPERM;
	}

	mutex_lock(&g->gsc_lock);
	if (nos_req.arg_len &&
	    copy_from_user(g->bbuf, u64_to_user_ptr(nos_req.buf), nos_req.arg_len)) {
		ret = -EFAULT;
		goto out;
	}
	req[0] = nos_req.app_id;
	req[1] = nos_req.params;
	req[2] = lower_32_bits(g->bbuf_da);
	req[3] = upper_32_bits(g->bbuf_da);
	req[4] = nos_req.arg_len;
	req[5] = lower_32_bits(g->bbuf_da);
	req[6] = upper_32_bits(g->bbuf_da);
	req[7] = nos_req.reply_len;
	ret = gsa_mbox_xfer(g, GSA_MB_CMD_GSC_NOS_CALL, req, ARRAY_SIZE(req),
			    rsp, ARRAY_SIZE(rsp), GSC_NOS_TIMEOUT_MS);
	if (ret < 0)
		goto out;
	if (ret < ARRAY_SIZE(rsp) || rsp[1] > g->bbuf_sz) {
		ret = -EIO;
		goto out;
	}
	nos_req.call_status = rsp[0];
	nos_req.reply_len = rsp[1];
	if (copy_to_user((void __user *)arg, &nos_req, sizeof(nos_req))) {
		ret = -EFAULT;
		goto out;
	}
	if (nos_req.reply_len &&
	    copy_to_user(u64_to_user_ptr(nos_req.buf), g->bbuf, nos_req.reply_len)) {
		ret = -EFAULT;
		goto out;
	}
	ret = 0;
out:
	mutex_unlock(&g->gsc_lock);
	return ret;
}

static long gsc_ioctl(struct file *filp, unsigned int cmd, unsigned long arg)
{
	struct gsa_aoc_dev *g = container_of(filp->private_data,
					     struct gsa_aoc_dev, gsc_misc);

	switch (cmd) {
	case GSC_IOC_GSA_NOS_CALL:
		return gsc_nos_call(g, arg);
	case GSC_IOC_TPM_DATAGRAM:
	case GSC_IOC_RESET:
		if (!gsc_unrestricted)
			return -EPERM;
		return -EOPNOTSUPP;
	default:
		return -ENOTTY;
	}
}

static const struct file_operations gsc_fops = {
	.owner = THIS_MODULE,
	.unlocked_ioctl = gsc_ioctl,
	.compat_ioctl = compat_ptr_ioctl,
};

static int gsc_init(struct gsa_aoc_dev *g)
{
	int ret;

	ret = dma_coerce_mask_and_coherent(g->dev, DMA_BIT_MASK(36));
	if (ret)
		return ret;
	g->bbuf_sz = PAGE_SIZE;
	g->bbuf = dmam_alloc_coherent(g->dev, g->bbuf_sz, &g->bbuf_da, GFP_KERNEL);
	if (!g->bbuf)
		return -ENOMEM;
	mutex_init(&g->gsc_lock);
	g->gsc_misc.minor = MISC_DYNAMIC_MINOR;
	g->gsc_misc.name = "gsc0";
	g->gsc_misc.fops = &gsc_fops;
	g->gsc_misc.mode = 0600;
	ret = misc_register(&g->gsc_misc);
	if (ret)
		g->gsc_misc.fops = NULL;	/* nothing to deregister on remove */
	return ret;
}

/* ---- Treiber --------------------------------------------------------- */
static int gsa_aoc_probe(struct platform_device *pdev)
{
	struct gsa_aoc_dev *g;
	int ret;

	g = devm_kzalloc(&pdev->dev, sizeof(*g), GFP_KERNEL);
	if (!g)
		return -ENOMEM;
	g->dev = &pdev->dev;
	g->mb = devm_ioremap(&pdev->dev, GSA_MBOX, 0x1000);
	if (!g->mb)
		return -ENOMEM;
	mutex_init(&g->mb_lock);
	mutex_init(&g->req_lock);
	mutex_init(&g->rsp_lock);
	init_completion(&g->comp);
	platform_set_drvdata(pdev, g);
	the_gsa = g;
	ret = gsc_init(g);
	if (ret)
		dev_warn(&pdev->dev, "/dev/gsc0 not available: %d\n", ret);
	dev_info(&pdev->dev, "GSA-AoC-Shim bereit (Mailbox 0x%x, hwmgr %s)\n",
		 GSA_MBOX, HWMGR_PORT);
	return 0;
}

static void gsa_aoc_remove(struct platform_device *pdev)
{
	struct gsa_aoc_dev *g = platform_get_drvdata(pdev);

	if (g->gsc_misc.fops)
		misc_deregister(&g->gsc_misc);
	mutex_lock(&g->req_lock);
	if (g->chan) {
		tipc_chan_shutdown(g->chan);
		tipc_chan_destroy(g->chan);
		g->chan = NULL;
	}
	mutex_unlock(&g->req_lock);
	if (the_gsa == g)
		the_gsa = NULL;
}

static const struct of_device_id gsa_aoc_match[] = {
	{ .compatible = "google,gs101-gsa-v1" },
	{ }
};
MODULE_DEVICE_TABLE(of, gsa_aoc_match);

static struct platform_driver gsa_aoc_driver = {
	.probe = gsa_aoc_probe,
	.remove = gsa_aoc_remove,
	.driver = {
		.name = "gsa-aoc",
		.of_match_table = gsa_aoc_match,
	},
};
module_platform_driver(gsa_aoc_driver);

MODULE_DESCRIPTION("Schlanker GSA-Shim für den AoC (gs101, Pixel 6)");
MODULE_LICENSE("GPL");
