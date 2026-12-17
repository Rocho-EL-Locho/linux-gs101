// SPDX-License-Identifier: GPL-2.0
/*
 * Schlanker GSA-Shim für den AoC auf dem Pixel 6 (gs101), postmarketOS.
 *
 * Googles echter GSA-Treiber (soc/gs .../gsa) zieht pkvm-s2mpu, gsc, tzprot u. a.
 * herein. Für den AoC braucht gm-aoc nur drei Funktionen aus <linux/gsa/gsa_aoc.h>:
 *   gsa_load_aoc_fw_image()  – signierte aoc.bin prüfen/laden (GSA-Mailbox, Kdo 90)
 *   gsa_send_aoc_cmd()       – AoC starten/zurücksetzen (Trusty-IPC an hwmgr.aoc)
 *   gsa_unload_aoc_fw_image() – AoC-Firmware entladen (Trusty-IPC)
 * Beides wurde im Spike (tools/aoc-spike/aoc_start2.c) am Gerät bewiesen.
 *
 * Dieser Treiber bindet an den DT-Knoten "google,gs101-gsa-v1", damit gm-aoc ihn
 * über das gsa-device-phandle findet, und stellt die API als EXPORT_SYMBOL_GPL
 * bereit. tipc-Logik nach GPL gsa_tz.c; Nachrichtenformat nach hwmgr-ipc.h.
 */
#include <linux/completion.h>
#include <linux/delay.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/trusty/trusty_ipc.h>
#include <linux/gsa/gsa_aoc.h>

#define GSA_MBOX	0x17c90000
#define INTCR0		0x24
#define INTMR0		0x28
#define INTSR0		0x2c
#define INTGR1		0x40
#define SR(n)		(0x80 + (n) * 4)
#define GSA_MB_CMD_LOAD_AOC_FW_IMG	90

#define HWMGR_PORT		"com.android.trusty.gsa.hwmgr.aoc"
#define HWMGR_CMD_RESP		(1U << 31)
#define HWMGR_CMD_STATE_CMD	1
#define HWMGR_CMD_UNLOAD_IMG	2

struct gsa_aoc_dev {
	struct device *dev;
	void __iomem *mb;
	/* Trusty-hwmgr-Kanal */
	struct tipc_chan *chan;
	struct mutex req_lock;		/* serialisiert hwmgr-Anfragen */
	struct mutex rsp_lock;		/* schützt den Antwortpuffer */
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
static int gsa_mbox_cmd(struct gsa_aoc_dev *g, u32 cmd, const u32 *args, u32 argc,
			unsigned int ms)
{
	unsigned long ende;
	u32 i, rcmd, err;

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
			return -ETIMEDOUT;
		}
		usleep_range(200, 400);
	}
	rcmd = readl(g->mb + SR(0));
	err = readl(g->mb + SR(1));
	writel(1, g->mb + INTCR0);
	writel(readl(g->mb + INTMR0) | 1, g->mb + INTMR0);
	if (rcmd != (cmd | BIT(31)))
		return -EIO;
	return err ? -(int)err : 0;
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

/* ---- Treiber --------------------------------------------------------- */
static int gsa_aoc_probe(struct platform_device *pdev)
{
	struct gsa_aoc_dev *g;

	g = devm_kzalloc(&pdev->dev, sizeof(*g), GFP_KERNEL);
	if (!g)
		return -ENOMEM;
	g->dev = &pdev->dev;
	g->mb = devm_ioremap(&pdev->dev, GSA_MBOX, 0x1000);
	if (!g->mb)
		return -ENOMEM;
	mutex_init(&g->req_lock);
	mutex_init(&g->rsp_lock);
	init_completion(&g->comp);
	platform_set_drvdata(pdev, g);
	the_gsa = g;
	dev_info(&pdev->dev, "GSA-AoC-Shim bereit (Mailbox 0x%x, hwmgr %s)\n",
		 GSA_MBOX, HWMGR_PORT);
	return 0;
}

static void gsa_aoc_remove(struct platform_device *pdev)
{
	struct gsa_aoc_dev *g = platform_get_drvdata(pdev);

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
