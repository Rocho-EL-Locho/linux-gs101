// SPDX-License-Identifier: GPL-2.0-only
/*
 * Samsung MFC v14 video codec of the Google Tensor gs101
 *
 * The codec is driven by a firmware on its own RISC core. The host writes the
 * parameters to shared registers, sends a command and gets one interrupt with
 * the result. Commands are sent one at a time from a workqueue, one job of the
 * mem2mem core after the other.
 *
 * Start-up, commands, registers and buffer sizes follow the exynos MFC driver
 * of the Android kernel, Copyright (c) 2016-2020 Samsung Electronics Co., Ltd.
 */

#include <linux/clk.h>
#include <linux/dma-mapping.h>
#include <linux/firmware.h>
#include <linux/interrupt.h>
#include <linux/iommu.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/soc/samsung/gs101-mif.h>
#include <linux/sort.h>
#include <media/v4l2-event.h>
#include <media/v4l2-ioctl.h>
#include <media/videobuf2-dma-contig.h>

#include "gs101-mfc.h"
#include "gs101-mfc-regs.h"

#define MFC_FW_NAME		"mfc/gs101-mfc.bin"
#define MFC_FW_SIZE		SZ_1M
/* Like Android: the firmware lies below all other buffers of the codec */
#define MFC_FW_IOVA		0x10000000
#define MFC_COMMON_SIZE		0x7800
#define MFC_HW_VER		0x14020100
#define MFC_REPLY_MS		4000
#define MFC_READY_US		500000
#define MFC_BUS_US		500000
#define MFC_IDLE_MS		1000
#define MFC_DEFAULT_FPS		240	/* until the rate is known */
#define MFC_DRIVER_US		500	/* per picture, on top of the firmware */
#define MFC_MAX_LOAD		5480873	/* macroblocks per second */

static unsigned int rate_khz;
module_param(rate_khz, uint, 0644);
MODULE_PARM_DESC(rate_khz, "fixed codec clock in kHz (0 = from the load)");

/*
 * Android's tables: codec and memory clock for a load in macroblocks per
 * second, and the time the firmware needs for each picture at that clock. The
 * second one is for encoding without a decoder beside it.
 */
struct mfc_level {
	u32 load;
	u32 mfc, mif;		/* kHz */
	u32 fw_us;
};

static const struct mfc_level mfc_levels[] = {
	{ 0,       134000, 421000,  2058 },
	{ 265147,  267000, 421000,  1379 },
	{ 551811,  267000, 676000,  1046 },
	{ 1202239, 356000, 1014000, 732 },
	{ 1887335, 465000, 1014000, 655 },
	{ 2088750, 664000, 1539000, 479 },
	{ 4385292, 711000, 1539000, 445 },
};

static const struct mfc_level mfc_enc_levels[] = {
	{ 0,       134000, 421000,  2058 },
	{ 265147,  267000, 421000,  1379 },
	{ 551811,  267000, 676000,  1046 },
	{ 1202239, 356000, 1014000, 732 },
	{ 1887335, 465000, 1014000, 655 },
	{ 2088750, 533000, 1539000, 559 },
	{ 2625764, 664000, 1539000, 479 },
};

/*
 * The entropy decoder works per bit: the lowest codec clock for the bit rate.
 * Android asks for 400, 534 and 666 MHz and gets the next step above.
 */
static const struct {
	u32 kbps;
	u32 mfc;		/* kHz */
} mfc_bit_levels[] = {
	{ 49152,  134000 },
	{ 98304,  267000 },
	{ 147456, 465000 },
	{ 196608, 664000 },
	{ U32_MAX, 711000 },
};

/* ---- memory ---- */

int mfc_mem_alloc(struct mfc_dev *mdev, struct mfc_mem *mem, size_t size, bool map)
{
	/* MPEG-2 needs no scratch buffer; the IOMMU code cannot allocate nothing */
	if (!size)
		return 0;

	size = PAGE_ALIGN(size);
	if (mem->cookie && mem->size >= size)
		return 0;
	mfc_mem_free(mdev, mem);

	mem->attrs = map ? 0 : DMA_ATTR_NO_KERNEL_MAPPING;
	mem->cookie = dma_alloc_attrs(mdev->dev, size, &mem->daddr, GFP_KERNEL,
				      mem->attrs);
	if (!mem->cookie)
		return -ENOMEM;
	mem->vaddr = map ? mem->cookie : NULL;
	mem->size = size;
	return 0;
}

void mfc_mem_free(struct mfc_dev *mdev, struct mfc_mem *mem)
{
	if (mem->cookie)
		dma_free_attrs(mdev->dev, mem->size, mem->cookie, mem->daddr,
			       mem->attrs);
	memset(mem, 0, sizeof(*mem));
}

/* ---- commands ---- */

static void mfc_dump(struct mfc_dev *mdev)
{
	dev_err(mdev->dev,
		"cmd %u reply %#x err %#x state %#x fw %#x stage %#x bus %#x rd %#x wr %#x\n",
		mfc_read(mdev, MFC_HOST2RISC_CMD), mfc_read(mdev, MFC_RISC2HOST_CMD),
		mfc_read(mdev, MFC_ERROR_CODE), mfc_read(mdev, MFC_STATE),
		mfc_read(mdev, MFC_FW_STATUS_INFO), mfc_read(mdev, MFC_DBG_STAGE_COUNTER),
		mfc_read(mdev, MFC_BUS_STATUS), mfc_read(mdev, MFC_RPEND),
		mfc_read(mdev, MFC_WPEND));
}

/*
 * Stop the RISC core. It may still write to buffers of the clients, which are
 * free after this: wait for the transfers on the bus before.
 */
static void mfc_risc_off(struct mfc_dev *mdev)
{
	u32 val;

	if (readl_poll_timeout(mdev->regs + MFC_BUS_STATUS, val, !val, 10, MFC_BUS_US))
		dev_err(mdev->dev, "bus stays busy: %#x\n", val);
	mfc_write(mdev, MFC_RISC_ON, 0);
}

/*
 * The firmware is gone, and with it all instances. Every context notices it by
 * the epoch and reports an error; the next user starts the firmware again.
 */
void mfc_hw_lost(struct mfc_dev *mdev, const char *why)
{
	dev_err(mdev->dev, "%s, firmware will be restarted\n", why);
	mfc_dump(mdev);
	mfc_risc_off(mdev);
	mdev->running = false;
	mdev->asleep = false;
	mdev->instances = 0;
	mdev->epoch++;
}

static irqreturn_t mfc_irq(int irq, void *data)
{
	struct mfc_dev *mdev = data;
	u32 reason = mfc_read(mdev, MFC_RISC2HOST_CMD) & MFC_RISC2HOST_CMD_MASK;

	mdev->err = mfc_read(mdev, MFC_ERROR_CODE);
	mfc_write(mdev, MFC_RISC2HOST_CMD, 0);
	mfc_write(mdev, MFC_RISC2HOST_INT, 0);
	if (!reason)
		return IRQ_HANDLED;

	mdev->reason = reason;
	complete(&mdev->done);
	return IRQ_HANDLED;
}

static void mfc_expect(struct mfc_dev *mdev)
{
	reinit_completion(&mdev->done);
	mdev->reason = 0;
	mdev->err = 0;
}

static int mfc_wait(struct mfc_dev *mdev)
{
	if (wait_for_completion_timeout(&mdev->done, msecs_to_jiffies(MFC_REPLY_MS)))
		return 0;
	mfc_hw_lost(mdev, "no reply");
	return -ETIMEDOUT;
}

/*
 * Send a command and wait for the reply, which is then in mdev->reason and
 * mdev->err. Called with hw_lock held or from runtime suspend. Returns an error
 * only if the firmware has to be restarted.
 */
int mfc_cmd(struct mfc_dev *mdev, u32 cmd)
{
	u32 val;
	int ret = 0;

	/* A picture that waits for its abort keeps the firmware busy */
	if (cmd != MFC_H2R_NAL_ABORT)
		ret = readl_poll_timeout(mdev->regs + MFC_FW_STATUS_INFO, val,
					 val & MFC_FW_STATUS_READY, 10, MFC_READY_US);
	if (ret) {
		mfc_hw_lost(mdev, "firmware is not ready");
		return ret;
	}

	mfc_expect(mdev);
	mfc_write(mdev, MFC_RISC2HOST_CMD, 0);
	mfc_write(mdev, MFC_HOST2RISC_CMD, cmd);
	mfc_write(mdev, MFC_HOST2RISC_INT, 1);

	ret = mfc_wait(mdev);
	if (ret)
		return ret;

	if ((mdev->err & MFC_ERROR_DECODE) == MFC_ERR_UNDEFINED_EXCEPTION) {
		mfc_hw_lost(mdev, "exception in the firmware");
		return -EIO;
	}
	return 0;
}

/* ---- firmware start and power ---- */

static int mfc_fw_alloc(struct mfc_dev *mdev)
{
	struct sg_table sgt;
	ssize_t mapped;
	int ret;

	ret = mfc_mem_alloc(mdev, &mdev->fw, MFC_FW_SIZE, true);
	if (ret)
		return ret;
	ret = mfc_mem_alloc(mdev, &mdev->common, MFC_COMMON_SIZE, true);
	if (ret)
		goto err_fw;

	ret = dma_get_sgtable(mdev->dev, &sgt, mdev->fw.vaddr, mdev->fw.daddr,
			      mdev->fw.size);
	if (ret)
		goto err_common;
	mapped = iommu_map_sgtable(mdev->domain, MFC_FW_IOVA, &sgt,
				   IOMMU_READ | IOMMU_WRITE);
	sg_free_table(&sgt);
	if (mapped == mdev->fw.size)
		return 0;

	dev_err(mdev->dev, "cannot map the firmware: %zd\n", mapped);
	if (mapped > 0)
		iommu_unmap(mdev->domain, MFC_FW_IOVA, mapped);
	ret = mapped < 0 ? mapped : -ENOMEM;
err_common:
	mfc_mem_free(mdev, &mdev->common);
err_fw:
	mfc_mem_free(mdev, &mdev->fw);
	return ret;
}

static void mfc_fw_free(struct mfc_dev *mdev)
{
	if (!mdev->fw.cookie)
		return;
	iommu_unmap(mdev->domain, MFC_FW_IOVA, mdev->fw.size);
	mfc_mem_free(mdev, &mdev->common);
	mfc_mem_free(mdev, &mdev->fw);
}

static int mfc_fw_load(struct mfc_dev *mdev)
{
	const struct firmware *fw;
	int ret;

	ret = request_firmware(&fw, MFC_FW_NAME, mdev->dev);
	if (ret)
		return ret;
	if (fw->size > mdev->fw.size) {
		release_firmware(fw);
		return -EFBIG;
	}
	memcpy(mdev->fw.vaddr, fw->data, fw->size);
	memset(mdev->fw.vaddr + fw->size, 0, mdev->fw.size - fw->size);
	release_firmware(fw);
	return 0;
}

/* Reset the RISC core and let it run into its command loop */
static int mfc_risc_start(struct mfc_dev *mdev)
{
	unsigned int i;
	int ret;

	mfc_write(mdev, MFC_RISC2HOST_CMD, 0);
	mfc_write(mdev, MFC_HOST2RISC_CMD, 0);
	for (i = 0; i < MFC_SHARED_COUNT; i++)
		mfc_write(mdev, MFC_SHARED_BEGIN + i * 4, 0);

	mfc_write(mdev, MFC_RESET, MFC_RESET_ALL);
	mfc_write(mdev, MFC_RESET, 0);
	mfc_write(mdev, MFC_RISC_NONSECURE_BASE, MFC_FW_IOVA);

	mfc_expect(mdev);
	mfc_write(mdev, MFC_OFF, 0);
	mfc_write(mdev, MFC_RISC_ON, 1);
	ret = mfc_wait(mdev);
	if (ret)
		return ret;
	if (mdev->reason != MFC_R2H_FW_STATUS) {
		mfc_hw_lost(mdev, "unexpected reply at the start");
		return -EIO;
	}
	return 0;
}

static int mfc_fw_check(struct mfc_dev *mdev, u32 reply)
{
	if (mdev->reason == reply && !mdev->err)
		return 0;
	dev_err(mdev->dev, "reply %u instead of %u, error %#x\n", mdev->reason, reply,
		mdev->err);
	mfc_hw_lost(mdev, "start failed");
	return -EIO;
}

static int mfc_cold_boot(struct mfc_dev *mdev)
{
	u32 ver;
	int ret;

	ret = mfc_fw_load(mdev);
	if (ret) {
		dev_err(mdev->dev, "firmware %s: %d\n", MFC_FW_NAME, ret);
		return ret;
	}

	ret = mfc_risc_start(mdev);
	if (ret)
		return ret;

	mfc_write(mdev, MFC_CONTEXT_MEM_ADDR, mdev->common.daddr);
	mfc_write(mdev, MFC_CONTEXT_MEM_SIZE, MFC_COMMON_SIZE);
	ret = mfc_cmd(mdev, MFC_H2R_SYS_INIT);
	if (!ret)
		ret = mfc_fw_check(mdev, MFC_R2H_SYS_INIT);
	if (ret)
		return ret;

	ver = mfc_read(mdev, MFC_HW_VERSION);
	if (ver != MFC_HW_VER) {
		dev_err(mdev->dev, "firmware is for version %#x\n", ver);
		return -ENODEV;
	}
	ver = mfc_read(mdev, MFC_FW_VERSION);
	if (ver != mdev->fw_version)
		dev_info(mdev->dev, "firmware 20%02x-%02x-%02x\n", (ver >> 16) & 0xff,
			 (ver >> 8) & 0xff, ver & 0xff);
	mdev->fw_version = ver;
	return 0;
}

static int mfc_wake_up(struct mfc_dev *mdev)
{
	int ret;

	ret = mfc_risc_start(mdev);
	if (!ret)
		ret = mfc_cmd(mdev, MFC_H2R_WAKEUP);
	if (!ret)
		ret = mfc_fw_check(mdev, MFC_R2H_WAKEUP);
	return ret;
}

/* Power on and make sure that the firmware takes commands */
int mfc_hw_get(struct mfc_dev *mdev)
{
	int ret;

	lockdep_assert_held(&mdev->hw_lock);

	ret = pm_runtime_resume_and_get(mdev->dev);
	if (ret)
		return ret;
	if (mdev->running)
		return 0;

	if (mdev->asleep && mfc_wake_up(mdev))
		mdev->asleep = false;
	if (!mdev->asleep) {
		ret = mfc_cold_boot(mdev);
		if (ret) {
			pm_runtime_put_sync(mdev->dev);
			return ret;
		}
	}
	mdev->asleep = false;
	mdev->running = true;
	return 0;
}

void mfc_hw_put(struct mfc_dev *mdev)
{
	pm_runtime_mark_last_busy(mdev->dev);
	pm_runtime_put_autosuspend(mdev->dev);
}

static int mfc_runtime_resume(struct device *dev)
{
	struct mfc_dev *mdev = dev_get_drvdata(dev);

	/* The clock may only be touched while the power domain is on */
	clk_set_rate(mdev->clk, mdev->rate);
	gs101_mif_anfordern(GS101_MIF_MFC, mdev->mif);
	enable_irq(mdev->irq);
	return 0;
}

/*
 * Nobody uses the hardware here. The hw_lock must not be taken: its owner may
 * wait for the end of this function in mfc_hw_get(). With open instances the
 * firmware saves its state to memory, like Android does it for system sleep.
 */
static int mfc_runtime_suspend(struct device *dev)
{
	struct mfc_dev *mdev = dev_get_drvdata(dev);

	if (mdev->running) {
		if (mdev->instances) {
			int ret = mfc_cmd(mdev, MFC_H2R_SLEEP);

			if (!ret)
				ret = mfc_fw_check(mdev, MFC_R2H_SLEEP);
			mdev->asleep = !ret;
		}
		mfc_write(mdev, MFC_OFF, 1);
		mdev->running = false;
	}
	disable_irq(mdev->irq);
	clk_set_rate(mdev->clk, mfc_levels[0].mfc * 1000UL);
	gs101_mif_anfordern(GS101_MIF_MFC, 0);
	return 0;
}

static int mfc_suspend(struct device *dev)
{
	struct mfc_dev *mdev = dev_get_drvdata(dev);
	int ret;

	v4l2_m2m_suspend(mdev->m2m);
	ret = pm_runtime_force_suspend(dev);
	if (ret)
		v4l2_m2m_resume(mdev->m2m);
	return ret;
}

static int mfc_resume(struct device *dev)
{
	struct mfc_dev *mdev = dev_get_drvdata(dev);
	int ret;

	ret = pm_runtime_force_resume(dev);
	v4l2_m2m_resume(mdev->m2m);
	return ret;
}

static const struct dev_pm_ops mfc_pm_ops = {
	SYSTEM_SLEEP_PM_OPS(mfc_suspend, mfc_resume)
	RUNTIME_PM_OPS(mfc_runtime_suspend, mfc_runtime_resume, NULL)
};

/* ---- clocks ---- */

static u32 mfc_kbps(struct mfc_ctx *ctx)
{
	unsigned int i, num = min(ctx->num_bytes, MFC_RATE_PICTURES);
	u64 sum = 0;

	/* As long as the picture rate is a guess, so is this */
	if (!num || !ctx->fps)
		return 0;
	for (i = 0; i < num; i++)
		sum += ctx->bytes[i];
	sum = div_u64(sum * 8, num * 1024) * ctx->fps;
	/* The other codecs take three times as long for a bit */
	if (ctx->codec->fourcc != V4L2_PIX_FMT_H264 && ctx->codec->fourcc != V4L2_PIX_FMT_HEVC)
		sum *= 3;
	return min_t(u64, sum, U32_MAX);
}

void mfc_clocks_update(struct mfc_dev *mdev)
{
	const struct mfc_level *levels = mfc_enc_levels;
	unsigned int i, num = ARRAY_SIZE(mfc_enc_levels);
	unsigned int all_fps = 0;
	struct mfc_ctx *ctx;
	unsigned long rate;
	u64 hw_load = 0, kbps = 0, load;
	u32 khz;

	lockdep_assert_held(&mdev->hw_lock);

	list_for_each_entry(ctx, &mdev->ctxs, list) {
		u32 mbs = DIV_ROUND_UP(ctx->width, 16) * DIV_ROUND_UP(ctx->height, 16);
		unsigned int fps = ctx->fps ?: MFC_DEFAULT_FPS;

		if (!ctx->active)
			continue;
		hw_load += div_u64((u64)mbs * fps * 100, ctx->ops->load(ctx));
		all_fps += fps;
		kbps += mfc_kbps(ctx);
		if (!ctx->ops->encoder) {
			levels = mfc_levels;
			num = ARRAY_SIZE(mfc_levels);
		}
	}

	for (i = num - 1; ; i--) {
		/* The hardware rests while firmware and driver work */
		u64 idle_us = (u64)all_fps * (MFC_DRIVER_US + levels[i].fw_us);

		load = MFC_MAX_LOAD;
		if (idle_us < USEC_PER_SEC)
			load = div_u64(hw_load * USEC_PER_SEC, USEC_PER_SEC - (u32)idle_us);
		if (!i || load > levels[i].load)
			break;
	}
	khz = levels[i].mfc;
	for (num = 0; kbps > mfc_bit_levels[num].kbps; num++)
		if (num == ARRAY_SIZE(mfc_bit_levels) - 1)
			break;
	khz = max(khz, mfc_bit_levels[num].mfc);
	rate = (rate_khz ?: khz) * 1000UL;
	if (rate == mdev->rate && levels[i].mif == mdev->mif)
		return;

	dev_dbg(mdev->dev, "load %llu MB/s, %llu kbit/s: codec %lu Hz, memory %u kHz\n",
		load, kbps, rate, levels[i].mif);
	mdev->rate = rate;
	mdev->mif = levels[i].mif;
	if (pm_runtime_get_if_active(mdev->dev) > 0) {
		clk_set_rate(mdev->clk, rate);
		gs101_mif_anfordern(GS101_MIF_MFC, mdev->mif);
		pm_runtime_put(mdev->dev);
	}
}

/* ---- instances ---- */

int mfc_inst_open(struct mfc_ctx *ctx)
{
	struct mfc_dev *mdev = ctx->mdev;
	const struct mfc_codec *codec = ctx->codec;
	u32 val;
	int ret;

	ret = mfc_mem_alloc(mdev, &ctx->inst_mem, codec->ctx_size, false);
	if (ret)
		return ret;

	val = mfc_read(mdev, MFC_CODEC_CONTROL);
	val &= ~(MFC_CODEC_CONTROL_OTF | MFC_CODEC_CONTROL_SECURE);
	mfc_write(mdev, MFC_CODEC_CONTROL, val);
	mfc_write(mdev, MFC_CODEC_TYPE, codec->id | MFC_CODEC_TYPE_CLEAR_CTX);
	mfc_write(mdev, MFC_CONTEXT_MEM_ADDR, ctx->inst_mem.daddr);
	mfc_write(mdev, MFC_CONTEXT_MEM_SIZE, codec->ctx_size);

	ret = mfc_cmd(mdev, MFC_H2R_OPEN_INSTANCE);
	if (ret)
		return ret;
	if (mdev->reason != MFC_R2H_OPEN_INSTANCE) {
		dev_err(mdev->dev, "cannot open an instance: reply %u, error %#x\n",
			mdev->reason, mdev->err);
		return -EIO;
	}

	ctx->inst = mfc_read(mdev, MFC_RET_INSTANCE_ID) & MFC_RET_INSTANCE_ID_MASK;
	ctx->inst_codec = codec;
	ctx->inst_open = true;
	ctx->epoch = mdev->epoch;
	mdev->instances++;
	return 0;
}

/* Close the instance; the caller made sure that no job of the context runs */
void mfc_inst_close(struct mfc_ctx *ctx)
{
	struct mfc_dev *mdev = ctx->mdev;

	lockdep_assert_held(&mdev->hw_lock);

	if (ctx->inst_open && ctx->epoch == mdev->epoch && !mfc_hw_get(mdev)) {
		/* the epoch changes if the firmware did not wake up again */
		if (ctx->epoch == mdev->epoch) {
			mfc_write(mdev, MFC_INSTANCE_ID, ctx->inst);
			if (!mfc_cmd(mdev, MFC_H2R_CLOSE_INSTANCE)) {
				if (mdev->reason == MFC_R2H_CLOSE_INSTANCE)
					mdev->instances--;
				else
					mfc_hw_lost(mdev, "cannot close an instance");
			}
		}
		mfc_hw_put(mdev);
	}
	ctx->inst_open = false;
	mfc_mem_free(mdev, &ctx->mv_mem);
	mfc_mem_free(mdev, &ctx->codec_mem);
	mfc_mem_free(mdev, &ctx->inst_mem);
}

/* ---- queues ---- */

/* Take the next OUTPUT buffer; the last one before STOP starts the drain */
struct vb2_v4l2_buffer *mfc_src_take(struct mfc_ctx *ctx)
{
	struct vb2_v4l2_buffer *src;
	unsigned long flags;

	spin_lock_irqsave(&ctx->drain_lock, flags);
	src = v4l2_m2m_src_buf_remove(ctx->fh.m2m_ctx);
	if (src && ctx->drain && src == ctx->last_src) {
		ctx->last_src = NULL;
		ctx->drain_now = true;
	}
	spin_unlock_irqrestore(&ctx->drain_lock, flags);
	return src;
}

/* Hand an empty buffer with the LAST flag to the client */
void mfc_send_last(struct mfc_ctx *ctx)
{
	struct vb2_v4l2_buffer *dst = v4l2_m2m_dst_buf_remove(ctx->fh.m2m_ctx);

	if (!dst) {
		ctx->last_pending = true;
		return;
	}
	ctx->last_pending = false;
	vb2_set_plane_payload(&dst->vb2_buf, 0, 0);
	dst->field = V4L2_FIELD_NONE;
	dst->flags = V4L2_BUF_FLAG_LAST;
	dst->sequence = ctx->sequence;
	v4l2_m2m_buf_done(dst, VB2_BUF_STATE_DONE);
}

void mfc_drain_start(struct mfc_ctx *ctx)
{
	unsigned long flags;

	/* Without streaming there is nothing to drain */
	if (!vb2_is_streaming(mfc_src_vq(ctx)))
		return;

	spin_lock_irqsave(&ctx->drain_lock, flags);
	if (!ctx->drain && !ctx->stopped) {
		ctx->drain = true;
		ctx->last_src = v4l2_m2m_last_src_buf(ctx->fh.m2m_ctx);
		ctx->drain_now = !ctx->last_src;
	}
	spin_unlock_irqrestore(&ctx->drain_lock, flags);
}

void mfc_drain_cancel(struct mfc_ctx *ctx)
{
	unsigned long flags;

	spin_lock_irqsave(&ctx->drain_lock, flags);
	ctx->drain = false;
	ctx->drain_now = false;
	ctx->last_src = NULL;
	spin_unlock_irqrestore(&ctx->drain_lock, flags);
}

/* Everything is out: report the end, and wait for START */
void mfc_drained(struct mfc_ctx *ctx)
{
	static const struct v4l2_event eos = { .type = V4L2_EVENT_EOS };
	unsigned long flags;

	spin_lock_irqsave(&ctx->drain_lock, flags);
	ctx->drain = false;
	ctx->drain_now = false;
	ctx->last_src = NULL;
	ctx->stopped = true;
	spin_unlock_irqrestore(&ctx->drain_lock, flags);

	v4l2_event_queue_fh(&ctx->fh, &eos);
	mfc_send_last(ctx);
}

/* Go on after a drain */
void mfc_restart(struct mfc_ctx *ctx)
{
	unsigned long flags;
	bool stopped;

	spin_lock_irqsave(&ctx->drain_lock, flags);
	stopped = ctx->stopped;
	ctx->stopped = false;
	spin_unlock_irqrestore(&ctx->drain_lock, flags);
	if (stopped)
		vb2_clear_last_buffer_dequeued(mfc_dst_vq(ctx));
}

static int mfc_cmp_u64(const void *a, const void *b)
{
	return cmp_int(*(const u64 *)a, *(const u64 *)b);
}

/*
 * Pictures per second, for the choice of the clocks. The time stamps come in
 * decoding order and may jump: the median of the distances counts, like in
 * Android, and it is only sorted into classes.
 */
void mfc_measure_rate(struct mfc_ctx *ctx, u64 ts)
{
	static const struct {
		u32 us, fps;
	} classes[] = {
		{ 40000, 24 }, { 25000, 30 }, { 12500, 60 }, { 6940, 120 },
		{ 4860, 180 }, { 3125, 240 }, { 0, 480 },
	};
	u64 t[MFC_RATE_PICTURES], us;
	unsigned int i;

	ctx->ts[ctx->num_ts++ % MFC_RATE_PICTURES] = ts;
	if (ctx->num_ts < MFC_RATE_PICTURES)
		return;

	memcpy(t, ctx->ts, sizeof(t));
	sort(t, MFC_RATE_PICTURES, sizeof(*t), mfc_cmp_u64, NULL);
	for (i = 0; i < MFC_RATE_PICTURES - 1; i++)
		t[i] = t[i + 1] - t[i];
	sort(t, MFC_RATE_PICTURES - 1, sizeof(*t), mfc_cmp_u64, NULL);
	us = div_u64(t[(MFC_RATE_PICTURES - 1) / 2], NSEC_PER_USEC);

	for (i = 0; i < ARRAY_SIZE(classes); i++) {
		if (us > classes[i].us) {
			ctx->fps = classes[i].fps;
			break;
		}
	}
}

/* Bytes of a compressed picture */
void mfc_measure_size(struct mfc_ctx *ctx, u32 bytes)
{
	ctx->bytes[ctx->num_bytes++ % MFC_RATE_PICTURES] = bytes;
}

/* Another stream follows */
void mfc_rate_reset(struct mfc_ctx *ctx)
{
	ctx->num_ts = 0;
	ctx->num_bytes = 0;
	ctx->fps = 0;
}

/* Count the context for the clocks, or no longer */
void mfc_ctx_activate(struct mfc_ctx *ctx, bool active)
{
	struct mfc_dev *mdev = ctx->mdev;

	mutex_lock(&mdev->hw_lock);
	ctx->active = active;
	if (!active) {
		/* After a seek the rate stays valid until there is a new one */
		ctx->num_ts = 0;
		mfc_clocks_update(mdev);
	}
	mutex_unlock(&mdev->hw_lock);
}

/* ---- mem2mem ---- */

static void mfc_work(struct work_struct *work)
{
	struct mfc_ctx *ctx = container_of(work, struct mfc_ctx, work);
	struct mfc_dev *mdev = ctx->mdev;
	int ret;

	mutex_lock(&mdev->hw_lock);
	ret = mfc_hw_get(mdev);
	if (!ret) {
		mfc_clocks_update(mdev);
		if (ctx->inst_open && ctx->epoch != mdev->epoch) {
			ctx->inst_open = false;
			ret = -EIO;
		} else {
			ret = ctx->ops->run(ctx);
		}
		mfc_hw_put(mdev);
	}
	/* Do not go on with this instance */
	if (ret)
		ctx->inst_codec = NULL;
	mutex_unlock(&mdev->hw_lock);

	if (ret) {
		dev_err(mdev->dev, "%s stopped: %d\n", ctx->ops->name, ret);
		vb2_queue_error(mfc_src_vq(ctx));
		vb2_queue_error(mfc_dst_vq(ctx));
	}
	v4l2_m2m_job_finish(mdev->m2m, ctx->fh.m2m_ctx);
}

static void mfc_device_run(void *priv)
{
	struct mfc_ctx *ctx = priv;

	queue_work(ctx->mdev->wq, &ctx->work);
}

static int mfc_job_ready(void *priv)
{
	struct mfc_ctx *ctx = priv;

	return ctx->ops->ready(ctx);
}

static const struct v4l2_m2m_ops mfc_m2m_ops = {
	.device_run = mfc_device_run,
	.job_ready = mfc_job_ready,
};

/* ---- open files ---- */

int mfc_ctx_init(struct mfc_ctx *ctx, struct mfc_dev *mdev, struct file *file,
		 const struct mfc_ops *ops,
		 int (*init_ctrls)(struct mfc_ctx *ctx),
		 int (*init_queues)(void *priv, struct vb2_queue *src, struct vb2_queue *dst))
{
	int ret;

	ctx->mdev = mdev;
	ctx->ops = ops;
	mutex_init(&ctx->lock);
	spin_lock_init(&ctx->drain_lock);
	INIT_WORK(&ctx->work, mfc_work);

	v4l2_fh_init(&ctx->fh, video_devdata(file));
	ret = init_ctrls(ctx);
	if (ret)
		goto err;
	ctx->fh.ctrl_handler = &ctx->hdl;
	ret = v4l2_ctrl_handler_setup(&ctx->hdl);
	if (ret)
		goto err;

	ctx->fh.m2m_ctx = v4l2_m2m_ctx_init(mdev->m2m, ctx, init_queues);
	if (IS_ERR(ctx->fh.m2m_ctx)) {
		ret = PTR_ERR(ctx->fh.m2m_ctx);
		goto err;
	}
	/* ops->ready() looks at the queues itself */
	v4l2_m2m_set_src_buffered(ctx->fh.m2m_ctx, true);
	v4l2_m2m_set_dst_buffered(ctx->fh.m2m_ctx, true);

	mutex_lock(&mdev->hw_lock);
	list_add_tail(&ctx->list, &mdev->ctxs);
	mutex_unlock(&mdev->hw_lock);
	v4l2_fh_add(&ctx->fh, file);
	return 0;

err:
	v4l2_ctrl_handler_free(&ctx->hdl);
	v4l2_fh_exit(&ctx->fh);
	mutex_destroy(&ctx->lock);
	return ret;
}

void mfc_ctx_release(struct mfc_ctx *ctx, struct file *file)
{
	struct mfc_dev *mdev = ctx->mdev;

	v4l2_m2m_ctx_release(ctx->fh.m2m_ctx);

	mutex_lock(&mdev->hw_lock);
	list_del(&ctx->list);
	mfc_inst_close(ctx);
	mutex_unlock(&mdev->hw_lock);

	v4l2_fh_del(&ctx->fh, file);
	v4l2_ctrl_handler_free(&ctx->hdl);
	v4l2_fh_exit(&ctx->fh);
	mutex_destroy(&ctx->lock);
}

int mfc_video_register(struct mfc_dev *mdev, struct video_device *vdev, const char *name,
		       const struct v4l2_file_operations *fops,
		       const struct v4l2_ioctl_ops *ioctl_ops)
{
	strscpy(vdev->name, name, sizeof(vdev->name));
	vdev->fops = fops;
	vdev->ioctl_ops = ioctl_ops;
	vdev->release = video_device_release_empty;
	vdev->v4l2_dev = &mdev->v4l2_dev;
	vdev->vfl_dir = VFL_DIR_M2M;
	vdev->device_caps = V4L2_CAP_VIDEO_M2M_MPLANE | V4L2_CAP_STREAMING;
	vdev->lock = &mdev->vlock;
	video_set_drvdata(vdev, mdev);
	return video_register_device(vdev, VFL_TYPE_VIDEO, -1);
}

/* ---- device ---- */

static int mfc_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct mfc_dev *mdev;
	int ret;

	mdev = devm_kzalloc(dev, sizeof(*mdev), GFP_KERNEL);
	if (!mdev)
		return -ENOMEM;
	mdev->dev = dev;
	mutex_init(&mdev->vlock);
	mutex_init(&mdev->hw_lock);
	init_completion(&mdev->done);
	INIT_LIST_HEAD(&mdev->ctxs);
	platform_set_drvdata(pdev, mdev);

	mdev->regs = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(mdev->regs))
		return PTR_ERR(mdev->regs);
	mdev->clk = devm_clk_get(dev, NULL);
	if (IS_ERR(mdev->clk))
		return dev_err_probe(dev, PTR_ERR(mdev->clk), "clock\n");

	mdev->domain = iommu_get_domain_for_dev(dev);
	if (!mdev->domain || !(mdev->domain->type & __IOMMU_DOMAIN_PAGING))
		return dev_err_probe(dev, -ENODEV, "needs a translating IOMMU\n");

	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (ret)
		return ret;
	vb2_dma_contig_set_max_seg_size(dev, DMA_BIT_MASK(32));

	mdev->irq = platform_get_irq(pdev, 0);
	if (mdev->irq < 0)
		return mdev->irq;
	/* Registers are only accessible with power: enabled in runtime resume */
	ret = devm_request_irq(dev, mdev->irq, mfc_irq, IRQF_NO_AUTOEN, dev_name(dev),
			       mdev);
	if (ret)
		return ret;

	mdev->wq = devm_alloc_ordered_workqueue(dev, "gs101-mfc", WQ_HIGHPRI);
	if (!mdev->wq)
		return -ENOMEM;

	ret = mfc_fw_alloc(mdev);
	if (ret)
		return dev_err_probe(dev, ret, "firmware memory\n");

	mdev->rate = mfc_levels[0].mfc * 1000UL;
	mdev->mif = mfc_levels[0].mif;
	pm_runtime_set_autosuspend_delay(dev, MFC_IDLE_MS);
	pm_runtime_use_autosuspend(dev);
	pm_runtime_enable(dev);

	ret = v4l2_device_register(dev, &mdev->v4l2_dev);
	if (ret)
		goto err_pm;
	mdev->m2m = v4l2_m2m_init(&mfc_m2m_ops);
	if (IS_ERR(mdev->m2m)) {
		ret = PTR_ERR(mdev->m2m);
		goto err_v4l2;
	}
	ret = mfc_dec_register(mdev);
	if (ret)
		goto err_m2m;
	ret = mfc_enc_register(mdev);
	if (ret)
		goto err_dec;
	return 0;

err_dec:
	video_unregister_device(&mdev->vdev_dec);
err_m2m:
	v4l2_m2m_release(mdev->m2m);
err_v4l2:
	v4l2_device_unregister(&mdev->v4l2_dev);
err_pm:
	pm_runtime_dont_use_autosuspend(dev);
	pm_runtime_disable(dev);
	mfc_fw_free(mdev);
	return ret;
}

static void mfc_remove(struct platform_device *pdev)
{
	struct mfc_dev *mdev = platform_get_drvdata(pdev);

	video_unregister_device(&mdev->vdev_enc);
	video_unregister_device(&mdev->vdev_dec);
	v4l2_m2m_release(mdev->m2m);
	v4l2_device_unregister(&mdev->v4l2_dev);
	pm_runtime_dont_use_autosuspend(&pdev->dev);
	pm_runtime_disable(&pdev->dev);
	if (!pm_runtime_status_suspended(&pdev->dev)) {
		mfc_runtime_suspend(&pdev->dev);
		pm_runtime_set_suspended(&pdev->dev);
	}
	mfc_fw_free(mdev);
}

static const struct of_device_id mfc_of_match[] = {
	{ .compatible = "google,gs101-mfc" },
	{ }
};
MODULE_DEVICE_TABLE(of, mfc_of_match);

static struct platform_driver mfc_driver = {
	.probe = mfc_probe,
	.remove = mfc_remove,
	.driver = {
		.name = "gs101-mfc",
		.of_match_table = mfc_of_match,
		.pm = pm_ptr(&mfc_pm_ops),
		/* open files refer to the device */
		.suppress_bind_attrs = true,
	},
};
module_platform_driver(mfc_driver);

MODULE_DESCRIPTION("Google gs101 MFC v14 video codec");
MODULE_LICENSE("GPL");
MODULE_FIRMWARE(MFC_FW_NAME);
