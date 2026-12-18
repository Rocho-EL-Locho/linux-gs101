// SPDX-License-Identifier: GPL-2.0-only
/*
 * gs101 PCIe: compatibility layer for Google's bcmdhd on channel 1 (phase C.2,
 * spec docs/superpowers/specs/2026-10-14-pixel6-c2-wlan-bcmdhd-design.md 3.3)
 * and for Google's modem driver cpif on channel 0 (telephony M.1, further down).
 * The six exynos_pcie_* functions that bcmdhd expects from Samsung's pcie-exynos-rc.c,
 * with the same semantics as exynos_pcie_rc_poweron/poweroff:
 * off/on keeps the PCI device (bcmdhd restores its configuration
 * itself); only an endpoint without driver is removed.
 * Plus ASPM L1 / L1 substates as Android's exynos_pcie_rc_set_l1ss() for
 * EP_BCM_WIFI, behind the switch pcie_gs101.l1ss (default 0 = off, like
 * Android's use-l1ss = "false"): plan
 * docs/wlan/2026-11-24-pcie-l1ss-portierungsplan.md.
 *
 * Local for the Pixel 6, not for upstream.
 */
#include <linux/bits.h>
#include <linux/debugfs.h>
#include <linux/delay.h>
#include <linux/exynos-pci-ctrl.h>
#include <linux/exynos-pci-noti.h>
#include <linux/fs.h>
#include <linux/gpio/consumer.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/moduleparam.h>
#include <linux/pci.h>
#include <linux/pm_runtime.h>
#include <linux/regulator/consumer.h>
#include <linux/seq_file.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <linux/uaccess.h>

#include "pcie-gs101.h"

/*
 * The instance per channel; the lock also serialises all on/off calls.
 * Separate so that a stuck link bring-up to the modem does not hold up WLAN.
 */
static struct gs101_pcie_ch {
	struct mutex lock;
	struct gs101_pcie *inst;
} gs101_pcie_chs[GS101_PCIE_KANAELE] = {
	[GS101_PCIE_MODEM_CH] = { .lock = __MUTEX_INITIALIZER(gs101_pcie_chs[GS101_PCIE_MODEM_CH].lock) },
	[GS101_PCIE_WLAN_CH] = { .lock = __MUTEX_INITIALIZER(gs101_pcie_chs[GS101_PCIE_WLAN_CH].lock) },
};

static struct gs101_pcie_ch *gs101_pcie_ch(struct gs101_pcie *p)
{
	return &gs101_pcie_chs[p->k->ch];
}

/* Referenzen mit pci_dev_put() abgeben */
static struct pci_dev *gs101_pcie_rp(struct gs101_pcie *p)
{
	return pci_get_slot(p->pci.pp.bridge->bus, PCI_DEVFN(0, 0));
}

static struct pci_dev *gs101_pcie_ep(struct pci_dev *rp)
{
	return rp && rp->subordinate ? pci_get_slot(rp->subordinate, PCI_DEVFN(0, 0)) : NULL;
}

/*
 * Like Samsung's skip_config: in state "aus" no DBI access to the
 * root port (clocks off → hang), reads return ~0. Check and access
 * under cfg_lock, which gs101_pcie_set_state() also takes - so no
 * access overlaps the transition to "aus". Bus 1: gs101_pcie_child_read/_write.
 */
static int gs101_pcie_own_read(struct pci_bus *bus, unsigned int devfn, int where,
			       int size, u32 *val)
{
	struct gs101_pcie *p = to_gs101_pcie(to_dw_pcie_from_pp(bus->sysdata));
	unsigned long flags;
	int ret;

	raw_spin_lock_irqsave(&p->cfg_lock, flags);
	if (p->state == GS101_PCIE_AN) {
		ret = pci_generic_config_read(bus, devfn, where, size, val);
	} else {
		PCI_SET_ERROR_RESPONSE(val);
		ret = PCIBIOS_DEVICE_NOT_FOUND;
	}
	raw_spin_unlock_irqrestore(&p->cfg_lock, flags);
	return ret;
}

static int gs101_pcie_own_write(struct pci_bus *bus, unsigned int devfn, int where,
				int size, u32 val)
{
	struct gs101_pcie *p = to_gs101_pcie(to_dw_pcie_from_pp(bus->sysdata));
	unsigned long flags;
	int ret = PCIBIOS_DEVICE_NOT_FOUND;

	raw_spin_lock_irqsave(&p->cfg_lock, flags);
	if (p->state == GS101_PCIE_AN)
		ret = pci_generic_config_write(bus, devfn, where, size, val);
	raw_spin_unlock_irqrestore(&p->cfg_lock, flags);
	return ret;
}

static struct pci_ops gs101_pcie_root_ops = {
	.map_bus = dw_pcie_own_conf_map_bus,
	.read = gs101_pcie_own_read,
	.write = gs101_pcie_own_write,
};

/*
 * Bus 1 like Samsung's exynos_pcie_rc_{rd,wr}_other_conf_new: with the link
 * down the access succeeds without effect, reads return 0 (there *val stays
 * untouched; the PCI core pre-set it to 0). bcmdhd switches the link off
 * in its .suspend and only on again in .resume; in between the PCI core
 * reads PMCSR in resume_noirq. With ~0 (DW default) it reports on every
 * wake-up "Unable to change power state from D3hot to D0, device
 * inaccessible"; with 0 it sees D0 as under Android and stays silent; the
 * endpoint is woken by bcmdhd itself afterwards (pci_set_power_state re-reads).
 */
static int gs101_pcie_child_read(struct pci_bus *bus, unsigned int devfn, int where,
				 int size, u32 *val)
{
	struct gs101_pcie *p = to_gs101_pcie(to_dw_pcie_from_pp(bus->sysdata));
	unsigned long flags;
	int ret = PCIBIOS_SUCCESSFUL;

	raw_spin_lock_irqsave(&p->cfg_lock, flags);
	if (p->state == GS101_PCIE_AN)
		ret = p->child_ops->read(bus, devfn, where, size, val);
	else
		*val = 0;
	raw_spin_unlock_irqrestore(&p->cfg_lock, flags);
	return ret;
}

static int gs101_pcie_child_write(struct pci_bus *bus, unsigned int devfn, int where,
				  int size, u32 val)
{
	struct gs101_pcie *p = to_gs101_pcie(to_dw_pcie_from_pp(bus->sysdata));
	unsigned long flags;
	int ret = PCIBIOS_SUCCESSFUL;

	raw_spin_lock_irqsave(&p->cfg_lock, flags);
	if (p->state == GS101_PCIE_AN)
		ret = p->child_ops->write(bus, devfn, where, size, val);
	raw_spin_unlock_irqrestore(&p->cfg_lock, flags);
	return ret;
}

static struct pci_ops gs101_pcie_child_ops = {
	.read = gs101_pcie_child_read,
	.write = gs101_pcie_child_write,
};

void gs101_pcie_rp_sichern(struct gs101_pcie *p)
{
	struct pci_dev *rp = gs101_pcie_rp(p);

	if (!rp)
		return;
	pci_save_state(rp);
	kfree(p->rp_state);
	p->rp_state = pci_store_saved_state(rp);
	pci_dev_put(rp);
}

static void gs101_pcie_restore_rp(struct gs101_pcie *p, struct pci_dev *rp)
{
	if (rp && p->rp_state) {
		pci_load_saved_state(rp, p->rp_state);
		pci_restore_state(rp);
	}
}

static void gs101_pcie_rescan(struct gs101_pcie *p)
{
	pci_lock_rescan_remove();
	pci_rescan_bus(p->pci.pp.bridge->bus);
	pci_unlock_rescan_remove();
}

int exynos_pcie_pm_resume(int ch_num)
{
	struct pci_dev *rp, *ep;
	struct gs101_pcie *p;
	unsigned int act;
	int ret = 0;

	if (gs101_pcie_compat_ch(ch_num))
		return -ENODEV;
	guard(mutex)(&gs101_pcie_chs[ch_num].lock);
	p = gs101_pcie_chs[ch_num].inst;
	if (!p)
		return -ENODEV;
	rp = gs101_pcie_rp(p);
	ep = gs101_pcie_ep(rp);
	act = gs101_pcie_resume_action(READ_ONCE(p->state) == GS101_PCIE_AN, ep);
	if (act & GS101_PCIE_RES_AN) {
		ret = gs101_pcie_bring_up(p);
		if (!ret) {
			p->pm_ons++;
			gs101_pcie_restore_rp(p, rp);
		}
	}
	if (!ret && (act & GS101_PCIE_RES_SCAN))
		gs101_pcie_rescan(p);
	pci_dev_put(ep);
	pci_dev_put(rp);
	return ret;
}
EXPORT_SYMBOL_GPL(exynos_pcie_pm_resume);

static void gs101_pcie_l1ss_ruecknahme(struct gs101_pcie *p, struct pci_dev *ep);

/* Link off, chip stays powered; remove endpoint without driver. Under the channel lock. */
static void gs101_pcie_suspend_locked(struct gs101_pcie *p)
{
	struct pci_dev *rp, *ep;
	unsigned int act;

	rp = gs101_pcie_rp(p);
	ep = gs101_pcie_ep(rp);
	/*
	 * bcmdhd switches L1ss off itself before its link off. On the other
	 * paths (debugfs "aus", rmmod) it is done here, so that the saved root
	 * port contains no ASPM: after bring-up L1ss is off as on Android until
	 * bcmdhd switches it on again.
	 */
	gs101_pcie_l1ss_ruecknahme(p, ep);
	act = gs101_pcie_suspend_action(READ_ONCE(p->state) == GS101_PCIE_AN, ep,
					ep && READ_ONCE(ep->dev.driver));
	if (act & GS101_PCIE_SUS_ENTFERNEN)
		pci_stop_and_remove_bus_device_locked(ep);
	if (act & GS101_PCIE_SUS_AUS) {
		gs101_pcie_rp_sichern(p);
		gs101_pcie_link_off(p);
		p->pm_offs++;
	}
	pci_dev_put(ep);
	pci_dev_put(rp);
}

/* like Samsung's exynos_pcie_rc_poweroff: only the link, WL_REG_ON stays */
void exynos_pcie_pm_suspend(int ch_num)
{
	if (gs101_pcie_compat_ch(ch_num))
		return;
	guard(mutex)(&gs101_pcie_chs[ch_num].lock);
	if (gs101_pcie_chs[ch_num].inst)
		gs101_pcie_suspend_locked(gs101_pcie_chs[ch_num].inst);
}
EXPORT_SYMBOL_GPL(exynos_pcie_pm_suspend);

int gs101_pcie_link_an(int ch_num)
{
	int ret = gs101_pcie_compat_ch(ch_num);
	struct gs101_pcie *p = ret ? NULL : READ_ONCE(gs101_pcie_chs[ch_num].inst);

	return gs101_pcie_link_zustand(ret, p, p && READ_ONCE(p->state) == GS101_PCIE_AN);
}
EXPORT_SYMBOL_GPL(gs101_pcie_link_an);

/*
 * For bcmdhd's dhd_wlan_power(): on = WL_REG_ON on (link follows with
 * pm_resume); off = link off like pm_suspend, then WL_REG_ON off - the
 * firmware is gone afterwards, the endpoint without driver removed.
 */
int gs101_pcie_wlan_power(int ch_num, int on)
{
	struct gs101_pcie *p;

	if (ch_num != GS101_PCIE_WLAN_CH)
		return -ENODEV;
	guard(mutex)(&gs101_pcie_chs[ch_num].lock);
	p = gs101_pcie_chs[ch_num].inst;
	if (!p)
		return -ENODEV;
	if (on)
		return gs101_pcie_chip_power(p, true);
	gs101_pcie_suspend_locked(p);
	return gs101_pcie_chip_power(p, false);
}
EXPORT_SYMBOL_GPL(gs101_pcie_wlan_power);

/*
 * ASPM L1 / L1 substates (plan 1.3-1.6). Switch l1ss: 0 = as before (no
 * register is touched, returns 0), 1 = as on Android. The block mask is
 * updated in both cases so that debugfs shows bcmdhd's calls and enabling
 * it at runtime finds the correct state.
 */
static bool gs101_pcie_l1ss;

bool gs101_pcie_l1ss_schalter(void)
{
	return READ_ONCE(gs101_pcie_l1ss);
}

struct gs101_pcie_l1ss_ctx {
	struct gs101_pcie *p;
	struct pci_dev *ep;
};

/* RC via DBI like Android's rd/wr_own_conf, EP via the bus; link is up (pm_lock) */
static int gs101_pcie_l1ss_rd(void *data, bool ep, u32 off, u32 *val)
{
	struct gs101_pcie_l1ss_ctx *c = data;

	if (ep)
		return pcibios_err_to_errno(pci_read_config_dword(c->ep, off, val));
	*val = dw_pcie_readl_dbi(&c->p->pci, off);
	return 0;
}

static int gs101_pcie_l1ss_wr(void *data, bool ep, u32 off, u32 val)
{
	struct gs101_pcie_l1ss_ctx *c = data;

	if (ep)
		return pcibios_err_to_errno(pci_write_config_dword(c->ep, off, val));
	dw_pcie_writel_dbi(&c->p->pci, off, val);
	return 0;
}

static const struct gs101_pcie_cfg_io gs101_pcie_l1ss_io = {
	.rd = gs101_pcie_l1ss_rd,
	.wr = gs101_pcie_l1ss_wr,
};

/*
 * Android writes to fixed offsets; here checked against the capability lists
 * first. For the modem Android searches those of the endpoint (@basen, see cfg_op).
 */
static int gs101_pcie_l1ss_offsets(struct gs101_pcie *p, struct pci_dev *ep,
				   u32 basen[GS101_PCIE_CFG_BASEN])
{
	u32 rc_exp = dw_pcie_find_capability(&p->pci, PCI_CAP_ID_EXP);
	u32 rc_l1ss = dw_pcie_find_ext_capability(&p->pci, PCI_EXT_CAP_ID_L1SS);
	u32 ep_ltr = pci_find_ext_capability(ep, PCI_EXT_CAP_ID_LTR);
	u32 ep_l1ss = pci_find_ext_capability(ep, PCI_EXT_CAP_ID_L1SS);

	basen[GS101_PCIE_CFG_EP_EXP] = ep->pcie_cap;
	basen[GS101_PCIE_CFG_EP_L1SS] = ep_l1ss;
	if (p->k->modem ? rc_exp == GS101_PCIE_RC_EXP_CAP && rc_l1ss == GS101_PCIE_RC_L1SS_CAP &&
			  ep->pcie_cap == GS101_PCIE_RC_EXP_CAP && ep_l1ss :
			  gs101_pcie_l1ss_offsets_ok(rc_exp, rc_l1ss, ep->pcie_cap, ep_ltr, ep_l1ss))
		return 0;
	dev_err(p->dev, "L1ss: Capabilities nicht an Androids Offsets (RC EXP 0x%x L1SS 0x%x, EP EXP 0x%x LTR 0x%x L1SS 0x%x), abgelehnt\n",
		rc_exp, rc_l1ss, ep->pcie_cap, ep_ltr, ep_l1ss);
	return -ENXIO;
}

/*
 * Watchdog (plan step 3): if ASPM bits are set in LNKCTL without this
 * layer having set them, the ASPM core or someone else was at work -
 * report and keep L1ss blocked until the link is brought up again.
 */
static bool gs101_pcie_l1ss_waechter(struct gs101_pcie *p, struct pci_dev *ep)
{
	u32 rc, epv = 0;

	if (p->l1ss_an)
		return p->l1ss_fremd;
	rc = dw_pcie_readl_dbi(&p->pci, GS101_PCIE_RC_EXP_CAP + PCI_EXP_LNKCTL);
	pci_read_config_dword(ep, ep->pcie_cap + PCI_EXP_LNKCTL, &epv);
	if (!((rc | epv) & PCI_EXP_LNKCTL_ASPMC))
		return p->l1ss_fremd;
	if (!p->l1ss_fremd)
		dev_err(p->dev, "L1ss: ASPM steht schon in LNKCTL (RC 0x%04x, EP 0x%04x), nicht von l1ss_ctrl gesetzt – ASPM-Kern aktiv? L1ss gesperrt\n",
			rc & 0xffff, epv & 0xffff);
	p->l1ss_fremd = true;
	return true;
}

/* Power-on sequence (Android set_l1ss, enable, mask 0). Under the channel lock, link up, @ep present. */
static int gs101_pcie_l1ss_einschalten(struct gs101_pcie *p, struct pci_dev *ep)
{
	struct gs101_pcie_l1ss_ctx c = { p, ep };
	u32 basen[GS101_PCIE_CFG_BASEN] = {};
	int ret;

	if (!p->l1ss_link) {
		dev_warn_ratelimited(p->dev, "L1ss: Link ohne L1ss-Vorbereitung aufgebaut – erst Link aus/an\n");
		return -EAGAIN;
	}
	ret = gs101_pcie_l1ss_offsets(p, ep, basen);
	if (ret)
		return ret;
	if (gs101_pcie_l1ss_waechter(p, ep))
		return -EPERM;
	p->l1ss_an = true;	/* from now on bits may be set, even if the sequence aborts */
	p->l1ss_ein++;
	ret = gs101_pcie_cfg_run(p->k->l1ss_ein, &gs101_pcie_l1ss_io, &c, true, basen);
	if (ret)
		dev_err(p->dev, "L1ss: Einschaltfolge abgebrochen (%d)\n", ret);
	return ret;
}

/* Power-off sequence, if enabled; the block mask stays. Under the channel lock. */
static void gs101_pcie_l1ss_ruecknahme(struct gs101_pcie *p, struct pci_dev *ep)
{
	struct gs101_pcie_l1ss_ctx c = { p, ep };
	u32 basen[GS101_PCIE_CFG_BASEN] = {};
	int ret;

	if (!p->l1ss_an || READ_ONCE(p->state) != GS101_PCIE_AN)
		return;
	p->l1ss_ausg++;
	if (ep && gs101_pcie_l1ss_offsets(p, ep, basen))
		ep = NULL;	/* endpoint does not answer: at least the root port */
	ret = gs101_pcie_cfg_run(p->k->l1ss_aus, &gs101_pcie_l1ss_io, &c, !!ep, basen);
	if (ret)
		dev_err(p->dev, "L1ss: Ausschaltfolge abgebrochen (%d)\n", ret);
	p->l1ss_an = false;
}

/*
 * Android exynos_pcie_l1_exit (:3774-3826): only with a clear block mask
 * pull the link out of L1 by software, wait up to 300 × 10 µs for L0, back to
 * hardware mode. Instead of Android's own spinlock, cfg_lock: it also
 * pins the state "an" (ELBI without clock would hang). bcmdhd does not
 * call this function in our build.
 */
#define GS101_PCIE_L1_EXIT_TRIES	300	/* MAX_L1_EXIT_TIMEOUT */

int exynos_pcie_l1_exit(int ch_num)
{
	struct gs101_pcie *p;
	void __iomem *elbi;
	unsigned long flags;
	unsigned int count = 0;
	u32 val = 0;
	int ret = 0;

	if (ch_num != GS101_PCIE_WLAN_CH)	/* Android: nur EP_BCM_WIFI */
		return -ENODEV;
	p = READ_ONCE(gs101_pcie_chs[ch_num].inst);
	if (!gs101_pcie_l1ss_schalter() || !p)
		return 0;
	elbi = p->base[GS101_PCIE_RG_ELBI];

	raw_spin_lock_irqsave(&p->cfg_lock, flags);
	if (p->state == GS101_PCIE_AN && !READ_ONCE(p->l1ss_maske)) {
		writel(1, elbi + ELBI_APP_REQ_EXIT_L1);
		val = readl(elbi + ELBI_APP_REQ_EXIT_L1_MODE);
		writel(val & ~APP_REQ_EXIT_L1_MODE, elbi + ELBI_APP_REQ_EXIT_L1_MODE);

		while (count < GS101_PCIE_L1_EXIT_TRIES) {
			val = readl(elbi + ELBI_RDLH_LINKUP) & GS101_LTSSM_MASK;
			if (val == GS101_LTSSM_L0)
				break;
			count++;
			udelay(10);
		}
		if (count >= GS101_PCIE_L1_EXIT_TRIES)
			ret = -EPIPE;

		val = readl(elbi + ELBI_APP_REQ_EXIT_L1_MODE);
		writel(val | APP_REQ_EXIT_L1_MODE, elbi + ELBI_APP_REQ_EXIT_L1_MODE);
		writel(0, elbi + ELBI_APP_REQ_EXIT_L1);
	}
	raw_spin_unlock_irqrestore(&p->cfg_lock, flags);
	if (ret)
		dev_err(p->dev, "l1_exit: kein L0 (LTSSM 0x%02x nach %u Versuchen)\n", val, count);
	return ret;
}
EXPORT_SYMBOL_GPL(exynos_pcie_l1_exit);

/*
 * Android exynos_pcie_rc_l1ss_ctrl/exynos_pcie_rc_set_l1ss (:3828-4282).
 * Return values as there: -1 with link down (mask only), 0 otherwise; in
 * addition an error if the power-on sequence is rejected. Lock: the channel's
 * instead of Android's conf_lock - all callers run in process context, and
 * the link cannot go down or up underneath it.
 */
int exynos_pcie_rc_l1ss_ctrl(int enable, int id, int ch_num)
{
	enum gs101_pcie_l1ss_tun tun;
	struct pci_dev *rp, *ep;
	struct gs101_pcie *p;
	int ret = 0;

	if (gs101_pcie_compat_ch(ch_num))
		return -ENODEV;
	guard(mutex)(&gs101_pcie_chs[ch_num].lock);
	p = gs101_pcie_chs[ch_num].inst;
	if (!p)
		return 0;
	rp = gs101_pcie_rp(p);
	ep = gs101_pcie_ep(rp);
	tun = gs101_pcie_l1ss_step(&p->l1ss_maske, enable, id,
				   READ_ONCE(p->state) == GS101_PCIE_AN && ep);
	if (gs101_pcie_l1ss_schalter()) {
		switch (tun) {
		case GS101_PCIE_L1SS_AN:
			ret = gs101_pcie_l1ss_einschalten(p, ep);
			break;
		case GS101_PCIE_L1SS_AUS:
			gs101_pcie_l1ss_ruecknahme(p, ep);
			break;
		case GS101_PCIE_L1SS_SPAETER:
			ret = -1;
			break;
		case GS101_PCIE_L1SS_NICHTS:
			break;
		}
	}
	pci_dev_put(ep);
	pci_dev_put(rp);
	return ret;
}
EXPORT_SYMBOL_GPL(exynos_pcie_rc_l1ss_ctrl);

/*
 * Runtime kill switch: 1 → 0 reverts an active power-on sequence
 * and blocks; 0 → 1 takes effect only at the next link bring-up (I/A, LNKCAP,
 * L1SS capability of the RC) and with the next enable by bcmdhd.
 */
static int gs101_pcie_l1ss_param_set(const char *val, const struct kernel_param *kp)
{
	struct pci_dev *rp, *ep;
	struct gs101_pcie *p;
	bool neu;
	int ret, ch;

	ret = kstrtobool(val, &neu);
	if (ret)
		return ret;
	/* switch first: an enable that already holds the lock reverts the loop */
	WRITE_ONCE(gs101_pcie_l1ss, neu);
	for (ch = 0; !neu && ch < GS101_PCIE_KANAELE; ch++) {
		guard(mutex)(&gs101_pcie_chs[ch].lock);
		p = gs101_pcie_chs[ch].inst;
		if (!p)
			continue;
		rp = gs101_pcie_rp(p);
		ep = gs101_pcie_ep(rp);
		gs101_pcie_l1ss_ruecknahme(p, ep);
		pci_dev_put(ep);
		pci_dev_put(rp);
	}
	return 0;
}

static const struct kernel_param_ops gs101_pcie_l1ss_param_ops = {
	.set = gs101_pcie_l1ss_param_set,
	.get = param_get_bool,
};
module_param_cb(l1ss, &gs101_pcie_l1ss_param_ops, &gs101_pcie_l1ss, 0644);
MODULE_PARM_DESC(l1ss, "ASPM L1/L1-Substates an WLAN und Modem wie Android (0 = aus, Vorgabe)");

/*
 * As on Android via the endpoint in reg->user to the channel. Without the
 * channel lock: cpif registers in the probe of its PCI driver, which the scan
 * calls after link bring-up. The instance lives as long as its endpoint exists.
 */
static struct gs101_pcie *gs101_pcie_von_user(struct exynos_pcie_register_event *reg)
{
	struct pci_dev *ep = reg ? reg->user : NULL;

	return ep ? to_gs101_pcie(to_dw_pcie_from_pp(ep->bus->sysdata)) : NULL;
}

int exynos_pcie_register_event(struct exynos_pcie_register_event *reg)
{
	struct gs101_pcie *p = gs101_pcie_von_user(reg);

	if (!p)
		return -ENODEV;
	guard(mutex)(&p->event_mutex);
	return gs101_pcie_event_set(&p->event_sub, reg);
}
EXPORT_SYMBOL_GPL(exynos_pcie_register_event);

int exynos_pcie_deregister_event(struct exynos_pcie_register_event *reg)
{
	struct gs101_pcie *p = gs101_pcie_von_user(reg);

	if (!p)
		return -ENODEV;
	guard(mutex)(&p->event_mutex);
	return gs101_pcie_event_clear(&p->event_sub, reg);
}
EXPORT_SYMBOL_GPL(exynos_pcie_deregister_event);

void gs101_pcie_event_raise(struct gs101_pcie *p, u32 event)
{
	unsigned long flags;

	/* Modem: one fault, one report ("already in recovery") until the next bring-up */
	if (p->k->modem) {
		if (READ_ONCE(p->linkdown) || READ_ONCE(p->cto))
			return;
		if (event == EXYNOS_PCIE_EVENT_CPL_TIMEOUT)
			WRITE_ONCE(p->cto, true);
		else
			WRITE_ONCE(p->linkdown, true);
	}

	spin_lock_irqsave(&p->event_lock, flags);
	p->event_pending |= event;
	spin_unlock_irqrestore(&p->event_lock, flags);
	schedule_work(&p->event_work);
}

/* callback outside the IRQ; event_mutex holds off a concurrent unsubscribe */
static void gs101_pcie_event_work(struct work_struct *w)
{
	struct gs101_pcie *p = container_of(w, struct gs101_pcie, event_work);
	struct exynos_pcie_register_event *sub;
	unsigned long flags;
	u32 ev, bit;

	spin_lock_irqsave(&p->event_lock, flags);
	ev = p->event_pending;
	p->event_pending = 0;
	spin_unlock_irqrestore(&p->event_lock, flags);

	guard(mutex)(&p->event_mutex);
	sub = p->event_sub;
	for (bit = EXYNOS_PCIE_EVENT_LINKDOWN; bit <= EXYNOS_PCIE_EVENT_LINKDOWN_RECOVERY_FAIL;
	     bit <<= 1) {
		if (!(ev & bit) || !gs101_pcie_event_wanted(sub, bit))
			continue;
		sub->notify.event = bit;
		sub->notify.user = sub->user;
		sub->callback(&sub->notify);
	}
}

static int gs101_pcie_wlan_show(struct seq_file *s, void *data)
{
	struct gs101_pcie *p = s->private;
	struct pci_dev *rp, *ep;

	guard(mutex)(&gs101_pcie_ch(p)->lock);
	if (gs101_pcie_ch(p)->inst != p) {	/* remove in progress: do not touch the bus anymore */
		seq_puts(s, "Zustand    abgemeldet\n");
		return 0;
	}
	rp = gs101_pcie_rp(p);
	ep = gs101_pcie_ep(rp);
	seq_printf(s, "Zustand    %s\n", READ_ONCE(p->state) == GS101_PCIE_AN ? "an" : "aus");
	seq_printf(s, "Chip       %s\n", p->chip_on ? "versorgt" : "stromlos");
	seq_printf(s, "Endgerät   %s\n",
		   !ep ? "keins" : ep->dev.driver ? ep->dev.driver->name : "ohne Treiber");
	seq_printf(s, "An/Aus     %u/%u\n", p->pm_ons, p->pm_offs);
	scoped_guard(mutex, &p->event_mutex)
		seq_printf(s, "Abonnent   %s\n", p->event_sub ? "ja" : "nein");
	pci_dev_put(ep);
	pci_dev_put(rp);
	return 0;
}

static int gs101_pcie_wlan_open(struct inode *inode, struct file *file)
{
	return single_open(file, gs101_pcie_wlan_show, inode->i_private);
}

static ssize_t gs101_pcie_wlan_write(struct file *file, const char __user *ubuf,
				     size_t len, loff_t *ppos)
{
	char buf[12];
	int ret;

	if (len >= sizeof(buf))
		return -EINVAL;
	if (copy_from_user(buf, ubuf, len))
		return -EFAULT;
	buf[len] = '\0';
	if (sysfs_streq(buf, "aus")) {
		exynos_pcie_pm_suspend(GS101_PCIE_WLAN_CH);
	} else if (sysfs_streq(buf, "chip-aus")) {
		ret = gs101_pcie_wlan_power(GS101_PCIE_WLAN_CH, 0);
		if (ret)
			return ret;
	} else if (sysfs_streq(buf, "chip-an")) {
		ret = gs101_pcie_wlan_power(GS101_PCIE_WLAN_CH, 1);
		if (ret)
			return ret;
	} else if (sysfs_streq(buf, "an")) {
		ret = exynos_pcie_pm_resume(GS101_PCIE_WLAN_CH);
		if (ret)
			return ret;
	} else {
		return -EINVAL;
	}
	return len;
}

static const struct file_operations gs101_pcie_wlan_fops = {
	.owner = THIS_MODULE,
	.open = gs101_pcie_wlan_open,
	.read = seq_read,
	.llseek = seq_lseek,
	.release = single_release,
	.write = gs101_pcie_wlan_write,
};

/*
 * Diagnostics and manual switch (Android: sysfs l12_state, PCS PM_POWER_STATE,
 * history buffer). First ELBI/PCS, then DBI (does not wake the link:
 * DBI_L1_EXIT_DISABLE), finally the endpoint - its config access pulls the
 * link out of L1, so the PCS state above is the one before the read.
 */
#define PCS_PM_POWER_STATE		0x188
#define ELBI_HISTORY_REG(x)		(0xc0c + (x) * 4)
#define GS101_PCIE_HISTORY_N		32

static int gs101_pcie_l1ss_show(struct seq_file *s, void *data)
{
	struct gs101_pcie *p = s->private;
	struct pci_dev *rp, *ep;
	u32 v, v2;
	int i;

	guard(mutex)(&gs101_pcie_ch(p)->lock);
	if (gs101_pcie_ch(p)->inst != p) {
		seq_puts(s, "Zustand      abgemeldet\n");
		return 0;
	}
	seq_printf(s, "Schalter     %d, Link %s L1ss aufgebaut%s\n", gs101_pcie_l1ss_schalter(),
		   p->l1ss_link ? "für" : "ohne", p->ia_ok ? "" : ", I/A fehlt im DT");
	seq_printf(s, "Zustand      %s%s\n", p->l1ss_an ? "an" : "aus",
		   p->l1ss_fremd ? ", gesperrt (fremdes ASPM in LNKCTL)" : "");
	seq_printf(s, "Sperrmaske   0x%08x%s\n", p->l1ss_maske,
		   p->l1ss_maske & PCIE_L1SS_CTRL_WIFI ? " WIFI" : "");
	seq_printf(s, "Folgen       ein %u, aus %u\n", p->l1ss_ein, p->l1ss_ausg);
	if (READ_ONCE(p->state) != GS101_PCIE_AN) {
		seq_puts(s, "Link         aus: Register nicht gelesen\n");
		return 0;
	}
	v = readl(p->base[GS101_PCIE_RG_PCS] + PCS_PM_POWER_STATE);
	seq_printf(s, "PCS-Zustand  %u %s (0x%08x)\n", v & 0x7, gs101_pcie_pm_state_name(v), v);
	v = readl(p->base[GS101_PCIE_RG_ELBI] + ELBI_RDLH_LINKUP) & GS101_LTSSM_MASK;
	seq_printf(s, "LTSSM        0x%02x %s\n", v, gs101_pcie_ltssm_name(v));
	v = readl(p->base[GS101_PCIE_RG_ELBI] + ELBI_STATE_HISTORY_CHECK);
	seq_printf(s, "Verlauf      %s (0x%08x), jüngster Eintrag zuerst\n",
		   p->l1ss_link ? "an" : "nicht eingeschaltet", v);
	for (i = GS101_PCIE_HISTORY_N - 1; p->l1ss_link && i >= 0; i--) {
		v = readl(p->base[GS101_PCIE_RG_ELBI] + ELBI_HISTORY_REG(i));
		seq_printf(s, "  [%2d] LTSSM 0x%02x %-16s L1sub 0x%x D 0x%x\n", i, (v >> 16) & 0x3f,
			   gs101_pcie_ltssm_name(v >> 16), v & 0x7, (v >> 8) & 0x7);
	}
	i = dw_pcie_find_capability(&p->pci, PCI_CAP_ID_EXP);
	seq_printf(s, "RC LNKCAP    0x%08x  LNKCTL 0x%04x  DEVCTL2 0x%04x\n",
		   dw_pcie_readl_dbi(&p->pci, i + PCI_EXP_LNKCAP),
		   dw_pcie_readw_dbi(&p->pci, i + PCI_EXP_LNKCTL),
		   dw_pcie_readw_dbi(&p->pci, i + PCI_EXP_DEVCTL2));
	i = dw_pcie_find_ext_capability(&p->pci, PCI_EXT_CAP_ID_L1SS);
	if (i)
		seq_printf(s, "RC L1SS      Cap 0x%08x  CTL1 0x%08x  CTL2 0x%08x  (bei 0x%x)\n",
			   dw_pcie_readl_dbi(&p->pci, i + PCI_L1SS_CAP),
			   dw_pcie_readl_dbi(&p->pci, i + PCI_L1SS_CTL1),
			   dw_pcie_readl_dbi(&p->pci, i + PCI_L1SS_CTL2), i);
	seq_printf(s, "RC 0xB44     0x%08x\n", dw_pcie_readl_dbi(&p->pci, 0xb44));

	rp = gs101_pcie_rp(p);
	ep = gs101_pcie_ep(rp);
	if (ep) {
		u16 lnkctl = 0, devctl2 = 0;

		pcie_capability_read_word(ep, PCI_EXP_LNKCTL, &lnkctl);
		pcie_capability_read_word(ep, PCI_EXP_DEVCTL2, &devctl2);
		seq_printf(s, "EP EXP       bei 0x%x  LNKCTL 0x%04x  DEVCTL2 0x%04x\n", ep->pcie_cap,
			   lnkctl, devctl2);
		i = pci_find_ext_capability(ep, PCI_EXT_CAP_ID_L1SS);
		if (i) {
			pci_read_config_dword(ep, i + PCI_L1SS_CTL1, &v);
			pci_read_config_dword(ep, i + PCI_L1SS_CTL2, &v2);
			seq_printf(s, "EP L1SS      CTL1 0x%08x  CTL2 0x%08x  (bei 0x%x)\n", v, v2, i);
		}
		i = pci_find_ext_capability(ep, PCI_EXT_CAP_ID_LTR);
		if (i) {
			pci_read_config_dword(ep, i + PCI_LTR_MAX_SNOOP_LAT, &v);
			seq_printf(s, "EP LTR       0x%08x  (bei 0x%x)\n", v, i);
		}
	} else {
		seq_puts(s, "EP           keins\n");
	}
	pci_dev_put(ep);
	pci_dev_put(rp);
	return 0;
}

static int gs101_pcie_l1ss_open(struct inode *inode, struct file *file)
{
	return single_open(file, gs101_pcie_l1ss_show, inode->i_private);
}

/* "an"/"aus" like Android's l12_state (blocker TEST); "exit" triggers exynos_pcie_l1_exit */
static ssize_t gs101_pcie_l1ss_write(struct file *file, const char __user *ubuf,
				     size_t len, loff_t *ppos)
{
	struct gs101_pcie *p = ((struct seq_file *)file->private_data)->private;
	char buf[12];
	int ret;

	if (len >= sizeof(buf))
		return -EINVAL;
	if (copy_from_user(buf, ubuf, len))
		return -EFAULT;
	buf[len] = '\0';
	if (!gs101_pcie_l1ss_schalter())
		return -EACCES;		/* Schalter aus: abgelehnt */
	if (sysfs_streq(buf, "an"))
		ret = exynos_pcie_rc_l1ss_ctrl(1, PCIE_L1SS_CTRL_TEST, p->k->ch);
	else if (sysfs_streq(buf, "aus"))
		ret = exynos_pcie_rc_l1ss_ctrl(0, PCIE_L1SS_CTRL_TEST, p->k->ch);
	else if (sysfs_streq(buf, "exit"))
		ret = exynos_pcie_l1_exit(p->k->ch);
	else
		return -EINVAL;
	if (ret == -1)			/* Android: link down, only mask kept */
		return -ENOLINK;
	return ret ? ret : len;
}

static const struct file_operations gs101_pcie_l1ss_fops = {
	.owner = THIS_MODULE,
	.open = gs101_pcie_l1ss_open,
	.read = seq_read,
	.llseek = seq_lseek,
	.release = single_release,
	.write = gs101_pcie_l1ss_write,
};

/*
 * In its boot loader the modem reports class 0 ("not defined"); the PCI core
 * assigns no addresses to such devices (pdev_resources_assignable). Hence
 * the scan in single steps, in between it gets a class. Android instead
 * rearranges the resources by hand in cpif.
 */
static void gs101_pcie_modem_scan(struct gs101_pcie *p)
{
	struct pci_bus *bus = p->pci.pp.bridge->bus;
	struct pci_dev *rp, *ep;

	pci_lock_rescan_remove();
	pci_scan_child_bus(bus);
	rp = gs101_pcie_rp(p);
	ep = gs101_pcie_ep(rp);
	if (ep && ep->class >> 8 == PCI_CLASS_NOT_DEFINED)
		ep->class = PCI_CLASS_COMMUNICATION_OTHER << 8;
	/*
	 * After system sleep the link is down until cpif brings it up. Without
	 * this 0 the PCI core waits 1 s for it at wake-up and then declares
	 * the modem permanently disconnected (all accesses return ~0).
	 */
	if (ep)
		ep->d3cold_delay = 0;
	pci_dev_put(ep);
	pci_dev_put(rp);
	pci_assign_unassigned_bus_resources(bus);
	pci_bus_add_devices(bus);
	pci_unlock_rescan_remove();
}

/*
 * Modem (channel 0): the functions that Google's cpif uses from pcie-exynos-rc.c.
 * The link is only up while data flows: cpif switches it with
 * poweron/poweroff, controlled by the wake lines between AP and modem.
 * Unlike with bcmdhd, the endpoint stays even without driver.
 */
static struct gs101_pcie *gs101_pcie_modem_inst(int ch_num)
{
	return ch_num == GS101_PCIE_MODEM_CH ? READ_ONCE(gs101_pcie_chs[ch_num].inst) : NULL;
}

/*
 * For cpif: modem is being switched on (@an) or off. While it runs, the
 * PHY rails stay on even without link, as on Android (fast bring-up).
 */
int gs101_pcie_modem_schienen(int ch_num, bool an)
{
	struct gs101_pcie *p;
	int ret = 0;

	if (ch_num != GS101_PCIE_MODEM_CH)
		return -EINVAL;
	guard(mutex)(&gs101_pcie_chs[ch_num].lock);
	p = gs101_pcie_chs[ch_num].inst;
	if (!p)
		return -ENODEV;
	if (an == p->schienen)
		return 0;
	if (an) {
		ret = regulator_enable(p->vdd18);
		if (!ret) {
			ret = regulator_enable(p->vdd085);
			if (ret)
				regulator_disable(p->vdd18);
		}
	} else {
		regulator_disable(p->vdd085);
		regulator_disable(p->vdd18);
	}
	if (!ret)
		p->schienen = an;
	return ret;
}
EXPORT_SYMBOL_GPL(gs101_pcie_modem_schienen);

int exynos_pcie_poweron(int ch_num, int spd)
{
	struct pci_dev *rp, *ep;
	struct gs101_pcie *p;
	bool scan;
	int ret;

	if (ch_num != GS101_PCIE_MODEM_CH || spd < 1 || spd > 3)
		return -EINVAL;
	scoped_guard(mutex, &gs101_pcie_chs[ch_num].lock) {
		p = gs101_pcie_chs[ch_num].inst;
		if (!p)
			return -ENODEV;
		/* after a fault first tear down cleanly, otherwise as on Android: already up → done */
		if (READ_ONCE(p->linkdown) || READ_ONCE(p->cto))
			gs101_pcie_link_off(p);
		else if (READ_ONCE(p->state) == GS101_PCIE_AN)
			return 0;
		p->pci.max_link_speed = spd;
		ret = gs101_pcie_bring_up(p);
		if (ret)
			return ret;
		WRITE_ONCE(p->linkdown, false);
		WRITE_ONCE(p->cto, false);
		p->pm_ons++;
		rp = gs101_pcie_rp(p);
		ep = gs101_pcie_ep(rp);
		gs101_pcie_restore_rp(p, rp);
		scan = !ep;
		pci_dev_put(ep);
		pci_dev_put(rp);
	}
	/* without the lock: the scan calls cpif's probe, which calls us again */
	if (scan)
		gs101_pcie_modem_scan(p);
	return 0;
}
EXPORT_SYMBOL_GPL(exynos_pcie_poweron);

void exynos_pcie_poweroff(int ch_num)
{
	struct pci_dev *rp, *ep;
	struct gs101_pcie *p;

	if (ch_num != GS101_PCIE_MODEM_CH)
		return;
	guard(mutex)(&gs101_pcie_chs[ch_num].lock);
	p = gs101_pcie_chs[ch_num].inst;
	if (!p || READ_ONCE(p->state) != GS101_PCIE_AN)
		return;
	rp = gs101_pcie_rp(p);
	ep = gs101_pcie_ep(rp);
	/* dead link (modem crashed): only the root port, else rp_sichern would save its ASPM too */
	gs101_pcie_l1ss_ruecknahme(p, exynos_pcie_rc_chk_link_status(ch_num) ? ep : NULL);
	gs101_pcie_rp_sichern(p);
	gs101_pcie_link_off(p);
	p->pm_offs++;
	pci_dev_put(ep);
	pci_dev_put(rp);
}
EXPORT_SYMBOL_GPL(exynos_pcie_poweroff);

/* 1 = link up. Also from interrupt context (cpif before every doorbell) */
int exynos_pcie_rc_chk_link_status(int ch_num)
{
	struct gs101_pcie *p = gs101_pcie_modem_inst(ch_num);
	unsigned long flags;
	int ret = 0;

	if (!p || READ_ONCE(p->cto))
		return 0;
	raw_spin_lock_irqsave(&p->cfg_lock, flags);
	if (p->state == GS101_PCIE_AN)
		ret = gs101_pcie_ltssm_up(readl(p->base[GS101_PCIE_RG_ELBI] + ELBI_RDLH_LINKUP) &
					  GS101_LTSSM_MASK);
	raw_spin_unlock_irqrestore(&p->cfg_lock, flags);
	return ret;
}
EXPORT_SYMBOL_GPL(exynos_pcie_rc_chk_link_status);

bool exynos_pcie_rc_get_sudden_linkdown_state(int ch_num)
{
	struct gs101_pcie *p = gs101_pcie_modem_inst(ch_num);

	return p && READ_ONCE(p->linkdown);
}
EXPORT_SYMBOL_GPL(exynos_pcie_rc_get_sudden_linkdown_state);

void exynos_pcie_rc_set_sudden_linkdown_state(int ch_num, bool recovery)
{
	struct gs101_pcie *p = gs101_pcie_modem_inst(ch_num);

	if (p)
		WRITE_ONCE(p->linkdown, recovery);
}
EXPORT_SYMBOL_GPL(exynos_pcie_rc_set_sudden_linkdown_state);

bool exynos_pcie_rc_get_cpl_timeout_state(int ch_num)
{
	struct gs101_pcie *p = gs101_pcie_modem_inst(ch_num);

	return p && READ_ONCE(p->cto);
}
EXPORT_SYMBOL_GPL(exynos_pcie_rc_get_cpl_timeout_state);

void exynos_pcie_rc_set_cpl_timeout_state(int ch_num, bool recovery)
{
	struct gs101_pcie *p = gs101_pcie_modem_inst(ch_num);

	if (p)
		WRITE_ONCE(p->cto, recovery);
}
EXPORT_SYMBOL_GPL(exynos_pcie_rc_set_cpl_timeout_state);

/* cpif declared the link dead (doorbell reads ~0): treat like a link down */
void exynos_pcie_rc_force_linkdown_work(int ch_num)
{
	struct gs101_pcie *p = gs101_pcie_modem_inst(ch_num);

	if (p)
		gs101_pcie_event_raise(p, EXYNOS_PCIE_EVENT_LINKDOWN);
}
EXPORT_SYMBOL_GPL(exynos_pcie_rc_force_linkdown_work);

void exynos_pcie_set_perst_gpio(int ch_num, bool on)
{
	struct gs101_pcie *p = gs101_pcie_modem_inst(ch_num);

	if (p)
		gpiod_set_value_cansleep(p->perst, !on);	/* @on: Pegel high = Reset frei */
}
EXPORT_SYMBOL_GPL(exynos_pcie_set_perst_gpio);

void exynos_pcie_set_ready_cto_recovery(int ch_num)
{
	struct gs101_pcie *p = gs101_pcie_modem_inst(ch_num);

	if (!p)
		return;
	guard(mutex)(&gs101_pcie_chs[ch_num].lock);
	gs101_pcie_abschuetteln(p);
}
EXPORT_SYMBOL_GPL(exynos_pcie_set_ready_cto_recovery);

/*
 * Target address of the MSI (cpif: reserved region cp_msi_rmem). Takes effect
 * from the next bring-up (dw_pcie_msi_init) and for MSIs allocated afterwards.
 */
int exynos_pcie_set_msi_ctrl_addr(int ch_num, u64 msi_ctrl_addr)
{
	struct gs101_pcie *p = gs101_pcie_modem_inst(ch_num);

	if (!p || !msi_ctrl_addr)
		return -EINVAL;
	p->pci.pp.msi_data = msi_ctrl_addr;
	return 0;
}
EXPORT_SYMBOL_GPL(exynos_pcie_set_msi_ctrl_addr);

/* Android's register dumps; here one line with the essentials */
void exynos_pcie_rc_register_dump(int ch_num)
{
	struct gs101_pcie *p = gs101_pcie_modem_inst(ch_num);

	if (p)
		gs101_pcie_melden(p);
}
EXPORT_SYMBOL_GPL(exynos_pcie_rc_register_dump);

/* Manual mode for diagnostics without cpif: "1"..."3" = link up with Gen1...3, "0" = off */
static int gs101_pcie_link_show(struct seq_file *s, void *data)
{
	struct gs101_pcie *p = s->private;
	struct pci_dev *rp, *ep;

	guard(mutex)(&gs101_pcie_ch(p)->lock);
	if (gs101_pcie_ch(p)->inst != p)
		return 0;
	rp = gs101_pcie_rp(p);
	ep = gs101_pcie_ep(rp);
	seq_printf(s, "Zustand    %s, An/Aus %u/%u, Schienen %s\n",
		   READ_ONCE(p->state) == GS101_PCIE_AN ? "an" : "aus", p->pm_ons, p->pm_offs,
		   p->schienen ? "gehalten" : "nur mit Link");
	if (ep)
		seq_printf(s, "Endgerät   %04x:%04x, %s\n", ep->vendor, ep->device,
			   ep->dev.driver ? ep->dev.driver->name : "ohne Treiber");
	else
		seq_puts(s, "Endgerät   keins\n");
	pci_dev_put(ep);
	pci_dev_put(rp);
	return 0;
}

static int gs101_pcie_link_open(struct inode *inode, struct file *file)
{
	return single_open(file, gs101_pcie_link_show, inode->i_private);
}

static ssize_t gs101_pcie_link_write(struct file *file, const char __user *ubuf,
				     size_t len, loff_t *ppos)
{
	unsigned int gen;
	int ret;

	ret = kstrtouint_from_user(ubuf, len, 0, &gen);
	if (ret)
		return ret;
	if (!gen)
		exynos_pcie_poweroff(GS101_PCIE_MODEM_CH);
	else
		ret = exynos_pcie_poweron(GS101_PCIE_MODEM_CH, gen);
	return ret ? ret : len;
}

static const struct file_operations gs101_pcie_link_fops = {
	.owner = THIS_MODULE,
	.open = gs101_pcie_link_open,
	.read = seq_read,
	.llseek = seq_lseek,
	.release = single_release,
	.write = gs101_pcie_link_write,
};

int gs101_pcie_compat_init(struct gs101_pcie *p)
{
	raw_spin_lock_init(&p->cfg_lock);
	spin_lock_init(&p->event_lock);
	INIT_WORK(&p->event_work, gs101_pcie_event_work);
	return devm_mutex_init(p->dev, &p->event_mutex);
}

void gs101_pcie_compat_attach(struct gs101_pcie *p)
{
	struct pci_host_bridge *bridge = p->pci.pp.bridge;
	struct pci_dev *rp;

	bridge->bus->ops = &gs101_pcie_root_ops;
	/* Bus 1: the DW core's accesses, preceded by the link-down check */
	p->child_ops = bridge->child_ops;
	gs101_pcie_child_ops.map_bus = p->child_ops->map_bus;
	bridge->child_ops = &gs101_pcie_child_ops;
	/*
	 * Power is switched by this layer alone. Runtime PM of the root port
	 * (D0/D3hot/D3cold) would otherwise run against the powered-down controller
	 * ("device inaccessible") and corrupt its state in the PCI core.
	 */
	rp = gs101_pcie_rp(p);
	if (rp) {
		if (rp->subordinate)
			rp->subordinate->ops = &gs101_pcie_child_ops;
		pm_runtime_forbid(&rp->dev);
		pci_dev_put(rp);
	}
	if (p->k->modem)
		debugfs_create_file("link", 0600, p->debugfs, p, &gs101_pcie_link_fops);
	else
		debugfs_create_file("wlan", 0600, p->debugfs, p, &gs101_pcie_wlan_fops);
	debugfs_create_file("l1ss", 0600, p->debugfs, p, &gs101_pcie_l1ss_fops);
	guard(mutex)(&gs101_pcie_ch(p)->lock);
	WRITE_ONCE(gs101_pcie_ch(p)->inst, p);
	/* Watchdog right after enumeration: has the ASPM core already enabled something? */
	if (p->l1ss_link && !p->k->modem) {
		u32 basen[GS101_PCIE_CFG_BASEN];
		struct pci_dev *ep;

		rp = gs101_pcie_rp(p);
		ep = gs101_pcie_ep(rp);
		if (ep && !gs101_pcie_l1ss_offsets(p, ep, basen))
			gs101_pcie_l1ss_waechter(p, ep);
		pci_dev_put(ep);
		pci_dev_put(rp);
	}
}

void gs101_pcie_compat_detach(struct gs101_pcie *p)
{
	guard(mutex)(&gs101_pcie_ch(p)->lock);
	WRITE_ONCE(gs101_pcie_ch(p)->inst, NULL);
}

/* after dw_pcie_host_deinit(): link_off cleared the IRQ enables, the handler reports nothing */
void gs101_pcie_compat_release(struct gs101_pcie *p)
{
	cancel_work_sync(&p->event_work);
	kfree(p->rp_state);
	p->rp_state = NULL;
}
