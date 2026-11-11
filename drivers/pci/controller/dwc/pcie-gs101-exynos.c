// SPDX-License-Identifier: GPL-2.0-only
/*
 * gs101-PCIe, Kanal 1: Kompatibilitätsschicht für Googles bcmdhd (Phase C.2,
 * Spec docs/superpowers/specs/2026-10-14-pixel6-c2-wlan-bcmdhd-design.md 3.3).
 * Die sechs exynos_pcie_*-Funktionen, die bcmdhd aus Samsungs pcie-exynos-rc.c
 * erwartet, mit derselben Semantik wie exynos_pcie_rc_poweron/poweroff:
 * Aus/An lässt das PCI-Gerät bestehen (bcmdhd stellt seine Konfiguration
 * selbst wieder her); nur ein Endgerät ohne Treiber wird entfernt.
 *
 * Lokal für das Pixel 6, nicht für upstream.
 */
#include <linux/debugfs.h>
#include <linux/exynos-pci-ctrl.h>
#include <linux/exynos-pci-noti.h>
#include <linux/fs.h>
#include <linux/pci.h>
#include <linux/pm_runtime.h>
#include <linux/seq_file.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <linux/uaccess.h>

#include "pcie-gs101.h"

/* einzige Instanz (Kanal 1); die Sperre serialisiert auch alle An/Aus-Aufrufe */
static struct gs101_pcie *gs101_pcie_inst;
static DEFINE_MUTEX(gs101_pcie_pm_lock);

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
 * Wie Samsungs skip_config: im Zustand „aus“ kein DBI-Zugriff auf den
 * Root-Port (Takte aus → Hänger), Lesen liefert ~0. Prüfung und Zugriff
 * unter cfg_lock, den auch gs101_pcie_set_state() nimmt – so überlappt kein
 * Zugriff den Wechsel nach „aus“. Bus 1: gs101_pcie_child_read/_write.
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
 * Bus 1 wie Samsungs exynos_pcie_rc_{rd,wr}_other_conf_new: Bei Link aus
 * gelingt der Zugriff ohne Wirkung, Lesen liefert 0 (dort bleibt *val
 * unberührt, der PCI-Kern hat es mit 0 vorbelegt). bcmdhd schaltet den Link
 * in seinem .suspend ab und erst in .resume wieder an; dazwischen liest der
 * PCI-Kern in resume_noirq PMCSR. Mit ~0 (DW-Vorgabe) meldet er bei jedem
 * Aufwachen „Unable to change power state from D3hot to D0, device
 * inaccessible“, mit 0 sieht er wie unter Android D0 und schweigt; das
 * Endgerät weckt bcmdhd danach selbst (pci_set_power_state liest neu).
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
	guard(mutex)(&gs101_pcie_pm_lock);
	p = gs101_pcie_inst;
	if (!p)
		return -ENODEV;
	rp = gs101_pcie_rp(p);
	ep = gs101_pcie_ep(rp);
	act = gs101_pcie_resume_action(READ_ONCE(p->state) == GS101_PCIE_AN, ep);
	if (act & GS101_PCIE_RES_AN) {
		ret = gs101_pcie_bring_up(p);
		if (!ret) {
			p->pm_ons++;
			if (rp && p->rp_state) {
				pci_load_saved_state(rp, p->rp_state);
				pci_restore_state(rp);
			}
		}
	}
	if (!ret && (act & GS101_PCIE_RES_SCAN))
		gs101_pcie_rescan(p);
	pci_dev_put(ep);
	pci_dev_put(rp);
	return ret;
}
EXPORT_SYMBOL_GPL(exynos_pcie_pm_resume);

/* Link aus, Chip bleibt versorgt; Endgerät ohne Treiber entfernen. Unter gs101_pcie_pm_lock. */
static void gs101_pcie_suspend_locked(struct gs101_pcie *p)
{
	struct pci_dev *rp, *ep;
	unsigned int act;

	rp = gs101_pcie_rp(p);
	ep = gs101_pcie_ep(rp);
	act = gs101_pcie_suspend_action(READ_ONCE(p->state) == GS101_PCIE_AN, ep,
					ep && READ_ONCE(ep->dev.driver));
	if (act & GS101_PCIE_SUS_ENTFERNEN)
		pci_stop_and_remove_bus_device_locked(ep);
	if (act & GS101_PCIE_SUS_AUS) {
		if (rp) {
			pci_save_state(rp);
			kfree(p->rp_state);
			p->rp_state = pci_store_saved_state(rp);
		}
		gs101_pcie_link_off(p);
		p->pm_offs++;
	}
	pci_dev_put(ep);
	pci_dev_put(rp);
}

/* wie Samsungs exynos_pcie_rc_poweroff: nur der Link, WL_REG_ON bleibt */
void exynos_pcie_pm_suspend(int ch_num)
{
	if (gs101_pcie_compat_ch(ch_num))
		return;
	guard(mutex)(&gs101_pcie_pm_lock);
	if (gs101_pcie_inst)
		gs101_pcie_suspend_locked(gs101_pcie_inst);
}
EXPORT_SYMBOL_GPL(exynos_pcie_pm_suspend);

int gs101_pcie_link_an(int ch_num)
{
	struct gs101_pcie *p = READ_ONCE(gs101_pcie_inst);

	return gs101_pcie_link_zustand(gs101_pcie_compat_ch(ch_num), p,
				       p && READ_ONCE(p->state) == GS101_PCIE_AN);
}
EXPORT_SYMBOL_GPL(gs101_pcie_link_an);

/*
 * Für bcmdhds dhd_wlan_power(): an = WL_REG_ON an (Link folgt mit
 * pm_resume); aus = Link aus wie pm_suspend, dann WL_REG_ON aus – die
 * Firmware ist danach weg, das Endgerät ohne Treiber entfernt.
 */
int gs101_pcie_wlan_power(int ch_num, int on)
{
	struct gs101_pcie *p;

	if (gs101_pcie_compat_ch(ch_num))
		return -ENODEV;
	guard(mutex)(&gs101_pcie_pm_lock);
	p = gs101_pcie_inst;
	if (!p)
		return -ENODEV;
	if (on)
		return gs101_pcie_chip_power(p, true);
	gs101_pcie_suspend_locked(p);
	return gs101_pcie_chip_power(p, false);
}
EXPORT_SYMBOL_GPL(gs101_pcie_wlan_power);

/* kein ASPM/L1-Substate in C.1/C.2: nichts zu tun */
int exynos_pcie_l1_exit(int ch_num)
{
	return gs101_pcie_compat_ch(ch_num);
}
EXPORT_SYMBOL_GPL(exynos_pcie_l1_exit);

int exynos_pcie_rc_l1ss_ctrl(int enable, int id, int ch_num)
{
	return gs101_pcie_compat_ch(ch_num);
}
EXPORT_SYMBOL_GPL(exynos_pcie_rc_l1ss_ctrl);

int exynos_pcie_register_event(struct exynos_pcie_register_event *reg)
{
	struct gs101_pcie *p;

	guard(mutex)(&gs101_pcie_pm_lock);
	p = gs101_pcie_inst;
	if (!p)
		return -ENODEV;
	guard(mutex)(&p->event_mutex);
	return gs101_pcie_event_set(&p->event_sub, reg);
}
EXPORT_SYMBOL_GPL(exynos_pcie_register_event);

int exynos_pcie_deregister_event(struct exynos_pcie_register_event *reg)
{
	struct gs101_pcie *p;

	guard(mutex)(&gs101_pcie_pm_lock);
	p = gs101_pcie_inst;
	if (!p)
		return -ENODEV;
	guard(mutex)(&p->event_mutex);
	return gs101_pcie_event_clear(&p->event_sub, reg);
}
EXPORT_SYMBOL_GPL(exynos_pcie_deregister_event);

void gs101_pcie_event_raise(struct gs101_pcie *p, u32 event)
{
	unsigned long flags;

	spin_lock_irqsave(&p->event_lock, flags);
	p->event_pending |= event;
	spin_unlock_irqrestore(&p->event_lock, flags);
	schedule_work(&p->event_work);
}

/* Rückruf außerhalb des IRQ; event_mutex hält ein gleichzeitiges Abmelden auf */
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

	guard(mutex)(&gs101_pcie_pm_lock);
	if (gs101_pcie_inst != p) {	/* Remove läuft: Bus nicht mehr anfassen */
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
	/* Bus 1: die Zugriffe des DW-Kerns, davor die Prüfung auf Link aus */
	p->child_ops = bridge->child_ops;
	gs101_pcie_child_ops.map_bus = p->child_ops->map_bus;
	bridge->child_ops = &gs101_pcie_child_ops;
	/*
	 * Strom schaltet allein diese Schicht. Runtime-PM des Root-Ports
	 * (D0/D3hot/D3cold) liefe sonst gegen den abgeschalteten Controller
	 * („device inaccessible“) und verfälschte dessen Zustand im PCI-Kern.
	 */
	rp = gs101_pcie_rp(p);
	if (rp) {
		if (rp->subordinate)
			rp->subordinate->ops = &gs101_pcie_child_ops;
		pm_runtime_forbid(&rp->dev);
		pci_dev_put(rp);
	}
	debugfs_create_file("wlan", 0600, p->debugfs, p, &gs101_pcie_wlan_fops);
	guard(mutex)(&gs101_pcie_pm_lock);
	gs101_pcie_inst = p;
}

void gs101_pcie_compat_detach(struct gs101_pcie *p)
{
	guard(mutex)(&gs101_pcie_pm_lock);
	gs101_pcie_inst = NULL;
}

/* nach dw_pcie_host_deinit(): link_off hat die IRQ-Freigaben gelöscht, der Handler meldet nichts mehr */
void gs101_pcie_compat_release(struct gs101_pcie *p)
{
	cancel_work_sync(&p->event_work);
	kfree(p->rp_state);
	p->rp_state = NULL;
}
