// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) 2020 Samsung Electronics Co., Ltd.
 *
 * Fehlerbehandlung der SysMMU v8 (Google gs101), portiert aus der
 * gleichnamigen Datei von Androids Treiber samsung-iommu. Auslesen und Dump
 * unverändert.
 *
 * Abweichungen von Android:
 *  - kein Secure-Zweig (kein Secure-IRQ, secure_base wird nie angefasst);
 *  - der Kunde wird über seinen Handler aus
 *    samsung_iommu_register_fault_handler() benachrichtigt, ohne Handler
 *    über report_iommu_fault() (Android: iommu_report_device_fault() über
 *    die Gruppe);
 *  - statt „panic-action“ (Scan-to-DRAM) wird der Interrupt gelöscht und
 *    gezählt, Panik nur mit samsung_iommu.fehler_panik=1;
 *  - ein Interrupt ohne angebundene Domäne oder bei ruhender SysMMU sperrt
 *    die Interruptleitung, ohne ein Register anzufassen;
 *  - der ausführliche Dump ist gedrosselt.
 */

#define pr_fmt(fmt) "sysmmu: " fmt

#include <linux/of.h>
#include <linux/panic.h>
#include <linux/pm_runtime.h>

#include "samsung-iommu.h"

#define MMU_TLB_INFO(n)			(0x2000 + ((n) * 0x20))
#define MMU_CAPA1_NUM_TLB_SET(reg)	(((reg) >> 16) & 0xFF)
#define MMU_CAPA1_NUM_TLB_WAY(reg)	((reg) & 0xFF)
#define MMU_CAPA1_SET_TLB_READ_ENTRY(tid, set, way, line)		\
					((set) | ((way) << 8) |		\
					 ((line) << 16) | ((tid) << 20))

#define MMU_TLB_ENTRY_VALID(reg)	((reg) >> 28)
#define MMU_SBB_ENTRY_VALID(reg)	((reg) >> 28)
#define MMU_VADDR_FROM_TLB(reg, idx)	((((reg) & 0xFFFFC) | ((idx) & 0x3)) << 12)
#define MMU_VID_FROM_TLB(reg)		(((reg) >> 20) & 0x7U)
#define MMU_PADDR_FROM_TLB(reg)		((phys_addr_t)((reg) & 0xFFFFFF) << 12)
#define MMU_VADDR_FROM_SBB(reg)		(((reg) & 0xFFFFF) << 12)
#define MMU_VID_FROM_SBB(reg)		(((reg) >> 20) & 0x7U)
#define MMU_PADDR_FROM_SBB(reg)		((phys_addr_t)((reg) & 0x3FFFFFF) << 10)

#define REG_MMU_INT_STATUS		0x060
#define REG_MMU_INT_CLEAR		0x064
#define REG_MMU_FAULT_RW_MASK		GENMASK(20, 20)
#define IS_READ_FAULT(x)		(((x) & REG_MMU_FAULT_RW_MASK) == 0)

#define SYSMMU_FAULT_PTW_ACCESS   0
#define SYSMMU_FAULT_PAGE_FAULT   1
#define SYSMMU_FAULT_ACCESS       2
#define SYSMMU_FAULT_RESERVED     3

#define SYSMMU_FAULTS_NUM         (SYSMMU_FAULT_RESERVED + 1)

static const char * const sysmmu_fault_name[SYSMMU_FAULTS_NUM] = {
	"PTW ACCESS FAULT",
	"PAGE FAULT",
	"ACCESS FAULT",
	"RESERVED",
};

static inline u32 __sysmmu_get_intr_status(struct sysmmu_drvdata *data)
{
	return readl_relaxed(data->sfrbase + REG_MMU_INT_STATUS);
}

static inline sysmmu_iova_t __sysmmu_get_fault_address(struct sysmmu_drvdata *data,
						       unsigned int vid)
{
	return readl_relaxed(MMU_VM_REG(data, IDX_FAULT_VA, vid));
}

static inline void sysmmu_tlb_compare(phys_addr_t pgtable[MAX_VIDS],
				      unsigned int idx_sub, u32 vpn, u32 ppn, u32 attr)
{
	sysmmu_pte_t *entry;
	sysmmu_iova_t vaddr = MMU_VADDR_FROM_TLB(vpn, idx_sub);
	unsigned int vid = MMU_VID_FROM_TLB(attr);
	phys_addr_t paddr = MMU_PADDR_FROM_TLB(ppn);
	phys_addr_t phys = 0;

	if (!pgtable[vid])
		return;

	entry = section_entry(phys_to_virt(pgtable[vid]), vaddr);

	if (lv1ent_section(entry)) {
		phys = section_phys(entry);
	} else if (lv1ent_page(entry)) {
		entry = page_entry(entry, vaddr);

		if (lv2ent_large(entry))
			phys = lpage_phys(entry);
		else if (lv2ent_small(entry))
			phys = spage_phys(entry);
	} else {
		pr_crit(">> Invalid address detected! entry: %#lx",
			(unsigned long)*entry);
		return;
	}

	if (paddr != phys) {
		pr_crit(">> TLB mismatch detected!\n");
		pr_crit("   TLB: %pa, PT entry: %pa\n", &paddr, &phys);
	}
}

static inline void sysmmu_sbb_compare(u32 sbb_vpn, u32 sbb_link, u32 sbbattr,
				      phys_addr_t pgtable[MAX_VIDS])
{
	sysmmu_pte_t *entry;
	sysmmu_iova_t vaddr = MMU_VADDR_FROM_SBB(sbb_vpn);
	unsigned int vid = MMU_VID_FROM_SBB(sbbattr);
	phys_addr_t paddr = MMU_PADDR_FROM_SBB(sbb_link);
	phys_addr_t phys = 0;

	if (!pgtable[vid])
		return;

	entry = section_entry(phys_to_virt(pgtable[vid]), vaddr);

	if (lv1ent_page(entry)) {
		phys = lv2table_base(entry);

		if (paddr != phys) {
			pr_crit(">> SBB mismatch detected!\n");
			pr_crit("   entry addr: %pa / SBB addr %pa\n",
				&paddr, &phys);
		}
	} else {
		pr_crit(">> Invalid address detected! entry: %#lx",
			(unsigned long)*entry);
	}
}

static inline
unsigned int dump_tlb_entry_port_type(struct sysmmu_drvdata *drvdata, phys_addr_t pgtable[MAX_VIDS],
				      unsigned int idx_way, unsigned int idx_set,
				      unsigned int idx_sub)
{
	u32 attr = readl_relaxed(MMU_REG(drvdata, IDX_TLB_ATTR));

	if (MMU_TLB_ENTRY_VALID(attr)) {
		u32 vpn, ppn;

		vpn = readl_relaxed(MMU_REG(drvdata, IDX_TLB_VPN)) + idx_sub;
		ppn = readl_relaxed(MMU_REG(drvdata, IDX_TLB_PPN));

		pr_crit("[%02u][%02u] VPN: %#010x, PPN: %#010x, ATTR: %#010x\n",
			idx_way, idx_set, vpn, ppn, attr);
		sysmmu_tlb_compare(pgtable, idx_sub, vpn, ppn, attr);

		return 1;
	}

	return 0;
}

#define MMU_NUM_TLB_SUBLINE		4
static unsigned int dump_tlb_entry_port(struct sysmmu_drvdata *drvdata,
					phys_addr_t pgtable[MAX_VIDS],
					unsigned int tlb, unsigned int way, unsigned int num_set)
{
	unsigned int cnt = 0;
	unsigned int set, line, val;

	for (set = 0; set < num_set; set++) {
		for (line = 0; line < MMU_NUM_TLB_SUBLINE; line++) {
			val = MMU_CAPA1_SET_TLB_READ_ENTRY(tlb, set, way, line);
			writel_relaxed(val, MMU_REG(drvdata, IDX_TLB_READ));
			cnt += dump_tlb_entry_port_type(drvdata, pgtable,
							way, set, line);
		}
	}

	return cnt;
}

static inline void dump_sysmmu_tlb_status(struct sysmmu_drvdata *drvdata,
					  phys_addr_t pgtable[MAX_VIDS])
{
	unsigned int t, i;
	u32 capa0, capa1, info;
	unsigned int cnt = 0;
	unsigned int num_tlb, num_port, num_sbb;
	void __iomem *sfrbase = drvdata->sfrbase;

	capa0 = readl_relaxed(sfrbase + REG_MMU_CAPA0_V7);
	capa1 = readl_relaxed(sfrbase + REG_MMU_CAPA1_V7);

	num_tlb = MMU_CAPA1_NUM_TLB(capa1);
	num_port = MMU_CAPA1_NUM_PORT(capa1);
	num_sbb = 1 << MMU_CAPA_NUM_SBB_ENTRY(capa0);

	pr_crit("SysMMU has %u TLBs, %u ports, %u sbb entries\n",
		num_tlb, num_port, num_sbb);

	for (t = 0; t < num_tlb; t++) {
		unsigned int num_set, num_way;

		info = readl_relaxed(sfrbase + MMU_TLB_INFO(t));
		num_way = MMU_CAPA1_NUM_TLB_WAY(info);
		num_set = MMU_CAPA1_NUM_TLB_SET(info);

		pr_crit("TLB.%u has %u way, %u set.\n", t, num_way, num_set);
		pr_crit("------------- TLB[WAY][SET][ENTRY] -------------\n");
		for (i = 0, cnt = 0; i < num_way; i++)
			cnt += dump_tlb_entry_port(drvdata, pgtable,
						   t, i, num_set);
	}
	if (!cnt)
		pr_crit(">> No Valid TLB Entries\n");

	pr_crit("--- SBB(Second-Level Page Table Base Address Buffer) ---\n");
	for (i = 0, cnt = 0; i < num_sbb; i++) {
		u32 sbb_vpn, sbblink, sbbattr;

		writel_relaxed(i, MMU_REG(drvdata, IDX_SBB_READ));
		sbb_vpn = readl_relaxed(MMU_REG(drvdata, IDX_SBB_VPN));

		if (MMU_SBB_ENTRY_VALID(sbb_vpn)) {
			sbblink = readl_relaxed(MMU_REG(drvdata, IDX_SBB_LINK));
			sbbattr = readl_relaxed(MMU_REG(drvdata, IDX_SBB_ATTR));

			pr_crit("[%02d] VPN: %#010x, PPN: %#010x, ATTR: %#010x",
				i, sbb_vpn, sbblink, sbbattr);
			sysmmu_sbb_compare(sbb_vpn, sbblink, sbbattr, pgtable);
			cnt++;
		}
	}
	if (!cnt)
		pr_crit(">> No Valid SBB Entries\n");
}

static inline void dump_sysmmu_status(struct sysmmu_drvdata *drvdata,
				      phys_addr_t pgtable[MAX_VIDS], unsigned int vid)
{
	int info;
	void __iomem *sfrbase = drvdata->sfrbase;

	info = MMU_RAW_VER(readl_relaxed(sfrbase + REG_MMU_VERSION));

	pr_crit("ADDR: (VA: %p), MMU_CTRL: %#010x, PT_BASE: %#010x\n",
		sfrbase,
		readl_relaxed(sfrbase + REG_MMU_CTRL),
		readl_relaxed(MMU_VM_REG(drvdata, IDX_FLPT_BASE, vid)));
	pr_crit("VERSION %d.%d.%d, MMU_CFG: %#010x, MMU_STATUS: %#010x\n",
		MMU_MAJ_VER(info), MMU_MIN_VER(info), MMU_REV_VER(info),
		readl_relaxed(sfrbase + REG_MMU_CFG),
		readl_relaxed(sfrbase + REG_MMU_STATUS));

	if (drvdata->has_vcr)
		pr_crit("MMU_CTRL_VM: %#010x, MMU_CFG_VM: %#010x\n",
			readl_relaxed(MMU_VM_REG(drvdata, IDX_CTRL_VM, vid)),
			readl_relaxed(MMU_VM_REG(drvdata, IDX_CFG_VM, vid)));

	dump_sysmmu_tlb_status(drvdata, pgtable);
}

static u32 sysmmu_get_fault_msg(struct sysmmu_drvdata *drvdata, unsigned int intr_type,
				unsigned int vid, sysmmu_iova_t fault_addr,
				char *fault_msg, size_t fault_msg_sz)
{
	const char *port_name = NULL;
	unsigned int info;

	of_property_read_string(drvdata->dev->of_node, "port-name", &port_name);

	info = readl_relaxed(MMU_VM_REG(drvdata, IDX_FAULT_TRANS_INFO, vid));
	scnprintf(fault_msg, fault_msg_sz,
		  "SysMMU %s %s from %s VID %u at %#010x",
		  IS_READ_FAULT(info) ? "READ" : "WRITE",
		  sysmmu_fault_name[intr_type],
		  port_name ? port_name : dev_name(drvdata->dev), vid,
		  fault_addr);

	return info;
}

static void sysmmu_show_fault_info_simple(struct sysmmu_drvdata *drvdata,
					  unsigned int intr_type, unsigned int vid,
					  sysmmu_iova_t fault_addr, phys_addr_t *pt)
{
	u32 info;
	char err_msg[128];

	info = sysmmu_get_fault_msg(drvdata, intr_type, vid, fault_addr,
				    err_msg, sizeof(err_msg));

	pr_crit("%s (pgtable @ %pa, AxID: %#x)\n", err_msg, pt, info & 0xFFFF);
}

static void sysmmu_show_fault_information(struct sysmmu_drvdata *drvdata,
					  unsigned int intr_type, unsigned int vid,
					  sysmmu_iova_t fault_addr)
{
	unsigned int i;
	phys_addr_t pgtable[MAX_VIDS] = {};

	for (i = 0; i < __max_vids(drvdata); i++) {
		pgtable[i] = readl_relaxed(MMU_VM_REG(drvdata, IDX_FLPT_BASE, i));
		pgtable[i] <<= PT_BASE_SHIFT;
	}

	pr_crit("----------------------------------------------------------\n");
	sysmmu_show_fault_info_simple(drvdata, intr_type, vid, fault_addr, &pgtable[vid]);

	for (i = 0; i < __max_vids(drvdata); i++) {
		if (pgtable[i] != drvdata->pgtable[i])
			pr_crit("Page table (VID %u) base of driver: %pa\n", i,
				&drvdata->pgtable[i]);
		if (pgtable[i] && !pfn_valid(PFN_DOWN(pgtable[i]))) {
			pr_crit("Page table (VID %u) base is not in a valid memory region\n", i);
			pgtable[i] = 0;
		}
	}

	if (pgtable[vid]) {
		sysmmu_pte_t *ent;

		ent = section_entry(phys_to_virt(pgtable[vid]), fault_addr);
		pr_crit("Lv1 entry: %#010x\n", *ent);

		if (lv1ent_page(ent)) {
			ent = page_entry(ent, fault_addr);
			pr_crit("Lv2 entry: %#010x\n", *ent);
		}
	}

	if (intr_type == SYSMMU_FAULT_PTW_ACCESS) {
		pr_crit("System MMU has failed to access page table\n");
		pgtable[vid] = 0;
	}

	dump_sysmmu_status(drvdata, pgtable, vid);
	pr_crit("----------------------------------------------------------\n");
}

/* Android prüft den Status nicht auf 0 (__ffs(0) ist nicht definiert). */
static bool sysmmu_get_interrupt_info(struct sysmmu_drvdata *data, unsigned int *intr_type,
				      unsigned int *vid, sysmmu_iova_t *addr)
{
	u32 status = __sysmmu_get_intr_status(data);
	u32 istatus;

	if (!status)
		return false;

	istatus = (unsigned int)__ffs(status);
	*vid = istatus / 4;
	*intr_type = istatus % 4;
	*addr = __sysmmu_get_fault_address(data, *vid);

	return true;
}

static void sysmmu_clear_interrupt(struct sysmmu_drvdata *data)
{
	u32 val = __sysmmu_get_intr_status(data);

	writel(val, data->sfrbase + REG_MMU_INT_CLEAR);
}

irqreturn_t samsung_sysmmu_irq(int irq, void *dev_id)
{
	unsigned int itype;
	unsigned int vid;
	sysmmu_iova_t addr;
	struct sysmmu_drvdata *drvdata = dev_id;

	/*
	 * Nur im Port: Ohne angebundene Domäne hat der Treiber die SysMMU nie
	 * eingeschaltet, bei ruhender SysMMU kann die Energiedomäne aus sein
	 * (Registerzugriff = Stillstand). In beiden Fällen kein Register
	 * anfassen; die Leitung sperren, damit ein stehender Pegel keinen
	 * Sturm auslöst. Das nächste Anbinden gibt sie wieder frei.
	 */
	if (!READ_ONCE(drvdata->rpm_resume) ||
	    !READ_ONCE(drvdata->attached_count[0])) {
		drvdata->n_irq_unerwartet++;
		drvdata->irq_gesperrt = true;
		disable_irq_nosync(irq);
		dev_err(drvdata->dev,
			"Interrupt %d ohne angebundene Domäne oder bei ruhender SysMMU, Leitung gesperrt\n",
			irq);
		return IRQ_HANDLED;
	}

	if (drvdata->hide_page_fault)
		return IRQ_WAKE_THREAD;

	dev_info(drvdata->dev, "[Non-secure] interrupt (%d) happened\n", irq);

	if (drvdata->async_fault_mode)
		return IRQ_WAKE_THREAD;

	if (sysmmu_get_interrupt_info(drvdata, &itype, &vid, &addr) &&
	    __ratelimit(&drvdata->dump_rs))
		sysmmu_show_fault_information(drvdata, itype, vid, addr);

	return IRQ_WAKE_THREAD;
}

irqreturn_t samsung_sysmmu_irq_thread(int irq, void *dev_id)
{
	unsigned int itype, vid;
	int ret = -ENODEV;
	u32 info;
	sysmmu_iova_t addr;
	struct sysmmu_drvdata *drvdata = dev_id;
	struct iommu_domain *domain;
	struct device *client;
	unsigned long flags;
	char fault_msg[128] = "Unspecified SysMMU fault";

	/* Prevent power down while handling faults */
	pm_runtime_get_sync(drvdata->dev);

	if (!sysmmu_get_interrupt_info(drvdata, &itype, &vid, &addr)) {
		dev_warn(drvdata->dev, "Interrupt %d ohne Fehlerstatus\n", irq);
		goto out;
	}

	info = sysmmu_get_fault_msg(drvdata, itype, vid, addr, fault_msg,
				    sizeof(fault_msg));

	spin_lock_irqsave(&drvdata->lock, flags);
	domain = drvdata->domain;
	client = drvdata->client;
	drvdata->n_fehler++;
	spin_unlock_irqrestore(&drvdata->lock, flags);

	/* Android: iommu_report_device_fault() an jedes Gerät der Gruppe */
	if (domain && client) {
		int flags = IS_READ_FAULT(info) ? IOMMU_FAULT_READ :
						  IOMMU_FAULT_WRITE;

		ret = samsung_sysmmu_melde_kunden(client, addr, flags);
		if (ret == -ENOENT)
			ret = report_iommu_fault(domain, client, addr, flags);
	}
	if (ret == -EAGAIN) {
		phys_addr_t pgtable;

		pgtable = readl_relaxed(MMU_VM_REG(drvdata, IDX_FLPT_BASE, vid));
		pgtable <<= PT_BASE_SHIFT;
		if (!drvdata->hide_page_fault)
			sysmmu_show_fault_info_simple(drvdata, itype, vid, addr, &pgtable);
		sysmmu_clear_interrupt(drvdata);
		goto out;
	}

	if ((drvdata->async_fault_mode || drvdata->hide_page_fault) &&
	    __ratelimit(&drvdata->dump_rs))
		sysmmu_show_fault_information(drvdata, itype, vid, addr);

	/* Androids Verhalten (panic-action); ohne Scan-to-DRAM nur auf Wunsch */
	if (samsung_iommu_fehler_panik) {
		pm_runtime_put(drvdata->dev);
		panic("%s", fault_msg);
	}

	/*
	 * Abweichung von Android: Interrupt löschen und weiterlaufen. Im
	 * Stall-Modus setzt das den angehaltenen Zugriff fort; steht die
	 * Abbildung weiter aus, folgt der nächste Fehler.
	 */
	dev_err_ratelimited(drvdata->dev, "%s – Interrupt gelöscht, läuft weiter\n",
			    fault_msg);
	sysmmu_clear_interrupt(drvdata);
out:
	pm_runtime_put(drvdata->dev);

	return IRQ_HANDLED;
}
