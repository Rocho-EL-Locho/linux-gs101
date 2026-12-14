// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) 2020 Samsung Electronics Co., Ltd.
 *
 * SysMMU v8 (Samsung/Google gs101), portiert aus Androids Treiber
 * samsung-iommu (Schritt 2 der Portierung, 5e.3).
 *
 * Hardware-Teil wie Android: Registersätze, An/Aus-Folgen (CTRL und CFG
 * werden nur bitweise geändert), TLB-Eigenschaften aus dem Gerätebaum,
 * Seitentabellenformat (65536 Einträge in Stufe 1, 1 M / 64 K / 4 K),
 * TLB-Pflege, Runtime-PM mit vollständigem Neuprogrammieren im Resume.
 *
 * Neu gegen den IOMMU-Kern dieses Baums (Vorlage exynos-iommu.c):
 * domain_alloc_paging, attach_dev mit Vorgänger, statische
 * Identitätsdomäne, map_pages, ein Gerät je Gruppe. Die Liste der SysMMUs
 * hängt an der Domäne (Android: an der Gruppe).
 *
 * Grundsatz des Ports: Die Identitätsdomäne fasst die Hardware nicht an.
 * Solange keine Übersetzungsdomäne angebunden ist (attached_count == 0),
 * schreibt der Treiber kein Register – weder im Probe noch im
 * Runtime-Resume/-Suspend noch im Interrupt. Die SysMMU bleibt dann im
 * Reset-Zustand (Durchlass), wie der Bootloader sie hinterlässt.
 *
 * Schalter:
 *   samsung_iommu.durchlass=1    Kunden bekommen die Identitätsdomäne
 *                                (Vorgabe bis zum Abschluss von 5e.3)
 *   samsung_iommu.fehler_panik=1 Panik bei einem Seitenfehler wie Android
 *   samsung_iommu.lesen=0        debugfs „lesen“ und die CTRL-Diagnose im
 *                                Resume fassen die Hardware nicht an
 *
 * debugfs (root) samsung-iommu/<Gerät>/:
 *   status  Kennwerte, Zustand und Zähler, ohne Hardwarezugriff; darunter
 *           „CTRL nach Resume“: jedes Resume liest MMU_CTRL einmal und
 *           vergleicht mit dem Reset-Wert 0x24 (Diagnose ab Schritt 4, mit
 *           samsung_iommu.lesen=0 abgeschaltet)
 *   lesen   echo version|capa1|ctrl|cfg liest genau ein Register bei
 *           eingeschalteter Energiedomäne; die Zeile „lese …“ erscheint
 *           vor dem Zugriff im Kernel-Protokoll
 *
 * Nicht portiert: Secure-IRQ und secure_base, PASID/VID 1–7, dma-window,
 * Gruppenknoten, pKVM-S2MPU, panic-action.
 *
 * Für Kunden (include/linux/samsung-iommu.h): Fehler-Handler je Gerät wie
 * Androids iommu_register_device_fault_handler() und die Abfrage
 * Durchlass/Übersetzung.
 */

#define pr_fmt(fmt) "sysmmu: " fmt

#include <linux/debugfs.h>
#include <linux/dma-mapping.h>
#include <linux/kmemleak.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/seq_file.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <linux/uaccess.h>

#include "dma-iommu.h"
#include "samsung-iommu.h"

#if IS_ENABLED(CONFIG_SAMSUNG_IOMMU_KUNIT_TEST)
/*
 * Im KUnit-Bau laufen die Registerzugriffe dieser Datei über ein Modell mit
 * Protokoll (samsung-iommu-test.c, am Ende eingebunden). Der Text der
 * Hardware-Funktionen bleibt dadurch derselbe wie bei Android.
 */
static u32 sysmmu_test_readl(const void __iomem *addr);
static void sysmmu_test_writel(u32 val, void __iomem *addr);
#undef readl
#undef readl_relaxed
#undef writel
#undef writel_relaxed
#define readl(a)		sysmmu_test_readl(a)
#define readl_relaxed(a)	sysmmu_test_readl(a)
#define writel(v, a)		sysmmu_test_writel(v, a)
#define writel_relaxed(v, a)	sysmmu_test_writel(v, a)
#endif

#define FLPD_SHAREABLE_FLAG	BIT(6)
#define SLPD_SHAREABLE_FLAG	BIT(4)

#define MMU_TLB_CFG_MASK(reg)		((reg) & (GENMASK(7, 5) | GENMASK(3, 2) | GENMASK(1, 1)))
#define MMU_TLB_MATCH_CFG_MASK(reg)	((reg) & (GENMASK(31, 16) | GENMASK(9, 8)))

#define REG_MMU_TLB_CFG(n)		(0x2000 + ((n) * 0x20) + 0x4)
#define REG_MMU_TLB_MATCH_CFG(n)	(0x2000 + ((n) * 0x20) + 0x8)
#define REG_MMU_TLB_MATCH_ID(n)		(0x2000 + ((n) * 0x20) + 0x14)

#define DEFAULT_QOS_VALUE	-1
#define DEFAULT_TLB_NONE	~0U
#define UNUSED_TLB_INDEX	~0U

#define REG_MMU_S2PF_ENABLE	0x7000
#define MMU_S2PF_ENABLE		BIT(0)

/* Notschalter: Kunden bekommen die Identitätsdomäne, Hardware unberührt */
static bool durchlass = true;
module_param(durchlass, bool, 0444);
MODULE_PARM_DESC(durchlass,
		 "Identitätsdomäne als Vorgabe, SysMMU wird nie beschrieben (Vorgabe 1)");

/* Androids Verhalten bei einem Seitenfehler (panic-action) */
bool samsung_iommu_fehler_panik;
module_param_named(fehler_panik, samsung_iommu_fehler_panik, bool, 0644);
MODULE_PARM_DESC(fehler_panik,
		 "Panik bei einem Seitenfehler wie Android (Vorgabe 0: löschen, zählen)");

/* Notschalter: 0 = debugfs „lesen“ und CTRL-Diagnose fassen die Hardware nicht an */
static bool lesen = true;
module_param(lesen, bool, 0644);
MODULE_PARM_DESC(lesen,
		 "Registerlesen über debugfs und CTRL-Diagnose im Resume erlauben (Vorgabe 1)");

/*
 * Nur im Port: Die Einschaltfolge ergänzt in MMU_CTRL die Bits des
 * Reset-Werts (0x24), wenn sie fehlen. 0 = wörtlich Android (CTRL | An).
 */
static bool ctrl_reset = true;
module_param(ctrl_reset, bool, 0444);
MODULE_PARM_DESC(ctrl_reset,
		 "Einschaltfolge ergänzt fehlende Reset-Bits 0x24 in MMU_CTRL (Vorgabe 1; 0 = wie Android)");

static const unsigned int sysmmu_reg_set[MAX_SET_IDX][MAX_REG_IDX] = {
	/* Default without VM */
	{
		/*
		 * SysMMUs without VM support do not have the two registers CTRL_VM and CFG_VM.
		 * Setting the offsets to 1 will trigger an unaligned access exception.
		 */
		0x1,	0x1,
		/* FLPT base, TLB invalidation, Fault information */
		0x000C,	0x0010,	0x0014,	0x0018,
		0x0020,	0x0024,	0x0070,	0x0078,
		/* TLB information */
		0x8000,	0x8004,	0x8008,	0x800C,
		/* SBB information */
		0x8020,	0x8024,	0x8028,	0x802C,
		/* secure FLPT base (same as non-secure) */
		0x000C,
	},
	/* VM */
	{
		/* CTRL_VM, CFG_VM */
		0x8000,	0x8004,
		/* FLPT base, TLB invalidation, Fault information */
		0x800C,	0x8010,	0x8014,	0x8018,
		0x8020,	0x8024,	0x1000,	0x1004,
		/* TLB information */
		0x3000,	0x3004,	0x3008,	0x300C,
		/* SBB information */
		0x3020,	0x3024,	0x3028,	0x302C,
		/* secure FLPT base */
		0x000C,
	},
};

static const struct iommu_ops samsung_sysmmu_ops;

struct samsung_sysmmu_domain {
	struct iommu_domain domain;
	sysmmu_pte_t *page_table;
	atomic_t *lv2entcnt;
	spinlock_t pgtablelock; /* serialize races to page table updates */
	/* Android: sysmmu_list[0] und sysmmu_list_lock[0] der Gruppe */
	struct list_head sysmmu_list;
	spinlock_t sysmmu_list_lock; /* Protects .sysmmu_list */
};

/* Android: Attrappen-Gerät sync_dev; hier wie exynos-iommu die erste SysMMU */
static struct device *sysmmu_dma_dev;
static struct kmem_cache *flpt_cache, *slpt_cache;
static struct dentry *sysmmu_debugfs_root;

static inline u32 __sysmmu_get_tlb_num(struct sysmmu_drvdata *data)
{
	return MMU_CAPA1_NUM_TLB(readl_relaxed(data->sfrbase +
					       REG_MMU_CAPA1_V7));
}

static inline u32 __sysmmu_get_hw_version(struct sysmmu_drvdata *data)
{
	return MMU_RAW_VER(readl_relaxed(data->sfrbase + REG_MMU_VERSION));
}

static inline bool __sysmmu_get_capa_no_block_mode(struct sysmmu_drvdata *data)
{
	return MMU_CAPA1_NO_BLOCK_MODE(readl_relaxed(data->sfrbase +
						     REG_MMU_CAPA1_V7));
}

static inline bool __sysmmu_get_capa_vcr_enabled(struct sysmmu_drvdata *data)
{
	return MMU_CAPA1_VCR_ENABLED(readl_relaxed(data->sfrbase +
						   REG_MMU_CAPA1_V7));
}

static inline void __sysmmu_tlb_invalidate_all(struct sysmmu_drvdata *data, unsigned int vid)
{
	writel(0x1, MMU_VM_REG(data, IDX_ALL_INV, vid));
}

static inline void __sysmmu_tlb_invalidate(struct sysmmu_drvdata *data, unsigned int vid,
					   dma_addr_t start, dma_addr_t end)
{
	writel_relaxed(ALIGN_DOWN(start, SPAGE_SIZE), MMU_VM_REG(data, IDX_RANGE_INV_START, vid));
	writel_relaxed(ALIGN_DOWN(end, SPAGE_SIZE), MMU_VM_REG(data, IDX_RANGE_INV_END, vid));
	writel(0x1, MMU_VM_REG(data, IDX_RANGE_INV, vid));
}

static inline void __sysmmu_disable(struct sysmmu_drvdata *data)
{
	if (data->no_block_mode) {
		__sysmmu_tlb_invalidate_all(data, 0);
	} else {
		u32 ctrl_val = readl_relaxed(data->sfrbase + REG_MMU_CTRL);

		ctrl_val &= ~CTRL_MMU_ENABLE;
		writel(ctrl_val | CTRL_MMU_BLOCK, data->sfrbase + REG_MMU_CTRL);
	}
}

static inline void __sysmmu_set_tlb(struct sysmmu_drvdata *data)
{
	struct tlb_props *tlb_props = &data->tlb_props;
	struct tlb_config *cfg = tlb_props->cfg;
	int id_cnt = tlb_props->id_cnt;
	int i;
	unsigned int index;

	if (tlb_props->default_cfg != DEFAULT_TLB_NONE)
		writel_relaxed(MMU_TLB_CFG_MASK(tlb_props->default_cfg),
			       data->sfrbase + REG_MMU_TLB_CFG(0));

	for (i = 0; i < id_cnt; i++) {
		if (cfg[i].index == UNUSED_TLB_INDEX)
			continue;

		index = cfg[i].index;
		writel_relaxed(MMU_TLB_CFG_MASK(cfg[i].cfg),
			       data->sfrbase + REG_MMU_TLB_CFG(index));
		writel_relaxed(MMU_TLB_MATCH_CFG_MASK(cfg[i].match_cfg),
			       data->sfrbase + REG_MMU_TLB_MATCH_CFG(index));
		writel_relaxed(cfg[i].match_id,
			       data->sfrbase + REG_MMU_TLB_MATCH_ID(index));
	}
}

static inline void __sysmmu_init_config(struct sysmmu_drvdata *data)
{
	u32 cfg = readl_relaxed(data->sfrbase + REG_MMU_CFG);

	if (data->qos != DEFAULT_QOS_VALUE) {
		cfg &= ~CFG_QOS(0xF);
		cfg |= CFG_QOS_OVRRIDE | CFG_QOS((u32)data->qos);
	}

	if (data->no_s2pf) {
		u32 val = readl_relaxed(data->sfrbase + REG_MMU_S2PF_ENABLE);

		writel_relaxed(val & ~MMU_S2PF_ENABLE, data->sfrbase + REG_MMU_S2PF_ENABLE);
	}

	__sysmmu_set_tlb(data);

	writel_relaxed(cfg, data->sfrbase + REG_MMU_CFG);
}

static inline void __sysmmu_enable_vid(struct sysmmu_drvdata *data, unsigned int vid)
{
	u32 ctrl_val;

	writel_relaxed(data->pgtable[vid] >> PT_BASE_SHIFT, MMU_VM_REG(data, IDX_FLPT_BASE, vid));

	__sysmmu_tlb_invalidate_all(data, vid);

	ctrl_val = readl_relaxed(MMU_VM_REG(data, IDX_CTRL_VM, vid));
	if (!data->async_fault_mode)
		ctrl_val |= CTRL_FAULT_STALL_MODE;
	else
		ctrl_val &= ~CTRL_FAULT_STALL_MODE;
	writel(ctrl_val | CTRL_VID_ENABLE, MMU_VM_REG(data, IDX_CTRL_VM, vid));
}

static inline void __sysmmu_enable(struct sysmmu_drvdata *data)
{
	unsigned int vid;
	u32 ctrl_val = readl_relaxed(data->sfrbase + REG_MMU_CTRL);

	/*
	 * Nur im Port. Android schreibt am Ende „gelesener Wert | An“ und
	 * verlässt sich darauf, dass CTRL auf dem Reset-Wert 0x24 steht (so
	 * nach jedem Einschalten der Energiedomäne, am Gerät 311× gelesen).
	 * Solange die Domäne noch im Zustand des Bootloaders ist – das erste
	 * Resume beim Probe von gs101-drm, bei laufendem Bootbild –, liest
	 * CTRL aber 0 (r292), und die wörtliche Folge schriebe 0x01 statt
	 * 0x25: Übersetzung an ohne Bit 2 (CTRL_INT_ENABLE, der Seitenfehler
	 * bliebe im Stall-Modus stumm) und ohne Bit 5. Deshalb die Bits des
	 * Reset-Werts ergänzen; so steht CTRL in der ersten Sitzung wie in
	 * jeder späteren. Schalter samsung_iommu.ctrl_reset=0 = wie Android.
	 */
	if (ctrl_reset && (ctrl_val & MMU_CTRL_RESET) != MMU_CTRL_RESET) {
		ctrl_val |= MMU_CTRL_RESET;
		data->n_ctrl_ergaenzt++;
	}

	if (!data->no_block_mode)
		writel_relaxed(ctrl_val | CTRL_MMU_BLOCK, data->sfrbase + REG_MMU_CTRL);

	__sysmmu_init_config(data);

	for (vid = 0; vid < __max_vids(data); vid++)
		if (data->pgtable[vid])
			__sysmmu_enable_vid(data, vid);

	writel(ctrl_val | CTRL_MMU_ENABLE, data->sfrbase + REG_MMU_CTRL);
}

static struct samsung_sysmmu_domain *to_sysmmu_domain(struct iommu_domain *dom)
{
	return container_of(dom, struct samsung_sysmmu_domain, domain);
}

static inline void pgtable_flush(void *vastart, void *vaend)
{
	/* Ohne gebundene SysMMU (KUnit) liest keine Hardware die Tabelle. */
	if (!sysmmu_dma_dev)
		return;

	dma_sync_single_for_device(sysmmu_dma_dev, virt_to_phys(vastart),
				   (size_t)(vaend - vastart), DMA_TO_DEVICE);
}

static bool samsung_sysmmu_capable(struct device *dev, enum iommu_cap cap)
{
	return cap == IOMMU_CAP_CACHE_COHERENCY;
}

static struct iommu_domain *samsung_sysmmu_domain_alloc_paging(struct device *dev)
{
	struct samsung_sysmmu_domain *domain;

	domain = kzalloc_obj(*domain);
	if (!domain)
		return NULL;

	domain->page_table =
		(sysmmu_pte_t *)kmem_cache_alloc(flpt_cache,
						 GFP_KERNEL | __GFP_ZERO);
	if (!domain->page_table)
		goto err_pgtable;

	domain->lv2entcnt = kvcalloc(NUM_LV1ENTRIES, sizeof(*domain->lv2entcnt),
				     GFP_KERNEL);
	if (!domain->lv2entcnt)
		goto err_counter;

	pgtable_flush(domain->page_table, domain->page_table + NUM_LV1ENTRIES);

	spin_lock_init(&domain->pgtablelock);
	spin_lock_init(&domain->sysmmu_list_lock);
	INIT_LIST_HEAD(&domain->sysmmu_list);

	/* Android: ops->pgsize_bitmap; die IOVA ist 32 Bit (sysmmu_iova_t) */
	domain->domain.pgsize_bitmap = SECT_SIZE | LPAGE_SIZE | SPAGE_SIZE;
	domain->domain.geometry.aperture_start = 0;
	domain->domain.geometry.aperture_end = DMA_BIT_MASK(32);
	domain->domain.geometry.force_aperture = true;

	return &domain->domain;

err_counter:
	kmem_cache_free(flpt_cache, domain->page_table);
err_pgtable:
	kfree(domain);
	return NULL;
}

static void samsung_sysmmu_domain_free(struct iommu_domain *dom)
{
	struct samsung_sysmmu_domain *domain = to_sysmmu_domain(dom);
	int i;

	WARN_ON(!list_empty(&domain->sysmmu_list));

	for (i = 0; i < NUM_LV1ENTRIES; i++) {
		sysmmu_pte_t *sent = domain->page_table + i;

		if (lv1ent_page(sent)) {
			phys_addr_t base = lv2table_base(sent);

			kmem_cache_free(slpt_cache, phys_to_virt(base));
		}
	}
	kmem_cache_free(flpt_cache, domain->page_table);
	kvfree(domain->lv2entcnt);
	kfree(domain);
}

static inline void samsung_sysmmu_detach_drvdata(struct sysmmu_drvdata *data)
{
	unsigned long flags;

	spin_lock_irqsave(&data->lock, flags);
	if (--data->attached_count[0] == 0) {
		if (pm_runtime_active(data->dev)) {
			__sysmmu_disable(data);
			data->n_disable++;
		}

		list_del(&data->list);
		data->pgtable[0] = 0;
		data->domain = NULL;
		data->client = NULL;
	}
	spin_unlock_irqrestore(&data->lock, flags);
}

/* Androids samsung_sysmmu_detach_dev(); der Kern dieses Baums ruft es nicht mehr */
static void samsung_sysmmu_detach_client(struct sysmmu_clientdata *client,
					 struct device *dev)
{
	struct samsung_sysmmu_domain *domain = to_sysmmu_domain(client->domain);
	struct sysmmu_drvdata *drvdata;
	unsigned long flags;
	phys_addr_t page_table;
	unsigned int i;

	spin_lock_irqsave(&domain->sysmmu_list_lock, flags);
	for (i = 0; i < client->sysmmu_count; i++) {
		drvdata = client->sysmmus[i];

		samsung_sysmmu_detach_drvdata(drvdata);
	}
	spin_unlock_irqrestore(&domain->sysmmu_list_lock, flags);

	client->domain = NULL;

	page_table = virt_to_phys(domain->page_table);
	dev_info(dev, "detached from pgtable %pap\n", &page_table);
}

/* Androids samsung_sysmmu_attach_dev() ohne dma-window und PASID */
static int samsung_sysmmu_attach_client(struct samsung_sysmmu_domain *domain,
					struct sysmmu_clientdata *client,
					struct device *dev)
{
	struct sysmmu_drvdata *drvdata;
	unsigned long flags;
	phys_addr_t page_table;
	int i;

	/* Nach einem Interrupt ohne Kunden gesperrte Leitung wieder freigeben */
	for (i = 0; i < (int)client->sysmmu_count; i++) {
		drvdata = client->sysmmus[i];

		if (drvdata->irq_gesperrt) {
			drvdata->irq_gesperrt = false;
			enable_irq(drvdata->irq);
		}
	}

	page_table = virt_to_phys(domain->page_table);

	spin_lock_irqsave(&domain->sysmmu_list_lock, flags);
	for (i = 0; i < (int)client->sysmmu_count; i++) {
		drvdata = client->sysmmus[i];

		spin_lock(&drvdata->lock);
		if (drvdata->attached_count[0]++ == 0) {
			list_add(&drvdata->list, &domain->sysmmu_list);
			drvdata->domain = &domain->domain;
			drvdata->client = dev;
			drvdata->pgtable[0] = page_table;

			if (pm_runtime_active(drvdata->dev)) {
				__sysmmu_enable(drvdata);
				drvdata->n_enable++;
			}
		} else if (drvdata->pgtable[0] != page_table) {
			dev_err(dev, "%s is already attached to other domain\n",
				dev_name(drvdata->dev));
			/* Android lässt den Zähler hier erhöht stehen */
			drvdata->attached_count[0]--;
			spin_unlock(&drvdata->lock);
			spin_unlock_irqrestore(&domain->sysmmu_list_lock, flags);
			goto err_drvdata_add;
		}
		spin_unlock(&drvdata->lock);
	}
	spin_unlock_irqrestore(&domain->sysmmu_list_lock, flags);

	client->domain = &domain->domain;

	dev_info(dev, "attached with pgtable %pap\n", &page_table);

	return 0;

err_drvdata_add:
	spin_lock_irqsave(&domain->sysmmu_list_lock, flags);
	while (i-- > 0) {
		drvdata = client->sysmmus[i];

		samsung_sysmmu_detach_drvdata(drvdata);
	}
	spin_unlock_irqrestore(&domain->sysmmu_list_lock, flags);

	return -EINVAL;
}

static int samsung_sysmmu_attach_dev(struct iommu_domain *dom,
				     struct device *dev,
				     struct iommu_domain *old)
{
	struct sysmmu_clientdata *client = dev_iommu_priv_get(dev);

	if (!client) {
		dev_err(dev, "has no IOMMU\n");
		return -ENODEV;
	}

	if (client->domain == dom)
		return 0;

	/* Androids Kern ruft vor dem Anbinden detach_dev der alten Domäne */
	if (client->domain)
		samsung_sysmmu_detach_client(client, dev);

	return samsung_sysmmu_attach_client(to_sysmmu_domain(dom), client, dev);
}

/*
 * Identitätsdomäne: Die Hardware wird nicht angefasst. War nie eine
 * Übersetzungsdomäne angebunden, steht die SysMMU im Reset-Zustand
 * (Durchlass) und bleibt dort.
 *
 * Nach einer Übersetzungsdomäne läuft Androids Abschaltfolge. Sie stellt
 * keinen Durchlass her (mit Blockmodus steht der Verkehr, ohne Blockmodus
 * bleibt die Übersetzung mit geleertem TLB an); Durchlass gilt erst wieder
 * nach dem nächsten Aus/An der Energiedomäne. Android kennt diesen Übergang
 * nicht, der Kunde muss dabei ruhen.
 */
static int samsung_sysmmu_identity_attach(struct iommu_domain *identity_domain,
					  struct device *dev,
					  struct iommu_domain *old)
{
	struct sysmmu_clientdata *client = dev_iommu_priv_get(dev);

	if (!client)
		return -ENODEV;

	if (!client->domain)
		return 0;

	samsung_sysmmu_detach_client(client, dev);
	dev_warn(dev,
		 "Übersetzung gelöst; Durchlass erst nach dem nächsten Aus/An der Energiedomäne\n");

	return 0;
}

/*
 * Schnittstelle für Kunden (5e.3 Schritt 3). Android hängt den Handler über
 * iommu_register_device_fault_handler() an das Gerät und meldet mit
 * iommu_report_device_fault(); hier liegt er in den Kundendaten. Der Mutex
 * hält den Handler fest, solange der IRQ-Thread ihn ausführt.
 */
static DEFINE_MUTEX(sysmmu_fault_lock);

/* Kundendaten nur, wenn das Gerät an einer SysMMU dieses Treibers hängt */
static struct sysmmu_clientdata *sysmmu_kundendaten(struct device *dev)
{
	if (!dev || !dev->iommu || !dev->iommu->iommu_dev ||
	    dev->iommu->iommu_dev->ops != &samsung_sysmmu_ops)
		return NULL;

	return dev_iommu_priv_get(dev);
}

int samsung_iommu_register_fault_handler(struct device *dev,
					 samsung_iommu_fault_handler_t handler,
					 void *token)
{
	struct sysmmu_clientdata *client = sysmmu_kundendaten(dev);
	int ret = 0;

	if (!client)
		return -ENODEV;
	if (!handler)
		return -EINVAL;

	mutex_lock(&sysmmu_fault_lock);
	if (client->fault_handler) {
		ret = -EBUSY;
	} else {
		client->fault_handler = handler;
		client->fault_token = token;
	}
	mutex_unlock(&sysmmu_fault_lock);

	return ret;
}
EXPORT_SYMBOL_GPL(samsung_iommu_register_fault_handler);

void samsung_iommu_unregister_fault_handler(struct device *dev)
{
	struct sysmmu_clientdata *client = sysmmu_kundendaten(dev);

	if (!client)
		return;

	mutex_lock(&sysmmu_fault_lock);
	client->fault_handler = NULL;
	client->fault_token = NULL;
	mutex_unlock(&sysmmu_fault_lock);
}
EXPORT_SYMBOL_GPL(samsung_iommu_unregister_fault_handler);

/* -ENODEV: kein Kunde einer SysMMU; sonst SAMSUNG_IOMMU_DURCHLASS/_UEBERSETZUNG */
int samsung_iommu_client_mode(struct device *dev)
{
	struct sysmmu_clientdata *client = sysmmu_kundendaten(dev);

	if (!client)
		return -ENODEV;

	return READ_ONCE(client->domain) ? SAMSUNG_IOMMU_UEBERSETZUNG :
					   SAMSUNG_IOMMU_DURCHLASS;
}
EXPORT_SYMBOL_GPL(samsung_iommu_client_mode);

int samsung_sysmmu_melde_kunden(struct device *dev, unsigned long iova, int flags)
{
	struct sysmmu_clientdata *client = sysmmu_kundendaten(dev);
	int ret = -ENOENT;

	if (!client)
		return ret;

	mutex_lock(&sysmmu_fault_lock);
	if (client->fault_handler)
		ret = client->fault_handler(dev, iova, flags, client->fault_token);
	mutex_unlock(&sysmmu_fault_lock);

	return ret;
}

static const struct iommu_domain_ops samsung_sysmmu_identity_ops = {
	.attach_dev = samsung_sysmmu_identity_attach,
};

static struct iommu_domain samsung_sysmmu_identity_domain = {
	.type = IOMMU_DOMAIN_IDENTITY,
	.ops = &samsung_sysmmu_identity_ops,
};

static inline sysmmu_pte_t make_sysmmu_pte(phys_addr_t paddr,
					   unsigned int pgsize, unsigned int attr)
{
	return ((sysmmu_pte_t)((paddr) >> PG_ENT_SHIFT)) | pgsize | attr;
}

static sysmmu_pte_t *alloc_lv2entry(struct samsung_sysmmu_domain *domain,
				    sysmmu_pte_t *sent, sysmmu_iova_t iova,
				    atomic_t *pgcounter, gfp_t gfp)
{
	if (lv1ent_section(sent)) {
		WARN(1, "Trying to install second level page table for va %#010x over valid 1MB descriptor: %#010x",
		     iova, *sent);
		return ERR_PTR(-EADDRINUSE);
	}

	/* Android: BUG() */
	if (WARN(!(lv1ent_page(sent) || *sent == 0),
		 "Found invalid first level page descriptor %#010x when trying to map va %#010x",
		 *sent, iova))
		return ERR_PTR(-EINVAL);

	if (lv1ent_unmapped(sent)) {
		unsigned long flags;
		sysmmu_pte_t *pent;

		pent = kmem_cache_zalloc(slpt_cache, gfp);
		if (!pent)
			return ERR_PTR(-ENOMEM);

		spin_lock_irqsave(&domain->pgtablelock, flags);
		if (lv1ent_unmapped(sent)) {
			*sent = make_sysmmu_pte(virt_to_phys(pent),
						SLPD_FLAG, 0);
			kmemleak_ignore(pent);
			atomic_set(pgcounter, 0);
			pgtable_flush(pent, pent + NUM_LV2ENTRIES);
			pgtable_flush(sent, sent + 1);
		} else {
			/* allocated entry is not used, so free it. */
			kmem_cache_free(slpt_cache, pent);
		}
		spin_unlock_irqrestore(&domain->pgtablelock, flags);
	}

	return page_entry(sent, iova);
}

static inline void clear_page_table(sysmmu_pte_t *ent, unsigned int n)
{
	memset(ent, 0, sizeof(*ent) * n);
}

static int lv1set_section(struct samsung_sysmmu_domain *domain,
			  sysmmu_pte_t *sent, sysmmu_iova_t iova,
			  phys_addr_t paddr, int prot, atomic_t *pgcnt)
{
	unsigned int attr = !!(prot & IOMMU_CACHE) ? FLPD_SHAREABLE_FLAG : 0;
	sysmmu_pte_t *pent_to_free = NULL;

	if (lv1ent_section(sent)) {
		WARN(1, "Trying to map 1MB@%#010x over valid 1MB descriptor: %#010x",
		     iova, *sent);
		return -EADDRINUSE;
	}

	if (lv1ent_page(sent)) {
		if (atomic_read(pgcnt) != 0) {
			WARN(1, "Trying to map 1MB@%#010x over base address of second level page table: %#010x",
			     iova, *sent);
			return -EADDRINUSE;
		}

		pent_to_free = page_entry(sent, 0);
		atomic_set(pgcnt, NUM_LV2ENTRIES);
	}

	*sent = make_sysmmu_pte(paddr, SECT_FLAG, attr);
	pgtable_flush(sent, sent + 1);

	if (pent_to_free) {
		struct iommu_iotlb_gather gather = {
			.start = iova,
			.end = iova + SECT_SIZE - 1,
		};

		iommu_iotlb_sync(&domain->domain, &gather);
		kmem_cache_free(slpt_cache, pent_to_free);
	}

	return 0;
}

static int lv2set_page(sysmmu_pte_t *pent, phys_addr_t paddr,
		       size_t size, int prot, atomic_t *pgcnt)
{
	unsigned int attr = !!(prot & IOMMU_CACHE) ? SLPD_SHAREABLE_FLAG : 0;

	if (size == SPAGE_SIZE) {
		if (WARN_ON(!lv2ent_unmapped(pent)))
			return -EADDRINUSE;

		*pent = make_sysmmu_pte(paddr, SPAGE_FLAG, attr);
		atomic_inc(pgcnt);
	} else {	/* size == LPAGE_SIZE */
		unsigned int i;

		for (i = 0; i < SPAGES_PER_LPAGE; i++, pent++) {
			if (WARN_ON(!lv2ent_unmapped(pent))) {
				clear_page_table(pent - i, i);
				return -EADDRINUSE;
			}

			*pent = make_sysmmu_pte(paddr, LPAGE_FLAG, attr);
		}
		atomic_add(SPAGES_PER_LPAGE, pgcnt);
	}

	return 0;
}

static int samsung_sysmmu_map(struct iommu_domain *dom, unsigned long l_iova,
			      phys_addr_t paddr, size_t size, int prot,
			      gfp_t gfp)
{
	struct samsung_sysmmu_domain *domain = to_sysmmu_domain(dom);
	sysmmu_iova_t iova = (sysmmu_iova_t)l_iova;
	atomic_t *lv2entcnt = &domain->lv2entcnt[lv1ent_offset(iova)];
	sysmmu_pte_t *entry;
	int ret = -ENOMEM;

	/* Do not use IO coherency if iOMMU_PRIV exists */
	if (!!(prot & IOMMU_PRIV))
		prot &= ~IOMMU_CACHE;

	entry = section_entry(domain->page_table, iova);

	if (size == SECT_SIZE) {
		ret = lv1set_section(domain, entry, iova, paddr, prot,
				     lv2entcnt);
	} else {
		sysmmu_pte_t *pent;

		pent = alloc_lv2entry(domain, entry, iova, lv2entcnt, gfp);

		if (IS_ERR(pent))
			ret = PTR_ERR(pent);
		else
			ret = lv2set_page(pent, paddr, size, prot, lv2entcnt);
	}

	if (ret)
		pr_err("failed to map %#zx @ %#x, ret:%d\n", size, iova, ret);

	return ret;
}

/* Der Kern dieses Baums kennt nur map_pages; Android: .map je Seite */
static int samsung_sysmmu_map_pages(struct iommu_domain *dom, unsigned long iova,
				    phys_addr_t paddr, size_t pgsize,
				    size_t pgcount, int prot, gfp_t gfp,
				    size_t *mapped)
{
	int ret;

	while (pgcount--) {
		ret = samsung_sysmmu_map(dom, iova, paddr, pgsize, prot, gfp);
		if (ret)
			return ret;

		iova += pgsize;
		paddr += pgsize;
		*mapped += pgsize;
	}

	return 0;
}

static inline void clear_and_flush_pgtable(sysmmu_pte_t *ent, int count, atomic_t *lv2entcnt)
{
	clear_page_table(ent, count);
	pgtable_flush(ent, ent + count);
	if (lv2entcnt)
		atomic_sub(count, lv2entcnt);
}

static void unmap_slpt(struct samsung_sysmmu_domain *domain, unsigned long iova, size_t size)
{
	sysmmu_pte_t *sent, *pent;
	unsigned long section_end, end = iova + size;
	atomic_t *lv2entcnt;
	int nent;

	sent = section_entry(domain->page_table, iova);
	while (iova < end) {
		section_end = (iova + SECT_SIZE) & SECT_MASK;
		if (end < section_end)
			section_end = end;

		if (WARN_ON(!lv1ent_page(sent)))
			goto next_section;

		pent = page_entry(sent, iova);
		lv2entcnt = &domain->lv2entcnt[lv1ent_offset(iova)];
		nent = (section_end - iova) >> SPAGE_ORDER;
		clear_and_flush_pgtable(pent, nent, lv2entcnt);

next_section:
		iova = section_end;
		sent++;
	}
}

static size_t samsung_sysmmu_unmap_pages(struct iommu_domain *dom, unsigned long iova_org,
					 size_t pgsize, size_t pgcount,
					 struct iommu_iotlb_gather *gather)
{
	struct samsung_sysmmu_domain *domain = to_sysmmu_domain(dom);
	unsigned long iova = iova_org;
	size_t size = pgsize * pgcount;

	if (pgsize == SECT_SIZE) {
		sysmmu_pte_t *sent, *flush_start;
		unsigned long flush_count = 0;

		sent = section_entry(domain->page_table, iova);
		flush_start = sent;
		while (pgcount--) {
			if (lv1ent_page(sent)) {
				if (flush_count) {
					clear_and_flush_pgtable(flush_start, flush_count, NULL);
					flush_count = 0;
				}
				flush_start = sent + 1;
				unmap_slpt(domain, iova, SECT_SIZE);
			} else {
				flush_count++;
			}
			iova += SECT_SIZE;
			sent++;
		}
		if (flush_count)
			clear_and_flush_pgtable(flush_start, flush_count, NULL);
	} else {
		unmap_slpt(domain, iova, size);
	}

	iommu_iotlb_gather_add_page(dom, gather, iova_org, size);

	return size;
}

static void samsung_sysmmu_flush_iotlb_all(struct iommu_domain *dom)
{
	unsigned long flags;
	struct samsung_sysmmu_domain *domain = to_sysmmu_domain(dom);
	struct sysmmu_drvdata *drvdata;

	spin_lock_irqsave(&domain->sysmmu_list_lock, flags);
	list_for_each_entry(drvdata, &domain->sysmmu_list, list) {
		spin_lock(&drvdata->lock);
		if (drvdata->attached_count[0] && drvdata->rpm_resume)
			__sysmmu_tlb_invalidate_all(drvdata, 0);
		spin_unlock(&drvdata->lock);
	}
	spin_unlock_irqrestore(&domain->sysmmu_list_lock, flags);
}

static int samsung_sysmmu_iotlb_sync_map(struct iommu_domain *dom,
					 unsigned long iova, size_t size)
{
	struct samsung_sysmmu_domain *domain = to_sysmmu_domain(dom);
	sysmmu_pte_t *sent, *pent;
	unsigned long section_end, end = iova + size;
	int idx_count;

	sent = section_entry(domain->page_table, iova);

	while (iova < end) {
		section_end = (iova + SECT_SIZE) & SECT_MASK;
		if (end < section_end)
			section_end = end;

		if (lv1ent_section(sent))
			goto next_section;

		pent = page_entry(sent, iova);
		idx_count = (section_end - iova) >> SPAGE_ORDER;
		pgtable_flush(pent, pent + idx_count);

next_section:
		iova = section_end;
		sent++;
	}

	return 0;
}

static void samsung_sysmmu_iotlb_sync(struct iommu_domain *dom,
				      struct iommu_iotlb_gather *gather)
{
	unsigned long flags;
	struct samsung_sysmmu_domain *domain = to_sysmmu_domain(dom);
	struct sysmmu_drvdata *drvdata;

	spin_lock_irqsave(&domain->sysmmu_list_lock, flags);
	list_for_each_entry(drvdata, &domain->sysmmu_list, list) {
		spin_lock(&drvdata->lock);
		if (drvdata->attached_count[0] && drvdata->rpm_resume)
			__sysmmu_tlb_invalidate(drvdata, 0, gather->start, gather->end);
		spin_unlock(&drvdata->lock);
	}
	spin_unlock_irqrestore(&domain->sysmmu_list_lock, flags);
}

static phys_addr_t samsung_sysmmu_iova_to_phys(struct iommu_domain *dom,
					       dma_addr_t d_iova)
{
	struct samsung_sysmmu_domain *domain = to_sysmmu_domain(dom);
	sysmmu_iova_t iova = (sysmmu_iova_t)d_iova;
	sysmmu_pte_t *entry;
	phys_addr_t phys = 0;

	entry = section_entry(domain->page_table, iova);

	if (lv1ent_section(entry)) {
		phys = section_phys(entry) + section_offs(iova);
	} else if (lv1ent_page(entry)) {
		entry = page_entry(entry, iova);

		if (lv2ent_large(entry))
			phys = lpage_phys(entry) + lpage_offs(iova);
		else if (lv2ent_small(entry))
			phys = spage_phys(entry) + spage_offs(iova);
	}

	return phys;
}

static struct iommu_device *samsung_sysmmu_probe_device(struct device *dev)
{
	struct sysmmu_clientdata *client = dev_iommu_priv_get(dev);
	int i;

	if (!client || !client->sysmmu_count) {
		dev_dbg(dev, "IOMMU instance data is not initialized\n");
		return ERR_PTR(-ENODEV);
	}

	client->dev_link = kcalloc(client->sysmmu_count,
				   sizeof(*client->dev_link), GFP_KERNEL);
	if (!client->dev_link)
		return ERR_PTR(-ENOMEM);

	for (i = 0; i < (int)client->sysmmu_count; i++) {
		client->dev_link[i] =
			device_link_add(dev,
					client->sysmmus[i]->dev,
					DL_FLAG_STATELESS | DL_FLAG_PM_RUNTIME);
		if (!client->dev_link[i]) {
			dev_err(dev, "failed to add device link of %s\n",
				dev_name(client->sysmmus[i]->dev));
			while (i-- > 0)
				device_link_del(client->dev_link[i]);
			kfree(client->dev_link);
			client->dev_link = NULL;
			return ERR_PTR(-EINVAL);
		}
		dev_dbg(dev, "device link to %s\n",
			dev_name(client->sysmmus[i]->dev));
	}

	return &client->sysmmus[0]->iommu;
}

static void samsung_sysmmu_release_device(struct device *dev)
{
	struct sysmmu_clientdata *client = dev_iommu_priv_get(dev);
	unsigned int i;

	if (!client)
		return;

	if (client->dev_link) {
		for (i = 0; i < client->sysmmu_count; i++)
			device_link_del(client->dev_link[i]);
		kfree(client->dev_link);
	}
	kfree(client->sysmmus);
	kfree(client);
}

static int samsung_sysmmu_of_xlate(struct device *dev,
				   const struct of_phandle_args *args)
{
	struct platform_device *sysmmu = of_find_device_by_node(args->np);
	struct sysmmu_drvdata *data;
	struct sysmmu_drvdata **new_link;
	struct sysmmu_clientdata *client;
	unsigned int fwid = 0;
	unsigned int i;
	int ret;

	if (!sysmmu)
		return -ENODEV;

	data = platform_get_drvdata(sysmmu);
	put_device(&sysmmu->dev);
	if (!data)
		return -ENODEV;

	client = dev_iommu_priv_get(dev);
	if (client) {
		/* Wiederholter Aufruf nach einem zurückgestellten Probe */
		for (i = 0; i < client->sysmmu_count; i++)
			if (client->sysmmus[i] == data)
				return 0;
	}

	ret = iommu_fwspec_add_ids(dev, &fwid, 1);
	if (ret) {
		dev_err(dev, "failed to add fwspec. (err:%d)\n", ret);
		return ret;
	}

	if (!client) {
		client = kzalloc_obj(*client);
		if (!client)
			return -ENOMEM;
		dev_iommu_priv_set(dev, client);
	}

	new_link = krealloc_array(client->sysmmus, client->sysmmu_count + 1,
				  sizeof(data), GFP_KERNEL);
	if (!new_link)
		return -ENOMEM;

	client->sysmmus = new_link;
	client->sysmmus[client->sysmmu_count++] = data;

	dev_info(dev, "has sysmmu %s (total count:%d)\n",
		 dev_name(data->dev), client->sysmmu_count);

	return ret;
}

static int samsung_sysmmu_def_domain_type(struct device *dev)
{
	return durchlass ? IOMMU_DOMAIN_IDENTITY : 0;
}

static const struct iommu_ops samsung_sysmmu_ops = {
	.capable		= samsung_sysmmu_capable,
	.identity_domain	= &samsung_sysmmu_identity_domain,
	.release_domain		= &samsung_sysmmu_identity_domain,
	.domain_alloc_paging	= samsung_sysmmu_domain_alloc_paging,
	.probe_device		= samsung_sysmmu_probe_device,
	.release_device		= samsung_sysmmu_release_device,
	.device_group		= generic_single_device_group,
	.of_xlate		= samsung_sysmmu_of_xlate,
	.get_resv_regions	= iommu_dma_get_resv_regions,
	.def_domain_type	= samsung_sysmmu_def_domain_type,
	.default_domain_ops	= &(const struct iommu_domain_ops) {
		.attach_dev		= samsung_sysmmu_attach_dev,
		.map_pages		= samsung_sysmmu_map_pages,
		.unmap_pages		= samsung_sysmmu_unmap_pages,
		.flush_iotlb_all	= samsung_sysmmu_flush_iotlb_all,
		.iotlb_sync_map		= samsung_sysmmu_iotlb_sync_map,
		.iotlb_sync		= samsung_sysmmu_iotlb_sync,
		.iova_to_phys		= samsung_sysmmu_iova_to_phys,
		.free			= samsung_sysmmu_domain_free,
	}
};

static int sysmmu_get_hw_info(struct sysmmu_drvdata *data)
{
	data->version = __sysmmu_get_hw_version(data);
	data->num_tlb = __sysmmu_get_tlb_num(data);

	/* Default value */
	data->reg_set = sysmmu_reg_set[REG_IDX_DEFAULT];

	if (__sysmmu_get_capa_vcr_enabled(data)) {
		data->reg_set = sysmmu_reg_set[REG_IDX_VM];
		data->has_vcr = true;
	}
	if (__sysmmu_get_capa_no_block_mode(data))
		data->no_block_mode = true;

	return 0;
}

/* Aus Androids sysmmu_parse_tlb_property(): Einträge über der TLB-Anzahl verwerfen */
static void sysmmu_set_tlb_property(struct sysmmu_drvdata *drvdata,
				    struct tlb_config *cfg, int cnt)
{
	struct tlb_props *tlb_props = &drvdata->tlb_props;
	int i;

	for (i = 0; i < cnt; i++) {
		if (cfg[i].index >= drvdata->num_tlb) {
			dev_err(drvdata->dev, "invalid index %d is ignored. (max:%d)\n",
				cfg[i].index, drvdata->num_tlb);
			cfg[i].index = UNUSED_TLB_INDEX;
		}
	}

	tlb_props->id_cnt = cnt;
	tlb_props->cfg = cfg;
}

static int sysmmu_parse_tlb_property(struct device *dev,
				     struct sysmmu_drvdata *drvdata)
{
	const char *default_props_name = "sysmmu,default_tlb";
	const char *props_name = "sysmmu,tlb_property";
	struct tlb_props *tlb_props = &drvdata->tlb_props;
	struct tlb_config *cfg;
	int cnt, ret;
	size_t readsize;

	if (of_property_read_u32(dev->of_node, default_props_name,
				 &tlb_props->default_cfg))
		tlb_props->default_cfg = DEFAULT_TLB_NONE;

	cnt = of_property_count_elems_of_size(dev->of_node, props_name,
					      sizeof(*cfg));
	if (cnt <= 0)
		return 0;

	cfg = devm_kcalloc(dev, (unsigned int)cnt, sizeof(*cfg), GFP_KERNEL);
	if (!cfg)
		return -ENOMEM;

	readsize = (unsigned int)cnt * sizeof(*cfg) / sizeof(u32);
	ret = of_property_read_variable_u32_array(dev->of_node, props_name,
						  (u32 *)cfg,
						  readsize, readsize);
	if (ret < 0) {
		dev_err(dev, "failed to get tlb property, return %d\n", ret);
		return ret;
	}

	sysmmu_set_tlb_property(drvdata, cfg, cnt);

	return 0;
}

static int sysmmu_parse_dt(struct device *sysmmu, struct sysmmu_drvdata *data)
{
	u32 qos;
	int ret;

	/* Parsing QoS */
	data->qos = DEFAULT_QOS_VALUE;
	ret = of_property_read_u32_index(sysmmu->of_node, "qos", 0, &qos);
	if (!ret && qos > 15)
		dev_err(sysmmu, "Invalid QoS value %d, use default.\n", qos);
	else if (!ret)
		data->qos = (int)qos;

	data->no_s2pf = of_property_read_bool(sysmmu->of_node, "sysmmu,no-s2pf");

	/* Kein Secure-IRQ, kein secure_base, keine panic-action (siehe Kopf) */

	data->hide_page_fault = of_property_read_bool(sysmmu->of_node,
						      "sysmmu,hide-page-fault");
	/* use async fault mode */
	data->async_fault_mode = of_property_read_bool(sysmmu->of_node,
						       "sysmmu,async-fault");

	ret = sysmmu_parse_tlb_property(sysmmu, data);
	if (ret)
		dev_err(sysmmu, "Failed to parse TLB property\n");

	return ret;
}

/* debugfs „lesen“ (Schritt 1): genau ein Register je Befehl */

struct sysmmu_reg {
	const char *name;
	u32 offset;
};

static const struct sysmmu_reg sysmmu_lesbar[] = {
	{ "version", REG_MMU_VERSION },
	{ "capa1", REG_MMU_CAPA1_V7 },
	{ "ctrl", REG_MMU_CTRL },
	{ "cfg", REG_MMU_CFG },
};

static int sysmmu_lese_register(struct sysmmu_drvdata *data,
				const struct sysmmu_reg *reg)
{
	struct device *dev = data->dev;
	u32 val;
	int ret;

	/* Das Resume schaltet Domäne und Takt ein und schreibt ohne Kunden nichts */
	ret = pm_runtime_resume_and_get(dev);
	if (ret) {
		dev_err(dev, "Runtime-Resume gescheitert: %d\n", ret);
		return ret;
	}

	dev_info(dev, "lese %s 0x%03x\n", reg->name, reg->offset);
	val = readl(data->sfrbase + reg->offset);
	dev_info(dev, "%s 0x%03x = 0x%08x\n", reg->name, reg->offset, val);

	data->letztes = reg;
	data->letzter_wert = val;
	data->gelesen++;

	pm_runtime_put(dev);
	return 0;
}

static ssize_t sysmmu_lesen_write(struct file *file, const char __user *ubuf,
				  size_t len, loff_t *ppos)
{
	struct seq_file *s = file->private_data;
	struct sysmmu_drvdata *data = s->private;
	char buf[16];
	unsigned int i;
	int ret;

	if (len == 0 || len >= sizeof(buf))
		return -EINVAL;
	if (copy_from_user(buf, ubuf, len))
		return -EFAULT;
	buf[len] = '\0';

	if (!lesen) {
		dev_info(data->dev, "Lesen gesperrt (samsung_iommu.lesen=0)\n");
		return -EPERM;
	}

	for (i = 0; i < ARRAY_SIZE(sysmmu_lesbar); i++)
		if (sysfs_streq(buf, sysmmu_lesbar[i].name))
			break;
	if (i == ARRAY_SIZE(sysmmu_lesbar))
		return -EINVAL;

	ret = mutex_lock_interruptible(&data->lesen_lock);
	if (ret)
		return ret;
	ret = sysmmu_lese_register(data, &sysmmu_lesbar[i]);
	mutex_unlock(&data->lesen_lock);

	return ret ? ret : len;
}

/* Zeigt nur gemerkte Werte, fasst die Hardware nicht an */
static int sysmmu_lesen_show(struct seq_file *s, void *unused)
{
	struct sysmmu_drvdata *data = s->private;
	unsigned int i;
	int ret;

	ret = mutex_lock_interruptible(&data->lesen_lock);
	if (ret)
		return ret;

	seq_puts(s, "Befehle:");
	for (i = 0; i < ARRAY_SIZE(sysmmu_lesbar); i++)
		seq_printf(s, " %s", sysmmu_lesbar[i].name);
	seq_printf(s, "\nTakt: %s\n", data->clk ? "gate" : "keiner");
	seq_printf(s, "gelesen: %u\n", data->gelesen);
	if (data->letztes)
		seq_printf(s, "zuletzt: %s 0x%03x = 0x%08x\n",
			   data->letztes->name, data->letztes->offset,
			   data->letzter_wert);
	else
		seq_puts(s, "zuletzt: -\n");

	mutex_unlock(&data->lesen_lock);
	return 0;
}

static int sysmmu_lesen_open(struct inode *inode, struct file *file)
{
	return single_open(file, sysmmu_lesen_show, inode->i_private);
}

static const struct file_operations sysmmu_lesen_fops = {
	.owner = THIS_MODULE,
	.open = sysmmu_lesen_open,
	.read = seq_read,
	.write = sysmmu_lesen_write,
	.llseek = seq_lseek,
	.release = single_release,
};

/* debugfs „status“: nur gemerkte Werte, kein Hardwarezugriff */
static int sysmmu_status_show(struct seq_file *s, void *unused)
{
	struct sysmmu_drvdata *data = s->private;
	const char *zustand;
	unsigned long flags;
	int i;

	spin_lock_irqsave(&data->lock, flags);

	if (!data->attached_count[0])
		zustand = "Durchlass (unberührt)";
	else if (data->rpm_resume)
		zustand = "an";
	else
		zustand = "aus";

	seq_printf(s, "Version: %d.%d.%d\n", MMU_MAJ_VER(data->version),
		   MMU_MIN_VER(data->version), MMU_REV_VER(data->version));
	seq_printf(s, "VCR: %d\n", data->has_vcr);
	seq_printf(s, "Blockmodus: %d\n", !data->no_block_mode);
	seq_printf(s, "TLBs: %u\n", data->num_tlb);
	seq_printf(s, "QoS: %d\n", data->qos);
	seq_printf(s, "Fehlermodus: %s\n",
		   data->async_fault_mode ? "async" : "stall");
	seq_printf(s, "TLB-Vorgabe: 0x%08x\n", data->tlb_props.default_cfg);
	for (i = 0; i < data->tlb_props.id_cnt; i++) {
		struct tlb_config *cfg = &data->tlb_props.cfg[i];

		if (cfg->index == UNUSED_TLB_INDEX)
			seq_puts(s, "TLB -: verworfen\n");
		else
			seq_printf(s, "TLB %u: cfg 0x%02x match_cfg 0x%03x match_id 0x%08x\n",
				   cfg->index, cfg->cfg, cfg->match_cfg,
				   cfg->match_id);
	}
	seq_printf(s, "Takt: %s\n", data->clk ? "gate" : "keiner");
	seq_printf(s, "Vorgabe: %s\n", durchlass ? "Durchlass" : "Übersetzung");
	seq_printf(s, "Zustand: %s\n", zustand);
	seq_printf(s, "Runtime-PM: %s\n", data->rpm_resume ? "aktiv" : "ruht");
	seq_printf(s, "angebunden: %d\n", data->attached_count[0]);
	seq_printf(s, "Tabelle: %pa\n", &data->pgtable[0]);
	seq_printf(s, "Resume: %u\n", data->n_resume);
	seq_printf(s, "Suspend: %u\n", data->n_suspend);
	seq_printf(s, "Einschaltfolgen: %u\n", data->n_enable);
	seq_printf(s, "Abschaltfolgen: %u\n", data->n_disable);
	seq_printf(s, "CTRL nach Resume: gleich %u, abweichend %u (Reset 0x%02x, zuletzt 0x%08x",
		   data->n_ctrl_gleich, data->n_ctrl_abweichend, MMU_CTRL_RESET,
		   data->ctrl_resume);
	if (data->n_ctrl_abweichend)
		seq_printf(s, ", zuletzt abweichend 0x%08x", data->ctrl_abweichend);
	seq_puts(s, ")\n");
	seq_printf(s, "CTRL unerwartet: %u", data->n_ctrl_unerwartet);
	if (data->n_ctrl_unerwartet)
		seq_printf(s, " (zuletzt Resume Nr. %u: zweites Lesen 0x%08x, VERSION 0x%08x = %s)",
			   data->resume_unerwartet, data->ctrl_zweit,
			   data->version_unerwartet,
			   data->version_unerwartet == MMU_VERSION_DPU ?
			   "erreichbar" : "nicht erreichbar");
	seq_putc(s, '\n');
	seq_printf(s, "CTRL-Reset-Bits ergänzt: %u (Schalter ctrl_reset=%d)\n",
		   data->n_ctrl_ergaenzt, ctrl_reset);
	seq_printf(s, "Fehler: %u\n", data->n_fehler);
	seq_printf(s, "unerwartete Interrupts: %u%s\n", data->n_irq_unerwartet,
		   data->irq_gesperrt ? " (Leitung gesperrt)" : "");

	spin_unlock_irqrestore(&data->lock, flags);
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(sysmmu_status);

static void sysmmu_debugfs_entfernen(void *dentry)
{
	debugfs_remove_recursive(dentry);
}

static void sysmmu_iommu_entfernen(void *iommu)
{
	iommu_device_sysfs_remove(iommu);
}

static int samsung_sysmmu_device_probe(struct platform_device *pdev)
{
	struct sysmmu_drvdata *data;
	struct device *dev = &pdev->dev;
	struct dentry *dir;
	int irq, ret;

	data = devm_kzalloc(dev, sizeof(*data), GFP_KERNEL);
	if (!data)
		return -ENOMEM;

	data->sfrbase = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(data->sfrbase))
		return PTR_ERR(data->sfrbase);

	irq = platform_get_irq(pdev, 0);
	if (irq < 0)
		return irq;
	data->irq = irq;

	/*
	 * Wie Android: Takt „gate“, darf fehlen. Android schaltet ihn nie; hier
	 * hält er CMU_DPU wach, solange die SysMMU Runtime-aktiv ist (Schritt 1).
	 */
	data->clk = devm_clk_get_optional(dev, "gate");
	if (IS_ERR(data->clk))
		return dev_err_probe(dev, PTR_ERR(data->clk),
				     "failed to get clock!\n");

	INIT_LIST_HEAD(&data->list);
	spin_lock_init(&data->lock);
	ret = devm_mutex_init(dev, &data->lesen_lock);
	if (ret)
		return ret;
	ratelimit_state_init(&data->dump_rs, 10 * HZ, 2);
	data->dev = dev;
	data->reg_set = sysmmu_reg_set[REG_IDX_DEFAULT];
	platform_set_drvdata(pdev, data);

	ret = devm_pm_runtime_enable(dev);
	if (ret)
		return ret;

	/*
	 * Android liest VERSION und CAPA1 ohne Runtime-PM-Referenz (die Domäne
	 * ist dort beim Start an). Hier ausdrücklich mit Referenz; das Resume
	 * schreibt nichts, weil keine Domäne angebunden ist.
	 */
	ret = pm_runtime_resume_and_get(dev);
	if (ret)
		return dev_err_probe(dev, ret, "Runtime-Resume gescheitert\n");
	ret = sysmmu_get_hw_info(data);
	pm_runtime_put_sync(dev);
	if (ret) {
		dev_err(dev, "failed to get h/w info\n");
		return ret;
	}

	ret = sysmmu_parse_dt(data->dev, data);
	if (ret)
		return ret;

	/* Android fordert den IRQ vor dem Lesen an; hier erst mit fertigen Daten */
	ret = devm_request_threaded_irq(dev, (unsigned int)irq, samsung_sysmmu_irq,
					samsung_sysmmu_irq_thread,
					IRQF_ONESHOT, dev_name(dev), data);
	if (ret) {
		dev_err(dev, "unabled to register handler of irq %d\n", irq);
		return ret;
	}

	ret = iommu_device_sysfs_add(&data->iommu, data->dev,
				     NULL, dev_name(dev));
	if (ret) {
		dev_err(dev, "failed to register iommu in sysfs\n");
		return ret;
	}
	ret = devm_add_action_or_reset(dev, sysmmu_iommu_entfernen, &data->iommu);
	if (ret)
		return ret;

	if (!sysmmu_dma_dev)
		sysmmu_dma_dev = dev;

	ret = iommu_device_register(&data->iommu, &samsung_sysmmu_ops, dev);
	if (ret) {
		dev_err(dev, "failed to register iommu\n");
		return ret;
	}

	dir = debugfs_create_dir(dev_name(dev), sysmmu_debugfs_root);
	debugfs_create_file("lesen", 0600, dir, data, &sysmmu_lesen_fops);
	debugfs_create_file("status", 0400, dir, data, &sysmmu_status_fops);
	ret = devm_add_action_or_reset(dev, sysmmu_debugfs_entfernen, dir);
	if (ret) {
		iommu_device_unregister(&data->iommu);
		return ret;
	}

	dev_info(dev, "initialized IOMMU. Ver %d.%d.%d, %sgate clock\n",
		 MMU_MAJ_VER(data->version),
		 MMU_MIN_VER(data->version),
		 MMU_REV_VER(data->version),
		 data->clk ? "" : "no ");
	dev_info(dev, "VCR %d, Blockmodus %d, %u TLBs, Vorgabe %s\n",
		 data->has_vcr, !data->no_block_mode, data->num_tlb,
		 durchlass ? "Durchlass" : "Übersetzung");
	return 0;
}

static int __maybe_unused samsung_sysmmu_runtime_suspend(struct device *sysmmu)
{
	unsigned long flags;
	struct sysmmu_drvdata *drvdata = dev_get_drvdata(sysmmu);

	spin_lock_irqsave(&drvdata->lock, flags);
	drvdata->rpm_resume = false;
	drvdata->n_suspend++;
	if (drvdata->attached_count[0] > 0) {
		__sysmmu_disable(drvdata);
		drvdata->n_disable++;
	}
	spin_unlock_irqrestore(&drvdata->lock, flags);

	/* Nur im Port: Takt „gate“, siehe Probe */
	clk_disable_unprepare(drvdata->clk);

	return 0;
}

/*
 * Diagnose (5e.3 Schritt 4), nur im Port: Im Resume – Energiedomäne und
 * Takt sind an – MMU_CTRL einmal lesen und mit dem Reset-Wert vergleichen.
 * Belegt ohne Schreibzugriff, dass die SysMMU nach jedem Einschalten der
 * Domäne im Durchlass steht, und dass die Kette Kunde → Gerätelink → Resume
 * läuft. Mit angebundener Übersetzungsdomäne ist „abweichend“ (0x25) nach
 * einem Suspend ohne Aus der Domäne der erwartete Wert, weil Androids
 * Abschaltfolge ohne Blockmodus das An-Bit stehen lässt. Gelesen wird vor
 * der Einschaltfolge; __sysmmu_enable() liest CTRL danach selbst.
 *
 * Jeder andere Wert ist unerwartet (r292: 0 in den beiden Resumes beim
 * Start). Dann zusätzlich CTRL ein zweites Mal und MMU_VERSION lesen –
 * beides Register, die Android im selben Zustand auch liest: Liefert
 * VERSION 0x80200001, ist der Block erreichbar und getaktet, und der Wert
 * ist der Inhalt von CTRL; lesen alle drei 0, antwortet der Block nicht.
 * Rückgabe: true bei einem unerwarteten Wert.
 */
static bool sysmmu_pruefe_ctrl(struct sysmmu_drvdata *drvdata)
{
	u32 ctrl;

	if (!lesen)
		return false;

	ctrl = readl_relaxed(drvdata->sfrbase + REG_MMU_CTRL);
	drvdata->ctrl_resume = ctrl;
	if (ctrl == MMU_CTRL_RESET) {
		drvdata->n_ctrl_gleich++;
		return false;
	}
	drvdata->n_ctrl_abweichend++;
	drvdata->ctrl_abweichend = ctrl;

	if (drvdata->attached_count[0] > 0 &&
	    ctrl == (MMU_CTRL_RESET | CTRL_MMU_ENABLE))
		return false;

	drvdata->n_ctrl_unerwartet++;
	drvdata->resume_unerwartet = drvdata->n_resume;
	drvdata->ctrl_zweit = readl_relaxed(drvdata->sfrbase + REG_MMU_CTRL);
	drvdata->version_unerwartet = readl_relaxed(drvdata->sfrbase +
						    REG_MMU_VERSION);

	return true;
}

static int __maybe_unused samsung_sysmmu_runtime_resume(struct device *sysmmu)
{
	unsigned long flags;
	struct sysmmu_drvdata *drvdata = dev_get_drvdata(sysmmu);
	bool abweichend, kunde;
	int ret;

	/* Nur im Port: Takt „gate“, siehe Probe */
	ret = clk_prepare_enable(drvdata->clk);
	if (ret) {
		dev_err(sysmmu, "Takt ließ sich nicht einschalten: %d\n", ret);
		return ret;
	}

	spin_lock_irqsave(&drvdata->lock, flags);
	drvdata->rpm_resume = true;
	drvdata->n_resume++;
	abweichend = sysmmu_pruefe_ctrl(drvdata);
	kunde = drvdata->attached_count[0] > 0;
	if (kunde) {
		__sysmmu_enable(drvdata);
		drvdata->n_enable++;
	}
	spin_unlock_irqrestore(&drvdata->lock, flags);

	if (abweichend)
		dev_warn_ratelimited(sysmmu,
				     "%s, aber CTRL 0x%08x statt 0x%02x nach dem Resume Nr. %u (zweites Lesen 0x%08x, VERSION 0x%08x: Block %s)\n",
				     kunde ? "Übersetzung" : "Durchlass",
				     drvdata->ctrl_abweichend, MMU_CTRL_RESET,
				     drvdata->resume_unerwartet,
				     drvdata->ctrl_zweit,
				     drvdata->version_unerwartet,
				     drvdata->version_unerwartet == MMU_VERSION_DPU ?
				     "erreichbar" : "nicht erreichbar");

	return 0;
}

static int __maybe_unused samsung_sysmmu_suspend(struct device *dev)
{
	if (pm_runtime_status_suspended(dev))
		return 0;

	dev->power.must_resume = true;
	return samsung_sysmmu_runtime_suspend(dev);
}

static int __maybe_unused samsung_sysmmu_resume(struct device *dev)
{
	if (pm_runtime_status_suspended(dev))
		return 0;

	return samsung_sysmmu_runtime_resume(dev);
}

static const struct dev_pm_ops samsung_sysmmu_pm_ops = {
	SET_RUNTIME_PM_OPS(samsung_sysmmu_runtime_suspend,
			   samsung_sysmmu_runtime_resume, NULL)
	SET_LATE_SYSTEM_SLEEP_PM_OPS(samsung_sysmmu_suspend,
				     samsung_sysmmu_resume)
};

static const struct of_device_id sysmmu_of_match[] = {
	{ .compatible = "samsung,sysmmu-v8" },
	{ }
};

static struct platform_driver samsung_sysmmu_driver = {
	.driver	= {
		.name			= "samsung-sysmmu",
		.of_match_table		= sysmmu_of_match,
		.pm			= &samsung_sysmmu_pm_ops,
		.suppress_bind_attrs	= true,
	},
	.probe	= samsung_sysmmu_device_probe,
};

/* Androids samsung_sysmmu_init_global(), hier vor dem Anmelden des Treibers */
static int __init samsung_sysmmu_init(void)
{
	int ret;

	flpt_cache = kmem_cache_create("samsung-iommu-lv1table",
				       LV1TABLE_SIZE, LV1TABLE_SIZE,
				       0, NULL);
	if (!flpt_cache)
		return -ENOMEM;

	slpt_cache = kmem_cache_create("samsung-iommu-lv2table",
				       LV2TABLE_SIZE, LV2TABLE_SIZE,
				       0, NULL);
	if (!slpt_cache) {
		ret = -ENOMEM;
		goto err_slpt;
	}

	sysmmu_debugfs_root = debugfs_create_dir("samsung-iommu", NULL);
	ret = platform_driver_register(&samsung_sysmmu_driver);
	if (ret)
		goto err_driver;

	return 0;

err_driver:
	debugfs_remove_recursive(sysmmu_debugfs_root);
	kmem_cache_destroy(slpt_cache);
err_slpt:
	kmem_cache_destroy(flpt_cache);
	return ret;
}
device_initcall(samsung_sysmmu_init);

#if IS_ENABLED(CONFIG_SAMSUNG_IOMMU_KUNIT_TEST)
#include "samsung-iommu-test.c"
#endif
