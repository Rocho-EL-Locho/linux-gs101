// SPDX-License-Identifier: GPL-2.0-only
/*
 * KUnit tests of the SysMMU v8 driver (without hardware).
 *
 * This file is included at the end of samsung-iommu.c. In the KUnit build
 * the driver's register accesses go through the model below:
 * a memory area the size of the register block plus a log of all
 * writes in their order.
 *
 * Checked are the decoding of VERSION/CAPA1 with the values read on the
 * device, the page table entries (1 M / 64 K / 4 K), the counters of the
 * level 2 tables, unmapping across section boundaries, the write sequences at
 * power-on and power-off against Android's order, the TLB properties of the
 * three DPU nodes and - as the core of step 2 - that no register is written
 * without an attached domain; plus the interface for clients
 * (fault handler, operating mode) and - as the core of step 4 - that a
 * client in bypass (identity domain) triggers no write.
 */

#include <kunit/device.h>
#include <kunit/test.h>

#include <dt-bindings/soc/samsung,sysmmu-v8.h>

#define MODELL_GROESSE	0x10000
#define MODELL_LOG_MAX	64

/* Read on the device (step 1), all three DPU SysMMUs identical */
#define DPU_VERSION	0x80200001
#define DPU_CAPA1	0x0000E0A1
#define DPU_CTRL	0x24
#define DPU_CFG		0x0

struct sysmmu_schreibzugriff {
	u32 offset;
	u32 wert;
};

static struct {
	u32 *reg;
	struct sysmmu_schreibzugriff log[MODELL_LOG_MAX];
	unsigned int n_schreiben;
	unsigned int n_lesen;
} modell;

static u32 sysmmu_test_readl(const void __iomem *addr)
{
	unsigned long off = (unsigned long)addr - (unsigned long)modell.reg;

	/* No test active or foreign address: real access */
	if (!modell.reg || off >= MODELL_GROESSE)
		return ioread32(addr);

	modell.n_lesen++;
	return modell.reg[off / 4];
}

static void sysmmu_test_writel(u32 val, void __iomem *addr)
{
	unsigned long off = (unsigned long)addr - (unsigned long)modell.reg;

	if (!modell.reg || off >= MODELL_GROESSE) {
		iowrite32(val, addr);
		return;
	}

	if (modell.n_schreiben < MODELL_LOG_MAX) {
		modell.log[modell.n_schreiben].offset = off;
		modell.log[modell.n_schreiben].wert = val;
	}
	modell.n_schreiben++;
	modell.reg[off / 4] = val;
}

static void modell_log_leeren(void)
{
	modell.n_schreiben = 0;
	modell.n_lesen = 0;
}

#define ERWARTE_SCHREIBEN(test, nr, off, val) do {			\
	KUNIT_ASSERT_LT(test, (unsigned int)(nr), modell.n_schreiben);	\
	KUNIT_EXPECT_EQ(test, modell.log[nr].offset, (u32)(off));	\
	KUNIT_EXPECT_EQ(test, modell.log[nr].wert, (u32)(val));	\
} while (0)

/* sysmmu,tlb_property of the DPU nodes as in gs101.dtsi (Android gs101-sysmmu.dtsi) */
static const struct tlb_config dpu01_tlb[] = {
	{ 1, TLB_CFG(BL1,  PREFETCH_PREDICTION), DIR_READ, SYSMMU_ID_MASK(0x2, 0x7) },
	{ 2, TLB_CFG(BL32, PREFETCH_PREDICTION), DIR_READ, SYSMMU_ID_MASK(0x4, 0x7) },
	{ 3, TLB_CFG(BL32, PREFETCH_PREDICTION), DIR_READ, SYSMMU_ID_MASK(0x5, 0x7) },
	{ 4, TLB_CFG(BL8,  PREFETCH_PREDICTION), DIR_READ, SYSMMU_ID_MASK(0x6, 0x7) },
	{ 5, TLB_CFG(BL8,  PREFETCH_PREDICTION), DIR_READ, SYSMMU_ID_MASK(0x7, 0x7) },
};

static const struct tlb_config dpu2_tlb[] = {
	{ 1, TLB_CFG(BL1,  PREFETCH_PREDICTION), DIR_READ,  SYSMMU_ID_MASK(0x2, 0x7) },
	{ 2, TLB_CFG(BL32, PREFETCH_PREDICTION), DIR_READ,  SYSMMU_ID_MASK(0x4, 0x7) },
	{ 3, TLB_CFG(BL32, PREFETCH_PREDICTION), DIR_READ,  SYSMMU_ID_MASK(0x5, 0x7) },
	{ 4, TLB_CFG(BL8,  PREFETCH_PREDICTION), DIR_READ,  SYSMMU_ID_MASK(0x6, 0x7) },
	{ 5, TLB_CFG(BL8,  PREFETCH_PREDICTION), DIR_READ,  SYSMMU_ID_MASK(0x7, 0x7) },
	{ 6, TLB_CFG(BL1,  PREFETCH_PREDICTION), DIR_WRITE, SYSMMU_ID_MASK(0x0, 0x7) },
	{ 7, TLB_CFG(BL1,  PREFETCH_PREDICTION), DIR_WRITE, SYSMMU_ID_MASK(0x1, 0x7) },
	{ 8, TLB_CFG(BL1,  PREFETCH_PREDICTION), DIR_WRITE, SYSMMU_ID_MASK(0x2, 0x7) },
	{ 9, TLB_CFG(BL1,  PREFETCH_PREDICTION), DIR_WRITE, SYSMMU_ID_MASK(0x3, 0x7) },
};

/* Writes of a power-on sequence with the TLB entries of dpu0/dpu1 */
#define DPU01_N_EIN	(1 + 3 * ARRAY_SIZE(dpu01_tlb) + 5)

struct sysmmu_test {
	struct device *dev;
	struct sysmmu_drvdata *data;
	struct iommu_domain *dom;
	struct samsung_sysmmu_domain *domain;
	struct sysmmu_clientdata client;
	struct sysmmu_drvdata *sysmmu;
};

static void sysmmu_test_domain_frei(void *dom)
{
	samsung_sysmmu_domain_free(dom);
}

/* SysMMU in the model: reset values as on the device, CAPA1 selectable */
static void sysmmu_test_hw(struct kunit *test, u32 capa1,
			   const struct tlb_config *tlb, int cnt)
{
	struct sysmmu_test *t = test->priv;
	struct sysmmu_drvdata *data = t->data;
	struct tlb_config *cfg;

	memset(modell.reg, 0, MODELL_GROESSE);
	modell.reg[REG_MMU_VERSION / 4] = DPU_VERSION;
	modell.reg[REG_MMU_CAPA1_V7 / 4] = capa1;
	modell.reg[REG_MMU_CTRL / 4] = DPU_CTRL;
	modell.reg[REG_MMU_CFG / 4] = DPU_CFG;

	data->has_vcr = false;
	data->no_block_mode = false;
	KUNIT_ASSERT_EQ(test, sysmmu_get_hw_info(data), 0);

	data->qos = 15;
	data->tlb_props.default_cfg = TLB_CFG(BL16, PREFETCH_PREDICTION);
	data->tlb_props.id_cnt = 0;
	data->tlb_props.cfg = NULL;
	if (cnt) {
		cfg = kunit_kmalloc_array(test, cnt, sizeof(*tlb), GFP_KERNEL);
		KUNIT_ASSERT_NOT_NULL(test, cfg);
		memcpy(cfg, tlb, cnt * sizeof(*tlb));
		sysmmu_set_tlb_property(data, cfg, cnt);
	}

	modell_log_leeren();
}

static int sysmmu_test_init(struct kunit *test)
{
	struct sysmmu_test *t;

	t = kunit_kzalloc(test, sizeof(*t), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, t);
	test->priv = t;

	memset(&modell, 0, sizeof(modell));
	modell.reg = kunit_kzalloc(test, MODELL_GROESSE, GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, modell.reg);

	t->dev = kunit_device_register(test, "sysmmu-test");
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, t->dev);

	t->data = kunit_kzalloc(test, sizeof(*t->data), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, t->data);
	t->data->dev = t->dev;
	t->data->sfrbase = (void __iomem *)modell.reg;
	t->data->reg_set = sysmmu_reg_set[REG_IDX_DEFAULT];
	t->data->qos = DEFAULT_QOS_VALUE;
	t->data->tlb_props.default_cfg = DEFAULT_TLB_NONE;
	INIT_LIST_HEAD(&t->data->list);
	spin_lock_init(&t->data->lock);
	dev_set_drvdata(t->dev, t->data);

	t->dom = samsung_sysmmu_domain_alloc_paging(NULL);
	KUNIT_ASSERT_NOT_NULL(test, t->dom);
	t->dom->ops = samsung_sysmmu_ops.default_domain_ops;
	t->domain = to_sysmmu_domain(t->dom);
	KUNIT_ASSERT_EQ(test, 0,
			kunit_add_action_or_reset(test, sysmmu_test_domain_frei,
						  t->dom));

	t->sysmmu = t->data;
	t->client.sysmmus = &t->sysmmu;
	t->client.sysmmu_count = 1;

	return 0;
}

static void sysmmu_test_exit(struct kunit *test)
{
	modell.reg = NULL;
}

/* VERSION 0x80200001 and CAPA1 0x0000E0A1 as read on the device */
static void sysmmu_test_hw_info(struct kunit *test)
{
	struct sysmmu_test *t = test->priv;
	struct sysmmu_drvdata *data = t->data;

	sysmmu_test_hw(test, DPU_CAPA1, NULL, 0);

	KUNIT_EXPECT_EQ(test, MMU_MAJ_VER(data->version), 8);
	KUNIT_EXPECT_EQ(test, MMU_MIN_VER(data->version), 1);
	KUNIT_EXPECT_EQ(test, MMU_REV_VER(data->version), 0);
	KUNIT_EXPECT_EQ(test, data->num_tlb, 10);
	KUNIT_EXPECT_TRUE(test, data->has_vcr);
	KUNIT_EXPECT_TRUE(test, data->no_block_mode);
	KUNIT_EXPECT_PTR_EQ(test, data->reg_set, &sysmmu_reg_set[REG_IDX_VM][0]);
	KUNIT_EXPECT_EQ(test, __max_vids(data), MAX_VIDS);

	/* Detection only reads and writes nothing */
	sysmmu_test_hw(test, 0x000060A1, NULL, 0);
	KUNIT_EXPECT_FALSE(test, data->no_block_mode);
	modell_log_leeren();
	sysmmu_get_hw_info(data);
	KUNIT_EXPECT_EQ(test, modell.n_schreiben, 0);
	KUNIT_EXPECT_EQ(test, modell.n_lesen, 4);
}

static void sysmmu_test_pte(struct kunit *test)
{
	/* Adresse um 4 Bit geschoben, Art in den unteren Bits */
	KUNIT_EXPECT_EQ(test, make_sysmmu_pte(0x987654000ULL, SPAGE_FLAG, 0),
			0x98765402U);
	KUNIT_EXPECT_EQ(test, make_sysmmu_pte(0x987650000ULL, LPAGE_FLAG,
					      SLPD_SHAREABLE_FLAG),
			0x98765011U);
	KUNIT_EXPECT_EQ(test, make_sysmmu_pte(0x900100000ULL, SECT_FLAG,
					      FLPD_SHAREABLE_FLAG),
			0x90010042U);
	KUNIT_EXPECT_EQ(test, lv1ent_offset(0xFAC00000U), 0xFACU);
	KUNIT_EXPECT_EQ(test, lv2ent_offset(0xFAC12000U), 0x12U);
	KUNIT_EXPECT_EQ(test, LV1TABLE_SIZE, 256UL * 1024);
	KUNIT_EXPECT_EQ(test, LV2TABLE_SIZE, 1024UL);
}

static void sysmmu_test_map_4k(struct kunit *test)
{
	struct sysmmu_test *t = test->priv;
	sysmmu_pte_t *sent, *pent;
	size_t mapped = 0;

	KUNIT_ASSERT_EQ(test, 0,
			samsung_sysmmu_map_pages(t->dom, 0x10001000, 0x987654000ULL,
						 SPAGE_SIZE, 3, IOMMU_READ,
						 GFP_KERNEL, &mapped));
	KUNIT_EXPECT_EQ(test, mapped, 3 * SPAGE_SIZE);

	sent = section_entry(t->domain->page_table, 0x10001000);
	KUNIT_ASSERT_TRUE(test, lv1ent_page(sent));
	pent = page_entry(sent, 0x10001000);
	KUNIT_EXPECT_EQ(test, pent[-1], 0U);
	KUNIT_EXPECT_EQ(test, pent[0], 0x98765402U);
	KUNIT_EXPECT_EQ(test, pent[1], 0x98765502U);
	KUNIT_EXPECT_EQ(test, pent[2], 0x98765602U);
	KUNIT_EXPECT_EQ(test, pent[3], 0U);
	KUNIT_EXPECT_EQ(test, atomic_read(&t->domain->lv2entcnt[0x100]), 3);
	KUNIT_EXPECT_EQ(test, samsung_sysmmu_iova_to_phys(t->dom, 0x10002234),
			(phys_addr_t)0x987655234ULL);
	KUNIT_EXPECT_EQ(test, samsung_sysmmu_iova_to_phys(t->dom, 0x10004000),
			(phys_addr_t)0);

	/* IOMMU_CACHE sets "shareable", IOMMU_PRIV removes it again */
	mapped = 0;
	KUNIT_ASSERT_EQ(test, 0,
			samsung_sysmmu_map_pages(t->dom, 0x10008000, 0x987654000ULL,
						 SPAGE_SIZE, 1, IOMMU_READ | IOMMU_CACHE,
						 GFP_KERNEL, &mapped));
	KUNIT_ASSERT_EQ(test, 0,
			samsung_sysmmu_map_pages(t->dom, 0x10009000, 0x987654000ULL,
						 SPAGE_SIZE, 1,
						 IOMMU_READ | IOMMU_CACHE | IOMMU_PRIV,
						 GFP_KERNEL, &mapped));
	KUNIT_EXPECT_EQ(test, *page_entry(sent, 0x10008000), 0x98765412U);
	KUNIT_EXPECT_EQ(test, *page_entry(sent, 0x10009000), 0x98765402U);
	KUNIT_EXPECT_EQ(test, atomic_read(&t->domain->lv2entcnt[0x100]), 5);
}

static void sysmmu_test_map_64k(struct kunit *test)
{
	struct sysmmu_test *t = test->priv;
	sysmmu_pte_t *sent, *pent;
	size_t mapped = 0;
	unsigned int i;

	KUNIT_ASSERT_EQ(test, 0,
			samsung_sysmmu_map_pages(t->dom, 0x10010000, 0x800010000ULL,
						 LPAGE_SIZE, 1, IOMMU_READ,
						 GFP_KERNEL, &mapped));
	KUNIT_EXPECT_EQ(test, mapped, LPAGE_SIZE);

	sent = section_entry(t->domain->page_table, 0x10010000);
	KUNIT_ASSERT_TRUE(test, lv1ent_page(sent));
	pent = page_entry(sent, 0x10010000);
	for (i = 0; i < SPAGES_PER_LPAGE; i++)
		KUNIT_EXPECT_EQ(test, pent[i], 0x80001001U);
	KUNIT_EXPECT_EQ(test, pent[SPAGES_PER_LPAGE], 0U);
	KUNIT_EXPECT_EQ(test, atomic_read(&t->domain->lv2entcnt[0x100]), 16);
	KUNIT_EXPECT_EQ(test, samsung_sysmmu_iova_to_phys(t->dom, 0x10013abc),
			(phys_addr_t)0x800013abcULL);
}

static void sysmmu_test_map_1m(struct kunit *test)
{
	struct sysmmu_test *t = test->priv;
	sysmmu_pte_t *sent;
	size_t mapped = 0;

	KUNIT_ASSERT_EQ(test, 0,
			samsung_sysmmu_map_pages(t->dom, 0x20000000, 0x900100000ULL,
						 SECT_SIZE, 2, IOMMU_READ | IOMMU_CACHE,
						 GFP_KERNEL, &mapped));
	KUNIT_EXPECT_EQ(test, mapped, 2 * SECT_SIZE);

	sent = section_entry(t->domain->page_table, 0x20000000);
	KUNIT_EXPECT_TRUE(test, lv1ent_section(sent));
	KUNIT_EXPECT_EQ(test, sent[0], 0x90010042U);
	KUNIT_EXPECT_EQ(test, sent[1], 0x90020042U);
	KUNIT_EXPECT_EQ(test, sent[2], 0U);
	KUNIT_EXPECT_EQ(test, samsung_sysmmu_iova_to_phys(t->dom, 0x201abcde),
			(phys_addr_t)0x9002abcdeULL);
}

/* Map 4 K pages on both sides of a section boundary and unmap in one go */
static void sysmmu_test_unmap_grenze(struct kunit *test)
{
	struct sysmmu_test *t = test->priv;
	struct iommu_iotlb_gather gather;
	sysmmu_pte_t *sent;
	size_t mapped = 0;

	KUNIT_ASSERT_EQ(test, 0,
			samsung_sysmmu_map_pages(t->dom, 0x100fe000, 0x880000000ULL,
						 SPAGE_SIZE, 4, IOMMU_READ,
						 GFP_KERNEL, &mapped));
	/* eine weitere Seite im zweiten Abschnitt bleibt stehen */
	KUNIT_ASSERT_EQ(test, 0,
			samsung_sysmmu_map_pages(t->dom, 0x10105000, 0x880010000ULL,
						 SPAGE_SIZE, 1, IOMMU_READ,
						 GFP_KERNEL, &mapped));
	KUNIT_EXPECT_EQ(test, atomic_read(&t->domain->lv2entcnt[0x100]), 2);
	KUNIT_EXPECT_EQ(test, atomic_read(&t->domain->lv2entcnt[0x101]), 3);

	iommu_iotlb_gather_init(&gather);
	KUNIT_EXPECT_EQ(test, 4 * SPAGE_SIZE,
			samsung_sysmmu_unmap_pages(t->dom, 0x100fe000, SPAGE_SIZE,
						   4, &gather));
	KUNIT_EXPECT_EQ(test, gather.start, 0x100fe000UL);
	KUNIT_EXPECT_EQ(test, gather.end, 0x10101fffUL);

	/* Level 2 tables remain, the entries are empty */
	sent = section_entry(t->domain->page_table, 0x100fe000);
	KUNIT_ASSERT_TRUE(test, lv1ent_page(sent));
	KUNIT_ASSERT_TRUE(test, lv1ent_page(sent + 1));
	KUNIT_EXPECT_EQ(test, *page_entry(sent, 0x100fe000), 0U);
	KUNIT_EXPECT_EQ(test, *page_entry(sent, 0x100ff000), 0U);
	KUNIT_EXPECT_EQ(test, *page_entry(sent + 1, 0x10100000), 0U);
	KUNIT_EXPECT_EQ(test, *page_entry(sent + 1, 0x10101000), 0U);
	KUNIT_EXPECT_EQ(test, *page_entry(sent + 1, 0x10105000), 0x88001002U);
	KUNIT_EXPECT_EQ(test, atomic_read(&t->domain->lv2entcnt[0x100]), 0);
	KUNIT_EXPECT_EQ(test, atomic_read(&t->domain->lv2entcnt[0x101]), 1);
	KUNIT_EXPECT_EQ(test, samsung_sysmmu_iova_to_phys(t->dom, 0x100ff000),
			(phys_addr_t)0);
}

/* Unmap in 1 M steps across sections and a level 2 table */
static void sysmmu_test_unmap_abschnitte(struct kunit *test)
{
	struct sysmmu_test *t = test->priv;
	struct iommu_iotlb_gather gather;
	sysmmu_pte_t *sent;
	size_t mapped = 0;

	KUNIT_ASSERT_EQ(test, 0,
			samsung_sysmmu_map_pages(t->dom, 0x30000000, 0x900000000ULL,
						 SECT_SIZE, 1, IOMMU_READ,
						 GFP_KERNEL, &mapped));
	KUNIT_ASSERT_EQ(test, 0,
			samsung_sysmmu_map_pages(t->dom, 0x30100000, 0x900100000ULL,
						 LPAGE_SIZE, 16, IOMMU_READ,
						 GFP_KERNEL, &mapped));
	KUNIT_ASSERT_EQ(test, 0,
			samsung_sysmmu_map_pages(t->dom, 0x30200000, 0x900200000ULL,
						 SECT_SIZE, 1, IOMMU_READ,
						 GFP_KERNEL, &mapped));
	KUNIT_EXPECT_EQ(test, mapped, 3 * SECT_SIZE);
	KUNIT_EXPECT_EQ(test, atomic_read(&t->domain->lv2entcnt[0x301]), 256);

	iommu_iotlb_gather_init(&gather);
	KUNIT_EXPECT_EQ(test, 3 * SECT_SIZE,
			samsung_sysmmu_unmap_pages(t->dom, 0x30000000, SECT_SIZE,
						   3, &gather));
	KUNIT_EXPECT_EQ(test, gather.start, 0x30000000UL);
	KUNIT_EXPECT_EQ(test, gather.end, 0x302fffffUL);

	sent = section_entry(t->domain->page_table, 0x30000000);
	KUNIT_EXPECT_EQ(test, sent[0], 0U);
	KUNIT_ASSERT_TRUE(test, lv1ent_page(sent + 1));
	KUNIT_EXPECT_EQ(test, sent[2], 0U);
	KUNIT_EXPECT_EQ(test, *page_entry(sent + 1, 0x30100000), 0U);
	KUNIT_EXPECT_EQ(test, *page_entry(sent + 1, 0x301ff000), 0U);
	KUNIT_EXPECT_EQ(test, atomic_read(&t->domain->lv2entcnt[0x301]), 0);
}

/* Ein Abschnitt ersetzt eine leere Stufe-2-Tabelle */
static void sysmmu_test_abschnitt_ueber_leerer_tabelle(struct kunit *test)
{
	struct sysmmu_test *t = test->priv;
	struct iommu_iotlb_gather gather;
	sysmmu_pte_t *sent;
	size_t mapped = 0;

	KUNIT_ASSERT_EQ(test, 0,
			samsung_sysmmu_map_pages(t->dom, 0x40000000, 0x900000000ULL,
						 SPAGE_SIZE, 1, IOMMU_READ,
						 GFP_KERNEL, &mapped));
	iommu_iotlb_gather_init(&gather);
	samsung_sysmmu_unmap_pages(t->dom, 0x40000000, SPAGE_SIZE, 1, &gather);

	sent = section_entry(t->domain->page_table, 0x40000000);
	KUNIT_ASSERT_TRUE(test, lv1ent_page(sent));

	KUNIT_ASSERT_EQ(test, 0,
			samsung_sysmmu_map_pages(t->dom, 0x40000000, 0x900100000ULL,
						 SECT_SIZE, 1, IOMMU_READ,
						 GFP_KERNEL, &mapped));
	KUNIT_EXPECT_EQ(test, sent[0], 0x90010002U);
	KUNIT_EXPECT_EQ(test, atomic_read(&t->domain->lv2entcnt[0x400]), 256);
}

/* Checks the power-on sequence of dpu0/dpu1 from log position nr (without block mode) */
static void sysmmu_erwarte_einschaltfolge(struct kunit *test, unsigned int nr)
{
	struct sysmmu_test *t = test->priv;
	unsigned int ende = nr + DPU01_N_EIN;

	KUNIT_ASSERT_GE(test, modell.n_schreiben, ende);

	/* TLB-Vorgabe, dann je Eintrag CFG, MATCH_CFG, MATCH_ID */
	ERWARTE_SCHREIBEN(test, nr + 0, 0x2004, 0x8a);
	ERWARTE_SCHREIBEN(test, nr + 1, 0x2024, 0x0a);
	ERWARTE_SCHREIBEN(test, nr + 2, 0x2028, 0x100);
	ERWARTE_SCHREIBEN(test, nr + 3, 0x2034, 0x70002);
	ERWARTE_SCHREIBEN(test, nr + 4, 0x2044, 0xaa);
	ERWARTE_SCHREIBEN(test, nr + 5, 0x2048, 0x100);
	ERWARTE_SCHREIBEN(test, nr + 6, 0x2054, 0x70004);
	ERWARTE_SCHREIBEN(test, nr + 13, 0x20a4, 0x6a);
	ERWARTE_SCHREIBEN(test, nr + 14, 0x20a8, 0x100);
	ERWARTE_SCHREIBEN(test, nr + 15, 0x20b4, 0x70007);
	/* CFG: only QoS 15 with override added */
	ERWARTE_SCHREIBEN(test, ende - 5, REG_MMU_CFG, 0xf80);
	/* VID 0: table base, flush TLB, CTRL_VM with stall and enable */
	ERWARTE_SCHREIBEN(test, ende - 4, 0x800c,
			  virt_to_phys(t->domain->page_table) >> PT_BASE_SHIFT);
	ERWARTE_SCHREIBEN(test, ende - 3, 0x8010, 1);
	ERWARTE_SCHREIBEN(test, ende - 2, 0x8000, 0x9);
	/* zuletzt CTRL: Reset-Wert 0x24 mit An-Bit */
	ERWARTE_SCHREIBEN(test, ende - 1, REG_MMU_CTRL, 0x25);
}

/* Write sequence of __sysmmu_enable as on the device: VCR, no block mode */
static void sysmmu_test_einschalten_dpu(struct kunit *test)
{
	struct sysmmu_test *t = test->priv;
	struct sysmmu_drvdata *data = t->data;

	sysmmu_test_hw(test, DPU_CAPA1, dpu01_tlb, ARRAY_SIZE(dpu01_tlb));

	/* Runtime PM of the test device is off: counts as active, attaching switches on */
	KUNIT_ASSERT_EQ(test, 0,
			samsung_sysmmu_attach_client(t->domain, &t->client, t->dev));
	KUNIT_EXPECT_EQ(test, modell.n_schreiben, DPU01_N_EIN);
	sysmmu_erwarte_einschaltfolge(test, 0);
	KUNIT_EXPECT_EQ(test, data->attached_count[0], 1);
	KUNIT_EXPECT_EQ(test, data->n_enable, 1);
	KUNIT_EXPECT_PTR_EQ(test, data->domain, t->dom);
	KUNIT_EXPECT_FALSE(test, list_empty(&t->domain->sysmmu_list));

	/* Power-off without block mode: only flush TLB, CTRL stays */
	modell_log_leeren();
	samsung_sysmmu_detach_client(&t->client, t->dev);
	KUNIT_EXPECT_EQ(test, modell.n_schreiben, 1);
	ERWARTE_SCHREIBEN(test, 0, 0x8010, 1);
	KUNIT_EXPECT_EQ(test, data->attached_count[0], 0);
	KUNIT_EXPECT_EQ(test, data->pgtable[0], (phys_addr_t)0);
	KUNIT_EXPECT_NULL(test, data->domain);
	KUNIT_EXPECT_NULL(test, t->client.domain);
	KUNIT_EXPECT_TRUE(test, list_empty(&t->domain->sysmmu_list));
}

/* With block mode: block first, finally enable without block; power-off = block */
static void sysmmu_test_einschalten_block(struct kunit *test)
{
	struct sysmmu_test *t = test->priv;

	sysmmu_test_hw(test, 0x000060A1, NULL, 0);
	t->data->async_fault_mode = true;

	KUNIT_ASSERT_EQ(test, 0,
			samsung_sysmmu_attach_client(t->domain, &t->client, t->dev));
	KUNIT_ASSERT_EQ(test, modell.n_schreiben, 7);
	ERWARTE_SCHREIBEN(test, 0, REG_MMU_CTRL, 0x26);
	ERWARTE_SCHREIBEN(test, 1, 0x2004, 0x8a);
	ERWARTE_SCHREIBEN(test, 2, REG_MMU_CFG, 0xf80);
	ERWARTE_SCHREIBEN(test, 3, 0x800c,
			  virt_to_phys(t->domain->page_table) >> PT_BASE_SHIFT);
	ERWARTE_SCHREIBEN(test, 4, 0x8010, 1);
	/* async: kein Stall-Bit */
	ERWARTE_SCHREIBEN(test, 5, 0x8000, 0x1);
	ERWARTE_SCHREIBEN(test, 6, REG_MMU_CTRL, 0x25);

	modell_log_leeren();
	samsung_sysmmu_detach_client(&t->client, t->dev);
	KUNIT_ASSERT_EQ(test, modell.n_schreiben, 1);
	ERWARTE_SCHREIBEN(test, 0, REG_MMU_CTRL, 0x26);
}

/* CFG is changed only by QoS, foreign bits stay; without "qos" unchanged */
static void sysmmu_test_cfg_bitweise(struct kunit *test)
{
	struct sysmmu_test *t = test->priv;

	sysmmu_test_hw(test, DPU_CAPA1, NULL, 0);
	t->data->tlb_props.default_cfg = DEFAULT_TLB_NONE;
	modell.reg[REG_MMU_CFG / 4] = 0x01100284;

	t->data->qos = 9;
	__sysmmu_init_config(t->data);
	KUNIT_ASSERT_EQ(test, modell.n_schreiben, 1);
	ERWARTE_SCHREIBEN(test, 0, REG_MMU_CFG, 0x01100c84);

	modell_log_leeren();
	modell.reg[REG_MMU_CFG / 4] = 0x01100284;
	t->data->qos = DEFAULT_QOS_VALUE;
	__sysmmu_init_config(t->data);
	KUNIT_ASSERT_EQ(test, modell.n_schreiben, 1);
	ERWARTE_SCHREIBEN(test, 0, REG_MMU_CFG, 0x01100284);
}

/*
 * Core of step 2: without an attached domain, runtime resume and
 * suspend as well as the system sleep callbacks write no register. Since
 * step 4 every resume reads MMU_CTRL exactly once (diagnostics); with
 * samsung_iommu.lesen=0 not even that.
 */
static void sysmmu_test_ohne_kunden_kein_zugriff(struct kunit *test)
{
	struct sysmmu_test *t = test->priv;
	struct sysmmu_drvdata *data = t->data;
	struct iommu_iotlb_gather gather = {
		.start = 0x10000000,
		.end = 0x10000fff,
	};

	sysmmu_test_hw(test, DPU_CAPA1, dpu01_tlb, ARRAY_SIZE(dpu01_tlb));

	KUNIT_EXPECT_EQ(test, 0, samsung_sysmmu_runtime_resume(t->dev));
	KUNIT_EXPECT_TRUE(test, data->rpm_resume);
	/* TLB maintenance of a domain without SysMMU reaches no hardware */
	samsung_sysmmu_flush_iotlb_all(t->dom);
	samsung_sysmmu_iotlb_sync(t->dom, &gather);
	KUNIT_EXPECT_EQ(test, 0, samsung_sysmmu_runtime_suspend(t->dev));
	KUNIT_EXPECT_FALSE(test, data->rpm_resume);
	/* System sleep with the device idle (state "suspended"): nothing to do */
	KUNIT_EXPECT_EQ(test, 0, samsung_sysmmu_suspend(t->dev));
	KUNIT_EXPECT_EQ(test, 0, samsung_sysmmu_resume(t->dev));

	KUNIT_EXPECT_EQ(test, modell.n_schreiben, 0);
	KUNIT_EXPECT_EQ(test, modell.n_lesen, 1);
	KUNIT_EXPECT_EQ(test, data->n_resume, 1);
	KUNIT_EXPECT_EQ(test, data->n_suspend, 1);
	KUNIT_EXPECT_EQ(test, data->n_enable, 0);
	KUNIT_EXPECT_EQ(test, data->n_disable, 0);
	KUNIT_EXPECT_EQ(test, data->n_ctrl_gleich, 1);
	KUNIT_EXPECT_EQ(test, data->n_ctrl_abweichend, 0);
	KUNIT_EXPECT_EQ(test, data->ctrl_resume, DPU_CTRL);
	KUNIT_EXPECT_EQ(test, modell.reg[REG_MMU_CTRL / 4], DPU_CTRL);
	KUNIT_EXPECT_EQ(test, modell.reg[REG_MMU_CFG / 4], DPU_CFG);

	/* Notschalter samsung_iommu.lesen=0: gar kein Zugriff */
	modell_log_leeren();
	lesen = false;
	KUNIT_EXPECT_EQ(test, 0, samsung_sysmmu_runtime_resume(t->dev));
	KUNIT_EXPECT_EQ(test, 0, samsung_sysmmu_runtime_suspend(t->dev));
	lesen = true;
	KUNIT_EXPECT_EQ(test, modell.n_schreiben, 0);
	KUNIT_EXPECT_EQ(test, modell.n_lesen, 0);
	KUNIT_EXPECT_EQ(test, data->n_ctrl_gleich, 1);
}

static void sysmmu_test_rpm_aus(void *dev)
{
	pm_runtime_disable(dev);
}

/*
 * With client: attaching with the SysMMU idle only records the table; every
 * runtime resume reprograms completely; TLB maintenance only between
 * resume and suspend.
 */
static void sysmmu_test_rpm_mit_kunde(struct kunit *test)
{
	struct sysmmu_test *t = test->priv;
	struct sysmmu_drvdata *data = t->data;
	struct iommu_iotlb_gather gather = {
		.start = 0x10001234,
		.end = 0x10003fff,
	};

	sysmmu_test_hw(test, DPU_CAPA1, dpu01_tlb, ARRAY_SIZE(dpu01_tlb));

	/* Runtime PM on, state "suspended" */
	pm_runtime_enable(t->dev);
	KUNIT_ASSERT_EQ(test, 0,
			kunit_add_action_or_reset(test, sysmmu_test_rpm_aus, t->dev));
	KUNIT_ASSERT_FALSE(test, pm_runtime_active(t->dev));

	KUNIT_ASSERT_EQ(test, 0,
			samsung_sysmmu_attach_client(t->domain, &t->client, t->dev));
	KUNIT_EXPECT_EQ(test, modell.n_schreiben, 0);
	KUNIT_EXPECT_EQ(test, modell.n_lesen, 0);
	KUNIT_EXPECT_EQ(test, data->pgtable[0], virt_to_phys(t->domain->page_table));

	/* TLB maintenance with the SysMMU idle: no access */
	samsung_sysmmu_flush_iotlb_all(t->dom);
	samsung_sysmmu_iotlb_sync(t->dom, &gather);
	KUNIT_EXPECT_EQ(test, modell.n_schreiben, 0);

	KUNIT_EXPECT_EQ(test, 0, samsung_sysmmu_runtime_resume(t->dev));
	KUNIT_EXPECT_EQ(test, modell.n_schreiben, DPU01_N_EIN);
	sysmmu_erwarte_einschaltfolge(test, 0);

	/* Flush range: start and end rounded down to 4 K, then trigger */
	modell_log_leeren();
	samsung_sysmmu_iotlb_sync(t->dom, &gather);
	KUNIT_ASSERT_EQ(test, modell.n_schreiben, 3);
	ERWARTE_SCHREIBEN(test, 0, 0x8020, 0x10001000);
	ERWARTE_SCHREIBEN(test, 1, 0x8024, 0x10003000);
	ERWARTE_SCHREIBEN(test, 2, 0x8018, 1);

	modell_log_leeren();
	samsung_sysmmu_flush_iotlb_all(t->dom);
	KUNIT_ASSERT_EQ(test, modell.n_schreiben, 1);
	ERWARTE_SCHREIBEN(test, 0, 0x8010, 1);

	/* Suspend: power-off sequence (without block mode only flush TLB) */
	modell_log_leeren();
	KUNIT_EXPECT_EQ(test, 0, samsung_sysmmu_runtime_suspend(t->dev));
	KUNIT_ASSERT_EQ(test, modell.n_schreiben, 1);
	ERWARTE_SCHREIBEN(test, 0, 0x8010, 1);

	/* Power domain off/on: registers in reset state, resume rewrites everything */
	memset(modell.reg, 0, MODELL_GROESSE);
	modell.reg[REG_MMU_CTRL / 4] = DPU_CTRL;
	modell_log_leeren();
	KUNIT_EXPECT_EQ(test, 0, samsung_sysmmu_runtime_resume(t->dev));
	KUNIT_EXPECT_EQ(test, modell.n_schreiben, DPU01_N_EIN);
	sysmmu_erwarte_einschaltfolge(test, 0);
	KUNIT_EXPECT_EQ(test, data->n_enable, 2);
	KUNIT_EXPECT_EQ(test, 0, samsung_sysmmu_runtime_suspend(t->dev));

	/* Unmap with the SysMMU idle: no access, untouched afterwards */
	modell_log_leeren();
	samsung_sysmmu_detach_client(&t->client, t->dev);
	KUNIT_EXPECT_EQ(test, 0, samsung_sysmmu_runtime_resume(t->dev));
	KUNIT_EXPECT_EQ(test, 0, samsung_sysmmu_runtime_suspend(t->dev));
	KUNIT_EXPECT_EQ(test, modell.n_schreiben, 0);
	/*
	 * only the resume's CTRL diagnostics: CTRL still reads 0x25, unexpected
	 * without clients, hence CTRL twice and VERSION
	 */
	KUNIT_EXPECT_EQ(test, modell.n_lesen, 3);
	KUNIT_EXPECT_EQ(test, data->n_ctrl_unerwartet, 1);
	/* 0x25 after the suspend without the domain going off was expected with a client */
	KUNIT_EXPECT_EQ(test, data->n_ctrl_ergaenzt, 0);
}

/*
 * Bootloader state (r292): CTRL reads 0 instead of 0x24. The power-on
 * sequence adds the reset bits and finally writes 0x25 as in every
 * later session; with samsung_iommu.ctrl_reset=0 literally Android
 * (0 | enable = 0x01). All other writes are the same.
 */
static void sysmmu_test_einschalten_ctrl_null(struct kunit *test)
{
	struct sysmmu_test *t = test->priv;
	struct sysmmu_drvdata *data = t->data;

	sysmmu_test_hw(test, DPU_CAPA1, dpu01_tlb, ARRAY_SIZE(dpu01_tlb));
	modell.reg[REG_MMU_CTRL / 4] = 0;

	KUNIT_ASSERT_TRUE(test, ctrl_reset);
	KUNIT_ASSERT_EQ(test, 0,
			samsung_sysmmu_attach_client(t->domain, &t->client, t->dev));
	KUNIT_EXPECT_EQ(test, modell.n_schreiben, DPU01_N_EIN);
	sysmmu_erwarte_einschaltfolge(test, 0);
	KUNIT_EXPECT_EQ(test, modell.reg[REG_MMU_CTRL / 4], 0x25U);
	KUNIT_EXPECT_EQ(test, data->n_ctrl_ergaenzt, 1);
	samsung_sysmmu_detach_client(&t->client, t->dev);

	/* Only one bit missing (0x20): also to 0x25 */
	modell.reg[REG_MMU_CTRL / 4] = 0x20;
	modell_log_leeren();
	KUNIT_ASSERT_EQ(test, 0,
			samsung_sysmmu_attach_client(t->domain, &t->client, t->dev));
	ERWARTE_SCHREIBEN(test, DPU01_N_EIN - 1, REG_MMU_CTRL, 0x25);
	KUNIT_EXPECT_EQ(test, data->n_ctrl_ergaenzt, 2);
	samsung_sysmmu_detach_client(&t->client, t->dev);

	/* Foreign bits stay, as on Android */
	modell.reg[REG_MMU_CTRL / 4] = 0x124;
	modell_log_leeren();
	KUNIT_ASSERT_EQ(test, 0,
			samsung_sysmmu_attach_client(t->domain, &t->client, t->dev));
	ERWARTE_SCHREIBEN(test, DPU01_N_EIN - 1, REG_MMU_CTRL, 0x125);
	KUNIT_EXPECT_EQ(test, data->n_ctrl_ergaenzt, 2);
	samsung_sysmmu_detach_client(&t->client, t->dev);

	/* Switch off: literally Android */
	modell.reg[REG_MMU_CTRL / 4] = 0;
	modell_log_leeren();
	ctrl_reset = false;
	KUNIT_EXPECT_EQ(test, 0,
			samsung_sysmmu_attach_client(t->domain, &t->client, t->dev));
	ctrl_reset = true;
	KUNIT_ASSERT_EQ(test, modell.n_schreiben, DPU01_N_EIN);
	ERWARTE_SCHREIBEN(test, DPU01_N_EIN - 1, REG_MMU_CTRL, 0x01);
	KUNIT_EXPECT_EQ(test, data->n_ctrl_ergaenzt, 2);
	samsung_sysmmu_detach_client(&t->client, t->dev);
}

/*
 * Diagnostics in resume: an unexpected CTRL (here 0 as in r292) is
 * counted and characterised by a second read and MMU_VERSION; in
 * bypass it is limited to reading. With a client 0x25 is expected (no
 * extra read), 0 is not - then the diagnostics report, and the power-on
 * sequence adds the reset bits.
 */
static void sysmmu_test_diagnose_ctrl_null(struct kunit *test)
{
	struct sysmmu_test *t = test->priv;
	struct sysmmu_drvdata *data = t->data;

	sysmmu_test_hw(test, DPU_CAPA1, dpu01_tlb, ARRAY_SIZE(dpu01_tlb));
	modell.reg[REG_MMU_CTRL / 4] = 0;

	/* Durchlass, Block erreichbar: drei Lesezugriffe, kein Schreiben */
	KUNIT_EXPECT_EQ(test, 0, samsung_sysmmu_runtime_resume(t->dev));
	KUNIT_EXPECT_EQ(test, 0, samsung_sysmmu_runtime_suspend(t->dev));
	KUNIT_EXPECT_EQ(test, modell.n_schreiben, 0);
	KUNIT_EXPECT_EQ(test, modell.n_lesen, 3);
	KUNIT_EXPECT_EQ(test, data->n_ctrl_abweichend, 1);
	KUNIT_EXPECT_EQ(test, data->n_ctrl_unerwartet, 1);
	KUNIT_EXPECT_EQ(test, data->resume_unerwartet, 1);
	KUNIT_EXPECT_EQ(test, data->ctrl_abweichend, 0U);
	KUNIT_EXPECT_EQ(test, data->ctrl_zweit, 0U);
	KUNIT_EXPECT_EQ(test, data->version_unerwartet, (u32)MMU_VERSION_DPU);
	KUNIT_EXPECT_EQ(test, modell.reg[REG_MMU_CTRL / 4], 0U);

	/* Block does not answer: VERSION also reads 0 */
	modell.reg[REG_MMU_VERSION / 4] = 0;
	modell_log_leeren();
	KUNIT_EXPECT_EQ(test, 0, samsung_sysmmu_runtime_resume(t->dev));
	KUNIT_EXPECT_EQ(test, 0, samsung_sysmmu_runtime_suspend(t->dev));
	KUNIT_EXPECT_EQ(test, modell.n_schreiben, 0);
	KUNIT_EXPECT_EQ(test, data->n_ctrl_unerwartet, 2);
	KUNIT_EXPECT_EQ(test, data->resume_unerwartet, 2);
	KUNIT_EXPECT_EQ(test, data->version_unerwartet, 0U);
	modell.reg[REG_MMU_VERSION / 4] = DPU_VERSION;

	/* With client (runtime PM on, idle): attaching only records the table */
	pm_runtime_enable(t->dev);
	KUNIT_ASSERT_EQ(test, 0,
			kunit_add_action_or_reset(test, sysmmu_test_rpm_aus, t->dev));
	KUNIT_ASSERT_EQ(test, 0,
			samsung_sysmmu_attach_client(t->domain, &t->client, t->dev));

	/* erstes Resume im Bootloader-Zustand: gemeldet, 0x25 geschrieben */
	modell_log_leeren();
	KUNIT_EXPECT_EQ(test, 0, samsung_sysmmu_runtime_resume(t->dev));
	KUNIT_EXPECT_EQ(test, data->n_ctrl_unerwartet, 3);
	KUNIT_EXPECT_EQ(test, data->resume_unerwartet, 3);
	KUNIT_EXPECT_EQ(test, modell.n_schreiben, DPU01_N_EIN);
	sysmmu_erwarte_einschaltfolge(test, 0);
	KUNIT_EXPECT_EQ(test, data->n_ctrl_ergaenzt, 1);

	/* Suspend/resume without the domain going off: 0x25 is expected, one more read */
	KUNIT_EXPECT_EQ(test, 0, samsung_sysmmu_runtime_suspend(t->dev));
	modell_log_leeren();
	KUNIT_EXPECT_EQ(test, 0, samsung_sysmmu_runtime_resume(t->dev));
	KUNIT_EXPECT_EQ(test, data->n_ctrl_abweichend, 4);
	KUNIT_EXPECT_EQ(test, data->n_ctrl_unerwartet, 3);
	KUNIT_EXPECT_EQ(test, data->n_ctrl_ergaenzt, 1);
	sysmmu_erwarte_einschaltfolge(test, 0);
	KUNIT_EXPECT_EQ(test, 0, samsung_sysmmu_runtime_suspend(t->dev));

	samsung_sysmmu_detach_client(&t->client, t->dev);
}

/* Two clients of the same domain are counted; a foreign table is rejected */
static void sysmmu_test_anbinden_mehrfach(struct kunit *test)
{
	struct sysmmu_test *t = test->priv;
	struct sysmmu_drvdata *data = t->data;
	struct sysmmu_clientdata zweiter = {
		.sysmmus = &t->sysmmu,
		.sysmmu_count = 1,
	};
	struct iommu_domain *fremd;

	sysmmu_test_hw(test, DPU_CAPA1, NULL, 0);

	KUNIT_ASSERT_EQ(test, 0,
			samsung_sysmmu_attach_client(t->domain, &t->client, t->dev));
	modell_log_leeren();
	KUNIT_ASSERT_EQ(test, 0,
			samsung_sysmmu_attach_client(t->domain, &zweiter, t->dev));
	KUNIT_EXPECT_EQ(test, data->attached_count[0], 2);
	KUNIT_EXPECT_EQ(test, modell.n_schreiben, 0);

	fremd = samsung_sysmmu_domain_alloc_paging(NULL);
	KUNIT_ASSERT_NOT_NULL(test, fremd);
	samsung_sysmmu_detach_client(&zweiter, t->dev);
	KUNIT_EXPECT_EQ(test, -EINVAL,
			samsung_sysmmu_attach_client(to_sysmmu_domain(fremd),
						     &zweiter, t->dev));
	KUNIT_EXPECT_EQ(test, data->attached_count[0], 1);
	KUNIT_EXPECT_NULL(test, zweiter.domain);
	samsung_sysmmu_domain_free(fremd);

	samsung_sysmmu_detach_client(&t->client, t->dev);
	KUNIT_EXPECT_EQ(test, data->attached_count[0], 0);
}

static void sysmmu_test_kunde_weg(void *dev)
{
	((struct device *)dev)->iommu = NULL;
}

/*
 * Makes the test device a client of the test SysMMU, as the IOMMU core leaves
 * it after of_xlate and probe_device (dev->iommu with client data).
 */
static void sysmmu_test_kunde(struct kunit *test)
{
	struct sysmmu_test *t = test->priv;
	struct dev_iommu *di;

	di = kunit_kzalloc(test, sizeof(*di), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, di);
	t->data->iommu.ops = &samsung_sysmmu_ops;
	di->iommu_dev = &t->data->iommu;
	di->priv = &t->client;
	t->dev->iommu = di;
	KUNIT_ASSERT_EQ(test, 0,
			kunit_add_action_or_reset(test, sysmmu_test_kunde_weg, t->dev));
}

static struct {
	struct device *dev;
	unsigned long iova;
	int flags;
	void *token;
	unsigned int n;
	int ret;
} sysmmu_test_fehler;

static int sysmmu_test_fehler_handler(struct device *dev, unsigned long iova,
				      int flags, void *token)
{
	sysmmu_test_fehler.dev = dev;
	sysmmu_test_fehler.iova = iova;
	sysmmu_test_fehler.flags = flags;
	sysmmu_test_fehler.token = token;
	sysmmu_test_fehler.n++;
	return sysmmu_test_fehler.ret;
}

/*
 * Interface for clients: a device without SysMMU is rejected, the
 * handler of a client gets address, direction and its token, and the
 * operating mode follows the attached domain. None of this touches a
 * register.
 */
static void sysmmu_test_kunden_schnittstelle(struct kunit *test)
{
	struct sysmmu_test *t = test->priv;
	int token;

	sysmmu_test_hw(test, DPU_CAPA1, NULL, 0);
	memset(&sysmmu_test_fehler, 0, sizeof(sysmmu_test_fehler));

	/* kein Kunde: nichts anzumelden, nichts zu melden */
	KUNIT_EXPECT_EQ(test, -ENODEV,
			samsung_iommu_register_fault_handler(t->dev,
							     sysmmu_test_fehler_handler,
							     &token));
	KUNIT_EXPECT_EQ(test, -ENODEV, samsung_iommu_client_mode(t->dev));
	KUNIT_EXPECT_EQ(test, -ENOENT,
			samsung_sysmmu_melde_kunden(t->dev, 0x1000, IOMMU_FAULT_READ));
	samsung_iommu_unregister_fault_handler(t->dev);

	sysmmu_test_kunde(test);

	/* Client without handler: the caller falls back to report_iommu_fault() */
	KUNIT_EXPECT_EQ(test, -ENOENT,
			samsung_sysmmu_melde_kunden(t->dev, 0x1000, IOMMU_FAULT_READ));
	KUNIT_EXPECT_EQ(test, -EINVAL,
			samsung_iommu_register_fault_handler(t->dev, NULL, &token));

	KUNIT_ASSERT_EQ(test, 0,
			samsung_iommu_register_fault_handler(t->dev,
							     sysmmu_test_fehler_handler,
							     &token));
	KUNIT_EXPECT_EQ(test, -EBUSY,
			samsung_iommu_register_fault_handler(t->dev,
							     sysmmu_test_fehler_handler,
							     &token));
	KUNIT_EXPECT_EQ(test, 0,
			samsung_sysmmu_melde_kunden(t->dev, 0xfac01000,
						    IOMMU_FAULT_READ));
	KUNIT_EXPECT_EQ(test, sysmmu_test_fehler.n, 1);
	KUNIT_EXPECT_PTR_EQ(test, sysmmu_test_fehler.dev, t->dev);
	KUNIT_EXPECT_EQ(test, sysmmu_test_fehler.iova, 0xfac01000UL);
	KUNIT_EXPECT_EQ(test, sysmmu_test_fehler.flags, IOMMU_FAULT_READ);
	KUNIT_EXPECT_PTR_EQ(test, sysmmu_test_fehler.token, (void *)&token);

	/* The handler's return value goes unchanged to the IRQ thread (-EAGAIN) */
	sysmmu_test_fehler.ret = -EAGAIN;
	KUNIT_EXPECT_EQ(test, -EAGAIN,
			samsung_sysmmu_melde_kunden(t->dev, 0x2000, IOMMU_FAULT_WRITE));
	KUNIT_EXPECT_EQ(test, sysmmu_test_fehler.flags, IOMMU_FAULT_WRITE);

	/* No register access up to here */
	KUNIT_EXPECT_EQ(test, modell.n_schreiben, 0);
	KUNIT_EXPECT_EQ(test, modell.n_lesen, 0);

	/*
	 * Operating mode: bypass, with a translation domain translation (attaching
	 * switches on here: without runtime PM the device counts as active)
	 */
	KUNIT_EXPECT_EQ(test, SAMSUNG_IOMMU_DURCHLASS,
			samsung_iommu_client_mode(t->dev));
	KUNIT_ASSERT_EQ(test, 0,
			samsung_sysmmu_attach_client(t->domain, &t->client, t->dev));
	KUNIT_EXPECT_EQ(test, SAMSUNG_IOMMU_UEBERSETZUNG,
			samsung_iommu_client_mode(t->dev));
	samsung_sysmmu_detach_client(&t->client, t->dev);
	KUNIT_EXPECT_EQ(test, SAMSUNG_IOMMU_DURCHLASS,
			samsung_iommu_client_mode(t->dev));

	samsung_iommu_unregister_fault_handler(t->dev);
	KUNIT_EXPECT_EQ(test, -ENOENT,
			samsung_sysmmu_melde_kunden(t->dev, 0x1000, IOMMU_FAULT_READ));
	KUNIT_EXPECT_EQ(test, sysmmu_test_fehler.n, 2);
}

/*
 * Core of step 4: the DECON is a client, the default is bypass. Attaching
 * the identity domain touches no register, and afterwards neither
 * runtime resume nor suspend writes - also over many cycles (display
 * off/on, hibernation) and also not when CTRL is not at its
 * reset value. Each resume reads MMU_CTRL exactly once.
 */
static void sysmmu_test_durchlass_mit_kunde(struct kunit *test)
{
	struct sysmmu_test *t = test->priv;
	struct sysmmu_drvdata *data = t->data;
	struct iommu_domain *ident = &samsung_sysmmu_identity_domain;
	struct iommu_iotlb_gather gather = {
		.start = 0xfac00000,
		.end = 0xfb5e3fff,
	};
	unsigned int i;

	sysmmu_test_hw(test, DPU_CAPA1, dpu01_tlb, ARRAY_SIZE(dpu01_tlb));
	sysmmu_test_kunde(test);

	/* Driver default: identity domain (samsung_iommu.durchlass=1) */
	KUNIT_ASSERT_TRUE(test, durchlass);
	KUNIT_EXPECT_EQ(test, IOMMU_DOMAIN_IDENTITY,
			samsung_sysmmu_def_domain_type(t->dev));

	/* Attach like the IOMMU core: attach_dev of the identity domain */
	KUNIT_ASSERT_EQ(test, 0,
			ident->ops->attach_dev(ident, t->dev, NULL));
	KUNIT_EXPECT_EQ(test, modell.n_schreiben, 0);
	KUNIT_EXPECT_EQ(test, modell.n_lesen, 0);
	KUNIT_EXPECT_NULL(test, t->client.domain);
	KUNIT_EXPECT_EQ(test, data->attached_count[0], 0);
	KUNIT_EXPECT_EQ(test, data->pgtable[0], (phys_addr_t)0);
	KUNIT_EXPECT_EQ(test, SAMSUNG_IOMMU_DURCHLASS,
			samsung_iommu_client_mode(t->dev));

	/* 50 cycles like the acceptance test (hibernation): one read per resume, no write */
	for (i = 0; i < 50; i++) {
		KUNIT_EXPECT_EQ(test, 0, samsung_sysmmu_runtime_resume(t->dev));
		KUNIT_EXPECT_TRUE(test, data->rpm_resume);
		/* TLB maintenance of a foreign domain does not reach the SysMMU */
		samsung_sysmmu_flush_iotlb_all(t->dom);
		samsung_sysmmu_iotlb_sync(t->dom, &gather);
		KUNIT_EXPECT_EQ(test, 0, samsung_sysmmu_runtime_suspend(t->dev));
		KUNIT_EXPECT_FALSE(test, data->rpm_resume);
	}
	KUNIT_EXPECT_EQ(test, modell.n_schreiben, 0);
	KUNIT_EXPECT_EQ(test, modell.n_lesen, 50);
	KUNIT_EXPECT_EQ(test, data->n_resume, 50);
	KUNIT_EXPECT_EQ(test, data->n_suspend, 50);
	KUNIT_EXPECT_EQ(test, data->n_enable, 0);
	KUNIT_EXPECT_EQ(test, data->n_disable, 0);
	KUNIT_EXPECT_EQ(test, data->n_ctrl_gleich, 50);
	KUNIT_EXPECT_EQ(test, data->n_ctrl_abweichend, 0);

	/* CTRL is not at the reset value: counted and recorded, not corrected */
	modell.reg[REG_MMU_CTRL / 4] = DPU_CTRL | CTRL_MMU_ENABLE;
	modell_log_leeren();
	KUNIT_EXPECT_EQ(test, 0, samsung_sysmmu_runtime_resume(t->dev));
	KUNIT_EXPECT_EQ(test, 0, samsung_sysmmu_runtime_suspend(t->dev));
	KUNIT_EXPECT_EQ(test, modell.n_schreiben, 0);
	/* unerwartet: CTRL zweimal und VERSION gelesen */
	KUNIT_EXPECT_EQ(test, modell.n_lesen, 3);
	KUNIT_EXPECT_EQ(test, data->n_ctrl_gleich, 50);
	KUNIT_EXPECT_EQ(test, data->n_ctrl_abweichend, 1);
	KUNIT_EXPECT_EQ(test, data->n_ctrl_unerwartet, 1);
	KUNIT_EXPECT_EQ(test, data->ctrl_abweichend, 0x25U);
	KUNIT_EXPECT_EQ(test, data->ctrl_zweit, 0x25U);
	KUNIT_EXPECT_EQ(test, data->version_unerwartet, (u32)MMU_VERSION_DPU);
	KUNIT_EXPECT_EQ(test, modell.reg[REG_MMU_CTRL / 4], 0x25U);

	/* Re-attaching the identity domain (core after errors): nothing more */
	modell_log_leeren();
	KUNIT_EXPECT_EQ(test, 0,
			ident->ops->attach_dev(ident, t->dev, NULL));
	KUNIT_EXPECT_EQ(test, modell.n_schreiben, 0);
	KUNIT_EXPECT_EQ(test, modell.n_lesen, 0);
}

/* TLB properties of the three DPU nodes against the TLB count from CAPA1 */
static void sysmmu_test_tlb_eigenschaften(struct kunit *test)
{
	struct sysmmu_test *t = test->priv;
	struct sysmmu_drvdata *data = t->data;
	unsigned int i;

	/* dpu0/dpu1: 5 entries, all valid with 10 TLBs */
	sysmmu_test_hw(test, DPU_CAPA1, dpu01_tlb, ARRAY_SIZE(dpu01_tlb));
	KUNIT_ASSERT_EQ(test, data->tlb_props.id_cnt, 5);
	for (i = 0; i < 5; i++)
		KUNIT_EXPECT_EQ(test, data->tlb_props.cfg[i].index, i + 1);
	__sysmmu_set_tlb(data);
	KUNIT_EXPECT_EQ(test, modell.n_schreiben, 1 + 3 * 5);

	/* dpu2: 9 entries (5 read, 4 write), the last one needs TLB 9 */
	sysmmu_test_hw(test, DPU_CAPA1, dpu2_tlb, ARRAY_SIZE(dpu2_tlb));
	KUNIT_ASSERT_EQ(test, data->tlb_props.id_cnt, 9);
	for (i = 0; i < 9; i++)
		KUNIT_EXPECT_EQ(test, data->tlb_props.cfg[i].index, i + 1);
	__sysmmu_set_tlb(data);
	KUNIT_ASSERT_EQ(test, modell.n_schreiben, 1 + 3 * 9);
	ERWARTE_SCHREIBEN(test, 0, 0x2004, 0x8a);
	/* Eintrag 6: Writeback, BL1, schreibend, ID 0 Maske 7 */
	ERWARTE_SCHREIBEN(test, 16, 0x20c4, 0x0a);
	ERWARTE_SCHREIBEN(test, 17, 0x20c8, 0x200);
	ERWARTE_SCHREIBEN(test, 18, 0x20d4, 0x70000);
	ERWARTE_SCHREIBEN(test, 25, 0x2124, 0x0a);
	ERWARTE_SCHREIBEN(test, 26, 0x2128, 0x200);
	ERWARTE_SCHREIBEN(test, 27, 0x2134, 0x70003);

	/* If the hardware had only 6 TLBs, entries 6-9 would be dropped */
	sysmmu_test_hw(test, 0x0000E061, dpu2_tlb, ARRAY_SIZE(dpu2_tlb));
	KUNIT_EXPECT_EQ(test, data->num_tlb, 6);
	for (i = 0; i < 5; i++)
		KUNIT_EXPECT_EQ(test, data->tlb_props.cfg[i].index, i + 1);
	for (i = 5; i < 9; i++)
		KUNIT_EXPECT_EQ(test, data->tlb_props.cfg[i].index, UNUSED_TLB_INDEX);
	__sysmmu_set_tlb(data);
	KUNIT_EXPECT_EQ(test, modell.n_schreiben, 1 + 3 * 5);

	/* Only permitted bits reach the registers */
	KUNIT_EXPECT_EQ(test, MMU_TLB_CFG_MASK(0xffffffffU), 0xeeU);
	KUNIT_EXPECT_EQ(test, MMU_TLB_MATCH_CFG_MASK(0xffffffffU), 0xffff0300U);
}

static struct kunit_case sysmmu_test_cases[] = {
	KUNIT_CASE(sysmmu_test_hw_info),
	KUNIT_CASE(sysmmu_test_pte),
	KUNIT_CASE(sysmmu_test_map_4k),
	KUNIT_CASE(sysmmu_test_map_64k),
	KUNIT_CASE(sysmmu_test_map_1m),
	KUNIT_CASE(sysmmu_test_unmap_grenze),
	KUNIT_CASE(sysmmu_test_unmap_abschnitte),
	KUNIT_CASE(sysmmu_test_abschnitt_ueber_leerer_tabelle),
	KUNIT_CASE(sysmmu_test_einschalten_dpu),
	KUNIT_CASE(sysmmu_test_einschalten_block),
	KUNIT_CASE(sysmmu_test_einschalten_ctrl_null),
	KUNIT_CASE(sysmmu_test_diagnose_ctrl_null),
	KUNIT_CASE(sysmmu_test_cfg_bitweise),
	KUNIT_CASE(sysmmu_test_ohne_kunden_kein_zugriff),
	KUNIT_CASE(sysmmu_test_rpm_mit_kunde),
	KUNIT_CASE(sysmmu_test_anbinden_mehrfach),
	KUNIT_CASE(sysmmu_test_kunden_schnittstelle),
	KUNIT_CASE(sysmmu_test_durchlass_mit_kunde),
	KUNIT_CASE(sysmmu_test_tlb_eigenschaften),
	{}
};

static struct kunit_suite sysmmu_test_suite = {
	.name = "samsung-iommu",
	.init = sysmmu_test_init,
	.exit = sysmmu_test_exit,
	.test_cases = sysmmu_test_cases,
};
kunit_test_suite(sysmmu_test_suite);
