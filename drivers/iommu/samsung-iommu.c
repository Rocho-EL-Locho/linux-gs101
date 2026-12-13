// SPDX-License-Identifier: GPL-2.0-only
/*
 * SysMMU v8 (Samsung/Google gs101) – Gerüst, Schritt 1 der Portierung von
 * Androids samsung-iommu: nur abbilden und auf Befehl EIN Register lesen.
 *
 * Der Treiber schreibt kein Register, fordert keinen Interrupt an und meldet
 * sich nicht beim IOMMU-Kern an. Probe bildet den Registerbereich ab und holt
 * den Takt; gelesen wird ausschließlich über debugfs:
 *
 *   echo version|capa1|ctrl|cfg > /sys/kernel/debug/samsung-iommu/<Gerät>/lesen
 *
 * Jeder Befehl liest genau ein Register bei eingeschalteter Energiedomäne
 * (Runtime-PM) und eingeschaltetem Takt. Die Zeile „lese …“ erscheint vor dem
 * Zugriff im Kernel-Protokoll, damit bei einem Hänger das Register feststeht.
 *
 * Registeradressen aus Androids drivers/iommu/samsung-iommu.h (gs101).
 */

#include <linux/clk.h>
#include <linux/debugfs.h>
#include <linux/io.h>
#include <linux/kernel.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/seq_file.h>
#include <linux/string.h>
#include <linux/uaccess.h>

#define REG_MMU_CTRL		0x000
#define REG_MMU_CFG		0x004
#define REG_MMU_VERSION		0x034
#define REG_MMU_CAPA1_V7	0x874

/* Notschalter: 0 = debugfs „lesen“ fasst die Hardware nicht an */
static bool lesen = true;
module_param(lesen, bool, 0644);
MODULE_PARM_DESC(lesen, "Registerlesen über debugfs erlauben (Vorgabe 1)");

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

struct sysmmu_drvdata {
	struct device *dev;
	void __iomem *sfrbase;
	struct clk *clk;
	struct mutex lock;	/* ein Lesebefehl zur Zeit; schützt letztes* */
	const struct sysmmu_reg *letztes;
	u32 letzter_wert;
	unsigned int gelesen;
};

static struct dentry *sysmmu_debugfs_root;

static int sysmmu_lese_register(struct sysmmu_drvdata *data,
				const struct sysmmu_reg *reg)
{
	struct device *dev = data->dev;
	u32 val;
	int ret;

	ret = pm_runtime_resume_and_get(dev);
	if (ret) {
		dev_err(dev, "Runtime-Resume gescheitert: %d\n", ret);
		return ret;
	}

	ret = clk_prepare_enable(data->clk);
	if (ret) {
		dev_err(dev, "Takt ließ sich nicht einschalten: %d\n", ret);
		goto put;
	}

	dev_info(dev, "lese %s 0x%03x\n", reg->name, reg->offset);
	val = readl(data->sfrbase + reg->offset);
	dev_info(dev, "%s 0x%03x = 0x%08x\n", reg->name, reg->offset, val);

	data->letztes = reg;
	data->letzter_wert = val;
	data->gelesen++;

	clk_disable_unprepare(data->clk);
put:
	pm_runtime_put(dev);
	return ret;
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

	ret = mutex_lock_interruptible(&data->lock);
	if (ret)
		return ret;
	ret = sysmmu_lese_register(data, &sysmmu_lesbar[i]);
	mutex_unlock(&data->lock);

	return ret ? ret : len;
}

/* Zeigt nur gemerkte Werte, fasst die Hardware nicht an */
static int sysmmu_lesen_show(struct seq_file *s, void *unused)
{
	struct sysmmu_drvdata *data = s->private;
	unsigned int i;
	int ret;

	ret = mutex_lock_interruptible(&data->lock);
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

	mutex_unlock(&data->lock);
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

static void sysmmu_debugfs_entfernen(void *dentry)
{
	debugfs_remove_recursive(dentry);
}

static int samsung_sysmmu_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct sysmmu_drvdata *data;
	struct dentry *dir;
	int ret;

	data = devm_kzalloc(dev, sizeof(*data), GFP_KERNEL);
	if (!data)
		return -ENOMEM;

	data->dev = dev;
	ret = devm_mutex_init(dev, &data->lock);
	if (ret)
		return ret;

	/* Nur abbilden – Probe liest und schreibt kein Register. */
	data->sfrbase = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(data->sfrbase))
		return PTR_ERR(data->sfrbase);

	/* Wie Android: Takt „gate“, darf fehlen */
	data->clk = devm_clk_get_optional(dev, "gate");
	if (IS_ERR(data->clk))
		return dev_err_probe(dev, PTR_ERR(data->clk),
				     "Takt „gate“ nicht erhalten\n");

	platform_set_drvdata(pdev, data);

	ret = devm_pm_runtime_enable(dev);
	if (ret)
		return ret;

	dir = debugfs_create_dir(dev_name(dev), sysmmu_debugfs_root);
	debugfs_create_file("lesen", 0600, dir, data, &sysmmu_lesen_fops);
	ret = devm_add_action_or_reset(dev, sysmmu_debugfs_entfernen, dir);
	if (ret)
		return ret;

	dev_info(dev, "Gerüst gebunden (nur lesen über debugfs), %s\n",
		 data->clk ? "Takt „gate“" : "kein Takt");
	return 0;
}

static const struct of_device_id samsung_sysmmu_of_match[] = {
	{ .compatible = "samsung,sysmmu-v8" },
	{ }
};

static struct platform_driver samsung_sysmmu_driver = {
	.driver = {
		.name = "samsung-sysmmu",
		.of_match_table = samsung_sysmmu_of_match,
		.suppress_bind_attrs = true,
	},
	.probe = samsung_sysmmu_probe,
};

static int __init samsung_sysmmu_init(void)
{
	int ret;

	sysmmu_debugfs_root = debugfs_create_dir("samsung-iommu", NULL);
	ret = platform_driver_register(&samsung_sysmmu_driver);
	if (ret)
		debugfs_remove_recursive(sysmmu_debugfs_root);
	return ret;
}
device_initcall(samsung_sysmmu_init);
