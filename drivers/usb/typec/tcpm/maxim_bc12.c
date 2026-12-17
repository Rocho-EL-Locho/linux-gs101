// SPDX-License-Identifier: GPL-2.0+
/*
 * BC1.2-Erkennung des MAX77759 und Stromgrenze für Netzteile ohne Typ-C-Angabe
 * (Pixel 6, lokal).
 *
 * Nach Googles bc_max77759.c und usb_psy.c (kernel/google-modules/soc/gs,
 * Copyright 2020-2021 Google LLC). Ein Kabel mit USB-A-Stecker sagt über die
 * CC-Leitung nur „Grundwert“, tcpm meldet dafür 0 mA. Was die Quelle liefern darf,
 * erkennt der Chip dann selbsttätig an D+/D-:
 *
 *   SDP (Rechner)            100 mA, nach der USB-Anmeldung 500/900 mA
 *   CDP (Rechner, Laden)     500 mA, nach 3 s 1500 mA
 *   DCP (Ladegerät)          500 mA, nach 3 s 1500 mA
 *   SDP ohne Anmeldung       wie DCP: Kabel ohne Datenleitungen an einem Netzteil
 *
 * Das Netzteil-Objekt heißt wie bei Android "usb"; dwc3 meldet dorthin, wie viel
 * Strom der Rechner freigegeben hat (usb-psy-name), der Lader liest CURRENT_MAX.
 */

#include <linux/cleanup.h>
#include <linux/device.h>
#include <linux/devm-helpers.h>
#include <linux/interrupt.h>
#include <linux/jiffies.h>
#include <linux/ktime.h>
#include <linux/module.h>
#include <linux/power_supply.h>
#include <linux/regmap.h>
#include <linux/usb/tcpci.h>
#include <linux/workqueue.h>

#include "tcpci_maxim.h"

#define VENDOR_ALERT_MASK1		0x82
#define VENDOR_ALERT_MASK2		0x83
#define VENDOR_BC_STATUS1		0x87
#define   CHGTYPRUN			BIT(6)
#define   DCDTMO			BIT(2)
#define   CHGTYP			GENMASK(1, 0)
#define VENDOR_BC_CTRL1			0x8f
#define   CHGDETMAN			BIT(1)
#define   CHGDETEN			BIT(0)

#define CHGTYPINT			BIT(0)
#define DCDTMOINT			BIT(1)
#define CHGTYPRUNFINT			BIT(4)

#define SDP_UA				100000	/* SDP_HS_CONN_UA */
#define SDP_MAX_UA			900000	/* SDP_SS_CONFIG_UA */
#define DCP_ANFANG_UA			500000	/* expedite_connect() */
#define DCP_UA				1500000	/* CDP_DCP_ICL_UA */
#define DCP_WARTE_MS			3000	/* BC_VOTE_DELAY_MS */
#define SDP_FRIST_MS			5000	/* SDP_ENUMERATION_TIMEOUT_MS */
#define START_FRIST_MS			90000	/* bis USB nach dem Start eingerichtet ist */

static bool bc12 = true;
module_param(bc12, bool, 0444);
MODULE_PARM_DESC(bc12, "Ladestrom an USB-A-Kabeln nach BC1.2 wählen (0 = dort nicht laden wie upstream)");

struct max_bc12 {
	struct max_tcpci_chip *chip;
	struct power_supply *psy;
	struct delayed_work work;
	struct mutex lock;		/* alles Folgende */
	enum power_supply_usb_type typ;
	bool senke;			/* tcpm lädt aus VBUS */
	bool wiederholt;		/* Erkennung schon einmal von Hand angestoßen */
	unsigned long seit;		/* jiffies der Erkennung */
	int gadget_ua;			/* vom Rechner freigegeben, 0 = nicht angemeldet */
	bool angemeldet;		/* seit dem Anstecken hat sich ein Rechner gemeldet */
	int grenze_ua;
};

static const char *typ_name(enum power_supply_usb_type typ)
{
	switch (typ) {
	case POWER_SUPPLY_USB_TYPE_SDP:
		return "SDP (Rechner)";
	case POWER_SUPPLY_USB_TYPE_CDP:
		return "CDP (Rechner, Laden)";
	case POWER_SUPPLY_USB_TYPE_DCP:
		return "DCP (Ladegerät)";
	default:
		return "nichts";
	}
}

/* Grenze zum jetzigen Stand; warte_ms: wann neu zu rechnen ist (0 = nie) */
static int bc12_grenze(struct max_bc12 *b, unsigned int *warte_ms)
{
	const unsigned int alter = jiffies_to_msecs(jiffies - b->seit);
	unsigned int frist = SDP_FRIST_MS;
	const s64 laufzeit = ktime_to_ms(ktime_get());

	*warte_ms = 0;
	if (!b->senke)
		return 0;

	switch (b->typ) {
	case POWER_SUPPLY_USB_TYPE_CDP:
	case POWER_SUPPLY_USB_TYPE_DCP:
		if (alter >= DCP_WARTE_MS)
			return DCP_UA;
		*warte_ms = DCP_WARTE_MS - alter;
		return DCP_ANFANG_UA;
	case POWER_SUPPLY_USB_TYPE_SDP:
		/* auch im USB-Ruhezustand 100 mA, weniger kann der Lader nicht */
		if (b->gadget_ua)
			return clamp(b->gadget_ua, SDP_UA, SDP_MAX_UA);
		/*
		 * Wie Android nur ersatzweise DCP, wenn sich seit dem Anstecken nie
		 * ein Rechner gemeldet hat – nicht nach einem USB-Reset oder Schlaf.
		 */
		if (b->angemeldet)
			return SDP_UA;
		if (laufzeit < START_FRIST_MS)
			frist = max_t(unsigned int, frist, alter + START_FRIST_MS - laufzeit);
		if (alter >= frist)
			return DCP_UA;
		*warte_ms = frist - alter;
		return SDP_UA;
	default:
		return 0;
	}
}

static void bc12_work(struct work_struct *work)
{
	struct max_bc12 *b = container_of(work, struct max_bc12, work.work);
	struct max_tcpci_chip *chip = b->chip;
	enum power_supply_usb_type typ = POWER_SUPPLY_USB_TYPE_UNKNOWN;
	unsigned int warte_ms;
	bool geaendert;
	int grenze;
	u8 st;

	scoped_guard(mutex, &b->lock) {
		if (max_tcpci_read8(chip, VENDOR_BC_STATUS1, &st) < 0) {
			dev_err(chip->dev, "BC1.2: Status nicht lesbar\n");
			return;
		}
		/* läuft noch: das Ende meldet CHGTYPRUNFINT */
		if (st & CHGTYPRUN)
			return;

		/*
		 * D+/D- ohne Kontakt: einmal je Anstecken neu versuchen. Nie bei
		 * angemeldetem USB, die Erkennung trennt die Datenleitungen.
		 */
		if ((st & DCDTMO) && !b->wiederholt && b->senke && !b->gadget_ua) {
			b->wiederholt = true;
			regmap_update_bits(chip->data.regmap, VENDOR_BC_CTRL1, CHGDETMAN, CHGDETMAN);
			return;
		}

		switch (st & CHGTYP) {
		case 1:
			typ = POWER_SUPPLY_USB_TYPE_SDP;
			break;
		case 2:
			typ = POWER_SUPPLY_USB_TYPE_CDP;
			break;
		case 3:
			typ = POWER_SUPPLY_USB_TYPE_DCP;
			break;
		}
		if (typ != b->typ) {
			b->typ = typ;
			b->seit = jiffies;
			/* nach einem PD-Netzteil stehen die Datenschalter offen */
			if (typ == POWER_SUPPLY_USB_TYPE_SDP || typ == POWER_SUPPLY_USB_TYPE_CDP)
				max_tcpci_write8(chip, TCPC_VENDOR_USBSW_CTRL,
						 TCPC_VENDOR_USBSW_CTRL_ENABLE_USB_DATA);
		}

		grenze = bc12_grenze(b, &warte_ms);
		geaendert = grenze != b->grenze_ua;
		b->grenze_ua = grenze;
		if (warte_ms)
			mod_delayed_work(system_freezable_wq, &b->work, msecs_to_jiffies(warte_ms) + 1);
		if (geaendert)
			dev_info(chip->dev, "BC1.2: %s, %d mA%s\n", typ_name(b->typ), grenze / 1000,
				 typ == POWER_SUPPLY_USB_TYPE_SDP && grenze == DCP_UA ?
				 " (keine USB-Anmeldung)" : "");
	}

	if (geaendert)
		power_supply_changed(b->psy);
}

/* aus dem Interrupt-Thread: VENDOR_ALERT auswerten und löschen */
void max_bc12_alert(struct max_tcpci_chip *chip)
{
	u16 alert;

	if (max_tcpci_read16(chip, TCPC_VENDOR_ALERT, &alert) < 0)
		return;
	max_tcpci_write16(chip, TCPC_VENDOR_ALERT, alert);

	if (chip->bc12 && (alert & (CHGTYPINT | DCDTMOINT | CHGTYPRUNFINT)))
		mod_delayed_work(system_freezable_wq, &chip->bc12->work, 0);
}

/* nach jedem (Neu-)Einrichten der TCPC-Register; liefert die Bits für TCPC_ALERT_MASK */
u16 max_bc12_init_regs(struct max_tcpci_chip *chip)
{
	if (!bc12)
		return 0;

	max_tcpci_write8(chip, VENDOR_ALERT_MASK2, 0);
	max_tcpci_write8(chip, VENDOR_ALERT_MASK1, CHGTYPINT | DCDTMOINT | CHGTYPRUNFINT);
	regmap_update_bits(chip->data.regmap, VENDOR_BC_CTRL1, CHGDETEN, CHGDETEN);

	return TCPC_ALERT_VENDOR;
}

/*
 * tcpm nimmt VBUS zum Laden (an) oder gibt ihn auf (aus: abgezogen, Rollentausch).
 * Nach einem Start mit gestecktem Kabel liegt das Ergebnis schon im Chip, deshalb
 * wird es hier immer neu gelesen.
 */
void max_bc12_set_senke(struct max_tcpci_chip *chip, bool an)
{
	struct max_bc12 *b = chip->bc12;

	if (!b)
		return;

	scoped_guard(mutex, &b->lock) {
		b->senke = an;
		if (!an) {
			b->typ = POWER_SUPPLY_USB_TYPE_UNKNOWN;
			b->gadget_ua = 0;
			b->angemeldet = false;
			b->grenze_ua = 0;
			b->wiederholt = false;
		}
	}

	if (an)
		mod_delayed_work(system_freezable_wq, &b->work, 0);
	else
		cancel_delayed_work(&b->work);
}

static enum power_supply_property bc12_props[] = {
	POWER_SUPPLY_PROP_ONLINE,
	POWER_SUPPLY_PROP_CURRENT_MAX,
	POWER_SUPPLY_PROP_USB_TYPE,
	POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT,
};

static int bc12_get(struct power_supply *psy, enum power_supply_property p,
		    union power_supply_propval *v)
{
	struct max_bc12 *b = power_supply_get_drvdata(psy);

	guard(mutex)(&b->lock);

	switch (p) {
	case POWER_SUPPLY_PROP_ONLINE:
		v->intval = b->grenze_ua > 0;
		return 0;
	case POWER_SUPPLY_PROP_CURRENT_MAX:
		v->intval = b->grenze_ua;
		return 0;
	case POWER_SUPPLY_PROP_USB_TYPE:
		v->intval = b->typ;
		return 0;
	case POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT:
		v->intval = b->gadget_ua;
		return 0;
	default:
		return -EINVAL;
	}
}

/* dwc3: so viel hat der Rechner bei der USB-Anmeldung freigegeben */
static int bc12_set(struct power_supply *psy, enum power_supply_property p,
		    const union power_supply_propval *v)
{
	struct max_bc12 *b = power_supply_get_drvdata(psy);

	if (p != POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT || v->intval < 0)
		return -EINVAL;

	scoped_guard(mutex, &b->lock) {
		b->gadget_ua = v->intval;
		if (v->intval > 0)
			b->angemeldet = true;
	}
	mod_delayed_work(system_freezable_wq, &b->work, 0);
	return 0;
}

static int bc12_writeable(struct power_supply *psy, enum power_supply_property p)
{
	return p == POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT;
}

static const struct power_supply_desc bc12_desc = {
	.name = "usb",
	.type = POWER_SUPPLY_TYPE_USB,
	.usb_types = BIT(POWER_SUPPLY_USB_TYPE_UNKNOWN) | BIT(POWER_SUPPLY_USB_TYPE_SDP) |
		     BIT(POWER_SUPPLY_USB_TYPE_CDP) | BIT(POWER_SUPPLY_USB_TYPE_DCP),
	.properties = bc12_props,
	.num_properties = ARRAY_SIZE(bc12_props),
	.get_property = bc12_get,
	.set_property = bc12_set,
	.property_is_writeable = bc12_writeable,
};

int max_bc12_probe(struct max_tcpci_chip *chip)
{
	struct power_supply_config cfg = {};
	struct device *dev = chip->dev;
	struct max_bc12 *b;
	int ret;

	if (!bc12)
		return 0;

	b = devm_kzalloc(dev, sizeof(*b), GFP_KERNEL);
	if (!b)
		return -ENOMEM;
	b->chip = chip;
	b->typ = POWER_SUPPLY_USB_TYPE_UNKNOWN;
	ret = devm_mutex_init(dev, &b->lock);
	if (ret)
		return ret;

	ret = devm_delayed_work_autocancel(dev, &b->work, bc12_work);
	if (ret)
		return ret;

	cfg.drv_data = b;
	b->psy = devm_power_supply_register(dev, &bc12_desc, &cfg);
	if (IS_ERR(b->psy))
		return PTR_ERR(b->psy);

	chip->bc12 = b;
	return 0;
}
