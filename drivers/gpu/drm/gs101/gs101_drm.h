/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Gemeinsame Deklarationen des gs101-Anzeigetreibers.
 *
 * Lokal für das Pixel 6, nicht für upstream.
 */
#ifndef __GS101_DRM_H__
#define __GS101_DRM_H__

#include <linux/platform_device.h>

struct dentry;

extern struct platform_driver gs101_decon_driver;
extern struct platform_driver gs101_dpp_driver;
extern struct platform_driver gs101_dsim_driver;

/* debugfs-Verzeichnis „gs101-drm“, angelegt beim Laden des Moduls */
extern struct dentry *gs101_debugfs_root;

struct drm_crtc;
struct drm_plane;
struct seq_file;

/* Trigger maskieren und ein laufendes Bild abwarten (vor dem DSIM-Stopp) */
void gs101_decon_quiesce(struct drm_crtc *crtc);
/* „Bildende“-Zähler (IRQ), für die Rettung im DSIM */
unsigned int gs101_decon_frames(struct drm_crtc *crtc);
/* Ebene L0 eingerichtet (nicht im Reset-Zustand): der DECON darf starten */
bool gs101_dpp_ready(struct drm_plane *plane);

/* 5e.1: Bildrate, Moduswechsel, Leerlauf-Absenkung (gs101_dsim.c) für debugfs „decon“ */
struct drm_device;
void gs101_dsim_rate_show(struct drm_device *drm, struct seq_file *s);

/*
 * 5e.1 Schritte 3 und 5 (gs101_dsim.c): Der Flush des DECON stellt vor dem
 * Bild die Bildrate des Modus her (@hz, erst Panel, dann DSIM) und stellt
 * den Zeitgeber der Leerlauf-Absenkung neu. _begin kommt mit gehaltener
 * Sperre der Bildrate zurück, _end gibt sie nach dem Auslösen frei
 * (Rückgabe NULL: kein DSIM gebunden, _end verträgt das).
 */
struct gs101_dsim;
struct gs101_dsim *gs101_dsim_flush_begin(struct drm_crtc *crtc, unsigned int hz);
void gs101_dsim_flush_end(struct gs101_dsim *dsim);
/* Notschalter: nur der 60-Hz-Modus (mode_valid des CRTC, debugfs „hz“) */
extern bool gs101_nur_60hz;

/* DECON-Gerät (Gerätelink DSIM → DECON, Hibernation Schritt 4) */
struct device *gs101_decon_device(struct drm_crtc *crtc);

/*
 * 5e.3 Schritt 3: Der DECON ist das DMA-Gerät der Karte (Androids
 * priv->iommu_client) und ab Schritt 4 Kunde der SysMMU. Der Gerätelink
 * DPP → DECON erzwingt „DPP aktiv ⇒ DECON aktiv“ (und damit später
 * „⇒ SysMMU programmiert“); gs101_dpp_fault_dump() gibt bei einem
 * SysMMU-Seitenfehler den Stand der Ebene aus.
 */
int gs101_dpp_link_decon(struct drm_plane *plane, struct device *decon);
void gs101_dpp_unlink_decon(struct drm_plane *plane);
void gs101_dpp_fault_dump(struct drm_plane *plane, unsigned long iova);

/*
 * Phase 5d.2: Energiedomänen DPU/DISP über Runtime-PM. Jedes Gerät (DECON,
 * DPP, DSIM) hält seine Referenz, solange es läuft; gibt das letzte sie ab,
 * schaltet genpd beide Domänen ab. Ab Hibernation Schritt 4 schalten DECON
 * und DPP ihre cmu_dpu-Takte in den Runtime-Rückrufen (gs101_pd_clk_*),
 * der DSIM hängt per Gerätelink am DECON.
 */
struct clk_bulk_data;

struct gs101_pd {
	struct device *dev;
	struct clk_bulk_data *clks;
	int nclks;
	bool held;		/* eigene Display-an-Referenz gehalten */
	unsigned int ons;	/* abgegeben und wieder geholt */
	unsigned int offs;	/* abgegeben */
};

/* Notschalter: Domänen nie abgeben (Verhalten 5d.1) */
extern bool gs101_pd_keep;
/* Notschalter decon_keep (Spec 5c 4.5) und dsim_keep (Spec 5b 4.8); sperren auch die Hibernation */
extern bool gs101_decon_keep;
extern bool gs101_dsim_keep;

int gs101_pd_init(struct gs101_pd *pd, struct device *dev, bool clocks);
int gs101_pd_on(struct gs101_pd *pd);
void gs101_pd_off(struct gs101_pd *pd);
void gs101_pd_put_sync(struct gs101_pd *pd);
/* Runtime-Rückrufe von DECON und DPP */
int gs101_pd_clk_on(struct gs101_pd *pd);
void gs101_pd_clk_off(struct gs101_pd *pd);
/* Lesen: nur wenn das Gerät aktiv ist (Domäne und Takte an); danach gs101_pd_idle() */
bool gs101_pd_active(struct gs101_pd *pd);
void gs101_pd_idle(struct gs101_pd *pd);

/* Registerbereich mit Namen abbilden, physische Basis für debugfs merken */
void __iomem *gs101_map(struct platform_device *pdev, const char *name,
			phys_addr_t *phys);

/* debugfs: Register im Zeilenformat von scripts/dpu-regdump.py */
struct gs101_reg_range {
	u32 from;
	u32 to;		/* ausschließlich */
};

void gs101_dump_ranges(struct seq_file *s, const char *blk, void __iomem *base,
		       phys_addr_t phys, const struct gs101_reg_range *r, size_t n);

#endif
