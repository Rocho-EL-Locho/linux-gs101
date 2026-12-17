/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * PCIe driver header file for gs101 SoC
 *
 * Copyright (C) 2020 Samsung Electronics Co., Ltd.
 *              http://www.samsung.com
 *
 * Pixel 6 / postmarketOS (Phase C.2): Bedingung CONFIG_PCI_EXYNOS_GS durch
 * CONFIG_PCIE_GS101 ersetzt; dazu die Funktionen, die bcmdhd aus Samsungs
 * pcie-exynos-rc.c nutzt – hier bereitgestellt von pcie-gs101-exynos.c.
 * Lokal, nicht für upstream.
 */
#ifndef __EXYNOS_PCIE_CTRL_H
#define __EXYNOS_PCIE_CTRL_H

/* PCIe L1SS Control ID */
#define PCIE_L1SS_CTRL_ARGOS	(0x1 << 0)
#define PCIE_L1SS_CTRL_BOOT	(0x1 << 1)
#define PCIE_L1SS_CTRL_CAMERA	(0x1 << 2)
#define PCIE_L1SS_CTRL_MODEM_IF	(0x1 << 3)
#define PCIE_L1SS_CTRL_WIFI	(0x1 << 4)
#define PCIE_L1SS_CTRL_SPEED	(0x1 << 30)
#define PCIE_L1SS_CTRL_TEST	(0x1 << 31)

struct exynos_pcie_register_event;

#if IS_ENABLED(CONFIG_PCIE_GS101)
extern int exynos_pcie_rc_l1ss_ctrl(int enable, int id, int ch_num);
extern int exynos_pcie_pm_resume(int ch_num);
extern void exynos_pcie_pm_suspend(int ch_num);
extern int exynos_pcie_l1_exit(int ch_num);
extern int exynos_pcie_register_event(struct exynos_pcie_register_event *reg);
extern int exynos_pcie_deregister_event(struct exynos_pcie_register_event *reg);
/* Pixel 6 (C.2): WL_REG_ON für bcmdhds dhd_wlan_power (gehört pcie-gs101) */
extern int gs101_pcie_wlan_power(int ch_num, int on);
extern int gs101_pcie_link_an(int ch_num);
/* Pixel 6 (Telefonie M.1): für Googles Modemtreiber cpif, nur Kanal 0 */
extern int gs101_pcie_modem_schienen(int ch_num, bool an);
extern int exynos_pcie_poweron(int ch_num, int spd);
extern void exynos_pcie_poweroff(int ch_num);
extern int exynos_pcie_rc_chk_link_status(int ch_num);
extern bool exynos_pcie_rc_get_sudden_linkdown_state(int ch_num);
extern void exynos_pcie_rc_set_sudden_linkdown_state(int ch_num, bool recovery);
extern bool exynos_pcie_rc_get_cpl_timeout_state(int ch_num);
extern void exynos_pcie_rc_set_cpl_timeout_state(int ch_num, bool recovery);
extern void exynos_pcie_rc_force_linkdown_work(int ch_num);
extern void exynos_pcie_set_perst_gpio(int ch_num, bool on);
extern void exynos_pcie_set_ready_cto_recovery(int ch_num);
extern int exynos_pcie_set_msi_ctrl_addr(int ch_num, u64 msi_ctrl_addr);
extern void exynos_pcie_rc_register_dump(int ch_num);
#endif

#endif
