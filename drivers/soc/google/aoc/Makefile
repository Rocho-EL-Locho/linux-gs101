# SPDX-License-Identifier: GPL-2.0
ccflags-y += -I$(src)
obj-$(CONFIG_WC_MBOX)		+= mailbox-wc.o
obj-$(CONFIG_AOC_DRIVER)	+= aoc_core.o
aoc_core-objs := aoc.o aoc_ipc_core.o aoc_firmware.o aoc_service_core.o aoc_v1.o
# Lokal (S.2.3): Androids Geräte- und Steuertreiber unverändert. aoc_channel_dev
# meldet dem USF-Dienst jeden Systemschlaf (SUSPEND_PREPARE/WAKEUP_COMPLETE) und
# stellt die Kanäle /dev/acd-* bereit, aoc_char_dev die Zeichengeräte (u. a.
# acd-debug), aoc_control_dev die Statistik unter …/control/.
obj-$(CONFIG_AOC_DRIVER)	+= aoc_channel_dev.o aoc_char_dev.o aoc_control_dev.o
