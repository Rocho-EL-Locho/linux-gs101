# SPDX-License-Identifier: GPL-2.0
ccflags-y += -I$(src)
obj-$(CONFIG_WC_MBOX)		+= mailbox-wc.o
obj-$(CONFIG_AOC_DRIVER)	+= aoc_core.o
aoc_core-objs := aoc.o aoc_ipc_core.o aoc_firmware.o aoc_service_core.o aoc_v1.o
# Local (S.2.3): Android's device and control drivers unchanged. aoc_channel_dev
# reports every system sleep to the USF service (SUSPEND_PREPARE/WAKEUP_COMPLETE) and
# provides the channels /dev/acd-*, aoc_char_dev the character devices (e.g.
# acd-debug), aoc_control_dev the statistics under .../control/.
obj-$(CONFIG_AOC_DRIVER)	+= aoc_channel_dev.o aoc_char_dev.o aoc_control_dev.o
