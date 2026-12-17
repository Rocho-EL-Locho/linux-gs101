# SPDX-License-Identifier: GPL-2.0
ccflags-y += -I$(src) -I$(src)/../aoc -I$(srctree)/sound/usb
obj-$(CONFIG_AOC_ALSA) += aoc_alsa_dev.o aoc_alsa_dev_util.o
aoc_alsa_dev_util-objs := aoc_alsa_path.o aoc_alsa_drv.o aoc_alsa_pcm.o \
	aoc_alsa_voice.o aoc_alsa_compr.o aoc_alsa_ctl.o aoc_alsa_hw.o \
	aoc_alsa_nohost.o aoc_alsa_incall.o aoc_alsa_voip.o
aoc_alsa_dev-objs := aoc_alsa_card.o
