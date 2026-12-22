# Changelog

## 7.3.10-r335 (unreleased)

- Bluetooth runs at 4 Mbaud like on Android instead of 3 (`samsung_tty`, `hci_bcm`, device tree). Switching it on takes about
  2.0 instead of 2.4 s, most of which is loading the firmware.

## 7.3.10-r334 (2026-12-22)

- Memory clock (`gs101-mif`): start and reboot like Android. For the first 60 s the clock stays at 2730 MHz or higher
  with the matching bus clock, for a reboot it goes to 1014 MHz or higher. Before, the first change came right after
  the PIN, while all drivers loaded; the first boots from a new A/B slot, where the bootloader retrains the DRAM, then
  sometimes reset about 1 s later.
- Build `clk-acpm` into the kernel (`CONFIG_EXYNOS_ACPM_CLK=y`), so that this happens before the PIN prompt.

## 7.3.10-r333 (2026-12-22)

- Update to Linux 7.3.10 (1,132 stable fixes, about 450 of them in code we build): among others ext4/jbd2, the USB
  gadget (network over USB), Bluetooth, ALSA, videobuf2 and power domains.
- MAX77759: stop setting the FSHIP_NOT_RD mark at every boot. Because of it the bootloader reported the boot reason
  `reboot,uvlo,pmic,if` every time and hid real ones, such as undervoltage or overcurrent on the main PMIC.

## 7.3.9-r332 (2026-12-22)

- Video codec (`gs101-mfc`): videos played in a loop no longer freeze. The firmware wants the picture buffers numbered
  without gaps after each flush; the driver passed the V4L2 indices, and the firmware dropped every picture (error
  0x21) if the client still held some at the flush, as Firefox does.
- Video codec: choose the clocks like Android, from the median picture rate of the last 15 time stamps, the bit rate
  and the time the firmware needs per picture. Streams with a high bit rate got too low a clock, above all after a seek.

## 7.3.9-r331 (2026-12-22)

- Video codec (`gs101-mfc`): new driver for the Samsung MFC v14 of the Tensor gs101, as two stateful V4L2 mem2mem
  devices. It decodes H.264, HEVC, VP9 (both also 10 bit), VP8, MPEG-2, MPEG-4 and H.263 and encodes H.264, HEVC, VP8
  and VP9. Register programming, clock levels and encoder defaults follow Android on the Pixel 6.
- Measured on a Pixel 6: 1080p60 H.264 takes 70 mW on top of idle instead of about 1 W in software; 2160p60 H.264 and
  HEVC decode faster than real time; recording 1080p30 takes 110 mW instead of 430 mW.
- Needs the firmware `mfc/gs101-mfc.bin` from the stock Android image (not redistributable; `oriole-android-parts`
  1.3.0 packs it as `firmware-google-oriole-video`). Without it the devices show up, but no stream starts.
- `gs101-mif` takes the codec into account when it chooses the memory clock.

## 7.3.9-r329 (2026-12-20)

- Memory frequency (gs101-mif): keep looking for the ACPM clock after the first minute, every 10 s without a limit.
  With an encrypted root, clk-acpm only loads after the PIN; the driver gave up after 60 s and left the DRAM at its
  boot frequency for the whole uptime, which cost about 47 mW in deep sleep.

## 7.3.9-r327 (2026-12-19)

- GSA: `/dev/gsc0` for the Titan M2 security chip, like Google's `gsa_gsc` driver: NOS calls go through the GSA
  mailbox (command 65) with a DMA bounce buffer, same ioctl as Android's `libnos_datagram_citadel`. Only the Nugget
  version/device id and the Weaver app pass; reset, TPM datagrams, firmware update, AVB/oemlock and KeyMint are
  refused unless `gsa_aoc.gsc_unrestricted=1`. GSA mailbox commands are serialised now.
- Groundwork for disk encryption with the UFS inline crypto engine (FMP); the kernel options are set in the package
  config of pmaports-oriole.
- Checked on a Pixel 6 (RAM boot): Weaver read/write/wrong key, FMP and dm-crypt give identical data in both
  directions and after 5 deep sleep cycles, all services as before.

## 7.3.9-r326 (2026-12-18)

- UFS: `boot_lun_enabled` is writable (1 = boot LU A, 2 = boot LU B), like Google's ufs-pixel driver, so the A/B
  slot can be switched from Linux the way Android's bootctrl does it (devinfo plus boot LU).

## 7.3.9-r324 (2026-12-18)

- The kernel package of the main project is now built straight from this tag (together with the tags of
  bcmdhd-gs101 and cpif-gs101) instead of a stack of patch files.
- Comments in our drivers translated to English (143 files). Code is unchanged: checked file by file with the
  comments removed. Kernel messages and parameter names are still German; they are used by scripts and will be
  renamed together with them.

## 7.3.9-r323 (2026-12-18)

First release as a separate repository.

- Base moved from a 7.3-rc6 snapshot (postmarketOS SoC tree `tensor-master` e8f42849) to the stable release
  **Linux 7.3.9**. Only the gs101 parts of the SoC tree are carried over; the rest was mainline code that 7.3.9
  already contains.
- All local changes rebased onto 7.3.9. Two needed a real merge with upstream changes: the error path of the gs101
  USB PHY init (`phy-exynos5-usbdrd.c`) and the CPU hotplug setup in `exynos-pmu.c`.
- Commit messages translated to English.
- Checked on a Pixel 6: all services as before, no new kernel errors, deep sleep, cold start after flashing.
