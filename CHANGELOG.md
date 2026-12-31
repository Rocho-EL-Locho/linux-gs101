# Changelog

## 7.3.11-r340 (2026-12-31)

- New: NFC. The driver `st-nci` runs the ST21NFCD of the Pixel 6: the raw NCI path of Kristian Brox from the kernel mailing list, one fix
  each by Tim auf der Landwehr and Luca Weiss, and on top reset, NFC mode, reference clock and system sleep the way Android does it. The
  chip is without a clock while nothing searches and off while the phone sleeps. Needs `CONFIG_NFC_ST_NCI_I2C` and `CONFIG_GS101_CLKOUT`,
  for the use of tags `neard` (our build) and `oriole-nfc` from `oriole-system` 1.13.0.
- NFC core: four deadlocks and a dead end, all in the code of Linux itself. The receive path waited for answers that only it could take
  (a tag shows up while the search ends, another device activates us, a program closes its socket after a failed read, a driver waits for
  the chip): NFC was deaf for 5 to 31 seconds, and with a tag in the case the phone could hang for good on its way to sleep. After a tag
  that the chip had lost itself, no new search started.
- KUnit tests with a model of the chip, 17 cases, also run with KASAN and lockdep.
- Tried on the phone with a bank card: found every time, 120 times stop and start of the search, camera and flashlight on the same bus
  meanwhile, sleep with the card on the phone. **Not tried yet:** reading and writing NTAG tags, power use over a longer sleep, and the tag
  that the chip loses itself (only with the model).

## 7.3.11-r339 (2026-12-24)

- Update to Linux 7.3.11 (361 stable fixes).
- Boot: accept the bootconfig of the Pixel bootloader again. 7.3.11 rejects any data after a null character, and this bootloader leaves
  a stray byte at the end of the buffer. Without the bootconfig, neither the running slot nor charging mode is known.
- Battery: the battery model also starts when the boot waits longer than a minute for the PIN. Before, the driver gave up on the
  EEPROM of the pack after 60 s. Until the next boot it then saved no learned values, and the charger took the battery for worn
  out (cycles counted a hundred times too high) and stopped 60 mV too early.

## 7.3.10-r338 (2026-12-24)

- GPU: new devfreq governor `gs101_quickstep` with the level table of Android. A level is left for the next one only at the load
  Android asks for, and only after several quiet samples for the one below. Before, `simple_ondemand` jumped to 848 MHz at 45 %
  load. With the camera open the GPU runs at 498 instead of 848 MHz and needs about a third less; swiping is as smooth as
  before. Back at runtime: `echo simple_ondemand > /sys/class/devfreq/1c500000.gpu/governor`.
- Camera: the CSIS capture device takes the line pitch from user space (`bytesperline`). The GPU can import the raw frames of
  libcamera now instead of having them copied.
- WiFi: bcmdhd-gs101 1.4 without the interface `aware_nmi0`, which kept the hotspot button of Plasma from working.

## 7.3.10-r337 (2026-12-24)

- Camera: optical image stabilizer of the main camera (new driver `lc898128`). In the hand the picture moves about 15 % as
  much from frame to frame as without it.
- Camera: flash for photos (`leds-lm3644` as a LED flash and V4L2 device). The driver limits current and time and keeps a rest
  after every flash; the torch stays as it was. Needs libcamera-gs101 r55.
- Charging: charge limit through the standard property `charge_control_end_threshold`, for example 80 %. The phone then runs
  from the cable.
- Temperature: the seven thermistors in the case (`s2mpg11_thermal`) are thermal zones. From 40 degrees at the case the phone
  charges slower, from 43 GPU and CPU slow down step by step as well, from 46 it stops charging. Before, only the zones inside
  the chip acted, near 90 degrees, and a steady load heated up the whole phone.
- The driver of the thermistors switches off the power meter of the S2MPG11, which the bootloader leaves on. It made all
  thermistors read 43 degrees too much for 6.4 s, twice in 205 s.
- Wireless charging: driver for the P9412 receiver, but it only watches for now (`p9412_charger.monitor`), because it was not
  tried on a charging pad yet. The USB-C port shares the 5 V regulator with it.
- Display (`gs101-drm`): show videos directly on a plane of the display controller instead of composing them on the GPU. Off by
  default (`gs101_drm.video_ebene=1` switches it on), needs a patched KWin.
- New options in the config: `CONFIG_CHARGER_P9412=m`, `CONFIG_S2MPG11_THERMAL=m`.

## 7.3.10-r335 (2026-12-22)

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
