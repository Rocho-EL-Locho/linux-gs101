# Changelog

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
