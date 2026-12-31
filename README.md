# linux-gs101

Linux kernel for the Google Pixel 6 (`oriole`, Tensor gs101) as used by the unofficial
[Pixel 6 port of Nura (formerly postmarketOS)](https://github.com/Rocho-EL-Locho/pixel6-nura-postmarketos-unofficial): the stable kernel from kernel.org plus our gs101 drivers and
fixes, one commit per change. Issues and questions go to the [main project](https://github.com/Rocho-EL-Locho/pixel6-nura-postmarketos-unofficial/issues).

> [!IMPORTANT]
> Code and text in this repository were written largely with AI (Claude). Nura, postmarketOS and the Linux kernel
> community do not accept AI-generated contributions of this kind: do not submit anything from here upstream, not even
> in parts or rewritten, and do not ask them for help with it. This is not an official project of Nura, postmarketOS
> or Google.

## What is in here

- The first commit is an unchanged import of the stable release **Linux 7.3.9**. Everything after it is ours or comes
  from the gs101 SoC tree of postmarketOS (`tensor-master`, commit e8f42849).
- Drivers written or reworked for the Pixel 6, among others: display (`drivers/gpu/drm/gs101`, panel S6E3FC3),
  GPU support for the Mali-G78 in panfrost, the AoC audio and sensor hub (`drivers/soc/google`), cameras
  (`drivers/media/platform/samsung/gs101-csis`, IMX355, IMX386, S5KGN1), hardware video codec
  (`drivers/media/platform/samsung/gs101-mfc`), charging and fuel gauge (MAX77759,
  battery model), suspend to RAM (`soc/samsung` gs101 sleep, power domains, CPU idle), PCIe for Wi-Fi and modem,
  Bluetooth (BCM4389), NFC (ST21NFCD), haptics (CS40L25), fingerprint sensor (Goodix behind Trusty), thermal control, flashlight.
- The Wi-Fi driver (Broadcom bcmdhd) and the modem driver (cpif) are built out of tree and are not part of this
  repository yet.
- Kernel messages and some parameter names are still in German; they will be renamed together with the scripts
  that use them. Comments are English.

## Building

The kernel is built as the postmarketOS package `linux-postmarketos-gs101` (config, out-of-tree drivers and
install steps are in that package). For a plain build:

```sh
make ARCH=arm64 LLVM=1 <config from the package> olddefconfig
make ARCH=arm64 LLVM=1 Image.lz4 dtbs modules
```

The device tree is `arch/arm64/boot/dts/exynos/google/gs101-oriole.dtb`.

## Documentation

Background for almost every change is in the main project (in German): the
[history with findings and causes](https://github.com/Rocho-EL-Locho/pixel6-nura-postmarketos-unofficial/blob/main/docs/status.md), the per-topic documents in
[docs/](https://github.com/Rocho-EL-Locho/pixel6-nura-postmarketos-unofficial/tree/main/docs) and the [build instructions](https://github.com/Rocho-EL-Locho/pixel6-nura-postmarketos-unofficial/blob/main/docs/building.md). Commit messages point to the
relevant document where there is one.

## Versions

Tags are named after the kernel release and the package revision of the main project, for example `v7.3.9-r323`.
Changes per release are in [CHANGELOG.md](CHANGELOG.md).

## License

GPL-2.0-only like the Linux kernel, see [COPYING](COPYING), unless a file says otherwise.
