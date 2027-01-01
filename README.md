# Lenovo TB-J716F (p11_pro_plus) Android 17 kernel

Kernel source tree used by the Lenovo TB-J716F (`p11_pro_plus`) crDroid 17 port.

Build status: the full crDroid 17 build completes with this tree; runtime has not been manually tested on the device.

## Origin and attribution

The device-specific kernel tree was started by David Wronek (`ungeskriptet`) as `android_kernel_lenovo_sm8250` for the Lenovo TB-J716F:

- Original device kernel: `https://github.com/ungeskriptet/android_kernel_lenovo_sm8250`

The Android 16/17 and crDroid 17 forward-port, BPF/K1 backports, storage and filesystem enablement, and device fixes were developed by `wanfanggreat`:

- Android 17 kernel: `https://github.com/wanfanggreat/android_kernel_lenovo_sm8250`

This fork is maintained by `johannesbrauer`:

- Current fork: `https://github.com/johannesbrauer/android_kernel_lenovo_sm8250`

The tree contains Linux 4.19 source and contributions from Linux kernel, Android Common, Qualcomm CodeAurora, and LineageOS developers. Individual authors and copyrights are recorded in git history and source headers. The full pre-snapshot history is preserved in tag `archive/lineage-21`; the current `17.0` branch starts with an imported snapshot commit and keeps the downstream commits after it. Preserve existing commit authorship and copyright notices when updating this fork.

## License

The kernel is licensed under GPL-2.0-only WITH Linux-syscall-note, as stated in `COPYING`. Other licenses and exceptions are listed in `LICENSES/`; see `Documentation/process/license-rules.rst` for the kernel licensing rules.

When redistributing modified kernel binaries, provide the corresponding source and preserve existing copyright, license, and SPDX notices.
