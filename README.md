# OpenWrt for MikroTik CRS326-24G-2S+ and CRS305-1G-4S+

> **AI usage disclaimer:** Most of the code, comments and documentation added
> in this branch was written with an AI assistant (Claude Opus 5.5 by
> Anthropic, through Claude Code) and tested on real
> hardware. The commits carry a `Co-Authored-By` line for it. Review the code
> before you rely on it.

This is an **unofficial development branch** (`mvebu-crs3xx`), not part of the
OpenWrt project and not submitted upstream. Please do not report problems with
it to OpenWrt. Use it at your own risk and back up the flash of your device
first.

Both switches use the Marvell Prestera 98DX3236 switch chip with an integrated
dual-core ARMv7 CPU. The switch ports are normal Linux network interfaces
(DSA), and bridging, VLANs and link aggregation run in the switch hardware.

### What this branch adds

* Device support for both switches, including sysupgrade
* DSA switch driver and tag driver for the 98DX3236 (`mv98dx3236`)
* Ethernet driver for the CPU port of the switch
* Marvell 88E1680 PHY support, including cable test (copper ports of the CRS326)
* GPIO driver for the shift register that handles the SFP cage signals
* Temperature sensor driver
* RouterBOOT `boot_os` setting: choose between OpenWrt and SwOS from OpenWrt

### Status

| Area | Status |
|---|---|
| Bridge, VLANs, RSTP in hardware | Works |
| Copper ports at 1G, SFP+ at 10G and 1G (fibre modules) | Works |
| LACP (802.3ad) with `layer3+4` hash | Works; other modes and hashes are untested |
| Per-port egress rate limit | Works |
| VLAN unaware bridge | Untagged traffic works; passing tagged frames through is untested |
| Ingress rate limit | Works for UDP, poor for TCP |
| IGMP snooping, port mirroring, DAC cables | Not or only partly tested |
| MSTP, QinQ, routing in hardware | Not supported |

Routing goes through the CPU: the CPU port reaches about 470 Mbit/s out and
290 Mbit/s in with TCP. SFP+ cage 1 of the CRS326 has a small CRC error rate
at 10G (about 4 per million frames).

### Switching between OpenWrt and SwOS

SwOS stays in its own flash partition; installing OpenWrt does not remove it.
To boot SwOS, run this in OpenWrt:

```
echo swos > /sys/firmware/mikrotik/soft_config/boot_os
echo 1 > /sys/firmware/mikrotik/soft_config/commit
reboot
```

`cat /sys/firmware/mikrotik/soft_config/boot_os` shows the current choice in
brackets.

OpenWrt is installed in the place of RouterOS, so "RouterOS" in the menus
below means OpenWrt. There are three ways back:

* **Serial console (tested):** press Delete when RouterBOOT offers its setup
  menu, choose `j` (boot os), select RouterOS, then exit the setup.
* **Network boot (tested):** boot an OpenWrt initramfs image over the network,
  then run the commands above with `firmware` instead of `swos`.
* **SwOS (not tested):** SwOS has a "Boot RouterOS" function that resets the
  same setting.

Make sure you have one of the tested ways available before you switch. All of
this was tested on the CRS326 only.

### Reverse engineering

There is no public register documentation for large parts of this chip, so the
drivers are based on reverse engineering of the vendor firmware (MikroTik SwOS
and RouterOS), done for interoperability:

* running SwOS in an emulator and logging its register accesses
* disassembling parts of SwOS and of the RouterOS switch driver to understand
  how the hardware is used
* reading registers and testing their effect on real devices

The drivers are a new implementation; no code or binary blobs were copied from
the vendor firmware. They do use register addresses and values found this way,
for example the SERDES lane setup.

### Public sources

Register names and hardware details also come from these open source projects:

| Source | License | Used for |
|---|---|---|
| Linux `mvpp2` driver | GPL-2.0 | Names of the port MAC registers and counters |
| Linux `prestera` driver | BSD-3-Clause OR GPL-2.0 | CPU port DMA registers, descriptors and tag format |
| Trusted Firmware-A, Marvell COMPHY driver | BSD-3-Clause | SERDES register names; the 10G receiver training is adapted from it |

---

![OpenWrt logo](include/logo.png)

OpenWrt Project is a Linux operating system targeting embedded devices. Instead
of trying to create a single, static firmware, OpenWrt provides a fully
writable filesystem with package management. This frees you from the
application selection and configuration provided by the vendor and allows you
to customize the device through the use of packages to suit any application.
For developers, OpenWrt is the framework to build an application without having
to build a complete firmware around it; for users this means the ability for
full customization, to use the device in ways never envisioned.

Sunshine!

## Download

Built firmware images are available for many architectures and come with a
package selection to be used as WiFi home router. To quickly find a factory
image usable to migrate from a vendor stock firmware to OpenWrt, try the
*Firmware Selector*.

* [OpenWrt Firmware Selector](https://firmware-selector.openwrt.org/)

If your device is supported, please follow the **Info** link to see install
instructions or consult the support resources listed below.

##

An advanced user may require additional or specific package. (Toolchain, SDK, ...) For everything else than simple firmware download, try the wiki download page:

* [OpenWrt Wiki Download](https://openwrt.org/downloads)

## Development

To build your own firmware you need a GNU/Linux, BSD or macOS system (case
sensitive filesystem required). Cygwin is unsupported because of the lack of a
case sensitive file system.

### Requirements

You need the following tools to compile OpenWrt, the package names vary between
distributions. A complete list with distribution specific packages is found in
the [Build System Setup](https://openwrt.org/docs/guide-developer/build-system/install-buildsystem)
documentation.

```
binutils bzip2 diff find flex gawk gcc-6+ getopt grep install libc-dev libz-dev
make4.1+ perl python3.8+ rsync subversion unzip which
```

### Quickstart

1. Run `./scripts/feeds update -a` to obtain all the latest package definitions
   defined in feeds.conf / feeds.conf.default

2. Run `./scripts/feeds install -a` to install symlinks for all obtained
   packages into package/feeds/

3. Run `make menuconfig` to select your preferred configuration for the
   toolchain, target system & firmware packages.

4. Run `make` to build your firmware. This will download all sources, build the
   cross-compile toolchain and then cross-compile the GNU/Linux kernel & all chosen
   applications for your target system.

### Related Repositories

The main repository uses multiple sub-repositories to manage packages of
different categories. All packages are installed via the OpenWrt package
manager called `opkg`. If you're looking to develop the web interface or port
packages to OpenWrt, please find the fitting repository below.

* [LuCI Web Interface](https://github.com/openwrt/luci): Modern and modular
  interface to control the device via a web browser.

* [OpenWrt Packages](https://github.com/openwrt/packages): Community repository
  of ported packages.

* [OpenWrt Routing](https://github.com/openwrt/routing): Packages specifically
  focused on (mesh) routing.

* [OpenWrt Video](https://github.com/openwrt/video): Packages specifically
  focused on display servers and clients (Xorg and Wayland).

## Support Information

For a list of supported devices see the [OpenWrt Hardware Database](https://openwrt.org/supported_devices)

### Documentation

* [Quick Start Guide](https://openwrt.org/docs/guide-quick-start/start)
* [User Guide](https://openwrt.org/docs/guide-user/start)
* [Developer Documentation](https://openwrt.org/docs/guide-developer/start)
* [Technical Reference](https://openwrt.org/docs/techref/start)

### Support Community

* [Forum](https://forum.openwrt.org): For usage, projects, discussions and hardware advise.
* [Support Chat](https://webchat.oftc.net/#openwrt): Channel `#openwrt` on **oftc.net**.

### Developer Community

* [Bug Reports](https://bugs.openwrt.org): Report bugs in OpenWrt
* [Dev Mailing List](https://lists.openwrt.org/mailman/listinfo/openwrt-devel): Send patches
* [Dev Chat](https://webchat.oftc.net/#openwrt-devel): Channel `#openwrt-devel` on **oftc.net**.

## License

OpenWrt is licensed under GPL-2.0
