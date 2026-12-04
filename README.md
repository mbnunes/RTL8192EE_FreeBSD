# Native `rtwn(4)` PCIe Driver for Realtek RTL8192EE on GhostBSD (FreeBSD 15)

A native FreeBSD `net80211` / `rtwn(4)` kernel module (`if_rtwn_rtl8192ee.ko`) for the **Realtek RTL8192EE PCIe Wireless Network Adapter** (`10ec:818b`), modeled after the Linux `rtlwifi/rtl8192ee` driver and designed to build out-of-tree against **GhostBSD / FreeBSD 15**.

## Overview

FreeBSD 15 already ships with `rtwn.ko` (including `rtl8192e` chipset routines for USB `rtl8192eu`) and the `rtwn-rtl8192eufw` firmware module, which is binary-compatible with RTL8192EE. However, the stock `if_rtwn_pci.ko` module only supports older Realtek PCIe chips (`RTL8188CE`, `RTL8192CE`, `RTL8188EE`) that use legacy `OWN`-bit descriptor rings.

This driver implements the **RTL8192EE New TRX Flow** natively for `rtwn(4)`:
- **TXBD (64-byte, 4-segment)** + **40-byte TX hardware descriptors** (64-byte stride) kicked via `REG_*Q_TXBD_IDX` write pointers;
- **RXBD (16-byte)** + **inline 24-byte `rx_desc`** at offset 0 of each RX buffer, tracked via `REG_RXQ_TXBD_IDX` (`0x3B4`);
- **PCIe DMA hang detection & recovery** (`REG_BACKDOOR_DBI_DATA` / `0x3F0`);
- **PCIe EFUSE MAC address offset** (`0xD0`, instead of USB `0xD7`);
- **Hardware quirks** from Linux `rtl8192ee` (RF Path A `0xB1 = 0x54418` RX sensitivity fix and `REG_SYS_SWR_CTRL1/2` LDPC RX hang fix).

Because it registers as an independent PCI driver (`rtwn92ee`) claiming only `10ec:818b`, it does **not** conflict with GhostBSD's stock `if_rtwn_pci.ko` and requires **no kernel rebuild**.

---

## Dependencies

### Build Dependencies (GhostBSD / FreeBSD 15)
Unlike vanilla FreeBSD, **GhostBSD does not pre-install `make`, `clang`, `ld`, development headers, or `/usr/src` by default**. You must install the base development toolchain and kernel source tree before building.

#### On GhostBSD (PkgBase)
```sh
# 1. Install the base development toolchain (clang, lld, bmake/make, headers, utilities)
sudo pkg install -y -g 'GhostBSD*-dev'

# 2. Install the kernel source tree (/usr/src/sys)
# On GhostBSD 26 / FreeBSD 15 PkgBase, userland (GhostBSD-src) and kernel (GhostBSD-src-sys) sources are separate packages:
sudo pkg install -y GhostBSD-src-sys

# 3. If make/clang/lld are still missing on a minimal install, install them explicitly:
sudo pkg install -y GhostBSD-bmake GhostBSD-clang GhostBSD-lld
```

Verify that all required build tools and kernel sources are present:
```sh
which cc make ld awk
ls /usr/src/sys/dev/rtwn/if_rtwnvar.h /usr/share/mk/bsd.kmod.mk
```

#### On Vanilla FreeBSD 15
`cc`, `make`, `ld`, and `awk` are part of the base system. If `/usr/src/sys` is not installed:
```sh
sudo pkg install -y git
sudo git clone --depth 1 -b stable/15 https://git.freebsd.org/src.git /usr/src
```

### Runtime Kernel Module Dependencies
All runtime dependencies are already included in GhostBSD / FreeBSD 15:
- `pci`
- `wlan` (`net80211`)
- `rtwn` (version 2, exporting `r92e_*`, `r12a_*`, `r88e_*`, `r92c_*` symbols)
- `rtwn-rtl8192eufw` (firmware module; if missing, run `sudo fwget` or load `rtwn-rtl8192eufw.ko`)

---

## Project Layout

| File | Description |
| :--- | :--- |
| `Makefile` | Out-of-tree FreeBSD `bsd.kmod.mk` build file (`KMOD = if_rtwn_rtl8192ee`) |
| `r92ee.h` | Driver prototypes and TX queue page counts (`REG_RQPN = 0x80E60808`) |
| `r92ee_reg.h` | PCIe, TXBD/RXBD, `HIMR`/`HISR`, DMA hang, and EFUSE `0xD0` register definitions |
| `r92ee_desc.h` | 64-byte `r92ee_tx_bd` and 16-byte `r92ee_rx_bd` DMA structures |
| `r92ee_var.h` | `r92ee_pci_softc` and TX/RX DMA ring structures |
| `r92ee_attach.c` | PCI probe/attach (`10ec:818b`), BAR2 MMIO, MSI, ASPM disable, DMA rings, `rtwn_attach()` |
| `r92ee_init.c` | Power-on/off, DMA hang reset, PCIe `init_bb`, `post_init`, and `parse_rom` |
| `r92ee_tx.c` | TXBD + 40-byte TX descriptor submission and beacon handling |
| `r92ee_rx.c` | RXBD + inline `rx_desc` reception, `HIMR`/`HISR` ISR, and TX completion |

---

## Building the Driver

1. Verify that your kernel sources match your running kernel:
   ```sh
   uname -r
   ls /usr/src/sys/dev/rtwn/if_rtwnvar.h
   ```
2. Build the kernel module:
   ```sh
   cd RTL8192EE
   make
   ```
   If your kernel source tree is in a non-default location, pass `SYSDIR`:
   ```sh
   make SYSDIR=/path/to/src/sys
   ```
3. To clean build artifacts:
   ```sh
   make clean
   ```

A successful build produces `if_rtwn_rtl8192ee.ko` in the current directory.

---

## Testing (Without Installing)

Load the required modules and test the driver before installing it permanently:

```sh
# 1. Load core rtwn driver and firmware
sudo kldload rtwn
sudo kldload rtwn-rtl8192eufw

# 2. Load the newly built RTL8192EE PCIe driver
sudo kldload ./if_rtwn_rtl8192ee.ko

# 3. Check kernel messages
dmesg | tail -n 30
```

You should see:
```text
rtwn92ee0: <Realtek RTL8192EE PCIe Wireless Network Adapter> ...
```

Create a `wlan0` interface and scan for networks:

```sh
sudo ifconfig wlan0 create wlandev rtwn92ee0
sudo ifconfig wlan0 up
sudo ifconfig wlan0 list scan
```

---

## Permanent Installation

Once verified, install the kernel module into `/boot/modules`:

```sh
sudo make install
```

Enable automatic loading at boot in `/boot/loader.conf`:

```sh
rtwn_load="YES"
rtwn-rtl8192eufw_load="YES"
if_rtwn_rtl8192ee_load="YES"
```

Configure the wireless interface in `/etc/rc.conf`:

```sh
wlans_rtwn92ee0="wlan0"
ifconfig_wlan0="WPA DHCP"
```

On vanilla FreeBSD (without GhostBSD's NetworkMgr), also add your Wi-Fi network credentials to `/etc/wpa_supplicant.conf`. Then reboot or run `sudo service netif restart`.

---

## Troubleshooting

- **Check PCI attachment:**
  ```sh
  pciconf -lv | grep -A4 -i 818b
  ```
- **Enable driver debug logging** (the module is compiled with `RTWN_DEBUG=1`):
  ```sh
  # Bitmask: 0x01=XMIT, 0x02=RECV, 0x04=STATE, 0x08=INTR, 0x10=RESET
  sudo sysctl dev.rtwn92ee.0.debug=0x1f
  dmesg | grep -i rtwn
  ```
- **Unload the module to rebuild/retest:**
  ```sh
  sudo ifconfig wlan0 destroy
  sudo kldunload if_rtwn_rtl8192ee
  ```
- **Missing firmware:** Ensure `rtwn-rtl8192eufw.ko` is loaded (`kldstat | grep rtwn`). On FreeBSD 15 / GhostBSD it is normally located in `/boot/kernel/rtwn-rtl8192eufw.ko`.
