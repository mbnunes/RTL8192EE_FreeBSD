/*-
 * SPDX-License-Identifier: BSD-2-Clause
 *
 * Copyright (c) 2026
 * Native FreeBSD 15 / GhostBSD rtwn PCIe driver for Realtek RTL8192EE (10ec:818b).
 * Hardware register definitions derived from Linux rtlwifi/rtl8192ee and
 * FreeBSD sys/dev/rtwn.
 */

#ifndef R92EE_REG_H
#define R92EE_REG_H

#include <dev/rtwn/rtl8192e/r92e_reg.h>
#include <dev/rtwn/rtl8192c/pci/r92ce_reg.h>

/*
 * System / Power / AFE / SWR registers (RTL8192EE).
 */
#define R92EE_SYS_SWR_CTRL1		0x0010
#define R92EE_SYS_SWR_CTRL2		0x0014
#define R92EE_AFE_CTRL2			0x0028
#define R92EE_AFE_CTRL4			0x0078
#define R92EE_PMC_DBG_CTRL2		0x00cc
#define R92EE_MAC_PHY_CTRL_NORMAL	0x00f8

/*
 * Interrupt mask and status registers (RTL8192EE).
 */
#define R92EE_HIMR			0x00b0
#define R92EE_HISR			0x00b4
#define R92EE_HIMRE			0x00b8
#define R92EE_HISRE			0x00bc

/* HIMR / HISR (DW0) bits. */
#define R92EE_IMR_ROK			0x00000001
#define R92EE_IMR_RDU			0x00000002
#define R92EE_IMR_VODOK			0x00000004
#define R92EE_IMR_VIDOK			0x00000008
#define R92EE_IMR_BEDOK			0x00000010
#define R92EE_IMR_BKDOK			0x00000020
#define R92EE_IMR_MGNTDOK		0x00000040
#define R92EE_IMR_HIGHDOK		0x00000080
#define R92EE_IMR_CPWM			0x00000100
#define R92EE_IMR_CPWM2			0x00000200
#define R92EE_IMR_C2HCMD		0x00000400
#define R92EE_IMR_HISR1_IND_INT		0x00000800
#define R92EE_IMR_ATIMEND		0x00001000
#define R92EE_IMR_BCNDOK0		0x00010000
#define R92EE_IMR_BCNDMAINT0		0x00100000
#define R92EE_IMR_TBDOK			0x02000000
#define R92EE_IMR_TBDER			0x04000000
#define R92EE_IMR_PSTIMEOUT		0x20000000

/* HIMRE / HISRE (DW1) bits. */
#define R92EE_IMRE_RXFOVW		0x00000100
#define R92EE_IMRE_TXFOVW		0x00000200
#define R92EE_IMRE_RXERR		0x00000400
#define R92EE_IMRE_TXERR		0x00000800

/*
 * RXDMA control (used during PCIe DMA hang reset).
 */
#define R92EE_RXDMA_CONTROL		0x0286

/*
 * PCIe DMA / TXBD / RXBD registers (RTL8192EE New TRX Flow).
 */
#define R92EE_PCIE_CTRL_REG		0x0300
#define R92EE_INT_MIG			0x0304

/* 64-bit Buffer Descriptor Ring Base Addresses (lo at +0, hi at +4). */
#define R92EE_BCNQ_DESA			0x0308
#define R92EE_MGQ_DESA			0x0310
#define R92EE_VOQ_DESA			0x0318
#define R92EE_VIQ_DESA			0x0320
#define R92EE_BEQ_DESA			0x0328
#define R92EE_BKQ_DESA			0x0330
#define R92EE_RX_DESA			0x0338
#define R92EE_HQ0_DESA			0x0340

/* Buffer Descriptor Ring Entry Count / Segment Configuration (16-bit). */
#define R92EE_MGQ_TXBD_NUM		0x0380
#define R92EE_RX_RXBD_NUM		0x0382
#define R92EE_VOQ_TXBD_NUM		0x0384
#define R92EE_VIQ_TXBD_NUM		0x0386
#define R92EE_BEQ_TXBD_NUM		0x0388
#define R92EE_BKQ_TXBD_NUM		0x038a
#define R92EE_HI0Q_TXBD_NUM		0x038c
#define R92EE_HI1Q_TXBD_NUM		0x038e
#define R92EE_HI2Q_TXBD_NUM		0x0390
#define R92EE_HI3Q_TXBD_NUM		0x0392
#define R92EE_HI4Q_TXBD_NUM		0x0394
#define R92EE_HI5Q_TXBD_NUM		0x0396
#define R92EE_HI6Q_TXBD_NUM		0x0398
#define R92EE_HI7Q_TXBD_NUM		0x039a

#define R92EE_TSFTIMER_HCI		0x039c

/* Read/Write Pointer Index Registers (32-bit: [31:16]=HW idx, [15:0]=Host idx). */
#define R92EE_VOQ_TXBD_IDX		0x03a0
#define R92EE_VIQ_TXBD_IDX		0x03a4
#define R92EE_BEQ_TXBD_IDX		0x03a8
#define R92EE_BKQ_TXBD_IDX		0x03ac
#define R92EE_MGQ_TXBD_IDX		0x03b0
#define R92EE_RXQ_TXBD_IDX		0x03b4
#define R92EE_HI0Q_TXBD_IDX		0x03b8

/* PCIe DBI / DMA Hang Debug Register. */
#define R92EE_BACKDOOR_DBI_DATA		0x03f0

/* Protocol / MAC misc registers. */
#define R92EE_RX_PKT_LIMIT		0x045b
#define R92EE_MAX_AGGR_NUM		0x04ca

/*
 * RTL8192EE PCIe EEPROM / EFUSE offset for MAC address (differs from USB 0xD7).
 */
#define R92EE_EEPROM_MAC_ADDR		0x00d0

#endif	/* R92EE_REG_H */
