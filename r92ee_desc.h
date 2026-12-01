/*-
 * SPDX-License-Identifier: BSD-2-Clause
 *
 * Copyright (c) 2026
 * RTL8192EE New TRX Flow (TXBD / RXBD) hardware descriptor definitions.
 */

#ifndef R92EE_DESC_H
#define R92EE_DESC_H

#include <sys/types.h>
#include <sys/endian.h>

/*
 * RTL8192EE uses 4 segments per TX Buffer Descriptor (SEG_NUM = 1 => 2^(1+1) = 4).
 * Each segment is 16 bytes -> 64 bytes per TXBD entry.
 */
#define R92EE_SEG_NUM			1
#define R92EE_TXBD_SEGS			(1 << (R92EE_SEG_NUM + 1))

/* TX hardware descriptor stride in DMA memory (40-byte r12au_tx_desc padded to 64). */
#define R92EE_TX_DESC_STRIDE		64
#define R92EE_TX_DESC_LEN		40

/*
 * Single 16-byte segment inside a TX Buffer Descriptor.
 *
 * Segment 0 (TX descriptor pointer):
 *   dw0[13:0]  = TX descriptor length (40 bytes)
 *   dw0[30:16] = PSB (packet size in 256-byte pages)
 *   dw0[31]    = OWN (used for Beacon queue)
 *   addr_lo    = physical address of 40-byte TX descriptor (low 32 bits)
 *   addr_hi    = physical address (high 32 bits, 0 for 32-bit DMA)
 *
 * Segment 1 (packet payload pointer):
 *   dw0[15:0]  = payload length in bytes
 *   dw0[31]    = AMSDU flag (0)
 *   addr_lo    = physical address of payload mbuf (low 32 bits)
 *   addr_hi    = physical address (high 32 bits, 0 for 32-bit DMA)
 */
struct r92ee_tx_bd_seg {
	uint32_t	dw0;
	uint32_t	addr_lo;
	uint32_t	addr_hi;
	uint32_t	rsvd;
} __packed;

struct r92ee_tx_bd {
	struct r92ee_tx_bd_seg	seg[R92EE_TXBD_SEGS];
} __packed __aligned(16);

_Static_assert(sizeof(struct r92ee_tx_bd) == 64,
    "struct r92ee_tx_bd must be 64 bytes");

#define R92EE_TXBD_DW0_LEN_M		0x00003fff
#define R92EE_TXBD_DW0_PSB_M		0x7fff0000
#define R92EE_TXBD_DW0_PSB_S		16
#define R92EE_TXBD_DW0_OWN		0x80000000

#define R92EE_TXBD_SEG_LEN_M		0x0000ffff
#define R92EE_TXBD_SEG_AMSDU		0x80000000

/*
 * 16-byte RX Buffer Descriptor (RXBD).
 *
 * On RX setup (Host -> HW):
 *   dw0[13:0]  = RX buffer length (MJUMPAGESIZE)
 *   dw0[15]    = LS (0)
 *   dw0[16]    = FS (0)
 *   dw0[30:16] = total length (0)
 *   addr_lo    = physical address of RX mbuf (low 32 bits)
 *   addr_hi    = physical address (high 32 bits, 0 for 32-bit DMA)
 *
 * On RX completion (HW -> Host):
 *   dw0[15]    = LS
 *   dw0[16]    = FS
 *   dw0[30:16] = total length written into RX buffer
 *   The 24-byte struct rtwn_rx_stat_common is placed at offset 0 of the RX mbuf.
 */
struct r92ee_rx_bd {
	uint32_t	dw0;
	uint32_t	addr_lo;
	uint32_t	addr_hi;
	uint32_t	rsvd;
} __packed __aligned(16);

_Static_assert(sizeof(struct r92ee_rx_bd) == 16,
    "struct r92ee_rx_bd must be 16 bytes");

#define R92EE_RXBD_DW0_BUFSZ_M		0x00003fff
#define R92EE_RXBD_DW0_LS		0x00008000
#define R92EE_RXBD_DW0_FS		0x00010000
#define R92EE_RXBD_DW0_TOTLEN_M		0x7fff0000
#define R92EE_RXBD_DW0_TOTLEN_S		16

#endif	/* R92EE_DESC_H */
