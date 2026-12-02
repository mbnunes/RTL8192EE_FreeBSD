/*-
 * SPDX-License-Identifier: BSD-2-Clause
 *
 * Copyright (c) 2026
 * Softc and DMA ring structures for RTL8192EE PCIe driver.
 */

#ifndef R92EE_VAR_H
#define R92EE_VAR_H

#include <dev/rtwn/if_rtwnvar.h>
#include "r92ee_desc.h"

#define R92EE_RX_RING_COUNT		256
#define R92EE_TX_RING_COUNT		256

/* sizeof(struct rtwn_rx_stat_common) + max C2H/TX report payload */
#define R92EE_RX_TMP_BUF_SIZE		128

enum {
	R92EE_BK_QUEUE = 0,
	R92EE_BE_QUEUE,
	R92EE_VI_QUEUE,
	R92EE_VO_QUEUE,
	R92EE_BEACON_QUEUE,
	R92EE_MGNT_QUEUE,
	R92EE_HIGH_QUEUE,
	R92EE_NTXQUEUES
};

struct r92ee_rx_data {
	bus_dmamap_t		map;
	struct mbuf		*m;
	bus_addr_t		paddr;
};

struct r92ee_rx_ring {
	struct r92ee_rx_bd	*bd;
	bus_addr_t		bd_paddr;
	bus_dma_tag_t		bd_dmat;
	bus_dmamap_t		bd_map;
	bus_dma_tag_t		data_dmat;
	struct r92ee_rx_data	rx_data[R92EE_RX_RING_COUNT];
	uint16_t		cur;
	int			rx_started;
};

struct r92ee_tx_data {
	bus_dmamap_t		map;
	struct mbuf		*m;
	struct ieee80211_node	*ni;
};

struct r92ee_tx_ring {
	/* TX Buffer Descriptors (64 bytes each, 4 segments). */
	struct r92ee_tx_bd	*bd;
	bus_addr_t		bd_paddr;
	bus_dma_tag_t		bd_dmat;
	bus_dmamap_t		bd_map;

	/* 40-byte TX Hardware Descriptors (64-byte stride). */
	uint8_t			*desc;
	bus_addr_t		desc_paddr;
	bus_dma_tag_t		desc_dmat;
	bus_dmamap_t		desc_map;

	/* Packet payload DMA tag and per-slot tracking. */
	bus_dma_tag_t		data_dmat;
	struct r92ee_tx_data	tx_data[R92EE_TX_RING_COUNT];

	int			queued;
	uint16_t		cur;	/* Host write pointer (WP) */
	uint16_t		last;	/* Host reclaim pointer (RP) */
};

struct r92ee_pci_softc {
	struct rtwn_softc	pc_sc;		/* MUST be first! */

	struct resource		*irq;
	struct resource		*mem;
	bus_space_tag_t		pc_st;
	bus_space_handle_t	pc_sh;
	void			*pc_ih;

	uint8_t			pc_rx_buf[R92EE_RX_TMP_BUF_SIZE];
	struct r92ee_rx_ring	rx_ring;
	struct r92ee_tx_ring	tx_ring[R92EE_NTXQUEUES];

	uint16_t		pc_qmap;
	uint32_t		tcr;

	uint8_t			pa_setting;	/* Physical EFUSE 0x1FA */
	uint8_t			board_type;	/* EFUSE 0xC1[7:5] */
	uint8_t			iqk_initialized;
	uint32_t		iqk_bb_backup[9];
};

#define R92EE_PCI_SOFTC(sc)	((struct r92ee_pci_softc *)(sc))

#endif	/* R92EE_VAR_H */
