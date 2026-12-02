/*-
 * SPDX-License-Identifier: BSD-2-Clause
 *
 * Copyright (c) 2026
 * PCIe attachment, MMIO accessors, DMA ring management, and rtwn(4) integration
 * for Realtek RTL8192EE (10ec:818b) on FreeBSD 15 / GhostBSD.
 */

#include <sys/cdefs.h>
#include "opt_wlan.h"

#include <sys/param.h>
#include <sys/sysctl.h>
#include <sys/lock.h>
#include <sys/mutex.h>
#include <sys/mbuf.h>
#include <sys/kernel.h>
#include <sys/socket.h>
#include <sys/systm.h>
#include <sys/malloc.h>
#include <sys/module.h>
#include <sys/bus.h>
#include <sys/endian.h>
#include <sys/linker.h>

#include <machine/bus.h>
#include <machine/resource.h>
#include <sys/rman.h>

#include <dev/pci/pcireg.h>
#include <dev/pci/pcivar.h>

#include <net/if.h>
#include <net/ethernet.h>
#include <net/if_media.h>

#include <net80211/ieee80211_var.h>
#include <net80211/ieee80211_radiotap.h>

#include <dev/rtwn/if_rtwnreg.h>
#include <dev/rtwn/if_rtwnvar.h>
#include <dev/rtwn/if_rtwn_nop.h>
#include <dev/rtwn/if_rtwn_debug.h>

#include <dev/rtwn/rtl8192c/r92c.h>
#include <dev/rtwn/rtl8188e/r88e.h>
#include <dev/rtwn/rtl8192e/r92e.h>
#include <dev/rtwn/rtl8192e/r92e_priv.h>
#include <dev/rtwn/rtl8192e/r92e_reg.h>
#include <dev/rtwn/rtl8192e/r92e_var.h>
#include <dev/rtwn/rtl8812a/r12a.h>
#include <dev/rtwn/rtl8812a/r12a_reg.h>
#include <dev/rtwn/rtl8812a/usb/r12au_tx_desc.h>
#include <dev/rtwn/rtl8821a/r21a.h>
#include <dev/rtwn/rtl8821a/r21a_reg.h>

#include "r92ee.h"
#include "r92ee_reg.h"
#include "r92ee_desc.h"
#include "r92ee_var.h"

struct r92ee_pci_ident {
	uint16_t	vendor;
	uint16_t	device;
	const char	*name;
};

static const struct r92ee_pci_ident r92ee_pci_ident_table[] = {
	{ 0x10ec, 0x818b, "Realtek RTL8192EE PCIe Wireless Network Adapter" },
};

static device_probe_t		r92ee_pci_probe;
static device_attach_t		r92ee_pci_attach;
static device_detach_t		r92ee_pci_detach;
static device_shutdown_t	r92ee_pci_shutdown;
static device_suspend_t		r92ee_pci_suspend;
static device_resume_t		r92ee_pci_resume;

/*
 * MMIO register accessors.
 */
int
r92ee_pci_write_1(struct rtwn_softc *sc, uint16_t addr, uint8_t val)
{
	struct r92ee_pci_softc *pc = R92EE_PCI_SOFTC(sc);

	bus_space_write_1(pc->pc_st, pc->pc_sh, addr, val);
	return (0);
}

int
r92ee_pci_write_2(struct rtwn_softc *sc, uint16_t addr, uint16_t val)
{
	struct r92ee_pci_softc *pc = R92EE_PCI_SOFTC(sc);

	bus_space_write_2(pc->pc_st, pc->pc_sh, addr, htole16(val));
	return (0);
}

int
r92ee_pci_write_4(struct rtwn_softc *sc, uint16_t addr, uint32_t val)
{
	struct r92ee_pci_softc *pc = R92EE_PCI_SOFTC(sc);

	bus_space_write_4(pc->pc_st, pc->pc_sh, addr, htole32(val));
	return (0);
}

uint8_t
r92ee_pci_read_1(struct rtwn_softc *sc, uint16_t addr)
{
	struct r92ee_pci_softc *pc = R92EE_PCI_SOFTC(sc);

	return (bus_space_read_1(pc->pc_st, pc->pc_sh, addr));
}

uint16_t
r92ee_pci_read_2(struct rtwn_softc *sc, uint16_t addr)
{
	struct r92ee_pci_softc *pc = R92EE_PCI_SOFTC(sc);

	return (le16toh(bus_space_read_2(pc->pc_st, pc->pc_sh, addr)));
}

uint32_t
r92ee_pci_read_4(struct rtwn_softc *sc, uint16_t addr)
{
	struct r92ee_pci_softc *pc = R92EE_PCI_SOFTC(sc);

	return (le32toh(bus_space_read_4(pc->pc_st, pc->pc_sh, addr)));
}

void
r92ee_pci_delay(struct rtwn_softc *sc, int usec)
{

	DELAY(usec);
}

void
r92ee_dma_map_addr(void *arg, bus_dma_segment_t *segs, int nsegs, int error)
{

	if (error != 0)
		return;
	KASSERT(nsegs == 1, ("too many DMA segments (%d), expected 1", nsegs));
	*(bus_addr_t *)arg = segs[0].ds_addr;
}

/*
 * RX ring allocation / reset / free.
 */
static void
r92ee_free_rx_list(struct rtwn_softc *sc)
{
	struct r92ee_pci_softc *pc = R92EE_PCI_SOFTC(sc);
	struct r92ee_rx_ring *ring = &pc->rx_ring;
	struct r92ee_rx_data *rx_data;
	int i;

	if (ring->bd_dmat != NULL) {
		if (ring->bd != NULL) {
			bus_dmamap_sync(ring->bd_dmat, ring->bd_map,
			    BUS_DMASYNC_POSTREAD | BUS_DMASYNC_POSTWRITE);
			bus_dmamap_unload(ring->bd_dmat, ring->bd_map);
			bus_dmamem_free(ring->bd_dmat, ring->bd, ring->bd_map);
			ring->bd = NULL;
		}
		bus_dma_tag_destroy(ring->bd_dmat);
		ring->bd_dmat = NULL;
	}

	if (ring->data_dmat != NULL) {
		for (i = 0; i < R92EE_RX_RING_COUNT; i++) {
			rx_data = &ring->rx_data[i];
			if (rx_data->m != NULL) {
				bus_dmamap_sync(ring->data_dmat, rx_data->map,
				    BUS_DMASYNC_POSTREAD);
				bus_dmamap_unload(ring->data_dmat,
				    rx_data->map);
				m_freem(rx_data->m);
				rx_data->m = NULL;
			}
			if (rx_data->map != NULL) {
				bus_dmamap_destroy(ring->data_dmat,
				    rx_data->map);
				rx_data->map = NULL;
			}
		}
		bus_dma_tag_destroy(ring->data_dmat);
		ring->data_dmat = NULL;
	}
}

static int
r92ee_alloc_rx_list(struct rtwn_softc *sc)
{
	struct r92ee_pci_softc *pc = R92EE_PCI_SOFTC(sc);
	struct r92ee_rx_ring *ring = &pc->rx_ring;
	struct r92ee_rx_data *rx_data;
	bus_size_t size;
	int i, error;

	size = sizeof(struct r92ee_rx_bd) * R92EE_RX_RING_COUNT;
	error = bus_dma_tag_create(bus_get_dma_tag(sc->sc_dev), PAGE_SIZE, 0,
	    BUS_SPACE_MAXADDR_32BIT, BUS_SPACE_MAXADDR, NULL, NULL,
	    size, 1, size, 0, NULL, NULL, &ring->bd_dmat);
	if (error != 0) {
		device_printf(sc->sc_dev, "could not create RXBD DMA tag\n");
		goto fail;
	}

	error = bus_dmamem_alloc(ring->bd_dmat, (void **)&ring->bd,
	    BUS_DMA_NOWAIT | BUS_DMA_ZERO | BUS_DMA_COHERENT, &ring->bd_map);
	if (error != 0) {
		device_printf(sc->sc_dev, "could not allocate RXBD memory\n");
		goto fail;
	}

	error = bus_dmamap_load(ring->bd_dmat, ring->bd_map, ring->bd, size,
	    r92ee_dma_map_addr, &ring->bd_paddr, BUS_DMA_NOWAIT);
	if (error != 0) {
		device_printf(sc->sc_dev, "could not load RXBD DMA map\n");
		goto fail;
	}

	error = bus_dma_tag_create(bus_get_dma_tag(sc->sc_dev), 1, 0,
	    BUS_SPACE_MAXADDR_32BIT, BUS_SPACE_MAXADDR, NULL, NULL,
	    MJUMPAGESIZE, 1, MJUMPAGESIZE, 0, NULL, NULL, &ring->data_dmat);
	if (error != 0) {
		device_printf(sc->sc_dev, "could not create RX buf DMA tag\n");
		goto fail;
	}

	for (i = 0; i < R92EE_RX_RING_COUNT; i++) {
		rx_data = &ring->rx_data[i];
		error = bus_dmamap_create(ring->data_dmat, 0, &rx_data->map);
		if (error != 0) {
			device_printf(sc->sc_dev,
			    "could not create RX buf DMA map\n");
			goto fail;
		}
		rx_data->m = m_getjcl(M_NOWAIT, MT_DATA, M_PKTHDR,
		    MJUMPAGESIZE);
		if (rx_data->m == NULL) {
			device_printf(sc->sc_dev,
			    "could not allocate RX mbuf\n");
			error = ENOMEM;
			goto fail;
		}
		error = bus_dmamap_load(ring->data_dmat, rx_data->map,
		    mtod(rx_data->m, void *), MJUMPAGESIZE, r92ee_dma_map_addr,
		    &rx_data->paddr, BUS_DMA_NOWAIT);
		if (error != 0) {
			device_printf(sc->sc_dev,
			    "could not load RX buf DMA map\n");
			goto fail;
		}
		bus_dmamap_sync(ring->data_dmat, rx_data->map,
		    BUS_DMASYNC_PREREAD);
		r92ee_setup_rx_bd(&ring->bd[i], rx_data->paddr, MJUMPAGESIZE);
	}

	bus_dmamap_sync(ring->bd_dmat, ring->bd_map, BUS_DMASYNC_PREWRITE);
	ring->cur = 0;
	ring->rx_started = 0;
	return (0);

fail:
	r92ee_free_rx_list(sc);
	return (error);
}

static void
r92ee_reset_rx_list(struct rtwn_softc *sc)
{
	struct r92ee_pci_softc *pc = R92EE_PCI_SOFTC(sc);
	struct r92ee_rx_ring *ring = &pc->rx_ring;
	int i;

	for (i = 0; i < R92EE_RX_RING_COUNT; i++) {
		bus_dmamap_sync(ring->data_dmat, ring->rx_data[i].map,
		    BUS_DMASYNC_PREREAD);
		r92ee_setup_rx_bd(&ring->bd[i], ring->rx_data[i].paddr,
		    MJUMPAGESIZE);
	}
	bus_dmamap_sync(ring->bd_dmat, ring->bd_map, BUS_DMASYNC_PREWRITE);
	ring->cur = 0;
	ring->rx_started = 0;
}

/*
 * TX ring allocation / reset / free.
 */
static void
r92ee_free_tx_list(struct rtwn_softc *sc, int qid)
{
	struct r92ee_pci_softc *pc = R92EE_PCI_SOFTC(sc);
	struct r92ee_tx_ring *ring = &pc->tx_ring[qid];
	struct r92ee_tx_data *data;
	int i;

	if (ring->bd_dmat != NULL) {
		if (ring->bd != NULL) {
			bus_dmamap_sync(ring->bd_dmat, ring->bd_map,
			    BUS_DMASYNC_POSTWRITE);
			bus_dmamap_unload(ring->bd_dmat, ring->bd_map);
			bus_dmamem_free(ring->bd_dmat, ring->bd, ring->bd_map);
			ring->bd = NULL;
		}
		bus_dma_tag_destroy(ring->bd_dmat);
		ring->bd_dmat = NULL;
	}

	if (ring->desc_dmat != NULL) {
		if (ring->desc != NULL) {
			bus_dmamap_sync(ring->desc_dmat, ring->desc_map,
			    BUS_DMASYNC_POSTWRITE);
			bus_dmamap_unload(ring->desc_dmat, ring->desc_map);
			bus_dmamem_free(ring->desc_dmat, ring->desc,
			    ring->desc_map);
			ring->desc = NULL;
		}
		bus_dma_tag_destroy(ring->desc_dmat);
		ring->desc_dmat = NULL;
	}

	if (ring->data_dmat != NULL) {
		for (i = 0; i < R92EE_TX_RING_COUNT; i++) {
			data = &ring->tx_data[i];
			if (data->m != NULL) {
				bus_dmamap_sync(ring->data_dmat, data->map,
				    BUS_DMASYNC_POSTWRITE);
				bus_dmamap_unload(ring->data_dmat, data->map);
				if (qid != R92EE_BEACON_QUEUE)
					m_freem(data->m);
				data->m = NULL;
			}
			if (data->ni != NULL) {
				ieee80211_free_node(data->ni);
				data->ni = NULL;
			}
			if (data->map != NULL) {
				bus_dmamap_destroy(ring->data_dmat, data->map);
				data->map = NULL;
			}
		}
		bus_dma_tag_destroy(ring->data_dmat);
		ring->data_dmat = NULL;
	}

	sc->qfullmsk &= ~(1 << qid);
	ring->queued = 0;
	ring->cur = ring->last = 0;
}

static int
r92ee_alloc_tx_list(struct rtwn_softc *sc, int qid)
{
	struct r92ee_pci_softc *pc = R92EE_PCI_SOFTC(sc);
	struct r92ee_tx_ring *ring = &pc->tx_ring[qid];
	bus_size_t bd_size, desc_size;
	int i, error;

	/* Allocate 64-byte TX Buffer Descriptors (TXBD). */
	bd_size = sizeof(struct r92ee_tx_bd) * R92EE_TX_RING_COUNT;
	error = bus_dma_tag_create(bus_get_dma_tag(sc->sc_dev), PAGE_SIZE, 0,
	    BUS_SPACE_MAXADDR_32BIT, BUS_SPACE_MAXADDR, NULL, NULL,
	    bd_size, 1, bd_size, 0, NULL, NULL, &ring->bd_dmat);
	if (error != 0)
		goto fail;

	error = bus_dmamem_alloc(ring->bd_dmat, (void **)&ring->bd,
	    BUS_DMA_NOWAIT | BUS_DMA_ZERO | BUS_DMA_COHERENT, &ring->bd_map);
	if (error != 0)
		goto fail;

	error = bus_dmamap_load(ring->bd_dmat, ring->bd_map, ring->bd,
	    bd_size, r92ee_dma_map_addr, &ring->bd_paddr, BUS_DMA_NOWAIT);
	if (error != 0)
		goto fail;

	/* Allocate 64-byte strided 40-byte TX Hardware Descriptors. */
	desc_size = R92EE_TX_DESC_STRIDE * R92EE_TX_RING_COUNT;
	error = bus_dma_tag_create(bus_get_dma_tag(sc->sc_dev), PAGE_SIZE, 0,
	    BUS_SPACE_MAXADDR_32BIT, BUS_SPACE_MAXADDR, NULL, NULL,
	    desc_size, 1, desc_size, 0, NULL, NULL, &ring->desc_dmat);
	if (error != 0)
		goto fail;

	error = bus_dmamem_alloc(ring->desc_dmat, (void **)&ring->desc,
	    BUS_DMA_NOWAIT | BUS_DMA_ZERO | BUS_DMA_COHERENT, &ring->desc_map);
	if (error != 0)
		goto fail;

	error = bus_dmamap_load(ring->desc_dmat, ring->desc_map, ring->desc,
	    desc_size, r92ee_dma_map_addr, &ring->desc_paddr, BUS_DMA_NOWAIT);
	if (error != 0)
		goto fail;

	/* Create payload DMA tag and maps. */
	error = bus_dma_tag_create(bus_get_dma_tag(sc->sc_dev), 1, 0,
	    BUS_SPACE_MAXADDR_32BIT, BUS_SPACE_MAXADDR, NULL, NULL,
	    MJUMPAGESIZE, 1, MJUMPAGESIZE, 0, NULL, NULL, &ring->data_dmat);
	if (error != 0)
		goto fail;

	for (i = 0; i < R92EE_TX_RING_COUNT; i++) {
		error = bus_dmamap_create(ring->data_dmat, 0,
		    &ring->tx_data[i].map);
		if (error != 0)
			goto fail;
		ring->tx_data[i].m = NULL;
		ring->tx_data[i].ni = NULL;
	}

	ring->queued = 0;
	ring->cur = ring->last = 0;
	return (0);

fail:
	r92ee_free_tx_list(sc, qid);
	return (error);
}

static void
r92ee_reset_beacon_ring(struct rtwn_softc *sc, int id)
{
	struct r92ee_pci_softc *pc = R92EE_PCI_SOFTC(sc);
	struct r92ee_tx_ring *ring = &pc->tx_ring[R92EE_BEACON_QUEUE];
	struct r92ee_tx_data *data = &ring->tx_data[id];
	struct r92ee_tx_bd *bd = &ring->bd[id];

	bd->seg[0].dw0 &= ~htole32(R92EE_TXBD_DW0_OWN);
	bus_dmamap_sync(ring->bd_dmat, ring->bd_map, BUS_DMASYNC_PREWRITE);

	if (data->m != NULL) {
		bus_dmamap_sync(ring->data_dmat, data->map,
		    BUS_DMASYNC_POSTWRITE);
		bus_dmamap_unload(ring->data_dmat, data->map);
		data->m = NULL;
	}
}

static void
r92ee_reset_tx_ring_stopped(struct rtwn_softc *sc, int qid)
{
	struct r92ee_pci_softc *pc = R92EE_PCI_SOFTC(sc);
	struct r92ee_tx_ring *ring = &pc->tx_ring[qid];
	int i;

	memset(ring->bd, 0, sizeof(struct r92ee_tx_bd) * R92EE_TX_RING_COUNT);
	memset(ring->desc, 0, R92EE_TX_DESC_STRIDE * R92EE_TX_RING_COUNT);
	bus_dmamap_sync(ring->bd_dmat, ring->bd_map, BUS_DMASYNC_PREWRITE);
	bus_dmamap_sync(ring->desc_dmat, ring->desc_map, BUS_DMASYNC_PREWRITE);

	for (i = 0; i < R92EE_TX_RING_COUNT; i++) {
		struct r92ee_tx_data *data = &ring->tx_data[i];

		if (data->m != NULL) {
			bus_dmamap_sync(ring->data_dmat, data->map,
			    BUS_DMASYNC_POSTWRITE);
			bus_dmamap_unload(ring->data_dmat, data->map);
			m_freem(data->m);
			data->m = NULL;
		}
		if (data->ni != NULL) {
			ieee80211_free_node(data->ni);
			data->ni = NULL;
		}
	}

	sc->qfullmsk &= ~(1 << qid);
	ring->queued = 0;
	ring->cur = ring->last = 0;
}

static void
r92ee_reset_lists(struct rtwn_softc *sc, struct ieee80211vap *vap)
{
	struct r92ee_pci_softc *pc = R92EE_PCI_SOFTC(sc);
	int i, j;

	for (i = 0; i < R92EE_NTXQUEUES; i++) {
		if (vap == NULL) {
			if (i != R92EE_BEACON_QUEUE)
				r92ee_reset_tx_ring_stopped(sc, i);
			else {
				for (j = 0; j < RTWN_PORT_COUNT; j++)
					r92ee_reset_beacon_ring(sc, j);
			}
		} else if (i == R92EE_BEACON_QUEUE &&
		    (vap->iv_opmode == IEEE80211_M_HOSTAP ||
		     vap->iv_opmode == IEEE80211_M_IBSS)) {
			struct rtwn_vap *uvp = RTWN_VAP(vap);

			r92ee_reset_beacon_ring(sc, uvp->id);
		} else {
			struct r92ee_tx_ring *ring = &pc->tx_ring[i];

			for (j = 0; j < R92EE_TX_RING_COUNT; j++) {
				struct r92ee_tx_data *data = &ring->tx_data[j];

				if (data->ni != NULL &&
				    data->ni->ni_vap == vap) {
					ieee80211_free_node(data->ni);
					data->ni = NULL;
				}
			}
		}
	}

	if (vap == NULL) {
		sc->qfullmsk = 0;
		r92ee_reset_rx_list(sc);
	}
}

static int
r92ee_fw_write_block(struct rtwn_softc *sc, const uint8_t *buf,
    uint16_t reg, int mlen)
{
	int i;

	for (i = 0; i < mlen; i++)
		r92ee_pci_write_1(sc, reg++, buf[i]);
	return (0);
}

static uint16_t
r92ee_get_qmap(struct rtwn_softc *sc)
{
	struct r92ee_pci_softc *pc = R92EE_PCI_SOFTC(sc);

	return (pc->pc_qmap);
}

static void
r92ee_beacon_update_begin(struct rtwn_softc *sc, struct ieee80211vap *vap)
{
	struct rtwn_vap *rvp = RTWN_VAP(vap);

	RTWN_ASSERT_LOCKED(sc);
	rtwn_beacon_enable(sc, rvp->id, 0);
}

static void
r92ee_beacon_update_end(struct rtwn_softc *sc, struct ieee80211vap *vap)
{
	struct rtwn_vap *rvp = RTWN_VAP(vap);

	RTWN_ASSERT_LOCKED(sc);
	if (rvp->curr_mode != R92C_MSR_NOLINK)
		rtwn_beacon_enable(sc, rvp->id, 1);
}

static void
r92ee_detach_private(struct rtwn_softc *sc)
{
	struct r92e_softc *rs = sc->sc_priv;

	if (rs != NULL) {
		free(rs, M_RTWN_PRIV);
		sc->sc_priv = NULL;
	}
}

static void
r92ee_attach_chip(struct r92ee_pci_softc *pc)
{
	struct rtwn_softc *sc = &pc->pc_sc;
	struct r92e_softc *rs;

	/* Bus / PCIe methods. */
	sc->sc_write_1			= r92ee_pci_write_1;
	sc->sc_write_2			= r92ee_pci_write_2;
	sc->sc_write_4			= r92ee_pci_write_4;
	sc->sc_read_1			= r92ee_pci_read_1;
	sc->sc_read_2			= r92ee_pci_read_2;
	sc->sc_read_4			= r92ee_pci_read_4;
	sc->sc_delay			= r92ee_pci_delay;
	sc->sc_tx_start			= r92ee_tx_start;
	sc->sc_reset_lists		= r92ee_reset_lists;
	sc->sc_abort_xfers		= rtwn_nop_softc;
	sc->sc_fw_write_block		= r92ee_fw_write_block;
	sc->sc_get_qmap			= r92ee_get_qmap;
	sc->sc_set_desc_addr		= r92ee_set_desc_addr;
	sc->sc_drop_incorrect_tx	= rtwn_nop_softc;
	sc->sc_beacon_update_begin	= r92ee_beacon_update_begin;
	sc->sc_beacon_update_end	= r92ee_beacon_update_end;
	sc->sc_beacon_unload		= r92ee_reset_beacon_ring;
	sc->bcn_check_interval		= 25000;

	/* Matches Linux _rtl92ee_init_mac(): REG_TRXDMA_CTRL |= 0xF5B1, TCR = 0x8200. */
	pc->pc_qmap			= 0xf5b0;
	pc->tcr				= 0x8200;

	/* RTL8192EE chip callbacks (reusing rtwn.ko r92e/r12a/r88e/r92c symbols). */
	sc->sc_flags			= RTWN_FLAG_EXT_HDR;
	sc->sc_start_xfers		= r92ee_start_xfers;
	sc->sc_set_chan			= r92ee_set_chan;
	sc->sc_fill_tx_desc		= r12a_fill_tx_desc;
	sc->sc_fill_tx_desc_raw		= r12a_fill_tx_desc_raw;
	sc->sc_fill_tx_desc_null	= r12a_fill_tx_desc_null;
	sc->sc_dump_tx_desc		= r92ee_dump_tx_desc;
	sc->sc_tx_radiotap_flags	= r12a_tx_radiotap_flags;
	sc->sc_rx_radiotap_flags	= r12a_rx_radiotap_flags;
	sc->sc_get_rx_stats		= r12a_get_rx_stats;
	sc->sc_get_rssi_cck		= r92e_get_rssi_cck;
	sc->sc_get_rssi_ofdm		= r88e_get_rssi_ofdm;
	sc->sc_classify_intr		= r92ee_classify_intr;
	sc->sc_handle_tx_report		= r12a_ratectl_tx_complete;
	sc->sc_handle_tx_report2	= rtwn_nop_softc_uint8_int;
	sc->sc_handle_c2h_report	= r92e_handle_c2h_report;
	sc->sc_check_frame		= rtwn_nop_int_softc_mbuf;
	sc->sc_rf_read			= r92ee_rf_read;
	sc->sc_rf_write			= r92ee_rf_write;
	sc->sc_check_condition		= r92c_check_condition;
	sc->sc_efuse_postread		= r92ee_efuse_postread;
	sc->sc_parse_rom		= r92ee_parse_rom;
	sc->sc_set_led			= r92e_set_led;
	sc->sc_power_on			= r92ee_power_on;
	sc->sc_power_off		= r92ee_power_off;
#ifndef RTWN_WITHOUT_UCODE
	sc->sc_fw_reset			= r92e_fw_reset;
	sc->sc_fw_download_enable	= r12a_fw_download_enable;
#endif
	sc->sc_llt_init			= rtwn_nop_int_softc;
	sc->sc_set_page_size		= r92ee_set_page_size;
	sc->sc_lc_calib			= r92c_lc_calib;
	sc->sc_iq_calib			= r92ee_iq_calib;
	sc->sc_read_chipid_vendor	= rtwn_nop_softc_uint32;
	sc->sc_adj_devcaps		= rtwn_nop_softc;
	sc->sc_vap_preattach		= rtwn_nop_softc_vap;
	sc->sc_postattach		= rtwn_nop_softc;
	sc->sc_detach_private		= r92ee_detach_private;
#ifndef RTWN_WITHOUT_UCODE
	sc->sc_set_media_status		= r92e_set_media_status;
	sc->sc_set_rsvd_page		= r88e_set_rsvd_page;
	sc->sc_set_pwrmode		= r92e_set_pwrmode;
	sc->sc_set_rssi			= rtwn_nop_softc;
#else
	sc->sc_set_media_status		= rtwn_nop_softc_int;
#endif
	sc->sc_beacon_init		= r12a_beacon_init;
	sc->sc_beacon_enable		= r92c_beacon_enable;
	sc->sc_sta_beacon_enable	= r92c_sta_beacon_enable;
	sc->sc_beacon_set_rate		= rtwn_nop_void_int;
	sc->sc_beacon_select		= r21a_beacon_select;
	sc->sc_temp_measure		= r88e_temp_measure;
	sc->sc_temp_read		= r88e_temp_read;
	sc->sc_init_tx_agg		= rtwn_nop_softc;
	sc->sc_init_rx_agg		= rtwn_nop_softc;
	sc->sc_init_ampdu		= r92ee_init_ampdu;
	sc->sc_init_intr		= r92ee_init_intr;
	sc->sc_init_edca		= r92ee_init_edca;
	sc->sc_init_bb			= r92ee_init_bb;
	sc->sc_init_rf			= r92ee_init_rf;
	sc->sc_init_antsel		= rtwn_nop_softc;
	sc->sc_post_init		= r92ee_post_init;
	sc->sc_init_bcnq1_boundary	= r92ee_init_bcnq1_boundary;
	sc->sc_set_tx_power		= r92e_set_tx_power;

	sc->mac_prog			= &rtl8192eu_mac[0];
	sc->mac_size			= nitems(rtl8192eu_mac);
	sc->bb_prog			= &rtl8192eu_bb[0];
	sc->bb_size			= nitems(rtl8192eu_bb);
	sc->agc_prog			= &rtl8192eu_agc[0];
	sc->agc_size			= nitems(rtl8192eu_agc);
	sc->rf_prog			= &rtl8192eu_rf[0];

	sc->name			= "RTL8192EE";
	sc->fwname			= "rtwn-rtl8192eufw";
	sc->fwsig			= 0x92e;

	sc->page_count			= R92EE_TX_PAGE_COUNT;
	sc->pktbuf_count		= 0;
	sc->ackto			= 0x40;
	sc->npubqpages			= R92EE_PUBQ_NPAGES;
	sc->nhqpages			= R92EE_HPQ_NPAGES;
	sc->nnqpages			= R92EE_NPQ_NPAGES;
	sc->nlqpages			= R92EE_LPQ_NPAGES;
	sc->page_size			= R92E_TX_PAGE_SIZE;
	sc->txdesc_len			= R92EE_TX_DESC_LEN;
	sc->efuse_maxlen		= R92E_EFUSE_MAX_LEN;
	sc->efuse_maplen		= R92E_EFUSE_MAP_LEN;
	sc->rx_dma_size			= R92E_RX_DMA_BUFFER_SIZE;

	sc->macid_limit			= R12A_MACID_MAX + 1;
	sc->cam_entry_limit		= R12A_CAM_ENTRY_COUNT;
	sc->fwsize_limit		= R92E_MAX_FW_SIZE;
	sc->temp_delta			= R88E_CALIB_THRESHOLD;

	sc->bcn_status_reg[0]		= R92C_TDECTRL;
	sc->bcn_status_reg[1]		= R21A_DWBCN1_CTRL;
	sc->rcr				= 0;

	sc->ntxchains			= 2;
	sc->nrxchains			= 2;

	rs = malloc(sizeof(struct r92e_softc), M_RTWN_PRIV, M_WAITOK | M_ZERO);
	sc->sc_priv = rs;
}

static const struct r92ee_pci_ident *
r92ee_pci_probe_sub(device_t dev)
{
	uint16_t vendor_id, device_id;
	int i;

	vendor_id = pci_get_vendor(dev);
	device_id = pci_get_device(dev);

	for (i = 0; i < nitems(r92ee_pci_ident_table); i++) {
		if (vendor_id == r92ee_pci_ident_table[i].vendor &&
		    device_id == r92ee_pci_ident_table[i].device)
			return (&r92ee_pci_ident_table[i]);
	}
	return (NULL);
}

static int
r92ee_pci_probe(device_t dev)
{
	const struct r92ee_pci_ident *ident;

	ident = r92ee_pci_probe_sub(dev);
	if (ident != NULL) {
		device_set_desc(dev, ident->name);
		return (BUS_PROBE_DEFAULT);
	}
	return (ENXIO);
}

static int
r92ee_pci_attach(device_t dev)
{
	const struct r92ee_pci_ident *ident;
	struct r92ee_pci_softc *pc = device_get_softc(dev);
	struct rtwn_softc *sc = &pc->pc_sc;
	struct ieee80211com *ic = &sc->sc_ic;
	uint32_t lcsr;
	int cap_off, i, error, rid;

	ident = r92ee_pci_probe_sub(dev);
	if (ident == NULL)
		return (ENXIO);

	error = pci_find_cap(dev, PCIY_EXPRESS, &cap_off);
	if (error != 0) {
		device_printf(dev, "PCIe capability structure not found!\n");
		return (error);
	}

	pci_enable_busmaster(dev);

	/* Map BAR2 (16KB MMIO register space). */
	rid = PCIR_BAR(2);
	pc->mem = bus_alloc_resource_any(dev, SYS_RES_MEMORY, &rid, RF_ACTIVE);
	if (pc->mem == NULL) {
		device_printf(dev, "can't map BAR2 memory space\n");
		return (ENOMEM);
	}
	pc->pc_st = rman_get_bustag(pc->mem);
	pc->pc_sh = rman_get_bushandle(pc->mem);

	/* Allocate MSI interrupt (fallback to legacy INTx). */
	rid = 1;
	if (pci_alloc_msi(dev, &rid) == 0)
		rid = 1;
	else
		rid = 0;
	pc->irq = bus_alloc_resource_any(dev, SYS_RES_IRQ, &rid,
	    RF_ACTIVE | (rid != 0 ? 0 : RF_SHAREABLE));
	if (pc->irq == NULL) {
		device_printf(dev, "can't map interrupt\n");
		goto detach;
	}

	/* Disable PCIe ASPM for stability. */
	lcsr = pci_read_config(dev, cap_off + PCIER_LINK_CTL, 4);
	lcsr &= ~PCIEM_LINK_CTL_ASPMC;
	pci_write_config(dev, cap_off + PCIER_LINK_CTL, lcsr, 4);

	sc->sc_dev = dev;
	ic->ic_name = device_get_nameunit(dev);

	rtwn_sysctlattach(sc);
	mtx_init(&sc->sc_mtx, ic->ic_name, MTX_NETWORK_LOCK, MTX_DEF);

	r92ee_attach_chip(pc);

	/* Allocate RX and TX DMA rings. */
	error = r92ee_alloc_rx_list(sc);
	if (error != 0) {
		device_printf(dev, "could not allocate RX ring (error %d)\n",
		    error);
		goto detach;
	}
	for (i = 0; i < R92EE_NTXQUEUES; i++) {
		error = r92ee_alloc_tx_list(sc, i);
		if (error != 0) {
			device_printf(dev,
			    "could not allocate TX ring %d (error %d)\n",
			    i, error);
			goto detach;
		}
	}

	/* Attach to FreeBSD net80211 / rtwn core. */
	error = rtwn_attach(sc);
	if (error != 0)
		goto detach;

	/* Establish interrupt handler. */
	error = bus_setup_intr(dev, pc->irq, INTR_TYPE_NET | INTR_MPSAFE,
	    NULL, r92ee_intr, sc, &pc->pc_ih);
	if (error != 0) {
		device_printf(dev, "can't establish interrupt (error %d)\n",
		    error);
		goto detach;
	}

	return (0);

detach:
	r92ee_pci_detach(dev);
	return (ENXIO);
}

static int
r92ee_pci_detach(device_t dev)
{
	struct r92ee_pci_softc *pc = device_get_softc(dev);
	struct rtwn_softc *sc = &pc->pc_sc;
	int i;

	rtwn_detach(sc);

	if (pc->irq != NULL) {
		if (pc->pc_ih != NULL)
			bus_teardown_intr(dev, pc->irq, pc->pc_ih);
		bus_release_resource(dev, SYS_RES_IRQ, rman_get_rid(pc->irq),
		    pc->irq);
		pci_release_msi(dev);
	}

	for (i = 0; i < R92EE_NTXQUEUES; i++)
		r92ee_free_tx_list(sc, i);
	r92ee_free_rx_list(sc);

	if (pc->mem != NULL)
		bus_release_resource(dev, SYS_RES_MEMORY,
		    rman_get_rid(pc->mem), pc->mem);

	if (sc->sc_detach_private != NULL)
		rtwn_detach_private(sc);
	if (mtx_initialized(&sc->sc_mtx))
		mtx_destroy(&sc->sc_mtx);

	return (0);
}

static int
r92ee_pci_shutdown(device_t self)
{
	struct r92ee_pci_softc *pc = device_get_softc(self);

	ieee80211_stop_all(&pc->pc_sc.sc_ic);
	return (0);
}

static int
r92ee_pci_suspend(device_t self)
{
	struct r92ee_pci_softc *pc = device_get_softc(self);

	rtwn_suspend(&pc->pc_sc);
	return (0);
}

static int
r92ee_pci_resume(device_t self)
{
	struct r92ee_pci_softc *pc = device_get_softc(self);

	rtwn_resume(&pc->pc_sc);
	return (0);
}

static device_method_t r92ee_pci_methods[] = {
	DEVMETHOD(device_probe,		r92ee_pci_probe),
	DEVMETHOD(device_attach,	r92ee_pci_attach),
	DEVMETHOD(device_detach,	r92ee_pci_detach),
	DEVMETHOD(device_shutdown,	r92ee_pci_shutdown),
	DEVMETHOD(device_suspend,	r92ee_pci_suspend),
	DEVMETHOD(device_resume,	r92ee_pci_resume),
	DEVMETHOD_END
};

static driver_t r92ee_pci_driver = {
	"rtwn_92ee",
	r92ee_pci_methods,
	sizeof(struct r92ee_pci_softc)
};

DRIVER_MODULE(if_rtwn_rtl8192ee, pci, r92ee_pci_driver, NULL, NULL);
MODULE_VERSION(if_rtwn_rtl8192ee, 1);
MODULE_PNP_INFO("U16:vendor;U16:device;D:#", pci, rtwn_92ee,
    r92ee_pci_ident_table, nitems(r92ee_pci_ident_table));
MODULE_DEPEND(if_rtwn_rtl8192ee, pci, 1, 1, 1);
MODULE_DEPEND(if_rtwn_rtl8192ee, wlan, 1, 1, 1);
MODULE_DEPEND(if_rtwn_rtl8192ee, rtwn, 2, 2, 2);
