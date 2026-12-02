/*-
 * SPDX-License-Identifier: BSD-2-Clause
 *
 * Copyright (c) 2026
 * RTL8192EE PCIe TX path (New TRX Flow: 64-byte TXBD + 40-byte TX_DESC).
 */

#include <sys/cdefs.h>
#include "opt_wlan.h"

#include <sys/param.h>
#include <sys/lock.h>
#include <sys/mutex.h>
#include <sys/mbuf.h>
#include <sys/kernel.h>
#include <sys/socket.h>
#include <sys/systm.h>
#include <sys/malloc.h>
#include <sys/queue.h>
#include <sys/taskqueue.h>
#include <sys/bus.h>
#include <sys/endian.h>

#include <machine/bus.h>
#include <machine/resource.h>
#include <sys/rman.h>

#include <net/if.h>
#include <net/if_var.h>
#include <net/ethernet.h>
#include <net/if_media.h>

#include <net80211/ieee80211_var.h>
#include <net80211/ieee80211_radiotap.h>

#include <dev/rtwn/if_rtwnreg.h>
#include <dev/rtwn/if_rtwnvar.h>
#include <dev/rtwn/if_rtwn_debug.h>

#include <dev/rtwn/rtl8812a/usb/r12au_tx_desc.h>

#include "r92ee.h"
#include "r92ee_reg.h"
#include "r92ee_desc.h"
#include "r92ee_var.h"

uint16_t
r92ee_txbd_idx_reg(int qid)
{

	switch (qid) {
	case R92EE_BK_QUEUE:
		return (R92EE_BKQ_TXBD_IDX);
	case R92EE_BE_QUEUE:
		return (R92EE_BEQ_TXBD_IDX);
	case R92EE_VI_QUEUE:
		return (R92EE_VIQ_TXBD_IDX);
	case R92EE_VO_QUEUE:
		return (R92EE_VOQ_TXBD_IDX);
	case R92EE_MGNT_QUEUE:
		return (R92EE_MGQ_TXBD_IDX);
	case R92EE_HIGH_QUEUE:
		return (R92EE_HI0Q_TXBD_IDX);
	default:
		return (R92EE_BEQ_TXBD_IDX);
	}
}

static struct mbuf *
r92ee_mbuf_defrag(struct mbuf *m0, int how)
{
	struct mbuf *m;

	KASSERT(m0->m_flags & M_PKTHDR,
	    ("M_PKTHDR flag is absent (m %p)!", m0));

	if (m0->m_pkthdr.len > MJUMPAGESIZE)
		return (NULL);
	if (m0->m_pkthdr.len > MCLBYTES) {
		m = m_getjcl(how, MT_DATA, M_PKTHDR, MJUMPAGESIZE);
		if (m == NULL)
			return (NULL);
		if (m_dup_pkthdr(m, m0, how) == 0) {
			m_freem(m);
			return (NULL);
		}
		m_copydata(m0, 0, m0->m_pkthdr.len, mtod(m, caddr_t));
		m->m_len = m->m_pkthdr.len;
		m_freem(m0);
		return (m);
	}
	return (m_defrag(m0, how));
}

static int
r92ee_map_wme_to_qid(struct mbuf *m, uint8_t type)
{

	switch (type) {
	case IEEE80211_FC0_TYPE_CTL:
	case IEEE80211_FC0_TYPE_MGT:
		return (R92EE_MGNT_QUEUE);
	default:
		switch (M_WME_GETAC(m)) {
		case WME_AC_BK:
			return (R92EE_BK_QUEUE);
		case WME_AC_VI:
			return (R92EE_VI_QUEUE);
		case WME_AC_VO:
			return (R92EE_VO_QUEUE);
		case WME_AC_BE:
		default:
			return (R92EE_BE_QUEUE);
		}
	}
}

static uint32_t
r92ee_fixup_qsel(uint32_t txdw1, int qid)
{
	uint8_t qsel;

	qsel = MS(txdw1, R12A_TXDW1_QSEL);
	switch (qid) {
	case R92EE_BK_QUEUE:
		if (qsel != 0x01 && qsel != 0x02)
			qsel = 0x02;
		break;
	case R92EE_BE_QUEUE:
		if (qsel != 0x00 && qsel != 0x03)
			qsel = 0x00;
		break;
	case R92EE_VI_QUEUE:
		if (qsel != 0x04 && qsel != 0x05)
			qsel = 0x05;
		break;
	case R92EE_VO_QUEUE:
		if (qsel != 0x06 && qsel != 0x07)
			qsel = 0x07;
		break;
	case R92EE_MGNT_QUEUE:
		qsel = R12A_TXDW1_QSEL_MGNT;
		break;
	case R92EE_HIGH_QUEUE:
		qsel = 0x11;
		break;
	default:
		break;
	}

	return (RW(txdw1, R12A_TXDW1_QSEL, qsel));
}

static void
r92ee_fill_tx_bd(struct r92ee_tx_bd *bd, bus_addr_t desc_paddr,
    bus_addr_t pkt_paddr, uint32_t pkt_len, int is_beacon)
{
	uint32_t psblen, dw0;

	memset(bd, 0, sizeof(*bd));

	/*
	 * PSB = number of 256-byte TX pages for (40-byte TX_DESC + payload).
	 * Mirrors Linux rtl92ee_pre_fill_tx_bd_desc().
	 */
	psblen = howmany(pkt_len + R92EE_TX_DESC_LEN, 256);

	/* Segment 0: 40-byte TX hardware descriptor. */
	dw0 = (R92EE_TX_DESC_LEN & R92EE_TXBD_DW0_LEN_M) |
	    ((psblen << R92EE_TXBD_DW0_PSB_S) & R92EE_TXBD_DW0_PSB_M);
	if (is_beacon)
		dw0 |= R92EE_TXBD_DW0_OWN;
	bd->seg[0].dw0 = htole32(dw0);
	bd->seg[0].addr_lo = htole32((uint32_t)desc_paddr);
	bd->seg[0].addr_hi = 0;

	/* Segment 1: 802.11 frame payload. */
	bd->seg[1].dw0 = htole32(pkt_len & R92EE_TXBD_SEG_LEN_M);
	bd->seg[1].addr_lo = htole32((uint32_t)pkt_paddr);
	bd->seg[1].addr_hi = 0;
}

static int
r92ee_tx_start_frame(struct rtwn_softc *sc, struct ieee80211_node *ni,
    struct mbuf *m, uint8_t *tx_desc, uint8_t type)
{
	struct r92ee_pci_softc *pc = R92EE_PCI_SOFTC(sc);
	struct r92ee_tx_ring *ring;
	struct r92ee_tx_data *data;
	struct r12au_tx_desc *txd;
	struct r92ee_tx_bd *bd;
	bus_dma_segment_t segs[1];
	bus_addr_t desc_paddr;
	int qid, nsegs, error;
	uint16_t cur;

	RTWN_ASSERT_LOCKED(sc);

	if (__predict_false(m->m_pkthdr.len <= 0 ||
	    m->m_pkthdr.len > MJUMPAGESIZE))
		return (EINVAL);

	qid = r92ee_map_wme_to_qid(m, type);
	ring = &pc->tx_ring[qid];
	cur = ring->cur;
	data = &ring->tx_data[cur];

	if (data->m != NULL || ring->queued >= (R92EE_TX_RING_COUNT - 1)) {
		sc->qfullmsk |= (1 << qid);
		RTWN_DPRINTF(sc, RTWN_DEBUG_XMIT,
		    "%s: ring #%d is full (queued %d)\n",
		    __func__, qid, ring->queued);
		return (ENOBUFS);
	}

	error = bus_dmamap_load_mbuf_sg(ring->data_dmat, data->map, m, segs,
	    &nsegs, BUS_DMA_NOWAIT);
	if (error != 0 && error != EFBIG) {
		device_printf(sc->sc_dev, "can't map tx mbuf (error %d)\n",
		    error);
		return (error);
	}
	if (error != 0) {
		struct mbuf *mnew;

		mnew = r92ee_mbuf_defrag(m, M_NOWAIT);
		if (mnew == NULL) {
			device_printf(sc->sc_dev, "can't defragment tx mbuf\n");
			return (ENOBUFS);
		}
		m = mnew;

		error = bus_dmamap_load_mbuf_sg(ring->data_dmat, data->map, m,
		    segs, &nsegs, BUS_DMA_NOWAIT);
		if (error != 0) {
			device_printf(sc->sc_dev,
			    "can't map defragmented tx mbuf (error %d)\n",
			    error);
			if (ni != NULL) {
				if_inc_counter(ni->ni_vap->iv_ifp,
				    IFCOUNTER_OERRORS, 1);
				ieee80211_free_node(ni);
			}
			m_freem(m);
			return (0);
		}
	}

	/* Populate 40-byte TX hardware descriptor at 64-byte strided slot. */
	txd = (struct r12au_tx_desc *)(ring->desc + cur * R92EE_TX_DESC_STRIDE);
	memset(txd, 0, R92EE_TX_DESC_STRIDE);
	memcpy(txd, tx_desc, R92EE_TX_DESC_LEN);
	txd->pktlen = htole16(m->m_pkthdr.len);
	txd->offset = R92EE_TX_DESC_LEN;
	txd->txdsum = htole16(m->m_pkthdr.len);	/* DWORD 7: tx_buffer_size */
	txd->flags0 &= ~RTWN_FLAGS0_OWN;
	/*
	 * Ensure TX_DESC QSEL always matches the PCIe TXBD ring (qid).
	 * In FreeBSD net80211, EAPOL non-QoS frames have M_WME_GETAC == VO
	 * while r12a_fill_tx_desc() sets QSEL = 0 (BE), and broadcast data
	 * frames (ARP/DHCP) get QSEL = MGNT while mapped to BEQ. On RTL8192EE
	 * New TRX Flow, a TXBD ring / QSEL mismatch stalls TXDMA.
	 */
	txd->txdw1 = htole32(r92ee_fixup_qsel(le32toh(txd->txdw1), qid));
	((uint32_t *)txd)[10] = htole32((uint32_t)segs[0].ds_addr);

	/* Populate 64-byte TXBD pointing to TX_DESC (seg 0) and payload (seg 1). */
	bd = &ring->bd[cur];
	desc_paddr = ring->desc_paddr + cur * R92EE_TX_DESC_STRIDE;
	r92ee_fill_tx_bd(bd, desc_paddr, segs[0].ds_addr, m->m_pkthdr.len, 0);

	RTWN_DPRINTF(sc, RTWN_DEBUG_XMIT,
	    "%s: qid %d, cur %u, queued %d, len %d\n",
	    __func__, qid, cur, ring->queued, m->m_pkthdr.len);
	rtwn_dump_tx_desc(sc, txd);

	bus_dmamap_sync(ring->data_dmat, data->map, BUS_DMASYNC_PREWRITE);
	bus_dmamap_sync(ring->desc_dmat, ring->desc_map, BUS_DMASYNC_PREWRITE);
	bus_dmamap_sync(ring->bd_dmat, ring->bd_map, BUS_DMASYNC_PREWRITE);

	data->m = m;
	data->ni = ni;

	ring->cur = (cur + 1) % R92EE_TX_RING_COUNT;
	ring->queued++;
	if (ring->queued >= (R92EE_TX_RING_COUNT - 1))
		sc->qfullmsk |= (1 << qid);

#ifndef D4054
	sc->sc_tx_timer = 5;
#endif

	/* Kick TX by updating host write pointer in REG_*Q_TXBD_IDX. */
	rtwn_write_2(sc, r92ee_txbd_idx_reg(qid), ring->cur);

	return (0);
}

static int
r92ee_tx_start_beacon(struct rtwn_softc *sc, struct mbuf *m,
    uint8_t *tx_desc, int id)
{
	struct r92ee_pci_softc *pc = R92EE_PCI_SOFTC(sc);
	struct r92ee_tx_ring *ring;
	struct r92ee_tx_data *data;
	struct r12au_tx_desc *txd;
	struct r92ee_tx_bd *bd;
	bus_dma_segment_t segs[1];
	bus_addr_t desc_paddr;
	int nsegs, error;

	RTWN_ASSERT_LOCKED(sc);

	KASSERT(id == 0 || id == 1, ("bogus vap id %d\n", id));

	if (__predict_false(m->m_pkthdr.len <= 0 ||
	    m->m_pkthdr.len > MJUMPAGESIZE))
		return (EINVAL);

	ring = &pc->tx_ring[R92EE_BEACON_QUEUE];
	data = &ring->tx_data[id];
	txd = (struct r12au_tx_desc *)(ring->desc + id * R92EE_TX_DESC_STRIDE);
	bd = &ring->bd[id];

	/* Clear OWN before unmapping to prevent hardware DMA UAF on error. */
	bd->seg[0].dw0 &= ~htole32(R92EE_TXBD_DW0_OWN);
	bus_dmamap_sync(ring->bd_dmat, ring->bd_map, BUS_DMASYNC_PREWRITE);

	if (data->m != NULL) {
		bus_dmamap_sync(ring->data_dmat, data->map,
		    BUS_DMASYNC_POSTWRITE);
		bus_dmamap_unload(ring->data_dmat, data->map);
		data->m = NULL;
	}

	error = bus_dmamap_load_mbuf_sg(ring->data_dmat, data->map, m, segs,
	    &nsegs, BUS_DMA_NOWAIT);
	if (error != 0) {
		device_printf(sc->sc_dev, "can't map beacon mbuf (error %d)\n",
		    error);
		return (error);
	}

	memset(txd, 0, R92EE_TX_DESC_STRIDE);
	memcpy(txd, tx_desc, R92EE_TX_DESC_LEN);
	txd->pktlen = htole16(m->m_pkthdr.len);
	txd->offset = R92EE_TX_DESC_LEN;
	txd->txdsum = htole16(m->m_pkthdr.len);
	txd->flags0 |= RTWN_FLAGS0_OWN;

	desc_paddr = ring->desc_paddr + id * R92EE_TX_DESC_STRIDE;
	r92ee_fill_tx_bd(bd, desc_paddr, segs[0].ds_addr, m->m_pkthdr.len, 1);

	rtwn_dump_tx_desc(sc, txd);

	bus_dmamap_sync(ring->data_dmat, data->map, BUS_DMASYNC_PREWRITE);
	bus_dmamap_sync(ring->desc_dmat, ring->desc_map, BUS_DMASYNC_PREWRITE);
	bus_dmamap_sync(ring->bd_dmat, ring->bd_map, BUS_DMASYNC_PREWRITE);

	data->m = m;
	ring->cur = 0;
	ring->last = 0;

	return (0);
}

int
r92ee_tx_start(struct rtwn_softc *sc, struct ieee80211_node *ni,
    struct mbuf *m, uint8_t *tx_desc, uint8_t type, int id)
{

	RTWN_ASSERT_LOCKED(sc);

	if (ni == NULL)
		return (r92ee_tx_start_beacon(sc, m, tx_desc, id));
	return (r92ee_tx_start_frame(sc, ni, m, tx_desc, type));
}

void
r92ee_dump_tx_desc(struct rtwn_softc *sc, const void *desc)
{
#ifdef RTWN_DEBUG
	const struct r12au_tx_desc *txd = desc;

	RTWN_DPRINTF(sc, RTWN_DEBUG_XMIT_DESC,
	    "%s: len %d, off %d, flags0 %02X, dw: 1 %08X, 2 %08X, 3 %08X, "
	    "4 %08X, 5 %08X, 6 %08X, sum %04X, flags7 %04X, 8 %08X, 9 %08X\n",
	    __func__, le16toh(txd->pktlen), txd->offset, txd->flags0,
	    le32toh(txd->txdw1), le32toh(txd->txdw2), le32toh(txd->txdw3),
	    le32toh(txd->txdw4), le32toh(txd->txdw5), le32toh(txd->txdw6),
	    le16toh(txd->txdsum), le16toh(txd->flags7), le32toh(txd->txdw8),
	    le32toh(txd->txdw9));
#endif
}
