/*-
 * SPDX-License-Identifier: BSD-2-Clause
 *
 * Copyright (c) 2026
 * RTL8192EE PCIe RX path (New TRX Flow: 16-byte RXBD + inline 24-byte rx_desc),
 * TX completion (HW read pointer), and interrupt handling.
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
#include <net/ethernet.h>
#include <net/if_media.h>

#include <net80211/ieee80211_var.h>

#include <dev/rtwn/if_rtwnreg.h>
#include <dev/rtwn/if_rtwnvar.h>
#include <dev/rtwn/if_rtwn_debug.h>
#include <dev/rtwn/if_rtwn_rx.h>
#include <dev/rtwn/if_rtwn_task.h>
#include <dev/rtwn/if_rtwn_tx.h>

#include <dev/rtwn/rtl8812a/r12a_fw_cmd.h>
#include <dev/rtwn/rtl8812a/r12a_rx_desc.h>

#include "r92ee.h"
#include "r92ee_reg.h"
#include "r92ee_desc.h"
#include "r92ee_var.h"

#define R92EE_INT_ENABLE \
	(R92EE_IMR_ROK | R92EE_IMR_RDU | R92EE_IMR_VODOK | R92EE_IMR_VIDOK | \
	 R92EE_IMR_BEDOK | R92EE_IMR_BKDOK | R92EE_IMR_MGNTDOK | \
	 R92EE_IMR_HIGHDOK | R92EE_IMR_C2HCMD | R92EE_IMR_PSTIMEOUT)

#define R92EE_INT_ENABLE_EX \
	(R92EE_IMRE_RXFOVW | R92EE_IMRE_RXERR)

void
r92ee_setup_rx_bd(struct r92ee_rx_bd *bd, bus_addr_t addr, size_t len)
{

	bd->dw0 = htole32((uint32_t)len & R92EE_RXBD_DW0_BUFSZ_M);
	bd->addr_lo = htole32((uint32_t)addr);
	bd->addr_hi = 0;
	bd->rsvd = 0;
}

int
r92ee_classify_intr(struct rtwn_softc *sc, void *buf, int len)
{
	struct r92c_rx_stat *stat = buf;
	uint32_t rxdw2 = le32toh(stat->rxdw2);

	if (rxdw2 & R12A_RXDW2_RPT_C2H) {
		int pos = sizeof(struct r92c_rx_stat);

		if (len < pos + 2)
			return (RTWN_RX_DATA);
		if (((uint8_t *)buf)[pos] == R12A_C2H_TX_REPORT)
			return (RTWN_RX_TX_REPORT);
		return (RTWN_RX_OTHER);
	}
	return (RTWN_RX_DATA);
}

void
r92ee_enable_intr(struct r92ee_pci_softc *pc)
{
	struct rtwn_softc *sc = &pc->pc_sc;

	rtwn_write_4(sc, R92EE_HIMR, R92EE_INT_ENABLE);
	rtwn_write_4(sc, R92EE_HIMRE, R92EE_INT_ENABLE_EX);
}

void
r92ee_start_xfers(struct rtwn_softc *sc)
{

	/* Clear pending interrupts. */
	rtwn_write_4(sc, R92EE_HISR, 0xffffffff);
	rtwn_write_4(sc, R92EE_HISRE, 0xffffffff);

	/* Enable interrupts. */
	rtwn_write_4(sc, R92EE_HIMR, R92EE_INT_ENABLE);
	rtwn_write_4(sc, R92EE_HIMRE, R92EE_INT_ENABLE_EX);
}

static void
r92ee_check_rx_dma_ok(struct r92ee_rx_ring *ring, struct r92ee_rx_bd *bd)
{
	uint32_t dw0;
	int cnt;

	for (cnt = 0; cnt < 20; cnt++) {
		bus_dmamap_sync(ring->bd_dmat, ring->bd_map,
		    BUS_DMASYNC_POSTREAD);
		dw0 = le32toh(bd->dw0);
		if ((dw0 & (R92EE_RXBD_DW0_TOTLEN_M | R92EE_RXBD_DW0_FS |
		    R92EE_RXBD_DW0_LS)) != 0)
			break;
		DELAY(1);
	}
}

static void
r92ee_rx_frame(struct r92ee_pci_softc *pc, struct rtwn_rx_stat_common *stat,
    uint16_t cur)
{
	struct rtwn_softc *sc = &pc->pc_sc;
	struct r92ee_rx_ring *ring = &pc->rx_ring;
	struct r92ee_rx_data *rx_data = &ring->rx_data[cur];
	struct ieee80211com *ic = &sc->sc_ic;
	struct ieee80211_node *ni;
	struct mbuf *m, *m1;
	uint32_t rxdw0;
	u_int infosz, pktlen, shift, totlen;
	int error;

	rxdw0 = le32toh(stat->rxdw0);
	if (__predict_false(rxdw0 & (RTWN_RXDW0_CRCERR | RTWN_RXDW0_ICVERR))) {
		RTWN_DPRINTF(sc, RTWN_DEBUG_RECV,
		    "%s: RX flags error (%s)\n", __func__,
		    (rxdw0 & RTWN_RXDW0_CRCERR) ? "CRC" : "ICV");
		goto fail;
	}

	pktlen = MS(rxdw0, RTWN_RXDW0_PKTLEN);
	infosz = MS(rxdw0, RTWN_RXDW0_INFOSZ) * 8;
	shift = MS(rxdw0, RTWN_RXDW0_SHIFT);
	totlen = (u_int)sizeof(*stat) + pktlen + infosz + shift;

	if (__predict_false(pktlen < sizeof(struct ieee80211_frame_ack) ||
	    totlen > MJUMPAGESIZE)) {
		RTWN_DPRINTF(sc, RTWN_DEBUG_RECV,
		    "%s: invalid RX frame len %u (infosz %u, shift %u)\n",
		    __func__, pktlen, infosz, shift);
		goto fail;
	}

	m1 = m_getjcl(M_NOWAIT, MT_DATA, M_PKTHDR, MJUMPAGESIZE);
	if (__predict_false(m1 == NULL)) {
		device_printf(sc->sc_dev, "%s: could not allocate RX mbuf\n",
		    __func__);
		goto fail;
	}

	bus_dmamap_unload(ring->data_dmat, rx_data->map);
	error = bus_dmamap_load(ring->data_dmat, rx_data->map,
	    mtod(m1, void *), MJUMPAGESIZE, r92ee_dma_map_addr,
	    &rx_data->paddr, BUS_DMA_NOWAIT);
	if (error != 0) {
		m_freem(m1);
		error = bus_dmamap_load(ring->data_dmat, rx_data->map,
		    mtod(rx_data->m, void *), MJUMPAGESIZE, r92ee_dma_map_addr,
		    &rx_data->paddr, BUS_DMA_NOWAIT);
		if (error != 0)
			panic("%s: could not reload old RX mbuf",
			    device_get_name(sc->sc_dev));
		goto fail;
	}

	/*
	 * In RTL8192EE New TRX Flow, the 24-byte rx_desc sits at offset 0 of
	 * the RX buffer. Strip those 24 bytes so m->m_data starts at
	 * [shift][PHY status][802.11 frame] as expected by rtwn_rx_common().
	 */
	m = rx_data->m;
	rx_data->m = m1;
	bus_dmamap_sync(ring->data_dmat, rx_data->map, BUS_DMASYNC_PREREAD);

	m->m_pkthdr.len = m->m_len = (int)totlen;
	m_adj(m, sizeof(*stat));

	ni = rtwn_rx_common(sc, m, stat);

	RTWN_UNLOCK(sc);
	if (ni != NULL) {
		(void)ieee80211_input_mimo(ni, m);
		ieee80211_free_node(ni);
	} else {
		(void)ieee80211_input_mimo_all(ic, m);
	}
	RTWN_LOCK(sc);
	return;

fail:
	bus_dmamap_sync(ring->data_dmat, rx_data->map, BUS_DMASYNC_PREREAD);
	counter_u64_add(ic->ic_ierrors, 1);
}

static void
r92ee_rx_done(struct rtwn_softc *sc)
{
	struct r92ee_pci_softc *pc = R92EE_PCI_SOFTC(sc);
	struct r92ee_rx_ring *ring = &pc->rx_ring;
	struct rtwn_rx_stat_common stat;
	struct r92ee_rx_bd *bd;
	struct r92ee_rx_data *rx_data;
	uint32_t reg, rxdw0;
	uint16_t hw_idx, host_idx, remain, cur;
	u_int pktlen;
	int copylen;

	reg = rtwn_read_4(sc, R92EE_RXQ_TXBD_IDX);
	if (__predict_false(reg == 0xffffffff))
		return;

	hw_idx = (uint16_t)((reg >> 16) & 0x7ff);
	host_idx = (uint16_t)(reg & 0x7ff);
	if (__predict_false(hw_idx >= R92EE_RX_RING_COUNT ||
	    host_idx >= R92EE_RX_RING_COUNT)) {
		device_printf(sc->sc_dev,
		    "%s: out-of-range RXBD indices (hw=%u, host=%u)\n",
		    __func__, hw_idx, host_idx);
		return;
	}

	if (hw_idx > 0)
		ring->rx_started = 1;
	if (!ring->rx_started)
		return;

	if (hw_idx >= host_idx)
		remain = hw_idx - host_idx;
	else
		remain = R92EE_RX_RING_COUNT - host_idx + hw_idx;
	if (remain > R92EE_RX_RING_COUNT)
		remain = R92EE_RX_RING_COUNT;

	while (remain > 0) {
		cur = ring->cur;
		bd = &ring->bd[cur];
		rx_data = &ring->rx_data[cur];

		r92ee_check_rx_dma_ok(ring, bd);

		bus_dmamap_sync(ring->data_dmat, rx_data->map,
		    BUS_DMASYNC_POSTREAD);

		/* Copy inline 24-byte RX descriptor from start of RX buffer. */
		memcpy(&stat, mtod(rx_data->m, void *), sizeof(stat));
		rxdw0 = le32toh(stat.rxdw0);
		pktlen = MS(rxdw0, RTWN_RXDW0_PKTLEN);

		/* Prepare compact buffer for classify_intr / C2H / TX report. */
		copylen = (int)sizeof(stat);
		memcpy(pc->pc_rx_buf, &stat, sizeof(stat));
		if (pktlen > 0 &&
		    pktlen <= (u_int)(sizeof(pc->pc_rx_buf) - sizeof(stat)) &&
		    (sizeof(stat) + pktlen) <= MJUMPAGESIZE) {
			memcpy(pc->pc_rx_buf + sizeof(stat),
			    mtod(rx_data->m, uint8_t *) + sizeof(stat), pktlen);
			copylen += (int)pktlen;
		}

		switch (rtwn_classify_intr(sc, pc->pc_rx_buf, copylen)) {
		case RTWN_RX_DATA:
			/* Note: r92ee_rx_frame() drops and reacquires RTWN_LOCK. */
			r92ee_rx_frame(pc, &stat, cur);
			break;
		case RTWN_RX_TX_REPORT:
			if (sc->sc_ratectl == RTWN_RATECTL_NET80211) {
				RTWN_NT_LOCK(sc);
				rtwn_handle_tx_report(sc, pc->pc_rx_buf,
				    copylen);
				RTWN_NT_UNLOCK(sc);
			}
			bus_dmamap_sync(ring->data_dmat, rx_data->map,
			    BUS_DMASYNC_PREREAD);
			break;
		case RTWN_RX_OTHER:
			rtwn_handle_c2h_report(sc, pc->pc_rx_buf, copylen);
			bus_dmamap_sync(ring->data_dmat, rx_data->map,
			    BUS_DMASYNC_PREREAD);
			break;
		default:
			bus_dmamap_sync(ring->data_dmat, rx_data->map,
			    BUS_DMASYNC_PREREAD);
			break;
		}

		/*
		 * Re-check running state BEFORE touching RXBD or hardware
		 * registers, since r92ee_rx_frame() temporarily dropped
		 * RTWN_LOCK and rtwn_stop() may have reset the rings.
		 */
		if (!(sc->sc_flags & RTWN_RUNNING))
			return;

		/* Refill RXBD with current (new or reused) buffer address. */
		r92ee_setup_rx_bd(bd, rx_data->paddr, MJUMPAGESIZE);
		bus_dmamap_sync(ring->bd_dmat, ring->bd_map,
		    BUS_DMASYNC_PREWRITE);

		ring->cur = (cur + 1) % R92EE_RX_RING_COUNT;
		remain--;

		/* Inform hardware of updated host read pointer. */
		rtwn_write_2(sc, R92EE_RXQ_TXBD_IDX, ring->cur);
	}
}

static void
r92ee_tx_done(struct rtwn_softc *sc, int qid)
{
	struct r92ee_pci_softc *pc = R92EE_PCI_SOFTC(sc);
	struct r92ee_tx_ring *ring = &pc->tx_ring[qid];
	struct r92ee_tx_data *data;
	uint32_t reg;
	uint16_t hw_rp;

	if (qid == R92EE_BEACON_QUEUE)
		return;

	reg = rtwn_read_4(sc, r92ee_txbd_idx_reg(qid));
	if (__predict_false(reg == 0xffffffff))
		return;

	hw_rp = (uint16_t)((reg >> 16) & 0x0fff);
	if (__predict_false(hw_rp >= R92EE_TX_RING_COUNT)) {
		device_printf(sc->sc_dev,
		    "%s: out-of-range TXBD hw_rp %u on qid %d\n",
		    __func__, hw_rp, qid);
		return;
	}

	RTWN_DPRINTF(sc, RTWN_DEBUG_INTR,
	    "%s: qid %d, last %u, hw_rp %u, cur %u, queued %d\n",
	    __func__, qid, ring->last, hw_rp, ring->cur, ring->queued);

	while (ring->last != hw_rp && ring->queued > 0) {
		data = &ring->tx_data[ring->last];

		if (data->m != NULL) {
			bus_dmamap_sync(ring->data_dmat, data->map,
			    BUS_DMASYNC_POSTWRITE);
			bus_dmamap_unload(ring->data_dmat, data->map);

			if (data->ni != NULL) {
				ieee80211_tx_complete(data->ni, data->m, 0);
				data->ni = NULL;
			} else {
				m_freem(data->m);
			}
			data->m = NULL;
		}

		ring->queued--;
		ring->last = (ring->last + 1) % R92EE_TX_RING_COUNT;
#ifndef D4054
		sc->sc_tx_timer = (ring->queued > 0) ? 5 : 0;
#endif
	}

	if ((sc->qfullmsk & (1 << qid)) != 0 &&
	    ring->queued < (R92EE_TX_RING_COUNT - 1)) {
		sc->qfullmsk &= ~(1 << qid);
		rtwn_start(sc);
	}
}

void
r92ee_intr(void *arg)
{
	struct rtwn_softc *sc = arg;
	struct r92ee_pci_softc *pc = R92EE_PCI_SOFTC(sc);
	uint32_t status, status_ex;
	int tx_rings, i;

	RTWN_LOCK(sc);

	status = rtwn_read_4(sc, R92EE_HISR);
	status_ex = rtwn_read_4(sc, R92EE_HISRE);
	if ((status == 0 || status == 0xffffffff) &&
	    (status_ex == 0 || status_ex == 0xffffffff))
		goto unlock;

	/* Disable interrupts while servicing. */
	rtwn_write_4(sc, R92EE_HIMR, 0);
	rtwn_write_4(sc, R92EE_HIMRE, 0);

	/* Acknowledge interrupts. */
	rtwn_write_4(sc, R92EE_HISR, status);
	rtwn_write_4(sc, R92EE_HISRE, status_ex);

	/* Ignore spurious interrupts if device is stopped or detaching. */
	if (!(sc->sc_flags & RTWN_RUNNING))
		goto unlock;

	if ((status & (R92EE_IMR_ROK | R92EE_IMR_RDU | R92EE_IMR_C2HCMD)) ||
	    (status_ex & (R92EE_IMRE_RXFOVW | R92EE_IMRE_RXERR))) {
		r92ee_rx_done(sc);
		if (!(sc->sc_flags & RTWN_RUNNING))
			goto unlock;
	}

	tx_rings = 0;
	if (status & R92EE_IMR_HIGHDOK)
		tx_rings |= (1 << R92EE_HIGH_QUEUE);
	if (status & R92EE_IMR_MGNTDOK)
		tx_rings |= (1 << R92EE_MGNT_QUEUE);
	if (status & R92EE_IMR_BKDOK)
		tx_rings |= (1 << R92EE_BK_QUEUE);
	if (status & R92EE_IMR_BEDOK)
		tx_rings |= (1 << R92EE_BE_QUEUE);
	if (status & R92EE_IMR_VIDOK)
		tx_rings |= (1 << R92EE_VI_QUEUE);
	if (status & R92EE_IMR_VODOK)
		tx_rings |= (1 << R92EE_VO_QUEUE);

	if (tx_rings != 0) {
		for (i = 0; i < R92EE_NTXQUEUES; i++) {
			if (tx_rings & (1 << i))
				r92ee_tx_done(sc, i);
		}
	}

	if (sc->sc_flags & RTWN_RUNNING)
		r92ee_enable_intr(pc);

unlock:
	RTWN_UNLOCK(sc);
}
