/*-
 * SPDX-License-Identifier: BSD-2-Clause
 *
 * Copyright (c) 2026
 * Hardware initialization, power sequencing, PCIe DMA hang recovery,
 * BB/MAC configuration, and ROM parsing for Realtek RTL8192EE PCIe.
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
#include <sys/linker.h>

#include <machine/bus.h>
#include <machine/resource.h>
#include <sys/rman.h>

#include <net/if.h>
#include <net/ethernet.h>
#include <net/if_media.h>

#include <net80211/ieee80211_var.h>
#include <net80211/ieee80211_radiotap.h>

#include <dev/rtwn/if_rtwnreg.h>
#include <dev/rtwn/if_rtwnvar.h>
#include <dev/rtwn/if_rtwn_debug.h>
#include <dev/rtwn/if_rtwn_efuse.h>

#include <dev/rtwn/rtl8192c/r92c.h>
#include <dev/rtwn/rtl8192e/r92e.h>
#include <dev/rtwn/rtl8192e/r92e_var.h>
#include <dev/rtwn/rtl8821a/r21a_reg.h>

#include "r92ee.h"
#include "r92ee_reg.h"
#include "r92ee_var.h"

/*
 * Check whether the RTL8192EE PCIe DMA engine is hung.
 * Mirrors Linux _rtl8192ee_check_pcie_dma_hang().
 */
static int
r92ee_check_pcie_dma_hang(struct rtwn_softc *sc)
{
	uint8_t tmp;

	/* Enable debug port (0x3F0 bit 26 => byte 0x3F3 bit 2). */
	tmp = rtwn_read_1(sc, R92EE_BACKDOOR_DBI_DATA + 3);
	if (!(tmp & 0x04)) {
		rtwn_write_1(sc, R92EE_BACKDOOR_DBI_DATA + 3, tmp | 0x04);
		rtwn_delay(sc, 100000);
	}

	/* Bit 0: TX hang, Bit 1: RX hang. */
	tmp = rtwn_read_1(sc, R92EE_BACKDOOR_DBI_DATA + 3);
	if ((tmp & 0x03) != 0) {
		RTWN_DPRINTF(sc, RTWN_DEBUG_RESET,
		    "%s: PCIe DMA hang detected (0x%02x)\n", __func__, tmp);
		return (1);
	}
	return (0);
}

/*
 * Reset the RTL8192EE PCIe DMA interface when a hang is detected.
 * Mirrors Linux _rtl8192ee_reset_pcie_interface_dma().
 */
static void
r92ee_reset_pcie_dma(struct rtwn_softc *sc, int mac_power_on)
{
	uint8_t tmp, backup_pause;
	int release_rx_pause;

	/* 1. Disable register write lock. */
	rtwn_setbits_1(sc, R92C_RSV_CTRL, 0x03, 0);
	rtwn_setbits_1(sc, R92EE_PMC_DBG_CTRL2, 0, 0x04);

	/* 2. Pause TX/RX DMA. */
	tmp = rtwn_read_1(sc, R92EE_RXDMA_CONTROL);
	if (tmp & 0x04) {
		release_rx_pause = 0;
	} else {
		rtwn_write_1(sc, R92EE_RXDMA_CONTROL, tmp | 0x04);
		release_rx_pause = 1;
	}

	backup_pause = rtwn_read_1(sc, R92EE_PCIE_CTRL_REG + 1);
	if (backup_pause != 0xff)
		rtwn_write_1(sc, R92EE_PCIE_CTRL_REG + 1, 0xff);

	/* 3. Reset TRX function if MAC was already powered on. */
	if (mac_power_on)
		rtwn_write_1(sc, R92C_CR, 0x00);

	/* 4. Reset PCIe DMA (0x003 bit 0 = 0). */
	rtwn_setbits_1(sc, R92C_SYS_FUNC_EN + 1, 0x01, 0);

	/* 5. Re-enable PCIe DMA (0x003 bit 0 = 1). */
	rtwn_setbits_1(sc, R92C_SYS_FUNC_EN + 1, 0, 0x01);

	/* 6. Re-enable TRX function if MAC was powered on. */
	if (mac_power_on)
		rtwn_write_1(sc, R92C_CR, 0xff);

	/* 7. Restore PCIe autoload done bit (0xF8 bit 17 => 0xFA bit 1). */
	rtwn_setbits_1(sc, R92EE_MAC_PHY_CTRL_NORMAL + 2, 0, 0x02);

	/* 8. Release TRX DMA if MAC was not powered on. */
	if (!mac_power_on) {
		if (release_rx_pause)
			rtwn_setbits_1(sc, R92EE_RXDMA_CONTROL, 0x04, 0);
		rtwn_write_1(sc, R92EE_PCIE_CTRL_REG + 1, backup_pause);
	}

	/* 9. Re-lock system registers. */
	rtwn_setbits_1(sc, R92EE_PMC_DBG_CTRL2, 0x04, 0);
}

int
r92ee_power_on(struct rtwn_softc *sc)
{
#define RTWN_CHK(res) do {	\
	if ((res) != 0)		\
		return (EIO);	\
} while (0)
	uint8_t clkr, cr;
	int mac_on, ntries;

	/* Detect surprise removal / invalid PCIe reads early. */
	if (rtwn_read_4(sc, R92C_SYS_CFG) == 0xffffffff)
		return (ENXIO);

	clkr = rtwn_read_1(sc, R92C_SYS_CLKR + 1);
	cr = rtwn_read_1(sc, R92C_CR);
	mac_on = ((clkr & 0x08) && cr != 0 && cr != 0xea);

	if (r92ee_check_pcie_dma_hang(sc))
		r92ee_reset_pcie_dma(sc, mac_on);

	/* Unlock ISO/CLK/Power control registers. */
	RTWN_CHK(rtwn_write_1(sc, R92C_RSV_CTRL, 0x00));

	/* Configure LDO / SWR according to BT coexistence strap. */
	if (rtwn_read_4(sc, R92C_SYS_CFG) & R92C_SYS_CFG_TRP_BT_EN) {
		RTWN_CHK(rtwn_write_1(sc, R92C_LDO_SWR_CTRL, 0xc3));
	} else {
		RTWN_CHK(rtwn_setbits_1(sc, 0x16, 0, 0x50));
		RTWN_CHK(rtwn_write_1(sc, R92C_LDO_SWR_CTRL, 0x83));
	}

	/* 40 MHz crystal & 92E AFE parameters. */
	RTWN_CHK(rtwn_setbits_1(sc, R92EE_AFE_CTRL2, 0x04, 0));
	RTWN_CHK(rtwn_setbits_4(sc, R92EE_AFE_CTRL4, 0x00000380, 0));
	RTWN_CHK(rtwn_setbits_1(sc, R92EE_AFE_CTRL2, 0x40, 0));
	RTWN_CHK(rtwn_setbits_4(sc, R92EE_AFE_CTRL4, 0x00200000, 0));

	/* Disable HWPDN, SW LPS and WL suspend. */
	RTWN_CHK(rtwn_setbits_1_shift(sc, R92C_APS_FSMCO,
	    R92C_APS_FSMCO_AFSM_HSUS | R92C_APS_FSMCO_AFSM_PCIE, 0, 1));
	RTWN_CHK(rtwn_setbits_1_shift(sc, R92C_APS_FSMCO,
	    R92C_APS_FSMCO_APFM_RSM | R92C_APS_FSMCO_AFSM_HSUS |
	    R92C_APS_FSMCO_AFSM_PCIE | R92C_APS_FSMCO_APDM_HPDN, 0, 1));

	/* Wait for power ready bit. */
	for (ntries = 0; ntries < 5000; ntries++) {
		if (rtwn_read_4(sc, R92C_APS_FSMCO) & R92C_APS_FSMCO_SUS_HOST)
			break;
		rtwn_delay(sc, 10);
	}
	if (ntries == 5000) {
		device_printf(sc->sc_dev,
		    "timeout waiting for chip power up\n");
		return (ETIMEDOUT);
	}

	/* Release WLON reset and trigger MAC power-on FSM. */
	RTWN_CHK(rtwn_setbits_1_shift(sc, R92C_APS_FSMCO, 0,
	    R92C_APS_FSMCO_RDY_MACON, 2));
	RTWN_CHK(rtwn_setbits_1_shift(sc, R92C_APS_FSMCO, 0,
	    R92C_APS_FSMCO_APFM_ONMAC, 1));
	for (ntries = 0; ntries < 5000; ntries++) {
		if (!(rtwn_read_2(sc, R92C_APS_FSMCO) &
		    R92C_APS_FSMCO_APFM_ONMAC))
			break;
		rtwn_delay(sc, 10);
	}
	if (ntries == 5000) {
		device_printf(sc->sc_dev,
		    "timeout waiting for MAC power on\n");
		return (ETIMEDOUT);
	}

	/* Release MAC IO register reset. */
	RTWN_CHK(rtwn_write_1(sc, R92C_CR, 0xff));
	rtwn_delay(sc, 2000);
	RTWN_CHK(rtwn_write_1(sc, R92C_HWSEQ_CTRL, 0x7f));
	rtwn_delay(sc, 2000);

	/* Wakeup online & GPIO mux. */
	RTWN_CHK(rtwn_setbits_1(sc, R92C_SYS_CLKR, 0, 0x08));
	RTWN_CHK(rtwn_setbits_1(sc, R92C_GPIO_MUXCFG + 1, 0x10, 0));

	/* Enable MAC DMA / WMAC / Schedule / Security blocks. */
	RTWN_CHK(rtwn_write_2(sc, R92C_CR,
	    R92C_CR_HCI_TXDMA_EN | R92C_CR_TXDMA_EN |
	    R92C_CR_HCI_RXDMA_EN | R92C_CR_RXDMA_EN |
	    R92C_CR_PROTOCOL_EN | R92C_CR_SCHEDULE_EN |
	    ((sc->sc_hwcrypto != RTWN_CRYPTO_SW) ? R92C_CR_ENSEC : 0) |
	    R92C_CR_CALTMR_EN));

	/* 40 MHz crystal finalization (Linux rtl92ee_hw_init). */
	RTWN_CHK(rtwn_write_1(sc, 0x577, 0x03));
	RTWN_CHK(rtwn_write_1(sc, R92EE_AFE_CTRL4, 0x2a));
	RTWN_CHK(rtwn_write_1(sc, R92EE_AFE_CTRL4 + 1, 0x00));
	RTWN_CHK(rtwn_write_1(sc, R92EE_AFE_CTRL2, 0x83));

	/* Reset PCIe DMA pointers before firmware download. */
	RTWN_CHK(rtwn_write_2(sc, R92EE_PCIE_CTRL_REG, 0x8000));

	return (0);
#undef RTWN_CHK
}

void
r92ee_power_off(struct rtwn_softc *sc)
{
	int ntries;

	/* Disable interrupts first. */
	rtwn_write_4(sc, R92EE_HIMR, 0);
	rtwn_write_4(sc, R92EE_HIMRE, 0);

	/* Stop MAC RX/TX. */
	if (rtwn_write_1(sc, R92C_CR, 0) == ENXIO)
		return;

	/* Block all TX queues and wait for scheduler idle. */
	rtwn_write_1(sc, R92C_TXPAUSE, R92C_TX_QUEUE_ALL);
	for (ntries = 0; ntries < 5000; ntries++) {
		if (rtwn_read_4(sc, R88E_SCH_TXCMD) == 0)
			break;
		rtwn_delay(sc, 10);
	}

	/* Turn off RF. */
	rtwn_write_1(sc, R92C_RF_CTRL, 0x00);

	/* Disable CCK/OFDM and reset BB. */
	rtwn_setbits_1(sc, R92C_SYS_FUNC_EN, R92C_SYS_FUNC_EN_BBRSTB, 0);
	rtwn_delay(sc, 1);
	rtwn_setbits_1(sc, R92C_SYS_FUNC_EN, R92C_SYS_FUNC_EN_BB_GLB_RST, 0);

	/* Reset MAC TRX & respond TxOK to scheduler. */
	rtwn_write_1(sc, R92C_CR,
	    R92C_CR_HCI_TXDMA_EN | R92C_CR_HCI_RXDMA_EN);
	rtwn_setbits_1_shift(sc, R92C_CR, R92C_CR_ENSEC, 0, 1);
	rtwn_setbits_1(sc, R92C_DUAL_TSF_RST, 0, R92C_DUAL_TSF_RST_TXOK);

	/* Reset MCU and MCU ready status. */
	rtwn_setbits_1_shift(sc, R92C_SYS_FUNC_EN, R92C_SYS_FUNC_EN_CPUEN, 0, 1);
	rtwn_write_1(sc, R92C_MCUFWDL, 0x00);

	/* Turn off MAC by hardware FSM. */
	rtwn_setbits_1_shift(sc, R92C_APS_FSMCO, 0, R92C_APS_FSMCO_APFM_OFF, 1);
	for (ntries = 0; ntries < 5000; ntries++) {
		if ((rtwn_read_2(sc, R92C_APS_FSMCO) &
		    R92C_APS_FSMCO_APFM_OFF) == 0)
			break;
		rtwn_delay(sc, 10);
	}

	/* Reset MCU IO wrapper. */
	rtwn_setbits_1(sc, R92C_RSV_CTRL + 1, 0x01, 0);
	rtwn_setbits_1(sc, R92C_RSV_CTRL + 1, 0, 0x01);

	/* Enable WL suspend and lock ISO/CLK/Power control registers. */
	rtwn_setbits_1_shift(sc, R92C_APS_FSMCO, R92C_APS_FSMCO_AFSM_PCIE,
	    R92C_APS_FSMCO_AFSM_HSUS, 1);
	rtwn_write_1(sc, R92C_RSV_CTRL, 0x0e);
}

/*
 * Program RTL8192EE TXBD / RXBD ring base addresses and entry counts.
 * Called from rtwn_dma_init() via sc->sc_set_desc_addr.
 */
void
r92ee_set_desc_addr(struct rtwn_softc *sc)
{
	struct r92ee_pci_softc *pc = R92EE_PCI_SOFTC(sc);
	uint16_t txbd_num, rxbd_num;

	/*
	 * Set TX Configuration Register, then restore byte 0x605 = 0x30 from
	 * RTL8192EE_MAC_ARRAY (Linux applies MAC_ARRAY after REG_TCR = 0x8200).
	 */
	rtwn_write_4(sc, R92C_TCR, pc->tcr);
	rtwn_write_1(sc, R92C_TCR + 1, 0x30);

	/*
	 * Match Linux _rtl92ee_init_mac(): REG_TRXDMA_CTRL = (val & 0xf) | 0xF5B1.
	 * rtwn_dma_init() only writes bits [15:4]; ensure bit 0 is also set.
	 */
	rtwn_setbits_2(sc, R92C_TRXDMA_CTRL, 0xfff0, pc->pc_qmap | 0x0001);

	/* Clear high 32-bit DMA addresses (32-bit DMA mode). */
	rtwn_write_4(sc, R92EE_BCNQ_DESA + 4, 0);
	rtwn_write_4(sc, R92EE_MGQ_DESA + 4, 0);
	rtwn_write_4(sc, R92EE_VOQ_DESA + 4, 0);
	rtwn_write_4(sc, R92EE_VIQ_DESA + 4, 0);
	rtwn_write_4(sc, R92EE_BEQ_DESA + 4, 0);
	rtwn_write_4(sc, R92EE_BKQ_DESA + 4, 0);
	rtwn_write_4(sc, R92EE_HQ0_DESA + 4, 0);
	rtwn_write_4(sc, R92EE_RX_DESA + 4, 0);

	/* Write 32-bit physical addresses of TXBD and RXBD rings. */
	rtwn_write_4(sc, R92EE_BCNQ_DESA,
	    (uint32_t)pc->tx_ring[R92EE_BEACON_QUEUE].bd_paddr);
	rtwn_write_4(sc, R92EE_MGQ_DESA,
	    (uint32_t)pc->tx_ring[R92EE_MGNT_QUEUE].bd_paddr);
	rtwn_write_4(sc, R92EE_VOQ_DESA,
	    (uint32_t)pc->tx_ring[R92EE_VO_QUEUE].bd_paddr);
	rtwn_write_4(sc, R92EE_VIQ_DESA,
	    (uint32_t)pc->tx_ring[R92EE_VI_QUEUE].bd_paddr);
	rtwn_write_4(sc, R92EE_BEQ_DESA,
	    (uint32_t)pc->tx_ring[R92EE_BE_QUEUE].bd_paddr);
	(void)rtwn_read_4(sc, R92EE_BEQ_DESA);
	rtwn_write_4(sc, R92EE_BKQ_DESA,
	    (uint32_t)pc->tx_ring[R92EE_BK_QUEUE].bd_paddr);
	rtwn_write_4(sc, R92EE_HQ0_DESA,
	    (uint32_t)pc->tx_ring[R92EE_HIGH_QUEUE].bd_paddr);
	rtwn_write_4(sc, R92EE_RX_DESA, (uint32_t)pc->rx_ring.bd_paddr);

	rtwn_write_4(sc, R92EE_TSFTIMER_HCI, 0x3fffffff);

	/* Enable PCIe DMA burst & disable interrupt migration. */
	rtwn_setbits_1(sc, R92EE_PCIE_CTRL_REG + 3, 0, 0xf7);
	rtwn_write_4(sc, R92EE_INT_MIG, 0);
	rtwn_write_4(sc, R92C_MCUTST_1, 0);

	/* Configure TXBD ring counts and segment mode (4 segments). */
	txbd_num = R92EE_TX_RING_COUNT | ((R92EE_SEG_NUM << 12) & 0x3000);
	rtwn_write_2(sc, R92EE_MGQ_TXBD_NUM, txbd_num);
	rtwn_write_2(sc, R92EE_VOQ_TXBD_NUM, txbd_num);
	rtwn_write_2(sc, R92EE_VIQ_TXBD_NUM, txbd_num);
	rtwn_write_2(sc, R92EE_BEQ_TXBD_NUM, txbd_num);
	rtwn_write_2(sc, R92EE_BKQ_TXBD_NUM, txbd_num);
	rtwn_write_2(sc, R92EE_HI0Q_TXBD_NUM, txbd_num);
	rtwn_write_2(sc, R92EE_HI1Q_TXBD_NUM, txbd_num);
	rtwn_write_2(sc, R92EE_HI2Q_TXBD_NUM, txbd_num);
	rtwn_write_2(sc, R92EE_HI3Q_TXBD_NUM, txbd_num);
	rtwn_write_2(sc, R92EE_HI4Q_TXBD_NUM, txbd_num);
	rtwn_write_2(sc, R92EE_HI5Q_TXBD_NUM, txbd_num);
	rtwn_write_2(sc, R92EE_HI6Q_TXBD_NUM, txbd_num);
	rtwn_write_2(sc, R92EE_HI7Q_TXBD_NUM, txbd_num);

	/* Configure RXBD ring count and enable RXBD mode (bit 15). */
	rxbd_num = R92EE_RX_RING_COUNT | ((R92EE_SEG_NUM << 13) & 0x6000) |
	    0x8000;
	rtwn_write_2(sc, R92EE_RX_RXBD_NUM, rxbd_num);

	rtwn_write_4(sc, R92EE_TSFTIMER_HCI, 0xffffffff);

	/*
	 * Ensure PCIe TX queues (BK/BE/VI/VO/MGQ/HIQ) are unpaused and only
	 * BCNQ is stopped (BIT(15) = 0x8000), matching Linux rtl92ee_hw_init().
	 */
	rtwn_write_2(sc, R92EE_PCIE_CTRL_REG, 0x8000);
}

int
r92ee_init_bcnq1_boundary(struct rtwn_softc *sc)
{
	uint8_t tx_boundary = sc->page_count + 1;
	int error;

	error = rtwn_write_1(sc, R88E_TXPKTBUF_BCNQ1_BDNY, tx_boundary);
	if (error != 0)
		return (error);
	return (rtwn_write_1(sc, R21A_DWBCN1_CTRL + 1, tx_boundary));
}

int
r92ee_set_page_size(struct rtwn_softc *sc)
{
	int error;

	/* RX page size 128B (0x1), TX page size 256B (0x3) -> 0x31. */
	error = rtwn_write_1(sc, R92C_PBP, 0x31);
	if (error != 0)
		return (error);

	error = rtwn_write_1(sc, R92C_RX_DRVINFO_SZ, R92C_RX_DRVINFO_SZ_DEF);
	if (error != 0)
		return (error);

	/*
	 * Trigger AUTO_LLT after RQPN, TX/RX boundaries, and PBP have all been
	 * written by rtwn_dma_init(), matching Linux _rtl92ee_llt_table_init().
	 */
	return (r92e_llt_init(sc));
}

/*
 * Initialize RTL8192EE Baseband (PCIe), matching Linux rtl92ee_phy_bb_config().
 */
void
r92ee_init_bb(struct rtwn_softc *sc)
{
	struct r92e_softc *rs = sc->sc_priv;
	uint32_t reg;
	uint8_t val;
	int i, j;

	/* Enable BB and RF (PCIe: do NOT set USBA/USBD bits). */
	rtwn_setbits_2(sc, R92C_SYS_FUNC_EN, 0,
	    R92C_SYS_FUNC_EN_BBRSTB | R92C_SYS_FUNC_EN_BB_GLB_RST |
	    R92C_SYS_FUNC_EN_DIO_RF);

	/* Path A RF Power On. */
	rtwn_write_1(sc, R92C_RF_CTRL,
	    R92C_RF_CTRL_EN | R92C_RF_CTRL_RSTB | R92C_RF_CTRL_SDMRSTB);

	/* Enable PCIe analog/digital/PLL and release BB reset. */
	rtwn_write_1(sc, R92C_SYS_FUNC_EN,
	    R92C_SYS_FUNC_EN_PPLL | R92C_SYS_FUNC_EN_PCIEA |
	    R92C_SYS_FUNC_EN_DIO_PCIE | R92C_SYS_FUNC_EN_BB_GLB_RST |
	    R92C_SYS_FUNC_EN_BBRSTB);

	/* PCIe AFE XTAL and GPIO/LED bit 23 (Linux rtl92ee_phy_bb_config). */
	rtwn_write_1(sc, R92C_AFE_XTAL_CTRL + 1, 0x80);
	rtwn_setbits_4(sc, R92C_LEDCFG0, 0, 0x00800000);

	/* Write BB initialization values. */
	for (i = 0; i < sc->bb_size; i++) {
		const struct rtwn_bb_prog *bb_prog = &sc->bb_prog[i];

		while (!rtwn_check_condition(sc, bb_prog->cond)) {
			KASSERT(bb_prog->next != NULL,
			    ("%s: wrong condition value (i %d)\n",
			    __func__, i));
			bb_prog = bb_prog->next;
		}

		for (j = 0; j < bb_prog->count; j++) {
			rtwn_bb_write(sc, bb_prog->reg[j], bb_prog->val[j]);
			rtwn_delay(sc, 1);
		}
	}

	/* Write AGC values. */
	for (i = 0; i < sc->agc_size; i++) {
		const struct rtwn_agc_prog *agc_prog = &sc->agc_prog[i];

		while (!rtwn_check_condition(sc, agc_prog->cond)) {
			KASSERT(agc_prog->next != NULL,
			    ("%s: wrong condition value (2) (i %d)\n",
			    __func__, i));
			agc_prog = agc_prog->next;
		}

		for (j = 0; j < agc_prog->count; j++) {
			rtwn_bb_write(sc, R92C_OFDM0_AGCRSSITABLE,
			    agc_prog->val[j]);
			rtwn_delay(sc, 1);
		}
	}

	if (rtwn_bb_read(sc, R92C_HSSI_PARAM2(0)) & R92C_HSSI_PARAM2_CCK_HIPWR)
		sc->sc_flags |= RTWN_FLAG_CCK_HIPWR;

	rtwn_bb_write(sc, R92C_OFDM0_AGCCORE1(0), 0x00040022);
	rtwn_delay(sc, 1);
	rtwn_bb_write(sc, R92C_OFDM0_AGCCORE1(0), 0x00040020);
	rtwn_delay(sc, 1);

	/* RTL8192EE PHY_REG_ARRAY sets 0xa70 = 0x101fbf00 (differs from 92EU). */
	rtwn_bb_write(sc, 0xa70, 0x101fbf00);

	/* Write crystal cap from EFUSE (Linux rtl92ee_phy_bb_config). */
	val = rs->crystalcap & 0x3f;
	reg = rtwn_bb_read(sc, R92E_AFE_XTAL_CTRL);
	rtwn_bb_write(sc, R92E_AFE_XTAL_CTRL,
	    RW(reg, R92E_AFE_XTAL_CTRL_ADDR, val | (val << 6)));
}

/*
 * RTL8192EE RF serial read/write, matching Linux _rtl92ee_phy_rf_serial_read()
 * and _rtl92ee_phy_rf_serial_write() (fixes r92e_rf_read() chain-1 edge bug).
 */
uint32_t
r92ee_rf_read(struct rtwn_softc *sc, int chain, uint8_t addr)
{
	uint32_t tmplong, tmplong2, val;

	tmplong = rtwn_bb_read(sc, R92C_HSSI_PARAM2(0));
	if (chain == 0)
		tmplong2 = tmplong;
	else
		tmplong2 = rtwn_bb_read(sc, R92C_HSSI_PARAM2(chain));

	tmplong2 = (tmplong2 & ~R92C_HSSI_PARAM2_READ_ADDR_M) |
	    ((uint32_t)addr << R92C_HSSI_PARAM2_READ_ADDR_S) |
	    R92C_HSSI_PARAM2_READ_EDGE;

	if (chain != 0) {
		rtwn_bb_write(sc, R92C_HSSI_PARAM2(chain),
		    tmplong2 & ~R92C_HSSI_PARAM2_READ_EDGE);
		rtwn_delay(sc, 10);
	}
	rtwn_bb_write(sc, R92C_HSSI_PARAM2(0),
	    tmplong & ~R92C_HSSI_PARAM2_READ_EDGE);
	rtwn_delay(sc, 10);
	rtwn_bb_write(sc, R92C_HSSI_PARAM2(chain), tmplong2);
	rtwn_delay(sc, 10);
	if (chain != 0)
		rtwn_bb_write(sc, R92C_HSSI_PARAM2(0),
		    tmplong | R92C_HSSI_PARAM2_READ_EDGE);
	rtwn_delay(sc, 20);

	if (rtwn_bb_read(sc, R92C_HSSI_PARAM1(chain)) & R92C_HSSI_PARAM1_PI)
		val = rtwn_bb_read(sc, R92C_HSPI_READBACK(chain));
	else
		val = rtwn_bb_read(sc, R92C_LSSI_READBACK(chain));
	return (MS(val, R92C_LSSI_READBACK_DATA));
}

void
r92ee_rf_write(struct rtwn_softc *sc, int chain, uint8_t addr, uint32_t val)
{
	uint32_t data_and_addr;

	data_and_addr = (((uint32_t)addr << 20) | (val & 0x000fffff)) &
	    0x0fffffff;
	rtwn_bb_write(sc, R92C_LSSI_PARAM(chain), data_and_addr);
}

static void
r92ee_config_rf_reg(struct rtwn_softc *sc, int chain, uint8_t addr,
    uint32_t data)
{
	uint32_t val;
	int count;

	/*
	 * Linux RTL8192EE_RADIOA_ARRAY inserts a 50ms delay (0xFE) before
	 * writing 0x18 = 0x0FC07 and 4 x 50ms (200ms) delays after it to allow
	 * RF calibration to settle. FreeBSD's rtl8192eu_rf0 omits 0xFE entries,
	 * which on PCIe MMIO causes 0x18 calibration to be interrupted in ~3us
	 * and rs->rf_chnlbw[0] to cache bit 15 (LCSTART) set!
	 */
	if (chain == 0 && addr == 0x18 && data == 0x0fc07) {
		rtwn_delay(sc, 50000);
		rtwn_rf_write(sc, chain, addr, data);
		rtwn_delay(sc, 200000);
		return;
	}

	rtwn_rf_write(sc, chain, addr, data);
	rtwn_delay(sc, 1);

	/*
	 * Linux RTL8192EE_RADIOB_ARRAY inserts 4 x 50ms (200ms) delays after
	 * writing 0x00 = 0x10159 before finalizing 0x1e/0x1f/0x00.
	 */
	if (chain == 1 && addr == 0x00 && data == 0x10159) {
		rtwn_delay(sc, 200000);
		return;
	}

	/* Verify/retry loops from Linux _rtl92ee_config_rf_reg(). */
	if (addr == 0xb6) {
		val = rtwn_rf_read(sc, chain, addr);
		rtwn_delay(sc, 1);
		for (count = 0; (val >> 8) != (data >> 8) && count < 6;
		    count++) {
			rtwn_rf_write(sc, chain, addr, data);
			rtwn_delay(sc, 1);
			val = rtwn_rf_read(sc, chain, addr);
		}
	} else if (addr == 0xb2) {
		val = rtwn_rf_read(sc, chain, addr);
		rtwn_delay(sc, 1);
		for (count = 0; val != data && count < 6; count++) {
			rtwn_rf_write(sc, chain, addr, data);
			rtwn_delay(sc, 1);
			rtwn_rf_write(sc, chain, 0x18, 0x0fc07);
			rtwn_delay(sc, 1);
			val = rtwn_rf_read(sc, chain, addr);
		}
	}
}

/*
 * Initialize RTL8192EE RF chains, matching Linux rtl92ee_phy_rf6052_config()
 * and rtl92ee_hw_init() RF setup.
 */
void
r92ee_init_rf(struct rtwn_softc *sc)
{
	struct r92e_softc *rs = sc->sc_priv;
	uint32_t reg, type;
	int i, j, chain, idx, off;

	for (chain = 0, i = 0; chain < sc->nrxchains; chain++, i++) {
		/* Save RF_ENV control type. */
		idx = chain / 2;
		off = (chain % 2) * 16;
		reg = rtwn_bb_read(sc, R92C_FPGA0_RFIFACESW(idx));
		type = (reg >> off) & 0x10;

		/* Set RF_ENV enable and output high. */
		rtwn_bb_setbits(sc, R92C_FPGA0_RFIFACEOE(chain), 0, 0x100000);
		rtwn_delay(sc, 1);
		rtwn_bb_setbits(sc, R92C_FPGA0_RFIFACEOE(chain), 0, 0x10);
		rtwn_delay(sc, 1);

		/* Set address and data lengths of RF registers. */
		rtwn_bb_setbits(sc, R92C_HSSI_PARAM2(chain),
		    R92C_HSSI_PARAM2_ADDR_LENGTH, 0);
		rtwn_delay(sc, 1);
		rtwn_bb_setbits(sc, R92C_HSSI_PARAM2(chain),
		    R92C_HSSI_PARAM2_DATA_LENGTH, 0);
		rtwn_delay(sc, 1);

		/* Write RF initialization values for this chain. */
		for (; sc->rf_prog[i].reg != NULL; i++) {
			const struct rtwn_rf_prog *prog = &sc->rf_prog[i];

			while (!rtwn_check_condition(sc, prog->cond))
				prog = prog->next;

			for (j = 0; j < prog->count; j++) {
				if (prog->reg[j] > 0xf8) {
					rtwn_delay(sc, prog->val[j]);
					continue;
				}
				r92ee_config_rf_reg(sc, chain, prog->reg[j],
				    prog->val[j]);
			}
		}

		/* Restore RF_ENV control type (fixed precedence vs r92e_init.c). */
		reg = rtwn_bb_read(sc, R92C_FPGA0_RFIFACESW(idx));
		reg = (reg & ~(0x10 << off)) | (type << off);
		rtwn_bb_write(sc, R92C_FPGA0_RFIFACESW(idx), reg);
	}

	/*
	 * Cache RF_CHNLBW after RF calibration has settled, force 20MHz bits
	 * [11:10] = 0b11 and clear LCSTART (bit 15), matching Linux hw.c:1346.
	 */
	rs->rf_chnlbw[0] = rtwn_rf_read(sc, 0, R92C_RF_CHNLBW);
	rs->rf_chnlbw[1] = rtwn_rf_read(sc, 1, R92C_RF_CHNLBW);
	rs->rf_chnlbw[0] = (rs->rf_chnlbw[0] & 0xffff73ff) | 0x00000c00;
	rtwn_rf_write(sc, 0, R92C_RF_CHNLBW, rs->rf_chnlbw[0]);
	rtwn_rf_write(sc, 1, R92C_RF_CHNLBW, rs->rf_chnlbw[0]);

	/* Turn CCK and OFDM blocks on. */
	rtwn_bb_setbits(sc, R92C_FPGA0_RFMOD, 0,
	    R92C_RFMOD_CCK_EN | R92C_RFMOD_OFDM_EN);

	/* Required by RTL8192EE hardware for RX sensitivity (Linux hw.c:1367). */
	rtwn_rf_write(sc, 0, 0xb1, 0x54418);
}

void
r92ee_init_intr(struct rtwn_softc *sc)
{

	/* Disable interrupts until r92ee_start_xfers(). */
	rtwn_write_4(sc, R92EE_HIMR, 0);
	rtwn_write_4(sc, R92EE_HIMRE, 0);
	rtwn_write_4(sc, R92EE_HISR, 0xffffffff);
	rtwn_write_4(sc, R92EE_HISRE, 0xffffffff);
}

void
r92ee_init_edca(struct rtwn_softc *sc)
{

	/* Set SIFS / Spec SIFS / Fast EDCA (mirrors Linux _rtl92ee_hw_configure). */
	rtwn_write_2(sc, R92C_SPEC_SIFS, 0x100a);
	rtwn_write_2(sc, R92C_MAC_SPEC_SIFS, 0x100a);
	rtwn_write_2(sc, R92C_SIFS_CCK, 0x100a);
	rtwn_write_2(sc, R92C_SIFS_OFDM, 0x100a);

	/* Initialize EDCA parameters for VO/VI/BE/BK. */
	rtwn_write_4(sc, R92C_EDCA_VO_PARAM, 0x002fa226);
	rtwn_write_4(sc, R92C_EDCA_VI_PARAM, 0x005ea328);
	rtwn_write_4(sc, R92C_EDCA_BE_PARAM, 0x005ea42b);
	rtwn_write_4(sc, R92C_EDCA_BK_PARAM, 0x0000a44f);
	rtwn_write_4(sc, R92C_FAST_EDCA_CTRL, 0x03086666);
}

void
r92ee_init_ampdu(struct rtwn_softc *sc)
{

	rtwn_write_1(sc, R92C_AGGR_BREAK_TIME, 0x16);
	rtwn_write_2(sc, R92EE_MAX_AGGR_NUM, 0x1717);
	rtwn_write_1(sc, R92EE_RX_PKT_LIMIT, 0x20);
}

void
r92ee_set_chan(struct rtwn_softc *sc, struct ieee80211_channel *c)
{

	r92e_set_chan(sc, c);

	/*
	 * RTL8192E quirk (Linux commit c6015bf3ff1ff / FreeBSD PR 247528):
	 * ensure MGT and HIGH TX queues are never left paused after channel
	 * switch / RF init, while preserving AC/BCN pause bits managed by
	 * rtwn_newstate() / rtwn_scan_start().
	 */
	rtwn_setbits_1(sc, R92C_TXPAUSE,
	    R92C_TX_QUEUE_MGT | R92C_TX_QUEUE_HIGH, 0);
}

void
r92ee_post_init(struct rtwn_softc *sc)
{
	struct r92ee_pci_softc *pc = R92EE_PCI_SOFTC(sc);
	struct r92e_softc *rs = sc->sc_priv;
	uint32_t tmp;

	/* Ensure RF path A reg 0xB1 = 0x54418 (Linux rtl92ee_hw_init). */
	rtwn_rf_write(sc, 0, 0xb1, 0x54418);

	/* Perform 2T2R IQ calibration (Linux rtl92ee_phy_iq_calibrate). */
	r92ee_iq_calib(sc);

	/*
	 * Apply PA bias from physical EFUSE 0x1FA (Linux rtl92ee_hw_init:1400).
	 * Without this on cards whose EFUSE bits [1:0] are 0, TX PA bias is
	 * unconfigured.
	 */
	if (!(pc->pa_setting & 0x01)) {
		rtwn_rf_setbits(sc, 0, 0x15, 0x0f, 0x05);
		RTWN_DPRINTF(sc, RTWN_DEBUG_RESET, "%s: PA BIAS path A\n",
		    __func__);
	}
	if (!(pc->pa_setting & 0x02) && sc->ntxchains > 1) {
		rtwn_rf_setbits(sc, 1, 0x15, 0x0f, 0x05);
		RTWN_DPRINTF(sc, RTWN_DEBUG_RESET, "%s: PA BIAS path B\n",
		    __func__);
	}

	/* Fix LDPC RX hang issue (Linux rtl92ee_hw_init). */
	tmp = rtwn_read_4(sc, R92EE_SYS_SWR_CTRL1);
	rtwn_write_1(sc, R92EE_SYS_SWR_CTRL2, 0x75);
	tmp = (tmp & 0xfff00fff) | (0x7e << 12);
	rtwn_write_4(sc, R92EE_SYS_SWR_CTRL1, tmp);

	/* Report TX status from hardware for rate adaptive. */
	rtwn_write_1(sc, R92C_FWHW_TXQ_CTRL + 1, 0x1f);

	/* Setup RTS BW equal to data BW (matches r92eu_post_init). */
	rtwn_setbits_1(sc, R92C_QUEUE_CTRL, 0x08, 0);

	/* Misc MAC settings from Linux rtl92ee_hw_init / _rtl92ee_hw_configure. */
	rtwn_write_1(sc, R92C_BCN_MAX_ERR, 0xff);
	rtwn_write_1(sc, 0x4c7, 0x80);
	rtwn_write_4(sc, 0x4fc, 0x00000000);
	rtwn_write_1(sc, R92C_NAV_UPPER, (30000 + 127) / 128);

	/* Perform LC calibration. */
	rtwn_lc_calib(sc);

	/*
	 * Explicitly unpause all TX queues after init/calibration.
	 * r92ee_power_off() sets R92C_TXPAUSE = 0xff, and rtwn_init() never
	 * clears it before reaching IEEE80211_S_RUN, which otherwise blocks
	 * management TX (Auth/Assoc) while DMA still signals MGNTDOK.
	 */
	rtwn_write_1(sc, R92C_TXPAUSE, 0x00);

	RTWN_DPRINTF(sc, RTWN_DEBUG_RESET,
	    "%s: pa_efuse=0x%02x board=0x%x chnlbw0=0x%05x tcr=0x%08x "
	    "rfA(00=%05x 15=%05x 18=%05x b1=%05x b2=%05x b6=%05x) "
	    "rfB(00=%05x 15=%05x 18=%05x)\n",
	    __func__, pc->pa_setting, pc->board_type, rs->rf_chnlbw[0],
	    rtwn_read_4(sc, R92C_TCR),
	    rtwn_rf_read(sc, 0, 0x00), rtwn_rf_read(sc, 0, 0x15),
	    rtwn_rf_read(sc, 0, 0x18), rtwn_rf_read(sc, 0, 0xb1),
	    rtwn_rf_read(sc, 0, 0xb2), rtwn_rf_read(sc, 0, 0xb6),
	    rtwn_rf_read(sc, 1, 0x00), rtwn_rf_read(sc, 1, 0x15),
	    rtwn_rf_read(sc, 1, 0x18));

#ifndef RTWN_WITHOUT_UCODE
	if (sc->sc_flags & RTWN_FW_LOADED) {
		if (sc->sc_ratectl_sysctl == RTWN_RATECTL_FW)
			sc->sc_ratectl = RTWN_RATECTL_NET80211;
		else
			sc->sc_ratectl = sc->sc_ratectl_sysctl;
	} else
#endif
		sc->sc_ratectl = RTWN_RATECTL_NONE;
}

/*
 * Read physical EFUSE byte 0x1FA (PA bias flags) while EFUSE access is active.
 */
void
r92ee_efuse_postread(struct rtwn_softc *sc)
{
	struct r92ee_pci_softc *pc = R92EE_PCI_SOFTC(sc);

	sc->next_rom_addr = 0x1fa;
	if (rtwn_efuse_read_next(sc, &pc->pa_setting) != 0)
		pc->pa_setting = 0xff;
	RTWN_DPRINTF(sc, RTWN_DEBUG_ROM, "%s: EFUSE[0x1fa]=0x%02x\n",
	    __func__, pc->pa_setting);
}

/*
 * Parse RTL8192EE EFUSE/ROM.
 * Reuses r92e_parse_rom() for TX power/crystalcap/thermal_meter, then
 * overrides the MAC address using the PCIe offset (0xD0 instead of USB 0xD7).
 */
void
r92ee_parse_rom(struct rtwn_softc *sc, uint8_t *buf)
{
	struct r92ee_pci_softc *pc = R92EE_PCI_SOFTC(sc);

	_Static_assert(R92EE_EEPROM_MAC_ADDR + IEEE80211_ADDR_LEN <=
	    R92E_EFUSE_MAP_LEN, "R92EE_EEPROM_MAC_ADDR exceeds EFUSE map");

	r92e_parse_rom(sc, buf);
	pc->board_type = (buf[0xc1] == 0xff) ? 0 : ((buf[0xc1] & 0xe0) >> 5);
	IEEE80211_ADDR_COPY(sc->sc_ic.ic_macaddr, buf + R92EE_EEPROM_MAC_ADDR);
}
