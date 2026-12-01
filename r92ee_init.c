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

#include <dev/rtwn/rtl8192c/r92c.h>
#include <dev/rtwn/rtl8192e/r92e.h>
#include <dev/rtwn/rtl8192e/r92e_var.h>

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

	/* Set TX Configuration Register (CFENDFORM | BIT(15)). */
	rtwn_write_4(sc, R92C_TCR, pc->tcr);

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
}

int
r92ee_set_page_size(struct rtwn_softc *sc)
{

	/* RX page size 128B (0x1), TX page size 256B (0x3) -> 0x31. */
	return (rtwn_write_1(sc, R92C_PBP, 0x31));
}

/*
 * Initialize RTL8192EE Baseband without touching USB-specific SYS_FUNC_EN bits.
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

	/* Write crystal cap from EFUSE. */
	val = rs->crystalcap & 0x3f;
	reg = rtwn_bb_read(sc, R92E_AFE_XTAL_CTRL);
	rtwn_bb_write(sc, R92E_AFE_XTAL_CTRL,
	    RW(reg, R92E_AFE_XTAL_CTRL_ADDR, val | (val << 6)));
	rtwn_bb_write(sc, R92C_AFE_XTAL_CTRL, 0x000f81fb);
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
r92ee_post_init(struct rtwn_softc *sc)
{
	uint32_t tmp;

	/*
	 * Required by RTL8192EE hardware: without RF path A reg 0xB1 = 0x54418,
	 * RX sensitivity is severely degraded (Linux rtl92ee_hw_init).
	 */
	rtwn_rf_write(sc, 0, 0xb1, 0x54418);

	/* Fix LDPC RX hang issue (Linux rtl92ee_hw_init). */
	tmp = rtwn_read_4(sc, R92EE_SYS_SWR_CTRL1);
	rtwn_write_1(sc, R92EE_SYS_SWR_CTRL2, 0x75);
	tmp = (tmp & 0xfff00fff) | (0x7e << 12);
	rtwn_write_4(sc, R92EE_SYS_SWR_CTRL1, tmp);

	/* Report TX status from hardware for rate adaptive. */
	rtwn_write_1(sc, R92C_FWHW_TXQ_CTRL + 1, 0x1f);

	/* Misc MAC settings from Linux rtl92ee_hw_init / _rtl92ee_hw_configure. */
	rtwn_write_1(sc, 0x4c7, 0x80);
	rtwn_write_4(sc, 0x4fc, 0x00000000);
	rtwn_write_1(sc, R92C_NAV_UPPER, (30000 + 127) / 128);

	/* Perform LC calibration. */
	rtwn_lc_calib(sc);
}

/*
 * Parse RTL8192EE EFUSE/ROM.
 * Reuses r92e_parse_rom() for TX power/crystalcap/thermal_meter, then
 * overrides the MAC address using the PCIe offset (0xD0 instead of USB 0xD7).
 */
void
r92ee_parse_rom(struct rtwn_softc *sc, uint8_t *buf)
{

	_Static_assert(R92EE_EEPROM_MAC_ADDR + IEEE80211_ADDR_LEN <=
	    R92E_EFUSE_MAP_LEN, "R92EE_EEPROM_MAC_ADDR exceeds EFUSE map");

	r92e_parse_rom(sc, buf);
	IEEE80211_ADDR_COPY(sc->sc_ic.ic_macaddr, buf + R92EE_EEPROM_MAC_ADDR);
}
