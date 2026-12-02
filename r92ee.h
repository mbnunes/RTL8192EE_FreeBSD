/*-
 * SPDX-License-Identifier: BSD-2-Clause
 *
 * Copyright (c) 2026
 * Prototypes and constants for RTL8192EE PCIe rtwn driver.
 */

#ifndef R92EE_H
#define R92EE_H

struct rtwn_softc;
struct r92ee_pci_softc;
struct r92ee_rx_bd;
struct ieee80211_channel;
struct ieee80211_node;
struct mbuf;

/* RTL8192EE PCIe queue page allocation (matches Linux rtl8192ee REG_RQPN 0x80E60808). */
#define R92EE_TX_PAGE_COUNT		246	/* txpktbuf_bndy = page_count + 1 = 0xF7 */
#define R92EE_PUBQ_NPAGES		230	/* 0xE6 */
#define R92EE_HPQ_NPAGES		8	/* 0x08 */
#define R92EE_NPQ_NPAGES		0	/* 0x00 */
#define R92EE_LPQ_NPAGES		8	/* 0x08 */

/* r92ee_attach.c */
int		r92ee_pci_write_1(struct rtwn_softc *, uint16_t, uint8_t);
int		r92ee_pci_write_2(struct rtwn_softc *, uint16_t, uint16_t);
int		r92ee_pci_write_4(struct rtwn_softc *, uint16_t, uint32_t);
uint8_t		r92ee_pci_read_1(struct rtwn_softc *, uint16_t);
uint16_t	r92ee_pci_read_2(struct rtwn_softc *, uint16_t);
uint32_t	r92ee_pci_read_4(struct rtwn_softc *, uint16_t);
void		r92ee_pci_delay(struct rtwn_softc *, int);
void		r92ee_dma_map_addr(void *, bus_dma_segment_t *, int, int);

/* r92ee_init.c */
int		r92ee_power_on(struct rtwn_softc *);
void		r92ee_power_off(struct rtwn_softc *);
uint32_t	r92ee_rf_read(struct rtwn_softc *, int, uint8_t);
void		r92ee_rf_write(struct rtwn_softc *, int, uint8_t, uint32_t);
void		r92ee_init_bb(struct rtwn_softc *);
void		r92ee_init_rf(struct rtwn_softc *);
void		r92ee_init_intr(struct rtwn_softc *);
void		r92ee_init_edca(struct rtwn_softc *);
void		r92ee_init_ampdu(struct rtwn_softc *);
void		r92ee_post_init(struct rtwn_softc *);
void		r92ee_efuse_postread(struct rtwn_softc *);
void		r92ee_parse_rom(struct rtwn_softc *, uint8_t *);
void		r92ee_set_desc_addr(struct rtwn_softc *);
int		r92ee_set_page_size(struct rtwn_softc *);
int		r92ee_init_bcnq1_boundary(struct rtwn_softc *);
void		r92ee_set_chan(struct rtwn_softc *,
		    struct ieee80211_channel *);

/* r92ee_calib.c */
void		r92ee_iq_calib(struct rtwn_softc *);

/* r92ee_tx.c */
uint16_t	r92ee_txbd_idx_reg(int);
int		r92ee_tx_start(struct rtwn_softc *, struct ieee80211_node *,
		    struct mbuf *, uint8_t *, uint8_t, int);
void		r92ee_dump_tx_desc(struct rtwn_softc *, const void *);

/* r92ee_rx.c */
void		r92ee_setup_rx_bd(struct r92ee_rx_bd *, bus_addr_t, size_t);
int		r92ee_classify_intr(struct rtwn_softc *, void *, int);
void		r92ee_enable_intr(struct r92ee_pci_softc *);
void		r92ee_start_xfers(struct rtwn_softc *);
void		r92ee_intr(void *);

#endif	/* R92EE_H */
