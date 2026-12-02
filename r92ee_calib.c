/*-
 * SPDX-License-Identifier: BSD-2-Clause
 *
 * Copyright (c) 2026
 * RTL8192EE 2T2R IQ calibration (ported from Linux rtlwifi/rtl8192ee/phy.c).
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

#include <net/if.h>
#include <net/ethernet.h>
#include <net/if_media.h>

#include <net80211/ieee80211_var.h>
#include <net80211/ieee80211_radiotap.h>

#include <dev/rtwn/if_rtwnreg.h>
#include <dev/rtwn/if_rtwnvar.h>
#include <dev/rtwn/if_rtwn_debug.h>

#include "r92ee.h"
#include "r92ee_reg.h"
#include "r92ee_var.h"

#define R92EE_IQK_ADDA_REG_NUM		16
#define R92EE_IQK_MAC_REG_NUM		4
#define R92EE_IQK_BB_REG_NUM		9
#define R92EE_IQK_DELAY_US		10000	/* 10ms */
#define R92EE_IQK_MAX_TOLERANCE		5

static void
r92ee_iqk_save_bb(struct rtwn_softc *sc, const uint16_t *regs,
    uint32_t *backup, int count)
{
	int i;

	for (i = 0; i < count; i++)
		backup[i] = rtwn_bb_read(sc, regs[i]);
}

static void
r92ee_iqk_reload_bb(struct rtwn_softc *sc, const uint16_t *regs,
    const uint32_t *backup, int count)
{
	int i;

	for (i = 0; i < count; i++)
		rtwn_bb_write(sc, regs[i], backup[i]);
}

static void
r92ee_iqk_save_mac(struct rtwn_softc *sc, const uint16_t *regs,
    uint32_t *backup)
{
	int i;

	for (i = 0; i < R92EE_IQK_MAC_REG_NUM - 1; i++)
		backup[i] = rtwn_read_1(sc, regs[i]);
	backup[i] = rtwn_read_4(sc, regs[i]);
}

static void
r92ee_iqk_reload_mac(struct rtwn_softc *sc, const uint16_t *regs,
    const uint32_t *backup)
{
	int i;

	for (i = 0; i < R92EE_IQK_MAC_REG_NUM - 1; i++)
		rtwn_write_1(sc, regs[i], (uint8_t)backup[i]);
	rtwn_write_4(sc, regs[i], backup[i]);
}

static void
r92ee_iqk_adda_on(struct rtwn_softc *sc, const uint16_t *regs)
{
	int i;

	for (i = 0; i < R92EE_IQK_ADDA_REG_NUM; i++)
		rtwn_bb_write(sc, regs[i], 0x0fc01616);
}

static uint8_t
r92ee_iqk_path_a_tx(struct rtwn_softc *sc)
{
	uint32_t reg_eac, reg_e94, reg_e9c;

	rtwn_bb_write(sc, 0xe28, 0x00000000);
	rtwn_rf_write(sc, 0, 0xdf, 0x00180);
	rtwn_bb_write(sc, 0xe28, 0x80800000);

	rtwn_bb_write(sc, 0xe30, 0x18008c1c);
	rtwn_bb_write(sc, 0xe34, 0x38008c1c);
	rtwn_bb_write(sc, 0xe50, 0x38008c1c);
	rtwn_bb_write(sc, 0xe54, 0x38008c1c);

	rtwn_bb_write(sc, 0xe38, 0x82140303);
	rtwn_bb_write(sc, 0xe3c, 0x68160000);

	rtwn_bb_write(sc, 0xe4c, 0x00462911);

	rtwn_bb_write(sc, 0xe48, 0xf9000000);
	rtwn_bb_write(sc, 0xe48, 0xf8000000);
	rtwn_delay(sc, R92EE_IQK_DELAY_US);

	reg_eac = rtwn_bb_read(sc, 0xeac);
	reg_e94 = rtwn_bb_read(sc, 0xe94);
	reg_e9c = rtwn_bb_read(sc, 0xe9c);

	if (!(reg_eac & (1U << 28)) &&
	    (((reg_e94 & 0x03ff0000) >> 16) != 0x142) &&
	    (((reg_e9c & 0x03ff0000) >> 16) != 0x042))
		return (0x01);

	return (0x00);
}

static uint8_t
r92ee_iqk_path_a_rx(struct rtwn_softc *sc)
{
	uint32_t reg_eac, reg_e94, reg_e9c, reg_ea4, tmp;
	uint8_t result = 0x00;

	/* Step 1: TXIMR */
	rtwn_bb_write(sc, 0xe28, 0x00000000);
	rtwn_rf_write(sc, 0, 0xef, 0x800a0);
	rtwn_rf_write(sc, 0, 0x30, 0x30000);
	rtwn_rf_write(sc, 0, 0x31, 0x0000f);
	rtwn_rf_write(sc, 0, 0x32, 0xf117b);

	rtwn_rf_write(sc, 0, 0xdf, 0x00980);
	rtwn_rf_write(sc, 0, 0x56, 0x51000);

	rtwn_bb_write(sc, 0xe28, 0x80800000);
	rtwn_bb_write(sc, 0xe40, 0x01007c00);
	rtwn_bb_write(sc, 0xe44, 0x01004800);

	rtwn_bb_write(sc, 0xe30, 0x18008c1c);
	rtwn_bb_write(sc, 0xe34, 0x38008c1c);
	rtwn_bb_write(sc, 0xe50, 0x38008c1c);
	rtwn_bb_write(sc, 0xe54, 0x38008c1c);

	rtwn_bb_write(sc, 0xe38, 0x82160c1f);
	rtwn_bb_write(sc, 0xe3c, 0x68160c1f);

	rtwn_bb_write(sc, 0xe4c, 0x0046a911);
	rtwn_bb_write(sc, 0xe48, 0xfa000000);
	rtwn_bb_write(sc, 0xe48, 0xf8000000);
	rtwn_delay(sc, R92EE_IQK_DELAY_US);

	reg_eac = rtwn_bb_read(sc, 0xeac);
	reg_e94 = rtwn_bb_read(sc, 0xe94);
	reg_e9c = rtwn_bb_read(sc, 0xe9c);

	if (!(reg_eac & (1U << 28)) &&
	    (((reg_e94 & 0x03ff0000) >> 16) != 0x142) &&
	    (((reg_e9c & 0x03ff0000) >> 16) != 0x042)) {
		result |= 0x01;
	} else {
		rtwn_bb_write(sc, 0xe28, 0x00000000);
		rtwn_rf_write(sc, 0, 0xdf, 0x00180);
		return (result);
	}

	tmp = 0x80007c00 | (reg_e94 & 0x03ff0000) |
	    ((reg_e9c & 0x03ff0000) >> 16);
	rtwn_bb_write(sc, 0xe40, tmp);

	/* Step 2: RX IQK */
	rtwn_bb_write(sc, 0xe28, 0x00000000);
	rtwn_rf_write(sc, 0, 0xef, 0x800a0);
	rtwn_rf_write(sc, 0, 0x30, 0x30000);
	rtwn_rf_write(sc, 0, 0x31, 0x0000f);
	rtwn_rf_write(sc, 0, 0x32, 0xf7ffa);

	rtwn_rf_write(sc, 0, 0xdf, 0x00980);
	rtwn_rf_write(sc, 0, 0x56, 0x51000);

	rtwn_bb_write(sc, 0xe28, 0x80800000);
	rtwn_bb_write(sc, 0xe44, 0x01004800);

	rtwn_bb_write(sc, 0xe30, 0x38008c1c);
	rtwn_bb_write(sc, 0xe34, 0x18008c1c);
	rtwn_bb_write(sc, 0xe50, 0x38008c1c);
	rtwn_bb_write(sc, 0xe54, 0x38008c1c);

	rtwn_bb_write(sc, 0xe38, 0x82160c1f);
	rtwn_bb_write(sc, 0xe3c, 0x28160c1f);

	rtwn_bb_write(sc, 0xe4c, 0x0046a891);
	rtwn_bb_write(sc, 0xe48, 0xfa000000);
	rtwn_bb_write(sc, 0xe48, 0xf8000000);
	rtwn_delay(sc, R92EE_IQK_DELAY_US);

	reg_eac = rtwn_bb_read(sc, 0xeac);
	reg_ea4 = rtwn_bb_read(sc, 0xea4);

	rtwn_bb_write(sc, 0xe28, 0x00000000);
	rtwn_rf_write(sc, 0, 0xdf, 0x00180);

	if (!(reg_eac & (1U << 27)) &&
	    (((reg_ea4 & 0x03ff0000) >> 16) != 0x132) &&
	    (((reg_eac & 0x03ff0000) >> 16) != 0x036))
		result |= 0x02;

	return (result);
}

static uint8_t
r92ee_iqk_path_b_tx(struct rtwn_softc *sc)
{
	uint32_t reg_eac, reg_eb4, reg_ebc;

	rtwn_bb_write(sc, 0xe28, 0x00000000);
	rtwn_rf_write(sc, 1, 0xdf, 0x00180);
	rtwn_bb_write(sc, 0xe28, 0x80800000);

	rtwn_bb_write(sc, 0xe28, 0x00000000);
	rtwn_bb_write(sc, 0xe28, 0x80800000);

	rtwn_bb_write(sc, 0xe30, 0x38008c1c);
	rtwn_bb_write(sc, 0xe34, 0x38008c1c);
	rtwn_bb_write(sc, 0xe50, 0x18008c1c);
	rtwn_bb_write(sc, 0xe54, 0x38008c1c);

	rtwn_bb_write(sc, 0xe58, 0x821403e2);
	rtwn_bb_write(sc, 0xe5c, 0x68160000);

	rtwn_bb_write(sc, 0xe4c, 0x00462911);

	rtwn_bb_write(sc, 0xe48, 0xfa000000);
	rtwn_bb_write(sc, 0xe48, 0xf8000000);
	rtwn_delay(sc, R92EE_IQK_DELAY_US);

	reg_eac = rtwn_bb_read(sc, 0xeac);
	reg_eb4 = rtwn_bb_read(sc, 0xeb4);
	reg_ebc = rtwn_bb_read(sc, 0xebc);

	if (!(reg_eac & (1U << 31)) &&
	    (((reg_eb4 & 0x03ff0000) >> 16) != 0x142) &&
	    (((reg_ebc & 0x03ff0000) >> 16) != 0x042))
		return (0x01);

	return (0x00);
}

static uint8_t
r92ee_iqk_path_b_rx(struct rtwn_softc *sc)
{
	uint32_t reg_eac, reg_eb4, reg_ebc, reg_ec4, reg_ecc, tmp;
	uint8_t result = 0x00;

	/* Step 1: TXIMR */
	rtwn_bb_write(sc, 0xe28, 0x00000000);
	rtwn_rf_write(sc, 1, 0xef, 0x800a0);
	rtwn_rf_write(sc, 1, 0x30, 0x30000);
	rtwn_rf_write(sc, 1, 0x31, 0x0000f);
	rtwn_rf_write(sc, 1, 0x32, 0xf117b);

	rtwn_rf_write(sc, 1, 0xdf, 0x00980);
	rtwn_rf_write(sc, 1, 0x56, 0x51000);

	rtwn_bb_write(sc, 0xe28, 0x80800000);
	rtwn_bb_write(sc, 0xe40, 0x01007c00);
	rtwn_bb_write(sc, 0xe44, 0x01004800);

	rtwn_bb_write(sc, 0xe30, 0x38008c1c);
	rtwn_bb_write(sc, 0xe34, 0x38008c1c);
	rtwn_bb_write(sc, 0xe50, 0x18008c1c);
	rtwn_bb_write(sc, 0xe54, 0x38008c1c);

	rtwn_bb_write(sc, 0xe58, 0x82160c1f);
	rtwn_bb_write(sc, 0xe5c, 0x68160c1f);

	rtwn_bb_write(sc, 0xe4c, 0x0046a911);
	rtwn_bb_write(sc, 0xe48, 0xfa000000);
	rtwn_bb_write(sc, 0xe48, 0xf8000000);
	rtwn_delay(sc, R92EE_IQK_DELAY_US);

	reg_eac = rtwn_bb_read(sc, 0xeac);
	reg_eb4 = rtwn_bb_read(sc, 0xeb4);
	reg_ebc = rtwn_bb_read(sc, 0xebc);

	if (!(reg_eac & (1U << 31)) &&
	    (((reg_eb4 & 0x03ff0000) >> 16) != 0x142) &&
	    (((reg_ebc & 0x03ff0000) >> 16) != 0x042)) {
		result |= 0x01;
	} else {
		rtwn_bb_write(sc, 0xe28, 0x00000000);
		rtwn_rf_write(sc, 1, 0xdf, 0x00180);
		return (result);
	}

	tmp = 0x80007c00 | (reg_eb4 & 0x03ff0000) |
	    ((reg_ebc & 0x03ff0000) >> 16);
	rtwn_bb_write(sc, 0xe40, tmp);

	/* Step 2: RX IQK */
	rtwn_bb_write(sc, 0xe28, 0x00000000);
	rtwn_rf_write(sc, 1, 0xef, 0x800a0);
	rtwn_rf_write(sc, 1, 0x30, 0x30000);
	rtwn_rf_write(sc, 1, 0x31, 0x0000f);
	rtwn_rf_write(sc, 1, 0x32, 0xf7ffa);

	rtwn_rf_write(sc, 1, 0xdf, 0x00980);
	rtwn_rf_write(sc, 1, 0x56, 0x51000);

	rtwn_bb_write(sc, 0xe28, 0x80800000);
	rtwn_bb_write(sc, 0xe44, 0x01004800);

	rtwn_bb_write(sc, 0xe30, 0x38008c1c);
	rtwn_bb_write(sc, 0xe34, 0x38008c1c);
	rtwn_bb_write(sc, 0xe50, 0x38008c1c);
	rtwn_bb_write(sc, 0xe54, 0x18008c1c);

	rtwn_bb_write(sc, 0xe58, 0x82160c1f);
	rtwn_bb_write(sc, 0xe5c, 0x28160c1f);

	rtwn_bb_write(sc, 0xe4c, 0x0046a891);
	rtwn_bb_write(sc, 0xe48, 0xfa000000);
	rtwn_bb_write(sc, 0xe48, 0xf8000000);
	rtwn_delay(sc, R92EE_IQK_DELAY_US);

	reg_eac = rtwn_bb_read(sc, 0xeac);
	reg_ec4 = rtwn_bb_read(sc, 0xec4);
	reg_ecc = rtwn_bb_read(sc, 0xecc);

	rtwn_bb_write(sc, 0xe28, 0x00000000);
	rtwn_rf_write(sc, 1, 0xdf, 0x00180);

	if (!(reg_eac & (1U << 30)) &&
	    (((reg_ec4 & 0x03ff0000) >> 16) != 0x132) &&
	    (((reg_ecc & 0x03ff0000) >> 16) != 0x036))
		result |= 0x02;

	return (result);
}

static void
r92ee_iqk_fill_matrix(struct rtwn_softc *sc, int chain, int iqk_ok,
    int32_t result[][8], int cand, int txonly)
{
	uint32_t oldval, tx_a, reg;
	int32_t x, y, tx_c;
	int base = chain * 4;

	if (cand == 0xff || !iqk_ok)
		return;

	if (chain == 0)
		oldval = (rtwn_bb_read(sc, 0xc80) >> 22) & 0x3ff;
	else
		oldval = (rtwn_bb_read(sc, 0xc88) >> 22) & 0x3ff;

	x = result[cand][base + 0];
	if (x & 0x200)
		x |= (int32_t)0xfffffc00;
	tx_a = (uint32_t)((x * (int32_t)oldval) >> 8);

	y = result[cand][base + 1];
	if (y & 0x200)
		y |= (int32_t)0xfffffc00;
	tx_c = (y * (int32_t)oldval) >> 8;

	if (chain == 0) {
		rtwn_bb_setbits(sc, 0xc80, 0x000003ff, tx_a & 0x3ff);
		rtwn_bb_setbits(sc, 0xc4c, 0x80000000,
		    (((x * (int32_t)oldval) >> 7) & 0x1) ? 0x80000000 : 0);
		rtwn_bb_setbits(sc, 0xc94, 0xf0000000,
		    ((uint32_t)(tx_c & 0x3c0)) << 22);
		rtwn_bb_setbits(sc, 0xc80, 0x003f0000,
		    ((uint32_t)(tx_c & 0x3f)) << 16);
		rtwn_bb_setbits(sc, 0xc4c, 0x20000000,
		    (((y * (int32_t)oldval) >> 7) & 0x1) ? 0x20000000 : 0);

		if (txonly)
			return;

		reg = (uint32_t)result[cand][2] & 0x3ff;
		rtwn_bb_setbits(sc, 0xc14, 0x000003ff, reg);
		reg = (uint32_t)result[cand][3] & 0x3f;
		rtwn_bb_setbits(sc, 0xc14, 0x0000fc00, reg << 10);
		reg = ((uint32_t)result[cand][3] >> 6) & 0xf;
		rtwn_bb_setbits(sc, 0xca0, 0xf0000000, reg << 28);
	} else {
		rtwn_bb_setbits(sc, 0xc88, 0x000003ff, tx_a & 0x3ff);
		rtwn_bb_setbits(sc, 0xc4c, 0x08000000,
		    (((x * (int32_t)oldval) >> 7) & 0x1) ? 0x08000000 : 0);
		rtwn_bb_setbits(sc, 0xc9c, 0xf0000000,
		    ((uint32_t)(tx_c & 0x3c0)) << 22);
		rtwn_bb_setbits(sc, 0xc88, 0x003f0000,
		    ((uint32_t)(tx_c & 0x3f)) << 16);
		rtwn_bb_setbits(sc, 0xc4c, 0x02000000,
		    (((y * (int32_t)oldval) >> 7) & 0x1) ? 0x02000000 : 0);

		if (txonly)
			return;

		reg = (uint32_t)result[cand][6] & 0x3ff;
		rtwn_bb_setbits(sc, 0xc1c, 0x000003ff, reg);
		reg = (uint32_t)result[cand][7] & 0x3f;
		rtwn_bb_setbits(sc, 0xc1c, 0x0000fc00, reg << 10);
		reg = ((uint32_t)result[cand][7] >> 6) & 0xf;
		rtwn_bb_setbits(sc, 0xc78, 0xf0000000, reg << 28);
	}
}

static int
r92ee_iqk_compare(int32_t result[][8], int c1, int c2)
{
	uint32_t diff, sim_bmap = 0;
	int32_t t1, t2;
	int i, j, final_cand[2] = { 0xff, 0xff }, ret = 1;

	for (i = 0; i < 8; i++) {
		if (i == 1 || i == 3 || i == 5 || i == 7) {
			t1 = (result[c1][i] & 0x200) ?
			    (result[c1][i] | (int32_t)0xfffffc00) : result[c1][i];
			t2 = (result[c2][i] & 0x200) ?
			    (result[c2][i] | (int32_t)0xfffffc00) : result[c2][i];
		} else {
			t1 = result[c1][i];
			t2 = result[c2][i];
		}
		diff = (uint32_t)((t1 > t2) ? (t1 - t2) : (t2 - t1));
		if (diff > R92EE_IQK_MAX_TOLERANCE) {
			if ((i == 2 || i == 6) && sim_bmap == 0) {
				if (result[c1][i] + result[c1][i + 1] == 0)
					final_cand[i / 4] = c2;
				else if (result[c2][i] + result[c2][i + 1] == 0)
					final_cand[i / 4] = c1;
				else
					sim_bmap |= (1U << i);
			} else {
				sim_bmap |= (1U << i);
			}
		}
	}

	if (sim_bmap == 0) {
		for (i = 0; i < 2; i++) {
			if (final_cand[i] != 0xff) {
				for (j = i * 4; j < (i + 1) * 4 - 2; j++)
					result[3][j] = result[final_cand[i]][j];
				ret = 0;
			}
		}
		return (ret);
	}
	if (!(sim_bmap & 0x03)) {
		result[3][0] = result[c1][0];
		result[3][1] = result[c1][1];
	}
	if (!(sim_bmap & 0x0c)) {
		result[3][2] = result[c1][2];
		result[3][3] = result[c1][3];
	}
	if (!(sim_bmap & 0x30)) {
		result[3][4] = result[c1][4];
		result[3][5] = result[c1][5];
	}
	if (!(sim_bmap & 0xc0)) {
		result[3][6] = result[c1][6];
		result[3][7] = result[c1][7];
	}
	return (0);
}

static void
r92ee_iqk_run(struct rtwn_softc *sc, int32_t result[][8], int t,
    uint32_t *adda_bak, uint32_t *mac_bak, uint32_t *bb_bak)
{
	static const uint16_t adda_reg[R92EE_IQK_ADDA_REG_NUM] = {
		0x85c, 0xe6c, 0xe70, 0xe74,
		0xe78, 0xe7c, 0xe80, 0xe84,
		0xe88, 0xe8c, 0xed0, 0xed4,
		0xed8, 0xedc, 0xee0, 0xeec
	};
	static const uint16_t mac_reg[R92EE_IQK_MAC_REG_NUM] = {
		0x522, 0x550, 0x551, 0x040
	};
	static const uint16_t bb_reg[R92EE_IQK_BB_REG_NUM] = {
		0xc04, 0xc08, 0x874, 0xb68, 0xb6c,
		0x870, 0x860, 0x864, 0x800
	};
	uint8_t tmp_c50, tmp_c58, patha_ok = 0, pathb_ok = 0;
	int i;

	tmp_c50 = (uint8_t)(rtwn_bb_read(sc, 0xc50) & 0xff);
	tmp_c58 = (uint8_t)(rtwn_bb_read(sc, 0xc58) & 0xff);

	if (t == 0) {
		r92ee_iqk_save_bb(sc, adda_reg, adda_bak, R92EE_IQK_ADDA_REG_NUM);
		r92ee_iqk_save_mac(sc, mac_reg, mac_bak);
		r92ee_iqk_save_bb(sc, bb_reg, bb_bak, R92EE_IQK_BB_REG_NUM);
	}

	r92ee_iqk_adda_on(sc, adda_reg);

	/* BB setting for IQK. */
	rtwn_bb_setbits(sc, 0x800, (1U << 24), 0);
	rtwn_bb_write(sc, 0xc04, 0x03a05600);
	rtwn_bb_write(sc, 0xc08, 0x000800e4);
	rtwn_bb_write(sc, 0x874, 0x22208200);

	rtwn_bb_setbits(sc, 0x870, 0, (1U << 10) | (1U << 26));
	rtwn_bb_setbits(sc, 0x860, 0, (1U << 10));
	rtwn_bb_setbits(sc, 0x864, 0, (1U << 10));

	/* Pause all TX queues during IQK. */
	rtwn_write_1(sc, R92C_TXPAUSE, 0xff);

	/* Enter IQK mode. */
	rtwn_bb_write(sc, 0xe28, 0x80800000);
	rtwn_bb_write(sc, 0xe40, 0x01007c00);
	rtwn_bb_write(sc, 0xe44, 0x01004800);

	/* Path A TX IQK */
	for (i = 0; i < 2; i++) {
		patha_ok = r92ee_iqk_path_a_tx(sc);
		if (patha_ok == 0x01) {
			result[t][0] = (rtwn_bb_read(sc, 0xe94) & 0x03ff0000) >> 16;
			result[t][1] = (rtwn_bb_read(sc, 0xe9c) & 0x03ff0000) >> 16;
			break;
		}
	}

	/* Path A RX IQK */
	for (i = 0; i < 2; i++) {
		patha_ok = r92ee_iqk_path_a_rx(sc);
		if (patha_ok == 0x03) {
			result[t][2] = (rtwn_bb_read(sc, 0xea4) & 0x03ff0000) >> 16;
			result[t][3] = (rtwn_bb_read(sc, 0xeac) & 0x03ff0000) >> 16;
			break;
		}
	}

	/* Path B IQK (2T2R) */
	if (sc->ntxchains > 1) {
		/* Put Path A in standby. */
		rtwn_bb_write(sc, 0xe28, 0x00000000);
		rtwn_rf_write(sc, 0, 0x00, 0x10000);
		rtwn_bb_write(sc, 0xe28, 0x80800000);

		r92ee_iqk_adda_on(sc, adda_reg);

		rtwn_bb_write(sc, 0xe28, 0x80800000);
		rtwn_bb_write(sc, 0xe40, 0x01007c00);
		rtwn_bb_write(sc, 0xe44, 0x01004800);

		for (i = 0; i < 2; i++) {
			pathb_ok = r92ee_iqk_path_b_tx(sc);
			if (pathb_ok == 0x01) {
				result[t][4] = (rtwn_bb_read(sc, 0xeb4) & 0x03ff0000) >> 16;
				result[t][5] = (rtwn_bb_read(sc, 0xebc) & 0x03ff0000) >> 16;
				break;
			}
		}

		for (i = 0; i < 2; i++) {
			pathb_ok = r92ee_iqk_path_b_rx(sc);
			if (pathb_ok == 0x03) {
				result[t][6] = (rtwn_bb_read(sc, 0xec4) & 0x03ff0000) >> 16;
				result[t][7] = (rtwn_bb_read(sc, 0xecc) & 0x03ff0000) >> 16;
				break;
			}
		}
	}

	/* Leave IQK mode. */
	rtwn_bb_write(sc, 0xe28, 0x00000000);

	/* Restore Path A RF 0x00 to active RX/TX mode (standby was written above). */
	if (sc->ntxchains > 1)
		rtwn_rf_write(sc, 0, 0x00, 0x33e70);

	if (t != 0) {
		r92ee_iqk_reload_bb(sc, adda_reg, adda_bak, R92EE_IQK_ADDA_REG_NUM);
		r92ee_iqk_reload_mac(sc, mac_reg, mac_bak);
		r92ee_iqk_reload_bb(sc, bb_reg, bb_bak, R92EE_IQK_BB_REG_NUM);

		/* Restore RX initial gain. */
		rtwn_bb_setbits(sc, 0xc50, 0xff, 0x50);
		rtwn_bb_setbits(sc, 0xc50, 0xff, tmp_c50);
		if (sc->ntxchains > 1) {
			rtwn_bb_setbits(sc, 0xc58, 0xff, 0x50);
			rtwn_bb_setbits(sc, 0xc58, 0xff, tmp_c58);
		}

		rtwn_bb_write(sc, 0xe30, 0x01008c00);
		rtwn_bb_write(sc, 0xe34, 0x01008c00);
	}
}

void
r92ee_iq_calib(struct rtwn_softc *sc)
{
	static const uint16_t iqk_matrix_regs[9] = {
		0xc14, 0xc1c, 0xc4c, 0xc78, 0xc80, 0xc88, 0xc94, 0xc9c, 0xca0
	};
	struct r92ee_pci_softc *pc = R92EE_PCI_SOFTC(sc);
	uint32_t adda_bak[R92EE_IQK_ADDA_REG_NUM];
	uint32_t mac_bak[R92EE_IQK_MAC_REG_NUM];
	uint32_t bb_bak[R92EE_IQK_BB_REG_NUM];
	int32_t result[4][8];
	int i, cand = 0xff, patha_ok = 0, pathb_ok = 0;

	memset(result, 0, sizeof(result));
	result[3][0] = 0x100;
	result[3][2] = 0x100;
	result[3][4] = 0x100;
	result[3][6] = 0x100;

	for (i = 0; i < 3; i++) {
		r92ee_iqk_run(sc, result, i, adda_bak, mac_bak, bb_bak);
		if (i == 1) {
			if (r92ee_iqk_compare(result, 0, 1)) {
				cand = 0;
				break;
			}
		} else if (i == 2) {
			if (r92ee_iqk_compare(result, 0, 2)) {
				cand = 0;
				break;
			}
			if (r92ee_iqk_compare(result, 1, 2))
				cand = 1;
			else
				cand = 3;
		}
	}

	if (cand != 0xff) {
		patha_ok = 1;
		pathb_ok = 1;
	}

	if (cand != 0xff && result[cand][0] != 0)
		r92ee_iqk_fill_matrix(sc, 0, patha_ok, result, cand,
		    (result[cand][2] == 0));
	if (cand != 0xff && sc->ntxchains > 1 && result[cand][4] != 0)
		r92ee_iqk_fill_matrix(sc, 1, pathb_ok, result, cand,
		    (result[cand][6] == 0));

	r92ee_iqk_save_bb(sc, iqk_matrix_regs, pc->iqk_bb_backup, 9);
	pc->iqk_initialized = 1;

	RTWN_DPRINTF(sc, RTWN_DEBUG_CALIB | RTWN_DEBUG_RESET,
	    "%s: cand=%d A_tx=(%03x,%03x) A_rx=(%03x,%03x) "
	    "B_tx=(%03x,%03x) B_rx=(%03x,%03x)\n",
	    __func__, cand,
	    cand < 4 ? result[cand][0] : 0,
	    cand < 4 ? result[cand][1] : 0,
	    cand < 4 ? result[cand][2] : 0,
	    cand < 4 ? result[cand][3] : 0,
	    cand < 4 ? result[cand][4] : 0,
	    cand < 4 ? result[cand][5] : 0,
	    cand < 4 ? result[cand][6] : 0,
	    cand < 4 ? result[cand][7] : 0);
}
