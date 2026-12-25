// SPDX-License-Identifier: GPL-2.0-only AND BSD-3-Clause
/*
 * Marvell Prestera 98DX3236 SFP ports: SERDES and 1000BASE-X PCS
 *
 * The 10G capable MACs 24-28 run 1000BASE-X or 10GBASE-R through a SERDES
 * lane each (MAC - 18; which MAC a port uses is board wiring). The lane
 * setup values were observed on the hardware, completed with the reset
 * values of a freshly powered lane.
 *
 * Accessing the internal SERDES registers (offset 0x800 and up) of a lane
 * that is not powered hangs the bus, so nothing here reads them before the
 * lane has been brought up by the first table entries.
 *
 * Copyright (C) 2026 Jan Froch
 *
 * The 10GBASE-R receiver training (mv98dx_sfp_rx_train) is adapted from
 * Trusted Firmware-A, drivers/marvell/comphy/phy-comphy-cp110.c:
 * Copyright (C) 2018 Marvell International Ltd., BSD-3-Clause
 */

#include <linux/bitfield.h>
#include <linux/delay.h>
#include <linux/iopoll.h>
#include <linux/phy/phy-common-props.h>
#include <linux/phylink.h>
#include <linux/workqueue.h>

#include <linux/of.h>

#include "mv98dx3236.h"

/*
 * SERDES lane registers (MV98DX_SERDES(lane) + offset).
 *
 * The lanes are the Marvell COMPHY also used in the Armada 3700 and CP110.
 * A lane has an external control block at offset 0 (power up, speed,
 * resets; "SD_EXTERNAL" in TF-A's comphy-cp110.h) and the PHY registers from
 * 0x800 ("HPIPE" in TF-A; word address * 4 in Linux'
 * phy-mvebu-a3700-comphy.c). Names and fields below are the ones of those
 * public sources. Registers and bits they do not describe are marked as
 * undocumented; their values are the observed ones.
 */
#define SD_EXT_CFG0			0x000	/* power up and speed */
#define   SD_EXT_CFG0_PU_PLL		BIT(1)
#define   SD_EXT_CFG0_GEN_RX		GENMASK(6, 3)
#define   SD_EXT_CFG0_GEN_TX		GENMASK(10, 7)
#define   SD_EXT_CFG0_PU_RX		BIT(11)
#define   SD_EXT_CFG0_PU_TX		BIT(12)
#define   SD_EXT_CFG0_HALF_BUS		BIT(14)
#define     SD_GEN_1_25G		0x6	/* 1000BASE-X (TF-A SGMII) */
#define     SD_GEN_10_3125G		0xe	/* 10GBASE-R (TF-A XFI) */
#define SD_EXT_CFG1			0x004	/* resets */
#define   SD_EXT_CFG1_RESET_IN		BIT(3)
#define   SD_EXT_CFG1_RESET_CORE	BIT(5)
#define   SD_EXT_CFG1_RF_RESET_IN	BIT(6)
/* bits 15:8 and 0 are undocumented: 0x88 at setup, 0xdd for TX updates */
#define   SD_EXT_CFG1_UNDOC_HI		GENMASK(15, 8)
#define   SD_EXT_CFG1_FW		0x8801
#define   SD_EXT_CFG1_ALT_HI		0xdd00
#define SD_EXT_CFG2			0x008
#define   SD_EXT_CFG2_PIN_DFE_EN	BIT(4)
#define   SD_EXT_CFG2_UNDOC		(BIT(3) | BIT(1) | BIT(0))
#define SD_EXT_STATUS			0x00c	/* bits 2:0 undocumented */
#define SD_EXT_UNDOC_28			0x028	/* undocumented */

#define HPIPE(off)			(0x800 + (off))
#define HPIPE_PWR_PLL			HPIPE(0x004)	/* power and PLL */
#define   HPIPE_PWR_PLL_REF_FREQ	GENMASK(4, 0)
#define   HPIPE_PWR_PLL_PHY_MODE	GENMASK(7, 5)
#define     HPIPE_PHY_MODE_SERDES	0x4
#define   HPIPE_PWR_PLL_LOCK		BIT(8)
#define   HPIPE_PWR_PLL_PU_DFE		BIT(10)
#define   HPIPE_PWR_PLL_PU_TX_INTP	BIT(11)
#define   HPIPE_PWR_PLL_PU_TX		BIT(12)
#define   HPIPE_PWR_PLL_PU_RX		BIT(13)
#define   HPIPE_PWR_PLL_PU_PLL		BIT(14)
#define   HPIPE_PWR_PLL_PU_IVREF	BIT(15)
#define HPIPE_KVCO_CAL_CTRL		HPIPE(0x008)	/* PLL calibration */
#define   HPIPE_KVCO_CAL_DONE		BIT(14)	/* undocumented, see init */
#define   HPIPE_KVCO_CAL_START		BIT(15)	/* undocumented, see init */
#define HPIPE_SQUELCH_FFE		HPIPE(0x018)
#define HPIPE_DFE_REG0			HPIPE(0x01c)
#define   HPIPE_DFE_RES_FORCE		BIT(15)
#define HPIPE_ADAPTED_DFE		HPIPE(0x030)
#define   HPIPE_ADAPTED_DFE_RES		GENMASK(14, 13)
#define HPIPE_G1_SET_0			HPIPE(0x034)	/* TX driver */
#define   HPIPE_G1_TX_AMP		GENMASK(5, 1)
#define   HPIPE_G1_TX_AMP_ADJ		BIT(6)
#define   HPIPE_G1_TX_EMPH1		GENMASK(10, 7)
#define   HPIPE_G1_TX_EMPH1_EN		BIT(11)
#define   HPIPE_G1_SET_0_UNDOC		BIT(14)
#define HPIPE_G1_SET_1			HPIPE(0x038)	/* RX sampler, DFE */
#define   HPIPE_G1_RX_SELMUFI		GENMASK(7, 6)
#define   HPIPE_G1_RX_SELMUFF		GENMASK(9, 8)
#define   HPIPE_G1_RX_DFE_EN		BIT(10)
#define   HPIPE_G1_RX_DIGCK_DIV		GENMASK(12, 11)
#define HPIPE_SYNC_PATTERN		HPIPE(0x090)
#define   HPIPE_SYNC_PATTERN_RXD_INV	BIT(11)
#define HPIPE_INTERFACE			HPIPE(0x094)
#define HPIPE_ISOLATION_CTRL		HPIPE(0x098)
#define HPIPE_G1_SET_2			HPIPE(0x0f4)	/* TX emphasis 0 */
#define   HPIPE_G1_TX_EMPH0		GENMASK(3, 0)
#define   HPIPE_G1_TX_EMPH0_EN		BIT(4)
#define   HPIPE_G1_SET_2_UNDOC		0x3140
#define HPIPE_VDD_CAL_0			HPIPE(0x108)
#define HPIPE_VDD_CAL_CTRL		HPIPE(0x114)
#define HPIPE_MISC			HPIPE(0x13c)
#define HPIPE_RX_CONTROL_1		HPIPE(0x140)
#define   HPIPE_RX_CTRL1_RXCLK2X_SEL	BIT(11)
#define   HPIPE_RX_CTRL1_CLK8T_EN	BIT(12)
#define HPIPE_SPD_DIV_FORCE		HPIPE(0x154)
/* bit 2 pulsed after the PLL calibration */
#define HPIPE_UNDOC_15C			HPIPE(0x15c)
/* + TX idle calibration */
#define HPIPE_CLK_ALIGN90		HPIPE(0x168)
#define   HPIPE_ALIGN90_EXT_EN		BIT(15)
#define HPIPE_SAMPLER_CAL		HPIPE(0x16c)
#define HPIPE_PWR_CTR_DTL		HPIPE(0x184)
#define HPIPE_ADAPTED_FFE		HPIPE(0x1a4)
#define   HPIPE_ADAPTED_FFE_CAP		GENMASK(11, 8)
/* TF-A masks bits 13:12; read like the 3 bit FFE_RES it is copied to */
#define   HPIPE_ADAPTED_FFE_RES		GENMASK(14, 12)
#define HPIPE_MISC_CTRL1		HPIPE(0x1cc)
#define HPIPE_FRAME_DET_CTRL_0		HPIPE(0x214)
#define HPIPE_FRAME_DET_CTRL_3		HPIPE(0x220)
#define HPIPE_DME			HPIPE(0x228)
#define HPIPE_TRX_TRAIN_CTRL		HPIPE(0x22c)
#define   HPIPE_RX_TRAIN_EN		BIT(0)
#define HPIPE_TX_TRAIN_CTRL_0		HPIPE(0x268)
#define HPIPE_TX_TRAIN_CTRL_4		HPIPE(0x278)
#define HPIPE_TRAIN_STATUS		HPIPE(0x2ac)
#define   HPIPE_TRAIN_DONE		(BIT(1) | BIT(3) | BIT(4))
#define   HPIPE_TRAIN_TIMEOUT		BIT(5)
#define   HPIPE_TRAIN_FAILED		BIT(6)
#define HPIPE_TX_TRAIN			HPIPE(0x31c)
#define   HPIPE_TX_TRAIN_CTRL_G0	BIT(2)
#define   HPIPE_TX_TRAIN_UNDOC		BIT(3)
#define   HPIPE_TX_TRAIN_CHK_INIT	BIT(4)
#define   HPIPE_TX_TRAIN_16BIT_AUTO_EN	BIT(8)
#define   HPIPE_TX_TRAIN_PAT_SEL	BIT(9)
#define HPIPE_CDR_CTRL			HPIPE(0x418)
#define HPIPE_CDR_CTRL1			HPIPE(0x41c)
#define HPIPE_CDR_CTRL2			HPIPE(0x420)
#define HPIPE_G1_SETTINGS_3		HPIPE(0x440)	/* RX FFE */
#define   HPIPE_FFE_CAP			GENMASK(3, 0)
#define   HPIPE_FFE_RES			GENMASK(6, 4)
#define   HPIPE_FFE_FORCE		BIT(7)
#define   HPIPE_FFE_DEG_RES_LEVEL	GENMASK(13, 12)
#define   HPIPE_FFE_LOAD_RES_LEVEL	GENMASK(15, 14)
#define HPIPE_G1_SETTINGS_4		HPIPE(0x444)
#define   HPIPE_G1_DFE_RES		GENMASK(9, 8)
#define HPIPE_TX_PRESET_INDEX		HPIPE(0x468)

/* lane power up: PHY generation (speed) for RX and TX */
#define SD_CFG0(gen, flags)						\
	(FIELD_PREP_CONST(SD_EXT_CFG0_GEN_RX, gen) |			\
	 FIELD_PREP_CONST(SD_EXT_CFG0_GEN_TX, gen) | (flags))
#define SD_CFG0_PU	(SD_EXT_CFG0_PU_PLL | SD_EXT_CFG0_PU_RX |	\
			 SD_EXT_CFG0_PU_TX)
#define SD_CFG1_RESETS	(SD_EXT_CFG1_FW | SD_EXT_CFG1_RESET_IN |	\
			 SD_EXT_CFG1_RESET_CORE)

/* all PHY blocks powered, SERDES mode, reference clock select 0xc */
#define HPIPE_PWR_PLL_ON						\
	(HPIPE_PWR_PLL_PU_IVREF | HPIPE_PWR_PLL_PU_PLL |		\
	 HPIPE_PWR_PLL_PU_RX | HPIPE_PWR_PLL_PU_TX |			\
	 HPIPE_PWR_PLL_PU_TX_INTP | HPIPE_PWR_PLL_PU_DFE |		\
	 HPIPE_PWR_PLL_LOCK |						\
	 FIELD_PREP_CONST(HPIPE_PWR_PLL_PHY_MODE, HPIPE_PHY_MODE_SERDES) | \
	 FIELD_PREP_CONST(HPIPE_PWR_PLL_REF_FREQ, 0xc))

/* TX driver: amplitude, amplitude adjust, emphasis 1 (and its enable) */
#define G1_TX(amp, adj, emph1, en)					\
	(HPIPE_G1_SET_0_UNDOC |						\
	 FIELD_PREP_CONST(HPIPE_G1_TX_AMP, amp) |			\
	 ((adj) ? HPIPE_G1_TX_AMP_ADJ : 0) |				\
	 FIELD_PREP_CONST(HPIPE_G1_TX_EMPH1, emph1) |			\
	 ((en) ? HPIPE_G1_TX_EMPH1_EN : 0))
/* TX emphasis 0 */
#define G1_TX_EMPH0(emph0)						\
	(HPIPE_G1_SET_2_UNDOC | HPIPE_G1_TX_EMPH0_EN |			\
	 FIELD_PREP_CONST(HPIPE_G1_TX_EMPH0, emph0))
/* RX: sampler selection, DFE on, digital clock divider 3 */
#define G1_RX								\
	(FIELD_PREP_CONST(HPIPE_G1_RX_SELMUFI, 1) |			\
	 FIELD_PREP_CONST(HPIPE_G1_RX_SELMUFF, 2) |			\
	 HPIPE_G1_RX_DFE_EN | FIELD_PREP_CONST(HPIPE_G1_RX_DIGCK_DIV, 3))
/* RX FFE: capacitor and resistor select, resistor levels */
#define G1_FFE(cap, res, deg, load)					\
	(FIELD_PREP_CONST(HPIPE_FFE_CAP, cap) |				\
	 FIELD_PREP_CONST(HPIPE_FFE_RES, res) |				\
	 FIELD_PREP_CONST(HPIPE_FFE_DEG_RES_LEVEL, deg) |		\
	 FIELD_PREP_CONST(HPIPE_FFE_LOAD_RES_LEVEL, load))
#define TX_TRAIN_FW							\
	(HPIPE_TX_TRAIN_UNDOC | HPIPE_TX_TRAIN_CHK_INIT |		\
	 HPIPE_TX_TRAIN_16BIT_AUTO_EN | HPIPE_TX_TRAIN_PAT_SEL)

struct mv98dx_serdes_reg {
	u16 off;
	u16 val;
};

/*
 * Lane setup for 1.25 Gbaud (1000BASE-X), in this order: power up at the 1.25G generation with the lane held in reset, then
 * the PHY settings (analog values without public documentation as plain
 * numbers), then the TX driver.
 */
static const struct mv98dx_serdes_reg mv98dx_serdes_1g[] = {
	/* reset inputs, receive polarity */
	{ SD_EXT_CFG1,		SD_EXT_CFG1_FW },
	{ SD_EXT_CFG1,		SD_CFG1_RESETS },
	{ HPIPE_SYNC_PATTERN,	0x4283 | HPIPE_SYNC_PATTERN_RXD_INV },
	/* power up at 1.25 Gbaud, half bus width */
	{ SD_EXT_CFG0,		SD_CFG0(SD_GEN_1_25G, SD_EXT_CFG0_HALF_BUS) },
	{ SD_EXT_CFG0,		SD_CFG0(SD_GEN_1_25G, SD_EXT_CFG0_HALF_BUS |
						      SD_CFG0_PU) },
	{ SD_EXT_CFG2,		SD_EXT_CFG2_PIN_DFE_EN | SD_EXT_CFG2_UNDOC },
	{ SD_EXT_UNDOC_28,	0x000c },
	/* PLL, receiver and transmitter settings */
	{ HPIPE_PWR_PLL,	HPIPE_PWR_PLL_ON },
	{ HPIPE_SQUELCH_FFE,	0x4f00 },
	{ HPIPE_DFE_REG0,	0xf047 },
	{ HPIPE_G1_SET_0,	G1_TX(22, 1, 0, 0) },
	{ HPIPE_G1_SET_1,	G1_RX },
	{ HPIPE_INTERFACE,	0x1fff },
	{ HPIPE_ISOLATION_CTRL,	0x0066 },
	{ HPIPE(0x104),		0x2208 },
	{ HPIPE_VDD_CAL_0,	0x243f },
	{ HPIPE_VDD_CAL_CTRL,	0x46cf },
	{ HPIPE(0x134),		0x004a },
	{ HPIPE_MISC,		0xe028 },
	{ HPIPE_RX_CONTROL_1,	HPIPE_RX_CTRL1_RXCLK2X_SEL },
	{ HPIPE_SPD_DIV_FORCE,	0x0087 },
	{ HPIPE_CLK_ALIGN90,	0xe014 },
	{ HPIPE_SAMPLER_CAL,	0x0014 },
	{ HPIPE_PWR_CTR_DTL,	0x10f3 },
	{ HPIPE(0x1a8),		0x4000 },
	{ HPIPE(0x1ac),		0x8498 },
	{ HPIPE(0x1dc),		0x0780 },
	{ HPIPE(0x1e0),		0x03fe },
	{ HPIPE_FRAME_DET_CTRL_0, 0x4418 },
	{ HPIPE_FRAME_DET_CTRL_3, 0x0400 },
	{ HPIPE_DME,		0x2fc0 },
	{ HPIPE_TX_TRAIN_CTRL_0, 0x8c02 },
	{ HPIPE_TX_TRAIN_CTRL_4, 0x21f3 },
	{ HPIPE(0x280),		0xc9f8 },
	{ HPIPE(0x29c),		0x05bc },
	{ HPIPE(0x2dc),		0x2233 },
	{ HPIPE_TX_TRAIN,	TX_TRAIN_FW },
	{ HPIPE(0x330),		0x013f },
	{ HPIPE(0x334),		0x0c03 },
	{ HPIPE(0x338),		0x3c00 },
	{ HPIPE(0x33c),		0x3c00 },
	{ HPIPE(0x368),		0x1000 },
	{ HPIPE(0x36c),		0x0ad9 },
	{ HPIPE(0x378),		0x1800 },
	{ HPIPE_CDR_CTRL,	0xe737 },
	{ HPIPE_CDR_CTRL2,	0x9ce0 },
	{ HPIPE_G1_SETTINGS_3,	G1_FFE(0xe, 3, 0, 0) },
	{ HPIPE_G1_SETTINGS_4,	0x2681 },
	{ HPIPE_TX_PRESET_INDEX, 0x0001 },
	{ HPIPE(0x46c),		0xfc7c },
	{ HPIPE(0x4a0),		0x0104 },
	{ HPIPE(0x4a4),		0x0302 },
	{ HPIPE(0x4a8),		0x0202 },
	{ HPIPE(0x4ac),		0x0202 },
	{ HPIPE(0x10c),		0x0830 },
	{ HPIPE(0x110),		0x0f30 },
	{ HPIPE(0x424),		0x0005 },
	{ HPIPE(0x39c),		0x0559 },
	/* undocumented table, 8 registers */
	{ HPIPE(0x244),		0x3f3e },
	{ HPIPE(0x248),		0x4f4e },
	{ HPIPE(0x24c),		0x5f5e },
	{ HPIPE(0x250),		0x6f6e },
	{ HPIPE(0x254),		0x3d3c },
	{ HPIPE(0x258),		0x4d4c },
	{ HPIPE(0x25c),		0x5d5c },
	{ HPIPE(0x260),		0x2f2e },
	{ HPIPE_TRX_TRAIN_CTRL,	0x4070 },
	{ HPIPE_MISC_CTRL1,	0x0451 },
	{ HPIPE(0x170),		0xdd8e },
	{ HPIPE_CDR_CTRL1,	0x303f },
	/* TX driver: amplitude 19, no emphasis, then enable emphasis 1 */
	{ HPIPE_G1_SET_0,	G1_TX(19, 1, 0, 0) },
	{ HPIPE_G1_SET_2,	G1_TX_EMPH0(0) },
	{ HPIPE_G1_SET_0,	G1_TX(19, 1, 0, 1) },
	{ HPIPE_TX_TRAIN,	TX_TRAIN_FW | HPIPE_TX_TRAIN_CTRL_G0 },
};

/*
 * Lane setup for 10.3125 Gbaud (10GBASE-R): the same sequence with the 10G
 * values; the first and last writes as observed with an FS SFP-10GSR-85
 * module.
 */
static const struct mv98dx_serdes_reg mv98dx_serdes_10g[] = {
	/* reset inputs, 10.3125G unpowered */
	{ SD_EXT_CFG1,		SD_CFG1_RESETS },
	{ SD_EXT_CFG1,		SD_CFG1_RESETS },
	{ SD_EXT_CFG0,		SD_CFG0(SD_GEN_10_3125G, 0) },
	{ SD_EXT_CFG1,		SD_EXT_CFG1_FW },
	{ SD_EXT_CFG1,		SD_EXT_CFG1_FW },
	{ SD_EXT_CFG1,		SD_CFG1_RESETS },
	{ HPIPE_SYNC_PATTERN,	0x4283 | HPIPE_SYNC_PATTERN_RXD_INV },
	/* power up at 10.3125 Gbaud, full bus width */
	{ SD_EXT_CFG0,		SD_CFG0(SD_GEN_10_3125G, 0) },
	{ SD_EXT_CFG0,		SD_CFG0(SD_GEN_10_3125G, SD_CFG0_PU) },
	{ SD_EXT_CFG2,		SD_EXT_CFG2_PIN_DFE_EN | SD_EXT_CFG2_UNDOC },
	{ SD_EXT_UNDOC_28,	0x000c },
	/* PLL, receiver and transmitter settings */
	{ HPIPE_PWR_PLL,	HPIPE_PWR_PLL_ON },
	{ HPIPE_SQUELCH_FFE,	0x4f00 },
	{ HPIPE_DFE_REG0,	0xfc2a },
	{ HPIPE_G1_SET_0,	G1_TX(15, 1, 9, 1) },
	{ HPIPE_G1_SET_1,	G1_RX },
	{ HPIPE_INTERFACE,	0x1fff },
	{ HPIPE_ISOLATION_CTRL,	0x00ee },
	{ HPIPE(0x104),		0x2208 },
	{ HPIPE_VDD_CAL_0,	0x243f },
	{ HPIPE_VDD_CAL_CTRL,	0x46cf },
	{ HPIPE(0x134),		0x004a },
	{ HPIPE_MISC,		0xe028 },
	{ HPIPE_RX_CONTROL_1,	HPIPE_RX_CTRL1_RXCLK2X_SEL |
				HPIPE_RX_CTRL1_CLK8T_EN },
	{ HPIPE_SPD_DIV_FORCE,	0x0087 },
	{ HPIPE_CLK_ALIGN90,	0x6014 },
	{ HPIPE_SAMPLER_CAL,	0x0014 },
	{ HPIPE_PWR_CTR_DTL,	0x10f3 },
	{ HPIPE(0x1a8),		0x4000 },
	{ HPIPE(0x1ac),		0x8498 },
	{ HPIPE(0x1dc),		0x0780 },
	{ HPIPE(0x1e0),		0x03fe },
	{ HPIPE_FRAME_DET_CTRL_0, 0x4418 },
	{ HPIPE_FRAME_DET_CTRL_3, 0x0400 },
	{ HPIPE_DME,		0x2fc0 },
	{ HPIPE_TX_TRAIN_CTRL_0, 0x8c02 },
	{ HPIPE_TX_TRAIN_CTRL_4, 0x21f3 },
	{ HPIPE(0x280),		0xc9f8 },
	{ HPIPE(0x29c),		0x027f },
	{ HPIPE(0x2dc),		0x0f91 },
	{ HPIPE_TX_TRAIN,	TX_TRAIN_FW },
	{ HPIPE(0x330),		0x012f },
	{ HPIPE(0x334),		0x0c03 },
	{ HPIPE(0x338),		0x1b00 },
	{ HPIPE(0x33c),		0x0f91 },
	{ HPIPE(0x368),		0x1000 },
	{ HPIPE(0x36c),		0x0ad9 },
	{ HPIPE(0x378),		0x1800 },
	{ HPIPE_CDR_CTRL,	0xe737 },
	{ HPIPE_CDR_CTRL2,	0x9ce0 },
	{ HPIPE_G1_SETTINGS_3,	G1_FFE(0xe, 3, 2, 1) },
	{ HPIPE_G1_SETTINGS_4,	0x2421 },
	{ HPIPE_TX_PRESET_INDEX, 0x0001 },
	{ HPIPE(0x46c),		0xfc7c },
	{ HPIPE(0x4a0),		0x0104 },
	{ HPIPE(0x4a4),		0x0302 },
	{ HPIPE(0x4a8),		0x0202 },
	{ HPIPE(0x4ac),		0x0202 },
	{ HPIPE(0x10c),		0x0830 },
	{ HPIPE(0x110),		0x0f30 },
	{ HPIPE(0x424),		0x0005 },
	{ HPIPE(0x39c),		0x0559 },
	/* undocumented table, 8 registers */
	{ HPIPE(0x244),		0x3f3e },
	{ HPIPE(0x248),		0x4f4e },
	{ HPIPE(0x24c),		0x5f5e },
	{ HPIPE(0x250),		0x6f6e },
	{ HPIPE(0x254),		0x3d3c },
	{ HPIPE(0x258),		0x4d4c },
	{ HPIPE(0x25c),		0x5d5c },
	{ HPIPE(0x260),		0x2f2e },
	{ HPIPE_TRX_TRAIN_CTRL,	0x4870 },
	{ HPIPE_MISC_CTRL1,	0x0451 },
	{ HPIPE(0x170),		0xdd8e },
	{ HPIPE_CDR_CTRL1,	0x303f },
	/* TX driver: amplitude 17, emphasis 0 = 2, emphasis 1 = 8 */
	{ HPIPE_G1_SET_0,	G1_TX(17, 1, 9, 1) },
	{ HPIPE_G1_SET_2,	G1_TX_EMPH0(2) },
	{ HPIPE_G1_SET_0,	G1_TX(17, 1, 8, 1) },
	{ HPIPE_TX_TRAIN,	TX_TRAIN_FW | HPIPE_TX_TRAIN_CTRL_G0 },
};

static int mv98dx_sfp_lane(struct mv98dx_priv *priv, int port)
{
	return mv98dx_mac_to_lane(priv, mv98dx_port_to_mac(priv, port));
}

/*
 * XLG 0x090 bit 0 of MAC 24 (undocumented): set on boards with a port on
 * MAC 28 (CRS326 port 25), clear with ports on MACs 24-27 (CRS305).
 */
static void mv98dx_sfp_mac24_mode(struct mv98dx_priv *priv, int mac)
{
	if (mac == 24 && priv->mac28)
		mv98dx_rmw(priv, XLG_BASE(mac) + XLG_MAC_UNDOC_90, 0, BIT(0));
}

static void mv98dx_serdes_write(struct mv98dx_priv *priv, int lane, u16 off,
				u32 val)
{
	mv98dx_write(priv, MV98DX_SERDES(lane) + off, val);
}

static int mv98dx_serdes_wait_ready(struct mv98dx_priv *priv, int lane)
{
	u32 val;
	int i;

	for (i = 0; i < 100; i++) {
		val = mv98dx_read(priv, MV98DX_SERDES(lane) +
				  HPIPE_KVCO_CAL_CTRL);
		if (val & HPIPE_KVCO_CAL_DONE)
			return 0;
		usleep_range(200, 400);
	}

	return -ETIMEDOUT;
}

/*
 * Bring a lane up: write the setup table, run the PLL calibration and
 * release the lane from reset.
 */
static int mv98dx_serdes_init(struct mv98dx_priv *priv, int lane,
			      bool rx_invert,
			      const struct mv98dx_serdes_reg *tbl, int n)
{
	u32 base = MV98DX_SERDES(lane);
	int i, ret;

	if (lane == 10)		/* undocumented, lane 10 only */
		mv98dx_rmw(priv, base + SD_EXT_STATUS, GENMASK(2, 0), 0);

	for (i = 0; i < n; i++) {
		u32 val = tbl[i].val;

		/* RX polarity: board wiring (DT "rx-polarity") */
		if (tbl[i].off == HPIPE_SYNC_PATTERN && !rx_invert)
			val &= ~HPIPE_SYNC_PATTERN_RXD_INV;
		mv98dx_serdes_write(priv, lane, tbl[i].off, val);
	}

	/*
	 * PLL calibration: wait for bit 14, pulse bit 15 and wait again (bits
	 * not in the public descriptions of this register).
	 */
	ret = mv98dx_serdes_wait_ready(priv, lane);
	if (!ret) {
		mv98dx_rmw(priv, base + HPIPE_KVCO_CAL_CTRL, 0,
			   HPIPE_KVCO_CAL_START);
		ret = mv98dx_serdes_wait_ready(priv, lane);
		mv98dx_rmw(priv, base + HPIPE_KVCO_CAL_CTRL,
			   HPIPE_KVCO_CAL_START, 0);
	}

	mv98dx_rmw(priv, base + HPIPE_UNDOC_15C, 0, BIT(2));
	mv98dx_rmw(priv, base + HPIPE_UNDOC_15C, BIT(2), 0);
	/* lane out of reset: RF_RESET_IN last */
	mv98dx_write(priv, base + SD_EXT_CFG1,
		     SD_CFG1_RESETS | SD_EXT_CFG1_RF_RESET_IN);

	return ret;
}

/*
 * TX driver of a lane: amplitude, amplitude adjust and the two emphasis
 * taps (G1_SET_0/G1_SET_2). The 10G values of the lane setup table
 * (17/1/2/8) are too weak for the second CRS326 cage: its module reports
 * RX_LOS at the far end (no modulation). 24/1/1/9 is still marginal (link sometimes stays down); 31/1/2/9 came
 * up reliably in all tests.
 */
static void mv98dx_serdes_tx_cfg(struct mv98dx_priv *priv, int lane, u32 amp,
				 u32 adj, u32 emph0, u32 emph1)
{
	u32 base = MV98DX_SERDES(lane);

	mv98dx_rmw(priv, base + HPIPE_G1_SET_0,
		   HPIPE_G1_TX_AMP | HPIPE_G1_TX_AMP_ADJ |
		   HPIPE_G1_TX_EMPH1 | HPIPE_G1_TX_EMPH1_EN,
		   FIELD_PREP(HPIPE_G1_TX_AMP, amp) |
		   (adj ? HPIPE_G1_TX_AMP_ADJ : 0) |
		   FIELD_PREP(HPIPE_G1_TX_EMPH1, emph1) | HPIPE_G1_TX_EMPH1_EN);
	mv98dx_rmw(priv, base + HPIPE_G1_SET_2,
		   HPIPE_G1_TX_EMPH0 | HPIPE_G1_TX_EMPH0_EN,
		   FIELD_PREP(HPIPE_G1_TX_EMPH0, emph0) | HPIPE_G1_TX_EMPH0_EN);

	/*
	 * Apply by pulsing RF_RESET_IN with the undocumented CFG1 bits
	 * 15:8 = 0xdd. With the 0x88 left by the
	 * SERDES init the far end lost the signal on ~20% of the TX writes,
	 * with 0xdd on none (10/10).
	 */
	mv98dx_rmw(priv, base + HPIPE_TX_TRAIN, 0, HPIPE_TX_TRAIN_CTRL_G0);
	mv98dx_rmw(priv, base + SD_EXT_CFG1,
		   SD_EXT_CFG1_RF_RESET_IN | SD_EXT_CFG1_UNDOC_HI,
		   SD_EXT_CFG1_RESET_IN | SD_EXT_CFG1_ALT_HI);
	mv98dx_rmw(priv, base + SD_EXT_CFG2, 0, SD_EXT_CFG2_UNDOC);
	usleep_range(2000, 3000);
	mv98dx_rmw(priv, base + SD_EXT_CFG1, SD_EXT_CFG1_UNDOC_HI,
		   SD_EXT_CFG1_RESET_IN | SD_EXT_CFG1_RF_RESET_IN |
		   SD_EXT_CFG1_ALT_HI);
	mv98dx_rmw(priv, base + SD_EXT_CFG2, 0, SD_EXT_CFG2_UNDOC);
}

/* MAC side of a 1000BASE-X SFP port: GMAC with its PCS */
static void mv98dx_sfp_mac_init_1g(struct mv98dx_priv *priv, int port)
{
	int mac = mv98dx_port_to_mac(priv, port);
	u32 gmac = GMAC_BASE(mac);
	u32 xlg = XLG_BASE(mac);

	mv98dx_sfp_mac24_mode(priv, mac);
	/* 10G PCS: hold its MAC and SERDES clocks in reset */
	mv98dx_rmw(priv, MPCS_BASE(mac) + MPCS_CLK_RESET, MPCS_CLK_RESET_ALL,
		   MPCS_CLK_RESET_UNDOC);

	/* keep the hardware defaults of the other bits, see the 10G variant */
	mv98dx_rmw(priv, gmac + GMAC_CTRL0, GMAC_CTRL0_PORT_EN,
		   GMAC_CTRL0_PORT_TYPE_1000BASEX);
	mv98dx_rmw(priv, gmac + GMAC_CTRL2, 0, GMAC_CTRL2_PORT_RESET);
	mv98dx_rmw(priv, gmac + GMAC_CTRL4, 0, GMAC_CTRL4_QSGMII_BYPASS_ACTIVE);
	mv98dx_rmw(priv, gmac + GMAC_CTRL4, 0, GMAC_CTRL4_SYNC_BYPASS_DIS);
	mv98dx_write(priv, xlg + XLG_MAC_CTRL3, XLG_MAC_CTRL3_GMAC);
	/*
	 * CTRL2 bit 0 selects SGMII in-band AN (config word 0x4001, no FD):
	 * a 1000BASE-X partner then never resolves the link. Keep it clear.
	 */
	mv98dx_rmw(priv, gmac + GMAC_CTRL2,
		   GMAC_CTRL2_PORT_RESET | GMAC_CTRL2_INBAND_AN,
		   GMAC_CTRL2_PCS_EN);
	mv98dx_write(priv, gmac + GMAC_CTRL0, GMAC_CTRL0_1000BASEX_INIT);
	mv98dx_rmw(priv, xlg + XLG_MAC_CTRL0, XLG_CTRL0_LOW, XLG_CTRL0_PORT_EN);
	mv98dx_rmw(priv, xlg + XLG_MAC_CTRL0, XLG_CTRL0_LOW,
		   XLG_CTRL0_PORT_EN | XLG_CTRL0_RX_FC_EN | XLG_CTRL0_TX_FC_EN);
	mv98dx_rmw(priv, gmac + GMAC_CTRL4, GMAC_CTRL4_LOW, GMAC_CTRL4_SFP);
}

/* MAC side of a 10GBASE-R SFP+ port: XLG MAC with the MPCS */
static void mv98dx_sfp_mac_init_10g(struct mv98dx_priv *priv, int port)
{
	int mac = mv98dx_port_to_mac(priv, port);
	u32 gmac = GMAC_BASE(mac);
	u32 xlg = XLG_BASE(mac);
	u32 mpcs = MPCS_BASE(mac);

	/*
	 * Keep the hardware defaults of all other bits (read-modify-write):
	 * with XLG CTRL0 bit 9, MPCS CTRL [13:11] +
	 * [5], MPCS CLK_RESET DIV_SET and GMAC CTRL4 [15:10] + [7] cleared the
	 * link LED is on but no frame passes in either direction.
	 */
	mv98dx_sfp_mac24_mode(priv, mac);
	mv98dx_rmw(priv, gmac + GMAC_CTRL4, GMAC_CTRL4_LOW, GMAC_CTRL4_SFP);
	mv98dx_write(priv, xlg + XLG_MAC_CTRL3, XLG_MAC_CTRL3_10G);
	/* 10G PCS: no error forwarding, then its clocks out of reset */
	mv98dx_rmw(priv, mpcs + MPCS_CTRL, MPCS_CTRL_FWD_ERR_CONN,
		   MPCS_CTRL_UNDOC);
	mv98dx_rmw(priv, mpcs + MPCS_CLK_RESET, GENMASK(7, 0),
		   MPCS_CLK_RESET_DIV_SET | MPCS_CLK_RESET_UNDOC |
		   MPCS_CLK_RESET_ALL);
	mv98dx_rmw(priv, xlg + XLG_MAC_CTRL0, XLG_CTRL0_LOW,
		   XLG_CTRL0_UNDOC | XLG_CTRL0_MAC_RESET_DIS);
	mv98dx_write(priv, xlg + XLG_MAC_CTRL1,
		     FIELD_PREP(XLG_MAC_CTRL1_MAX_RX, 10240 / 2));
	mv98dx_rmw(priv, gmac + GMAC_CTRL0, 0, GMAC_CTRL0_PORT_EN);
	mv98dx_rmw(priv, xlg + XLG_MAC_CTRL0, XLG_CTRL0_LOW,
		   XLG_CTRL0_PORT_EN | XLG_CTRL0_MAC_RESET_DIS);
	mv98dx_rmw(priv, xlg + XLG_MAC_CTRL0, XLG_CTRL0_LOW,
		   XLG_CTRL0_PORT_EN | XLG_CTRL0_MAC_RESET_DIS |
		   XLG_CTRL0_RX_FC_EN | XLG_CTRL0_TX_FC_EN);
	mv98dx_write(priv, gmac + GMAC_AN_CTRL, GMAC_AN_CTRL_10G);
}

/*
 * The TX driver values written during the SERDES init are in the registers
 * but often not in effect: the far end module keeps reporting RX_LOS until
 * the values change while the lane runs. Write a different setting and then
 * the wanted one again right after the MAC init. (A second kick 2 s later
 * took a working link down once - not done.)
 */
static void mv98dx_sfp_tx_kick(struct mv98dx_priv *priv, int port)
{
	int lane = mv98dx_sfp_lane(priv, port);

	mv98dx_serdes_tx_cfg(priv, lane, 24, 1, 1, 9);
	usleep_range(1000, 2000);
	mv98dx_serdes_tx_cfg(priv, lane, 31, 1, 2, 9);
}

/*
 * Receiver settings right after the 10G SERDES init (table values and the
 * board FFE resistor). Every training starts from them: a training that
 * starts from the results of a previous one converges elsewhere (seen: DFE
 * resolution 3 instead of 2, with CRC errors).
 */
static void mv98dx_sfp_rx_base_save(struct mv98dx_priv *priv, int port,
				    int lane)
{
	struct mv98dx_pcs *p = &priv->sfp_pcs[port - 24];
	u32 b = MV98DX_SERDES(lane);

	p->rx_base_g3 = mv98dx_read(priv, b + HPIPE_G1_SETTINGS_3);
	p->rx_base_g4 = mv98dx_read(priv, b + HPIPE_G1_SETTINGS_4);
	p->rx_base_al = mv98dx_read(priv, b + HPIPE_CLK_ALIGN90);
	p->rx_base_dfe = mv98dx_read(priv, b + HPIPE_DFE_REG0);
	p->rx_base_valid = true;
}

static void mv98dx_sfp_rx_base_restore(struct mv98dx_priv *priv, int port,
				       u32 b)
{
	struct mv98dx_pcs *p = &priv->sfp_pcs[port - 24];

	if (!p->rx_base_valid)
		return;
	mv98dx_write(priv, b + HPIPE_G1_SETTINGS_3, p->rx_base_g3);
	mv98dx_write(priv, b + HPIPE_G1_SETTINGS_4, p->rx_base_g4);
	mv98dx_write(priv, b + HPIPE_CLK_ALIGN90, p->rx_base_al);
	mv98dx_write(priv, b + HPIPE_DFE_REG0, p->rx_base_dfe);
}

/* (re)initialise SERDES and MAC of an SFP cage for @interface */
int mv98dx_sfp_port_init(struct mv98dx_priv *priv, int port,
			 phy_interface_t interface)
{
	int idx = port - 24, mac = mv98dx_port_to_mac(priv, port), ret;
	int lane = mv98dx_mac_to_lane(priv, mac);
	bool tengig = interface == PHY_INTERFACE_MODE_10GBASER;
	struct mv98dx_port *p = priv->ports[port];
	unsigned int pol;
	bool rx_inv;

	if (test_bit(port, &priv->sfp_up) && priv->sfp_iface[idx] == interface)
		return 0;

	/* board wiring: DT "rx-polarity" of the port (phy-common-props) */
	ret = phy_get_manual_rx_polarity(of_fwnode_handle(p->np),
					 phy_modes(interface), &pol);
	if (ret)
		return ret;
	rx_inv = pol == PHY_POL_INVERT;

	if (tengig) {
		/* GMAC mode, MPCS held in reset, then the SERDES */
		mv98dx_rmw(priv, MPCS_BASE(mac) + MPCS_CLK_RESET,
			   MPCS_CLK_RESET_ALL, MPCS_CLK_RESET_UNDOC);
		mv98dx_rmw(priv, GMAC_BASE(mac) + GMAC_CTRL2, 0,
			   GMAC_CTRL2_PORT_RESET);
		mv98dx_rmw(priv, XLG_BASE(mac) + XLG_MAC_CTRL0, XLG_CTRL0_LOW,
			   0);
		mv98dx_write(priv, XLG_BASE(mac) + XLG_MAC_CTRL3,
			     XLG_MAC_CTRL3_GMAC);
		ret = mv98dx_serdes_init(priv, lane, rx_inv, mv98dx_serdes_10g,
					 ARRAY_SIZE(mv98dx_serdes_10g));
		mv98dx_serdes_tx_cfg(priv, lane, 31, 1, 2, 9);
		/* board specific receiver FFE resistor, see mv98dx_board */
		if (priv->rx_ffe_res[mac - 24])
			mv98dx_rmw(priv,
				   MV98DX_SERDES(lane) + HPIPE_G1_SETTINGS_3,
				   HPIPE_FFE_RES,
				   FIELD_PREP(HPIPE_FFE_RES,
					      priv->rx_ffe_res[mac - 24]));
		mv98dx_sfp_rx_base_save(priv, port, lane);
	} else {
		priv->sfp_pcs[idx].rx_base_valid = false;
		ret = mv98dx_serdes_init(priv, lane, rx_inv, mv98dx_serdes_1g,
					 ARRAY_SIZE(mv98dx_serdes_1g));
	}
	if (ret)
		dev_warn(priv->dev, "port %d: SERDES calibration timeout\n",
			 port);

	if (tengig) {
		mv98dx_sfp_mac_init_10g(priv, port);
		mv98dx_sfp_tx_kick(priv, port);
	} else {
		mv98dx_sfp_mac_init_1g(priv, port);
	}

	priv->sfp_iface[idx] = interface;
	priv->sfp_pcs[idx].rx_trained = false;
	priv->sfp_pcs[idx].rx_train_tries = 0;
	set_bit(port, &priv->sfp_up);
	mv98dx_port_apply_mtu(priv, port);

	return 0;
}

/*
 * Clock and data recovery settings that TF-A rx_pre_train() uses for the
 * training: midpoint thresholds 8 and no midpoint phase offset (the 10G
 * table has 3/9 and 0x37). Its gain/boost settings (TRX0/1/2 at 0x4cc..
 * 0x4d8) are not taken over: these registers do not exist on this SERDES
 * (they read 0 and ignore writes). Off by default, for comparisons.
 */
static bool rx_pretrain;
module_param(rx_pretrain, bool, 0644);
MODULE_PARM_DESC(rx_pretrain, "use the TF-A CDR settings for the 10G receiver training");

#define HPIPE_CDR_MIDPOINT_THRES	GENMASK(15, 12)	/* CDR_CTRL1/2 */
#define HPIPE_CDR_MIDPOINT_PHASE_OS	GENMASK(5, 0)	/* CDR_CTRL */

static void mv98dx_sfp_rx_pretrain(struct mv98dx_priv *priv, u32 b)
{
	mv98dx_rmw(priv, b + HPIPE_CDR_CTRL1, HPIPE_CDR_MIDPOINT_THRES,
		   FIELD_PREP(HPIPE_CDR_MIDPOINT_THRES, 8));
	mv98dx_rmw(priv, b + HPIPE_CDR_CTRL2, HPIPE_CDR_MIDPOINT_THRES,
		   FIELD_PREP(HPIPE_CDR_MIDPOINT_THRES, 8));
	mv98dx_rmw(priv, b + HPIPE_CDR_CTRL, HPIPE_CDR_MIDPOINT_PHASE_OS, 0);
}

/*
 * 10GBASE-R receiver training. The SERDES is the Marvell COMPHY known from
 * CP110 (registers at lane + 0x800); adapted from TF-A
 * mvebu_cp110_comphy_xfi_rx_training(). Needs a valid signal, no traffic.
 * @apply: switch to the trained values, else restore the previous ones.
 */
int mv98dx_sfp_rx_train(struct mv98dx_priv *priv, int port, bool apply)
{
	u32 b = MV98DX_SERDES(mv98dx_sfp_lane(priv, port));
	u32 g3, g4, al, dfe, st = 0, ffe, ad, res, cap, dres;
	int i, ret = -ETIMEDOUT;

	if (!test_bit(port, &priv->sfp_up) ||
	    priv->sfp_iface[port - 24] != PHY_INTERFACE_MODE_10GBASER)
		return -EOPNOTSUPP;	/* lane registers may hang the bus */

	/* start from the settings of the SERDES init, not a previous run */
	mv98dx_sfp_rx_base_restore(priv, port, b);
	if (READ_ONCE(rx_pretrain))
		mv98dx_sfp_rx_pretrain(priv, b);

	g3 = mv98dx_read(priv, b + HPIPE_G1_SETTINGS_3);
	g4 = mv98dx_read(priv, b + HPIPE_G1_SETTINGS_4);
	al = mv98dx_read(priv, b + HPIPE_CLK_ALIGN90);
	dfe = mv98dx_read(priv, b + HPIPE_DFE_REG0);

	mv98dx_rmw(priv, b + HPIPE_G1_SETTINGS_3, HPIPE_FFE_FORCE, 0);
	mv98dx_rmw(priv, b + HPIPE_CLK_ALIGN90, HPIPE_ALIGN90_EXT_EN, 0);
	mv98dx_rmw(priv, b + HPIPE_DFE_REG0, HPIPE_DFE_RES_FORCE, 0);
	mv98dx_rmw(priv, b + HPIPE_TRX_TRAIN_CTRL, 0, HPIPE_RX_TRAIN_EN);
	msleep(50);	/* the status bits are sticky */
	for (i = 0; i < 100; i++) {
		st = mv98dx_read(priv, b + HPIPE_TRAIN_STATUS);
		if (st & (HPIPE_TRAIN_TIMEOUT | HPIPE_TRAIN_FAILED)) {
			ret = -EIO;
			break;
		}
		if ((st & HPIPE_TRAIN_DONE) == HPIPE_TRAIN_DONE) {
			ret = 0;
			break;
		}
		usleep_range(1000, 2000);
	}
	mv98dx_rmw(priv, b + HPIPE_TRX_TRAIN_CTRL, HPIPE_RX_TRAIN_EN, 0);
	ffe = mv98dx_read(priv, b + HPIPE_ADAPTED_FFE);
	ad = mv98dx_read(priv, b + HPIPE_ADAPTED_DFE);
	res = FIELD_GET(HPIPE_ADAPTED_FFE_RES, ffe);
	cap = FIELD_GET(HPIPE_ADAPTED_FFE_CAP, ffe);
	dres = FIELD_GET(HPIPE_ADAPTED_DFE_RES, ad);
	dev_info(priv->dev,
		 "port %d RX train: %d status %#x FFE res %u cap %u DFE res %u\n",
		 port, ret, st, res, cap, dres);

	if (!ret && apply) {
		mv98dx_rmw(priv, b + HPIPE_G1_SETTINGS_3,
			   HPIPE_FFE_RES | HPIPE_FFE_CAP | HPIPE_FFE_FORCE,
			   FIELD_PREP(HPIPE_FFE_RES, res) |
			   FIELD_PREP(HPIPE_FFE_CAP, cap) | HPIPE_FFE_FORCE);
		mv98dx_rmw(priv, b + HPIPE_DFE_REG0, 0, HPIPE_DFE_RES_FORCE);
		mv98dx_rmw(priv, b + HPIPE_G1_SETTINGS_4, HPIPE_G1_DFE_RES,
			   FIELD_PREP(HPIPE_G1_DFE_RES, dres));
	} else {
		mv98dx_write(priv, b + HPIPE_G1_SETTINGS_3, g3);
		mv98dx_write(priv, b + HPIPE_G1_SETTINGS_4, g4);
		mv98dx_write(priv, b + HPIPE_CLK_ALIGN90, al);
		mv98dx_write(priv, b + HPIPE_DFE_REG0, dfe);
	}
	return ret;
}

/* PCS: 1000BASE-X of the GMAC or 10GBASE-R of the XLG MAC/MPCS */
static struct mv98dx_pcs *pcs_to_mv98dx_pcs(struct phylink_pcs *pcs)
{
	return container_of(pcs, struct mv98dx_pcs, pcs);
}

static unsigned int mv98dx_pcs_inband_caps(struct phylink_pcs *pcs,
					   phy_interface_t interface)
{
	if (interface == PHY_INTERFACE_MODE_10GBASER)
		return LINK_INBAND_DISABLE;
	return LINK_INBAND_DISABLE | LINK_INBAND_ENABLE;
}

/*
 * Receiver training before a 10GBASE-R link is reported up, so that no
 * traffic flows while it runs (like the Realtek PCS driver, which
 * calibrates once a signal is present): the PCS has block lock, the port
 * is trained once, and phylink only sees the link after that. A failed run
 * is repeated at the next poll; after MV98DX_RX_TRAIN_TRIES the link comes
 * up with the fixed settings. Returns true when the link may be reported.
 */
static bool rx_train = true;
module_param(rx_train, bool, 0644);
MODULE_PARM_DESC(rx_train, "train the 10G SFP+ receivers before link up");

#define MV98DX_RX_TRAIN_TRIES	3

static bool mv98dx_sfp_link_train(struct mv98dx_pcs *p)
{
	struct mv98dx_priv *priv = p->priv;
	int mac = mv98dx_port_to_mac(priv, p->port);
	int ret;

	if (!READ_ONCE(rx_train)) {
		p->rx_trained = true;
		return true;
	}

	ret = mv98dx_sfp_rx_train(priv, p->port, true);
	if (ret && ret != -EOPNOTSUPP &&
	    ++p->rx_train_tries < MV98DX_RX_TRAIN_TRIES)
		return false;
	if (ret && ret != -EOPNOTSUPP)
		dev_warn(priv->dev, "port %d: RX training failed (%d), using the fixed receiver settings\n",
			 p->port, ret);
	p->rx_trained = true;

	/* the training may have taken the block lock away for a moment */
	return !!(mv98dx_read(priv, XLG_BASE(mac) + XLG_MAC_STATUS) &
		  XLG_MAC_STATUS_LINK);
}

static void mv98dx_pcs_get_state(struct phylink_pcs *pcs, unsigned int neg_mode,
				 struct phylink_link_state *state)
{
	struct mv98dx_pcs *p = pcs_to_mv98dx_pcs(pcs);
	int mac = mv98dx_port_to_mac(p->priv, p->port);
	u32 val;

	if (state->interface == PHY_INTERFACE_MODE_10GBASER) {
		val = mv98dx_read(p->priv, XLG_BASE(mac) + XLG_MAC_STATUS);
		state->link = !!(val & XLG_MAC_STATUS_LINK);
		if (!state->link) {
			p->rx_trained = false;
			p->rx_train_tries = 0;
			goto no_link;
		}
		if (!p->rx_trained && !mv98dx_sfp_link_train(p)) {
			state->link = false;	/* again at the next poll */
			goto no_link;
		}
		state->speed = SPEED_10000;
		state->duplex = DUPLEX_FULL;
		return;
	}

	val = mv98dx_read(p->priv, GMAC_BASE(mac) + GMAC_STATUS);

	state->link = !!(val & GMAC_STATUS_LINK);
	state->an_complete = !!(val & GMAC_STATUS_AN_DONE);
	if (!state->link)
		goto no_link;
	state->speed = SPEED_1000;
	state->duplex = (val & GMAC_STATUS_FULL_DUPLEX) ? DUPLEX_FULL :
							   DUPLEX_HALF;
	if (val & GMAC_STATUS_RX_PAUSE)
		state->pause |= MLO_PAUSE_RX;
	if (val & GMAC_STATUS_TX_PAUSE)
		state->pause |= MLO_PAUSE_TX;
	return;

no_link:
	/*
	 * Like the PHY ports and the generic PCS helpers: no speed/duplex
	 * without a link (phylink presets the configured speed when in-band
	 * AN is off; ethtool and LuCI would show it for a port without link).
	 */
	state->speed = SPEED_UNKNOWN;
	state->duplex = DUPLEX_UNKNOWN;
	state->pause = MLO_PAUSE_NONE;
}

static int mv98dx_pcs_config(struct phylink_pcs *pcs, unsigned int neg_mode,
			     phy_interface_t interface,
			   const unsigned long *advertising,
			   bool permit_pause_to_mac)
{
	struct mv98dx_pcs *p = pcs_to_mv98dx_pcs(pcs);
	u32 an = GMAC_AN_CTRL_1000BASEX;

	mv98dx_sfp_port_init(p->priv, p->port, interface);
	if (interface == PHY_INTERFACE_MODE_10GBASER)
		return 0;

	if (neg_mode != PHYLINK_PCS_NEG_INBAND_ENABLED)
		an = GMAC_AN_CTRL_1000BASEX_FORCED;
	if (!permit_pause_to_mac)
		an &= ~GMAC_AN_FC_AUTONEG;
	mv98dx_write(p->priv,
		     GMAC_BASE(mv98dx_port_to_mac(p->priv, p->port)) +
		     GMAC_AN_CTRL, an);

	return 0;
}

static void mv98dx_pcs_an_restart(struct phylink_pcs *pcs)
{
	struct mv98dx_pcs *p = pcs_to_mv98dx_pcs(pcs);
	int mac = mv98dx_port_to_mac(p->priv, p->port);
	u32 reg = GMAC_BASE(mac) + GMAC_AN_CTRL;

	mv98dx_rmw(p->priv, reg, 0, GMAC_AN_RESTART);
	mv98dx_rmw(p->priv, reg, GMAC_AN_RESTART, 0);
}

static const struct phylink_pcs_ops mv98dx_pcs_ops = {
	.pcs_inband_caps = mv98dx_pcs_inband_caps,
	.pcs_get_state = mv98dx_pcs_get_state,
	.pcs_config = mv98dx_pcs_config,
	.pcs_an_restart = mv98dx_pcs_an_restart,
};

void mv98dx_sfp_pcs_setup(struct mv98dx_priv *priv)
{
	int i;

	for (i = 0; i < ARRAY_SIZE(priv->sfp_pcs); i++) {
		struct mv98dx_pcs *p = &priv->sfp_pcs[i];

		p->priv = priv;
		p->port = 24 + i;
		p->pcs.ops = &mv98dx_pcs_ops;
		p->pcs.poll = true;
	}
}
