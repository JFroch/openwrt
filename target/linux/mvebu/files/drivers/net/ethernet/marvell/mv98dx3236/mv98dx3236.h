/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Marvell Prestera 98DX3236 switch driver
 *
 * Copyright (C) 2026 Jan Froch
 */
#ifndef _MV98DX3236_H
#define _MV98DX3236_H

#include <linux/bitfield.h>
#include <linux/hrtimer.h>
#include <linux/if_vlan.h>
#include <linux/netdevice.h>
#include <linux/platform_device.h>
#include <linux/mutex.h>
#include <linux/phylink.h>
#include <linux/spinlock.h>
#include <linux/workqueue.h>
#include <net/flow_offload.h>
#include <net/pkt_cls.h>
#include <net/pkt_sched.h>
#include <net/switchdev.h>

/* hardware port number space (tag, tables), CPU = 63 */
#define MV98DX_NUM_PORTS		64
#define MV98DX_CPU_PORT		63
/*
 * Port numbers 0-23 are the GE ports, 24-27 the 10G capable ones (CRS326:
 * 24 and 25, CRS305: 24-27). The port number is the one of the DSA tag; its
 * MAC is the same, unless the DT port node names another one ("marvell,mac":
 * the second SFP+ cage of the CRS326 is port 25 on MAC 28).
 */
#define MV98DX_FRONT_PORTS	28
#define MV98DX_SFP_PORTS		4	/* 24-27 */
#define MV98DX_DEV_NUM		16	/* own device number (MG_GLOBAL_CTRL) */

/*
 * The 64 MiB switch window is linear for the MG unit (switch addresses
 * below 16 MiB). Everything else goes through region 1 of the address
 * completion register (MG 0x000, bits 15:8 = switch address bits 31:24).
 */
#define MV98DX_REGION1		0x1000000
#define MV98DX_REGION_OFFS	GENMASK(23, 0)	/* offset inside a region */
#define MV98DX_REGION_SEL	GENMASK(31, 24)	/* selected by ADDR_COMPL */

/* MG unit (management, CPU interface) */
#define MG_ADDR_COMPL		0x0000
#define   MG_ADDR_COMPL_REGION1	GENMASK(15, 8)
#define MG_GLOBAL_CTRL		0x0058
#define   MG_GLOBAL_CTRL_DEVNUM	GENMASK(13, 4)
#define   MG_GLOBAL_CTRL_BIT19	BIT(19)
#define MG_VENDOR_ID		0x0050
#define   MG_VENDOR_ID_VENDOR	GENMASK(15, 0)	/* PCI vendor ID */
#define MG_DEVICE_ID		0x004c
#define   MG_DEVICE_ID_REV	GENMASK(3, 0)
#define   MG_DEVICE_ID_DEV	GENMASK(19, 4)

/*
 * Per port egress enable (exact meaning unknown, probably the TXQ queue
 * enable bitmap). 0xffff lets a port send; the boot loader clears it for
 * the port it netbooted from: nothing is sent on a port with 0.
 */
#define MV98DX_EGRESS_PORT_EN(p)	(0x02800080 + (p) * 0x200)
#define   EGRESS_PORT_EN_ALL	GENMASK(15, 0)

/*
 * Tail drop profile 0 (used by all ports): [13:0] buffers, [27:14]
 * descriptors one port may use of the 5902/6144 of the chip. The boot
 * loader leaves 25/40; 100/200 are used here.
 */
#define MV98DX_TXQ_PROFILE0	0x02800030
#define MV98DX_TXQ_PROFILE0_TC0	0x02940000
#define   TXQ_LIMITS(buf, desc)	((buf) | (desc) << 14)

/*
 * Egress shaper: one token bucket per port. Every update adds TOKENS bits; updates come every 128 core
 * clocks (SLOW: 640) on the GE ports and every 64 on the 10G ports. The buckets
 * are only refilled with TB_UPDATE set (the boot loader leaves it clear):
 * without it a shaped port stops sending for good,
 * also after its shaper is switched off again.
 */
#define MV98DX_TXQ_CTRL1		0x02800004
#define   TXQ_CTRL1_TB_UPDATE	BIT(28)
/*
 * 10G port token update interval: TXQ_CTRL3_TB_XG_FW gives 64 core clocks,
 * the reset default 8.
 */
#define MV98DX_TXQ_CTRL3		0x0280000c
#define   TXQ_CTRL3_TB_XG	GENMASK(29, 18)
#define   TXQ_CTRL3_TB_XG_FW	0x20500000
#define MV98DX_PORT_TB(p)		(0x02ac0008 + (p) * 0x200)
#define   PORT_TB_EN		BIT(0)
#define   PORT_TB_SLOW		BIT(1)
#define   PORT_TB_TOKENS	GENMASK(15, 4)
#define   PORT_TB_SIZE		GENMASK(27, 16)
#define   PORT_TB_SIZE_DEFAULT	0x19	/* unit unknown */
#define MV98DX_CORE_KHZ		167000
#define MV98DX_TB_MAX_KBPS	10000000

/*
 * Trunks (LAG). Trunk numbers are 1 based.
 */
#define MV98DX_MAX_LAGS		8
#define MV98DX_LAG_MEMBERS	8
#define MV98DX_TRUNK_HASH		0x16000070
/* hash inputs: L4 ports, IP addresses, MAC addresses */
#define   TRUNK_HASH_L4		BIT(4)
#define   TRUNK_HASH_IP		BIT(5)
#define   TRUNK_HASH_MAC	BIT(7)
#define   TRUNK_HASH_ALL	(TRUNK_HASH_MAC | TRUNK_HASH_IP | TRUNK_HASH_L4)
#define MV98DX_TRUNK_PORT_ID(p)	(0x1c00002c + ((p) / 4) * 4)
#define   TRUNK_PORT_ID(p, t)	((t) << (((p) % 4) * 7))
#define MV98DX_TRUNK_MEMBER(t, i)	(0x14400000 + (t) * 0x20 + (i) * 4)
#define   TRUNK_MEMBER(p)	(MV98DX_DEV_NUM << 6 | (p))
#define   TRUNK_MEMBER_NONE	TRUNK_MEMBER(62)
#define MV98DX_TRUNK_COUNT(t)	(0x14009000 + (((t) - 1) / 8) * 4)
#define   TRUNK_COUNT(t, n)	((n) << ((((t) - 1) % 8) * 4))
/* ports that may forward frames received on trunk t */
#define MV98DX_TRUNK_NON_MEMBERS(t) (0x02a40000 + (t) * 0x10)
/* member sending for hash value i, two banks of 8 */
#define MV98DX_TRUNK_DESIGNATED(i) (0x02e4000c + (i) * 0x10)
#define   TRUNK_ALL_PORTS	0x8fffffff

/*
 * Source ID egress filter: frames of a port carry its ID (bridge port config
 * [10:6]) and only leave on the ports in the mask of that ID. Enabled per
 * egress port in MV98DX_EGR_SRC_ID_EN (reset value: all). Used as port
 * isolation matrix (like rtl83xx traffic_set): front port p has ID p + 1,
 * whose mask holds the ports of the same bridge (standalone: none), without
 * the pairs of isolated ports. ID 0 (CPU) may reach all ports.
 */
#define MV98DX_SRC_ID_PORTS(id)	(0x02a4000c + (id) * 0x10)
#define MV98DX_EGR_SRC_ID_EN	0x028001d4
#define MV98DX_SRC_ID(port)	((port) + 1)
#define MV98DX_SRC_ID_CPU_BIT	BIT(31)	/* bit 31 = CPU in port bitmaps; kept */

/*
 * Per port ingress VLAN entry (3 words, writing word 2 commits the entry),
 * fields of word 0 below.
 */
#define MV98DX_PORT_VLAN(p)	(0x16001000 + (p) * 0x10)
/* ingress port bridge config: learning, rate limits, source ID, filtering */
#define MV98DX_PORT_BRG_CFG(p)	(0x01000000 + (p) * 0x1000)
/*
 * Ingress rate limit: LIMIT units of 64 bytes (layer 2, with FCS) pass per
 * window; the window follows the speed class of the port (MV98DX_RL_SPEED_*):
 * 10.24 ms at 1G, 102.4 ms at 100M, 1.024 s at 10M, 1.024 ms on the 10G
 * ports (measured). Enables per frame kind in the port bridge config:
 * broadcast, multicast, known unicast and (not measured) unknown unicast.
 * The boot loader limits broadcast and unknown unicast on the port it
 * boots from.
 */
#define   PORT_BRG_LIMIT_BC	BIT(2)
#define   PORT_BRG_LIMIT_MC	BIT(3)
#define   PORT_BRG_LIMIT_UC	BIT(4)
#define   PORT_BRG_LIMIT_UNK_UC	BIT(11)
#define   PORT_BRG_LIMIT_ALL	(PORT_BRG_LIMIT_BC | PORT_BRG_LIMIT_MC | \
				 PORT_BRG_LIMIT_UC | PORT_BRG_LIMIT_UNK_UC)
#define MV98DX_PORT_BRG_LIMIT(p)	(0x01000010 + (p) * 0x1000)
#define   PORT_BRG_LIMIT	GENMASK(20, 5)
/* speed class of the GE ports for the rate limit window (set on link up) */
#define MV98DX_RL_SPEED_1G	0x1900000c	/* bit p: 1G */
/* bit p + 1: 100M; neither: 10M */
#define MV98DX_RL_SPEED_100M	0x19000014
/* undocumented, needed */
#define   RL_SPEED_100M_B25	BIT(25)
#define   PORT_BRG_SRC_ID	GENMASK(10, 6)
#define   PORT_BRG_LEARN_DIS	BIT(15)
/* drop VIDs the port is no member of */
#define   PORT_BRG_INGRESS_FILTER BIT(21)
#define   PORT_VLAN_TRUNK	GENMASK(6, 0)
#define   PORT_VLAN_PVID	GENMASK(26, 15)
/*
 * Each of bits 27/28 makes the port assign its PVID to tagged frames too
 * (the boot loader leaves bits 27-29 set).
 * Cleared, tagged frames are classified by their VID (verified with a looped
 * cable).
 */
#define   PORT_VLAN_FORCE_PVID	(BIT(27) | BIT(28))
/* ingress mirror to the analyzer; the boot loader leaves it set */
#define   PORT_VLAN_INGRESS_MIRROR BIT(7)

/*
 * VLAN tag ethertypes (TPIDs). The ingress table holds 8 TPIDs, each port
 * selects the ones recognised as tag (16 bit select per port; [7:0] are
 * taken as outer tag TPIDs, [15:8] as inner). The egress table holds 8
 * TPIDs too, each port has the index of the one its outer and inner tags get.
 * The reset values have 0x8100 everywhere and all bits selected. 802.1ad
 * bridges use entry 7 (0x88a8). Layout from the RouterOS register dump
 * ("TPID IN", "TPID EG", "tag0/tag1").
 */
#define MV98DX_TPID_IN(i)		(0x16000300 + ((i) / 2) * 4)
#define MV98DX_TPID_IN_SEL(p)	(0x16000310 + ((p) / 2) * 4)
#define   TPID_HALF(i)		(0xffff << (((i) & 1) * 16))
#define   TPID_HALF_VAL(i, v)	((v) << (((i) & 1) * 16))
#define   TPID_SEL_OUTER(m)	(m)
#define   TPID_SEL_INNER(m)	((m) << 8)
#define MV98DX_TPID_EG(i)		(0x1c000430 + ((i) / 2) * 4)
#define MV98DX_TPID_EG_OUTER(p)	(0x1c000440 + ((p) / 8) * 4)
#define   TPID_EG_IDX(p, v)	((v) << (((p) % 8) * 3))
#define MV98DX_TPID_ENTRIES	8
#define MV98DX_TPID_8021AD	7
/* 802.1Q ports: all entries but the 802.1ad one; 802.1ad ports: outer only */
#define   TPID_SEL_8021Q	(TPID_SEL_OUTER(0x7f) | TPID_SEL_INNER(0x7f))
#define   TPID_SEL_8021AD	TPID_SEL_OUTER(BIT(MV98DX_TPID_8021AD))

/*
 * Port mirroring (EQ unit), one analyzer is used:
 * analyzer interface 1 at 0x1400b020 (port << 7 | dev << 2, bit 20 always set),
 * global enable 0x1400b040 = 4. Ingress: port VLAN entry w0 bit 7 plus the
 * analyzer index (3 bits per port, 10 ports per word) at 0x1400b000. Egress:
 * index at 0x1400b010, bit port in 0x1400000c and bit 20 in the egress port
 * register. Verified on hardware (lan1 -> lan13, both ways).
 */
#define MV98DX_MIRR_IN_IDX(p)	(0x1400b000 + ((p) / 10) * 4)
#define MV98DX_MIRR_OUT_IDX(p)	(0x1400b010 + ((p) / 10) * 4)
#define   MIRR_IDX(p, v)	((v) << (((p) % 10) * 3))
#define MV98DX_MIRR_ANALYZER	0x1400b020
#define   MIRR_ANALYZER_MASK	(BIT(20) | GENMASK(12, 2))
#define   MIRR_ANALYZER_B20	BIT(20)
#define   MIRR_ANALYZER_PORT	GENMASK(12, 7)
#define   MIRR_ANALYZER_DEV	GENMASK(6, 2)
#define MV98DX_MIRR_GLOBAL	0x1400b040
#define   MIRR_GLOBAL_EN	4
#define MV98DX_MIRR_EGRESS_PORTS	0x1400000c
#define   EGRESS_PORT_MIRROR	BIT(20)	/* in MV98DX_EGRESS_PORT_EN() */

/*
 * VLAN table (VLT): 4 words per VID. Port membership is 2 bits per port
 * (bit 0 member, bit 1 tagged) from bit 24 of word 0 on, up to word 2
 * bit 15. The packet commands are 3 bit fields:
 * 0 forward, 1 mirror to CPU, 2 trap to CPU, 3 drop.
 */
#define MV98DX_VLAN_ENTRY(vid)	(0x03a00000 + (vid) * 0x20)
#define   VLAN_W0_VALID		BIT(0)
#define   VLAN_W0_UNREG_MC	GENMASK(5, 3)	/* non IP multicast */
#define   VLAN_W0_UNREG_IP4MC	GENMASK(8, 6)
#define   VLAN_W0_UNREG_IP6MC	GENMASK(11, 9)	/* (not verified) */
#define   VLAN_W0_UNKNOWN_UC	GENMASK(14, 12)
#define   VLAN_W2_BC_A		GENMASK(20, 18)	/* broadcast (IPv4 / other) */
#define   VLAN_W2_BC_B		GENMASK(23, 21)
/* flood VIDX 0xfff (the boot loader) */
#define   VLAN_W3_FLOOD_ALL	0x000fff40
#define   VLAN_CMD_FORWARD	0
#define   VLAN_CMD_MIRROR	1
#define   VLAN_CMD_TRAP		2
#define   VLAN_CMD_DROP		3
/*
 * Internal VIDs (see mv98dx_vid_sync). The hardware drops everything classified
 * to VID 4095, which makes it the PVID of VLAN aware ports without PVID. All
 * VLAN unaware bridges share 4094 (and so their FDB, as on Realtek; the port
 * isolation masks keep their traffic apart); standalone ports share the
 * highest VID not used otherwise (priv->standalone_vid, normally 4093), which
 * moves when a bridge starts using it as a VLAN.
 */
#define MV98DX_VID_NO_PVID	4095
#define MV98DX_VID_UNAWARE	4094

/* bridge VLAN membership as configured (front ports), see mv98dx_vlan_sync() */
struct mv98dx_vlan {
	u32 members;
	u32 untagged;
	/*
	 * Bridge ports whose bridge has the VLAN itself ("self"): one bit per
	 * port, as every port gets (and on leaving drops) its own copy of the
	 * bridge VLANs. Any bit set floods copies to the CPU.
	 */
	u32 host_ports;
	/* ports with an 802.1Q upper (VLAN netdev) of this VID */
	u32 uppers;
};

/*
 * FDB unit. Address update (AU) messages to the CPU are read from a FIFO,
 * 4 words each, 0xffffffff when empty. If nobody reads it, the FIFO fills
 * up (e.g. with aging messages) and FDB actions stall.
 */
#define MV98DX_FDB_GLOBAL		0x0b000000
#define   FDB_GLOBAL_FW_CLR	(GENMASK(7, 6) | GENMASK(20, 19))
#define   FDB_GLOBAL_FW_SET	BIT(7)	/* bits 20:19 = 0: AU msgs to FIFO */
/* lookup/learn by MAC + VID (else MAC only) */
#define   FDB_GLOBAL_IVL	BIT(3)
/* bit 1 undocumented, set at init */
#define MV98DX_FDB_CFG_68		0x0b000068
#define MV98DX_FDB_ACTION		0x0b000004
#define   FDB_ACTION_EN		BIT(0)
#define   FDB_ACTION_TRIGGER	BIT(1)
/* bits 2, 4 (undocumented): flush the dynamic entries */
#define   FDB_ACTION_FLUSH	(BIT(4) | BIT(2) | FDB_ACTION_EN)
#define   FDB_ACTION_AGE	GENMASK(10, 5)	/* ageing period, see below */
#define MV98DX_FDB_ACTION_VID	0x0b000008	/* 0xfff00000 | vid << 8 */
/*
 * Action filter: port number and the mask of the port bits to compare. The
 * upper mask bits are undocumented (live verified: port | FDB_ACTION_PORT_MATCH matches only that port).
 */
#define MV98DX_FDB_ACTION_PORT	0x0b000020
#define   FDB_ACT_PORT		GENMASK(6, 0)
#define   FDB_ACT_PORT_CMP	GENMASK(13, 7)
#define   FDB_ACT_UNDOC_CMP	GENMASK(17, 15)
#define   FDB_ACTION_PORT_MATCH	(FIELD_PREP_CONST(FDB_ACT_PORT_CMP, 0x7f) | \
				 FDB_ACT_UNDOC_CMP)
/*
 * Ageing period unit: 2350 / 167 s (167 MHz core clock), about 14 s; an
 * entry ages out after one to two periods.
 */
#define MV98DX_AGEING_UNIT_MS	14072
#define MV98DX_AGEING_MIN_MS	MV98DX_AGEING_UNIT_MS
#define MV98DX_AGEING_MAX_MS	(63 * MV98DX_AGEING_UNIT_MS)

/*
 * Frame size limits: the bridge MRU profiles (two 16 bit profiles per
 * register, the boot loader: 1522) are opened up to the maximum, the MACs limit
 * each port to its MTU.
 */
#define MV98DX_MRU_PROFILES(n)	(0x01000300 + (n) * 4)	/* n = 0..3 */
#define MV98DX_MAX_FRAME		10240
#define MV98DX_FRAME_OVERHEAD	(ETH_HLEN + VLAN_HLEN + ETH_FCS_LEN)
#define MV98DX_MAX_MTU		(MV98DX_MAX_FRAME - MV98DX_FRAME_OVERHEAD)

/*
 * IEEE reserved multicast 01:80:c2:00:00:xx: command per address (2 bits,
 * 0 = normal bridging, 2 = trap) and global enable. Trapping happens before
 * the span state check, so STP blocked ports still receive BPDUs.
 */
#define MV98DX_BRG_GLOBAL0	0x01040000
#define   BRG_GLOBAL0_IEEE_TRAP	BIT(5)
#define MV98DX_IEEE_RSVD_CMD	0x01000800	/* addresses 0x00..0x0f */
#define   IEEE_RSVD_TRAP(x)	(2 << (2 * (x)))
#define   IEEE_RSVD_DEFAULT	(IEEE_RSVD_TRAP(0x00) /* STP */ | \
				 IEEE_RSVD_TRAP(0x02) /* LACP */ | \
				 IEEE_RSVD_TRAP(0x03) /* EAPOL */ | \
				 IEEE_RSVD_TRAP(0x0e) /* LLDP */)

/*
 * VIDX (multicast port group) table: one word per group, bit 0 = CPU,
 * bit p + 1 = port p. VIDX 0xfff is the flood group (all ports). FDB entries of multicast addresses point to a VIDX.
 */
#define MV98DX_VIDX_ENTRY(n)	(0x03900000 + (n) * 0x10)
#define MV98DX_VIDX_FLOOD		0xfff
#define MV98DX_VIDX_FIRST		1
/* driver allocated groups 1..0x2ff */
#define MV98DX_VIDX_COUNT		0x2ff

/* span state group table (2 words per group, 2 bits per port) */
#define MV98DX_STG_ENTRY(n)	(0x03880000 + (n) * 0x10)
#define   STG_DISABLED		0
#define   STG_BLOCKING		1
#define   STG_LEARNING		2
#define   STG_FORWARDING	3
#define MV98DX_FDB_AU_FIFO	0x0b000034
#define   AU_FIFO_EMPTY		0xffffffff
/* message from CPU */
#define MV98DX_FDB_MSG(n)		(0x0b000040 + (n) * 4)
#define MV98DX_FDB_MSG_CTRL	0x0b000050
#define   FDB_MSG_START		BIT(0)
#define   FDB_MSG_OK		BIT(1)
/*
 * NA message: w0[31:16] = MAC bytes 4-5, w1 = MAC bytes 0-3,
 * w2 = VID | port << 18, w3 = dev << 21 | bit 7 | bit 18 static | bit 31 skip.
 * Delete = NA without static and with skip (ignored by lookups, removed
 * by the next aging pass); a static entry with skip stays forever.
 */
#define   FDB_MSG_W2_PORT	GENMASK(23, 18)
#define   FDB_MSG_W2_VIDX	GENMASK(28, 17)	/* multicast DA: port group */
#define   FDB_MSG_W3_DEV	GENMASK(25, 21)
#define   FDB_MSG_W3_BASE	BIT(7)
#define   FDB_MSG_W3_STATIC	BIT(18)
#define   FDB_MSG_W3_DELETE	BIT(31)

/*
 * FDB table: 16K entries of 4 words, readable directly. Layout as observed
 * on the live table (learned, static and deleted MAC entries):
 * MAC bits 14:0 in w0, 46:15 in w1, bit 47 in w2.
 */
#define MV98DX_FDB_ENTRY(i, w)	(0x0b400000 + (i) * 16 + (w) * 4)
#define MV98DX_FDB_ENTRIES	16384
#define   FDB_ENT_W0_VALID	BIT(0)
#define   FDB_ENT_W0_VID	GENMASK(16, 5)
#define   FDB_ENT_W0_MAC_LO	GENMASK(31, 17)
#define   FDB_ENT_W2_MAC_HI	BIT(0)
#define   FDB_ENT_W2_TRUNK	BIT(13)		/* PORT holds a trunk number */
#define   FDB_ENT_W2_PORT	GENMASK(19, 14)
#define   FDB_ENT_W2_STATIC	BIT(25)
/* set by a delete message, the entry is ignored until it ages out */
#define   FDB_ENT_W3_SKIP	BIT(9)

/* SMI masters */
#define MV98DX_SMI_MGMT(bus)	((bus) ? 0x09004054 : 0x07004054)
#define   SMI_DATA		GENMASK(15, 0)
#define   SMI_PHY		GENMASK(20, 16)
#define   SMI_REG		GENMASK(25, 21)
#define   SMI_OP_READ		BIT(26)
#define   SMI_READ_VALID	BIT(27)
#define   SMI_BUSY		BIT(28)

/*
 * Port LEDs: the LED stream of the LMS units drives the front LEDs, and the
 * state of each LED is a software controlled bit. Which stream position belongs to which port is board wiring
 * and comes from the "leds" nodes of the DT ports. The stream is as long
 * as the highest position used (LED_CTRL0_LAST: 31 on the CRS326, 7 on the
 * CRS305 where only the SFP+ cages are on it).
 */
#define MV98DX_LED_MAX		31
#define MV98DX_LED_CTRL0		0x07004100
#define MV98DX_LED_CTRL1		0x09004100
#define MV98DX_LED_DATA_LO	0x07004108
#define MV98DX_LED_DATA_HI	0x08004108
#define MV98DX_LED_DATA2_LO	0x09004108
#define MV98DX_LED_DATA2_HI	0x0a004108
/* undocumented bits set in every LED data word */
#define   LED_DATA_INIT		(BIT(31) | BIT(28) | BIT(15) | BIT(12))
/* stream control: [12:8] last LED position, other bits undocumented */
#define   LED_CTRL0_LAST	GENMASK(12, 8)
#define   LED_CTRL0_FW	0x41090000	/* undocumented */
#define MV98DX_LED_CTRL1_INIT	GENMASK(31, 8)	/* undocumented */
#define MV98DX_LED_UNIT_CFG	0x0500000c
/* meaning unknown, set at init */
#define   LED_UNIT_CFG_EN	BIT(10)

/*
 * MAC MIB counters, 32 words per MAC, clear on read. Layout as in mvpp2
 * (good octets received at 0x00, good octets sent at 0x38). They count only
 * while GMAC_CTRL0_MIB_EN is set.
 */
#define MV98DX_MIB(mac)		(0x11000000 + (mac) * 0x400)
#define MV98DX_MIB_WORDS		32
#define   MIB_GOOD_OCTETS_RX	0x00
#define   MIB_GOOD_OCTETS_TX	0x38

/*
 * SERDES lanes (SFP cages: lane 6 = MAC 24, lane 10 = MAC 28); the lane
 * registers are described in mv98dx3236_sfp.c.
 */
#define MV98DX_SERDES(lane)	(0x13000000 + (lane) * 0x1000)

/*
 * Port MAC blocks (GOP). Same register layout as the GMAC, XLG MAC and MPCS
 * of the Armada 7k/8k (Linux mvpp2); names follow mvpp2. Bits mvpp2 does
 * not describe are marked undocumented.
 */

/* XLG MAC of the 10G capable MACs (mvpp2 XLG registers at 0x100) */
#define XLG_BASE(mac)		(0x120c0000 + (mac) * 0x1000)
#define   XLG_MAC_CTRL0		0x00
#define     XLG_CTRL0_PORT_EN	BIT(0)
#define     XLG_CTRL0_MAC_RESET_DIS BIT(1)
#define     XLG_CTRL0_RX_FC_EN	BIT(7)
#define     XLG_CTRL0_TX_FC_EN	BIT(8)
#define     XLG_CTRL0_LOW	GENMASK(8, 0)
#define     XLG_CTRL0_UNDOC	BIT(9)	/* undocumented, set for 10GBASE-R */
#define   XLG_MAC_CTRL1		0x04
#define     XLG_MAC_CTRL1_MAX_RX GENMASK(12, 0)	/* max frame / 2 */
/* as mvpp2 XLG: bit 0 link (to verify) */
#define   XLG_MAC_STATUS	0x0c
#define     XLG_MAC_STATUS_LINK	BIT(0)
#define   XLG_MAC_CTRL3		0x1c
#define     XLG_MAC_CTRL3_MODE	GENMASK(15, 13)
#define     XLG_MAC_CTRL3_GMAC	FIELD_PREP_CONST(XLG_MAC_CTRL3_MODE, 0)
#define     XLG_MAC_CTRL3_10G	FIELD_PREP_CONST(XLG_MAC_CTRL3_MODE, 1)
#define   XLG_MAC_UNDOC_90	0x90	/* bit 0: see mv98dx_sfp_mac24_mode() */

/* 10G PCS (mvpp2 MPCS) */
#define MPCS_BASE(mac)		(0x12180000 + (mac) * 0x1000)
#define   MPCS_CTRL		0x014
#define     MPCS_CTRL_FWD_ERR_CONN BIT(10)
#define     MPCS_CTRL_UNDOC	(GENMASK(13, 11) | BIT(5))	/* undocumented */
#define   MPCS_CLK_RESET	0x14c
#define     MPCS_CLK_RESET_SD_TX BIT(0)
#define     MPCS_CLK_RESET_SD_RX BIT(1)
#define     MPCS_CLK_RESET_MAC	BIT(2)
#define     MPCS_CLK_RESET_ALL	(MPCS_CLK_RESET_SD_TX |		\
				 MPCS_CLK_RESET_SD_RX | MPCS_CLK_RESET_MAC)
#define     MPCS_CLK_RESET_UNDOC BIT(7)	/* undocumented, both modes */
#define     MPCS_CLK_RESET_DIV_SET BIT(11)

/* GigE MAC (same block as the mvpp2/mvneta GMAC) */
#define GMAC_BASE(mac)		(0x12000000 + (mac) * 0x1000)
#define GMAC_CTRL0		0x00
#define   GMAC_CTRL0_PORT_EN	BIT(0)
#define   GMAC_CTRL0_PORT_TYPE_1000BASEX BIT(1)
#define   GMAC_CTRL0_MIB_EN	BIT(15)
#define   GMAC_CTRL0_MAX_RX	GENMASK(14, 2)	/* max frame / 2 */
/* 1000BASE-X, max frame size 10240, enabled, MIB on */
#define   GMAC_CTRL0_1000BASEX_INIT					\
	(GMAC_CTRL0_MIB_EN | FIELD_PREP_CONST(GMAC_CTRL0_MAX_RX, 10240 / 2) | \
	 GMAC_CTRL0_PORT_TYPE_1000BASEX | GMAC_CTRL0_PORT_EN)
#define GMAC_CTRL1		0x04
#define GMAC_CTRL2		0x08
#define   GMAC_CTRL2_INBAND_AN	BIT(0)
#define   GMAC_CTRL2_PCS_EN	BIT(3)
#define   GMAC_CTRL2_PORT_RESET	BIT(6)
#define GMAC_AN_CTRL		0x0c
#define   GMAC_AN_FORCE_DOWN	BIT(0)
#define   GMAC_AN_FORCE_UP	BIT(1)
#define   GMAC_AN_INBAND_EN	BIT(2)
#define   GMAC_AN_INBAND_BYPASS	BIT(3)
#define   GMAC_AN_RESTART	BIT(4)
#define   GMAC_AN_GMII_SPEED	BIT(6)
#define   GMAC_AN_SPEED_EN	BIT(7)
#define   GMAC_AN_FC_ADV_EN	BIT(9)
#define   GMAC_AN_FC_AUTONEG	BIT(11)	/* pause from in-band AN */
#define   GMAC_AN_FULL_DUPLEX	BIT(12)
#define   GMAC_AN_DUPLEX_EN	BIT(13)
#define   GMAC_AN_UNDOC		BIT(15)	/* undocumented, always set */
#define GMAC_STATUS		0x10
#define   GMAC_STATUS_LINK	BIT(0)
#define   GMAC_STATUS_FULL_DUPLEX BIT(3)
#define   GMAC_STATUS_RX_PAUSE	BIT(4)
#define   GMAC_STATUS_TX_PAUSE	BIT(5)
#define   GMAC_STATUS_AN_DONE	BIT(11)
#define GMAC_CTRL4		0x90
#define   GMAC_CTRL4_UNDOC	BIT(1)
#define   GMAC_CTRL4_RX_FC_EN	BIT(3)
#define   GMAC_CTRL4_TX_FC_EN	BIT(4)
#define   GMAC_CTRL4_SYNC_BYPASS_DIS BIT(6)
#define   GMAC_CTRL4_QSGMII_BYPASS_ACTIVE BIT(7)
#define   GMAC_CTRL4_LOW	GENMASK(7, 0)
/* SFP ports: both bypass bits, pause in both directions */
#define   GMAC_CTRL4_SFP						\
	(GMAC_CTRL4_QSGMII_BYPASS_ACTIVE | GMAC_CTRL4_SYNC_BYPASS_DIS |	\
	 GMAC_CTRL4_TX_FC_EN | GMAC_CTRL4_RX_FC_EN | GMAC_CTRL4_UNDOC)

/* in-band AN as the boot loader sets it on copper: speed, duplex from AN */
#define GMAC_AN_CTRL_QSGMII	(GMAC_AN_UNDOC | GMAC_AN_DUPLEX_EN |	\
				 GMAC_AN_SPEED_EN | GMAC_AN_RESTART |	\
				 GMAC_AN_INBAND_EN)
/* 1000BASE-X: in-band AN, 1G full duplex, pause */
#define GMAC_AN_CTRL_1000BASEX	(GMAC_AN_UNDOC | GMAC_AN_FULL_DUPLEX |	\
				 GMAC_AN_FC_AUTONEG | GMAC_AN_FC_ADV_EN | \
				 GMAC_AN_GMII_SPEED | GMAC_AN_RESTART |	\
				 GMAC_AN_INBAND_EN)
#define GMAC_AN_CTRL_1000BASEX_FORCED					\
	(GMAC_AN_CTRL_1000BASEX & ~GMAC_AN_INBAND_EN)
/* while the port runs 10GBASE-R (XLG MAC) */
#define GMAC_AN_CTRL_10G	(GMAC_AN_UNDOC | GMAC_AN_DUPLEX_EN |	\
				 GMAC_AN_FC_AUTONEG | GMAC_AN_FC_ADV_EN | \
				 GMAC_AN_SPEED_EN | GMAC_AN_RESTART |	\
				 GMAC_AN_INBAND_EN)

struct mv98dx_priv;
struct mv98dx_port_stats;
struct mv98dx_flow;

/* ingress policy rules (tc flower), see mv98dx3236_tcam.c */
#define MV98DX_TCAM_LINES	256

struct mv98dx_pcs {
	struct phylink_pcs pcs;
	struct mv98dx_priv *priv;
	int port;
	/* receiver training after a 10GBASE-R link up, see mv98dx_sfp.c */
	struct delayed_work rx_train;
	unsigned int rx_train_tries;
};

/*
 * Properties of a packet processor model (of_device_id data). The register
 * map is shared by the family; arrays in mv98dx_priv are sized for the
 * largest model (MV98DX_FRONT_PORTS).
 */
struct mv98dx_chip_info {
	const char *name;
	unsigned int num_ports;		/* front ports 0..num_ports-1 */
	unsigned int max_mac;		/* highest port MAC (GOP) number */
	unsigned int lane_offset;	/* SERDES lane = MAC - lane_offset */
};

/*
 * A front port: its netdev and what it is part of. @bridge is set while the
 * port (directly or through its LAG) is a port of an offloaded bridge.
 */
struct mv98dx_port {
	struct mv98dx_priv *priv;
	struct net_device *ndev;
	struct device_node *np;
	int index;			/* port number */
	struct phylink *pl;
	struct phylink_config pl_config;
	struct net_device *bridge;
	struct net_device *lag;		/* offloaded LAG (bond) it is in */
	bool lag_tx_enabled;
	u8 stp_state;
	/* tc matchall rules: mirror and police */
	unsigned long mirror_cookie;
	bool mirror_ingress;
	unsigned long police_cookie;
};

/* SDMA rings of the CPU port, see mv98dx3236_rxtx.c */
struct mv98dx_desc;

#define MV98DX_RX_QUEUES	8
#define MV98DX_RX_RING		128
#define MV98DX_TX_RING		256

struct mv98dx_rx_ring {
	struct mv98dx_desc *desc;
	dma_addr_t desc_dma;
	struct sk_buff *skb[MV98DX_RX_RING];
	dma_addr_t dma[MV98DX_RX_RING];
	unsigned int next;
	struct sk_buff *jumbo;		/* multi descriptor frame in progress */
	unsigned int jumbo_left;	/* bytes still to come */
	bool jumbo_drop;		/* ... that is being dropped */
};

struct mv98dx_sdma {
	struct net_device *napi_dev;	/* dummy netdev for the NAPI context */
	struct napi_struct napi;
	struct hrtimer poll_timer;
	int irq;
	bool running;
	struct mv98dx_rx_ring rx[MV98DX_RX_QUEUES];
	struct mv98dx_desc *tx_desc;
	dma_addr_t tx_desc_dma;
	struct sk_buff *tx_skb[MV98DX_TX_RING];
	dma_addr_t tx_dma[MV98DX_TX_RING];
	unsigned int tx_head, tx_tail;
	spinlock_t tx_lock;		/* TX ring head/tail and descriptors */
	unsigned int users;		/* open ports */
};

struct mv98dx_priv {
	const struct mv98dx_chip_info *info;
	struct device *dev;
	void __iomem *regs;
	spinlock_t compl_lock;	/* address completion register */
	struct mutex smi_lock;
	struct mii_bus *smi[2];
	/* MAC of each port (DT "marvell,mac") */
	u8 port_mac[MV98DX_FRONT_PORTS];
	bool mac28;			/* a port uses MAC 28 */
	/* receiver FFE resistor of the 10G MACs 24-28 (board), 0 = default */
	u8 rx_ffe_res[5];
	struct mv98dx_pcs sfp_pcs[MV98DX_SFP_PORTS];	/* ports 24-27 */
	/* SFP ports (bitmap) with SERDES/MAC init done */
	unsigned long sfp_up;
	/* interface mode of each SFP port */
	phy_interface_t sfp_iface[MV98DX_SFP_PORTS];
	struct delayed_work au_work;	/* AU FIFO drain */
	struct mutex fdb_lock;
	u32 fdb_age;			/* FDB_ACTION_AGE field */
	u64 stg;			/* shadow of span state group 0 */
	u16 mtu[MV98DX_FRONT_PORTS];
	struct mv98dx_vlan *vlans;	/* VLAN_N_VID entries */
	struct list_head fdb_refs;	/* refcounted hardware FDB entries */
	struct mutex fdb_refs_lock;	/* also for mdbs and vidx_used */
	struct list_head mdbs;		/* offloaded multicast groups */
	DECLARE_BITMAP(vidx_used, MV98DX_VIDX_FIRST + MV98DX_VIDX_COUNT);
	u16 pvid[32];			/* bridge PVID per port, 0 = none */
	unsigned long vlan_aware;	/* ports in a VLAN filtering bridge */
	struct dentry *debugfs;
	unsigned int lag_members;	/* ports in any offloaded LAG */
	u32 lag_hash;			/* TRUNK_HASH_* in use by them */
	/* ports of an 802.1ad bridge; TPID entry 7 set up for them */
	unsigned long qinq;
	bool tpid_8021ad;
	/* ports with the isolated bridge flag */
	unsigned long isolated;
	unsigned long mirr_in;		/* ports mirrored on ingress */
	unsigned long mirr_out;		/* ports mirrored on egress */
	unsigned long shaped;		/* ports with an offloaded TBF */
	/* police_rate, speed, limit registers */
	struct mutex police_lock;
	u64 police_rate[MV98DX_FRONT_PORTS];	/* bytes/s, 0 = no policer */
	int speed[MV98DX_FRONT_PORTS];	/* link speed, for the limiter window */
	int mirr_to;			/* analyzer port, -1 if none */
	u16 standalone_vid;		/* shared VID of standalone ports */
	spinlock_t led_lock;		/* LED shadow + data registers */
	/* LED stream position of each port's link and 10G LED (DT), -1 none */
	s8 led_idx[MV98DX_FRONT_PORTS];
	s8 led_speed_idx[MV98DX_FRONT_PORTS];
	int led_last;			/* highest position used, -1 none */
	unsigned long led_link;		/* ports with link (LED on) */
	/* SFP+ ports with a 10G link (second LED) */
	unsigned long led_10g;
	unsigned long led_blank;	/* ports blanked for activity */
	u64 led_credit[MV98DX_FRONT_PORTS];	/* traffic not yet shown */
	unsigned int led_elapsed;	/* ms since the last MIB poll */
	struct delayed_work led_work;	/* activity flicker */
	/* accumulated MIB counters per port */
	struct mv98dx_port_stats *stats;
	spinlock_t stats_lock;		/* stats (MIB reads and their sums) */
	struct mutex mib_lock;		/* one MIB read sequence at a time */
	/* read-modify-write of the port VLAN entries */
	struct mutex port_vlan_lock;
	/* tc flower rules in TCAM line order, tcam_used of them */
	struct mutex tcam_lock;
	struct mv98dx_flow *tcam[MV98DX_TCAM_LINES];
	unsigned int tcam_used;
	unsigned int tcam_port_rules[MV98DX_FRONT_PORTS];
	/* rule counters in use, and their periodic collection */
	DECLARE_BITMAP(tcam_counters, MV98DX_TCAM_LINES);
	struct delayed_work tcam_work;
	/* front ports (NULL: not in the DT) */
	struct mv98dx_port *ports[MV98DX_FRONT_PORTS];
	struct mv98dx_sdma sdma;
	u8 switch_id[ETH_ALEN];		/* port parent ID */
	/* offloaded LAGs by trunk number (1..MV98DX_MAX_LAGS) */
	struct net_device *lags[MV98DX_MAX_LAGS + 1];
	struct notifier_block netdev_nb;
	struct notifier_block switchdev_nb;
	struct notifier_block switchdev_blocking_nb;
	struct workqueue_struct *wq;	/* ordered: deferred FDB events */
};

static inline int mv98dx_port_to_mac(struct mv98dx_priv *priv, int port)
{
	return priv->port_mac[port];
}

/* SERDES lane of a 10G capable MAC (98DX3236: MAC 24 -> 6 ... 28 -> 10) */
static inline int mv98dx_mac_to_lane(struct mv98dx_priv *priv, int mac)
{
	return mac - priv->info->lane_offset;
}

u32 mv98dx_read(struct mv98dx_priv *priv, u32 addr);
void mv98dx_write(struct mv98dx_priv *priv, u32 addr, u32 val);
void mv98dx_rmw(struct mv98dx_priv *priv, u32 addr, u32 clr, u32 set);
void mv98dx_port_vlan_rmw(struct mv98dx_priv *priv, int port, u32 clr,
			  u32 set);

void mv98dx_tcam_init(struct mv98dx_priv *priv);
void mv98dx_tcam_cleanup(struct mv98dx_priv *priv);
int mv98dx_cls_flower_add(struct mv98dx_priv *priv, int port,
			  struct flow_cls_offload *cls);
int mv98dx_cls_flower_del(struct mv98dx_priv *priv, int port,
			  struct flow_cls_offload *cls);
int mv98dx_cls_flower_stats(struct mv98dx_priv *priv, int port,
			    struct flow_cls_offload *cls);

int mv98dx_mdio_register(struct mv98dx_priv *priv);

void mv98dx_fdb_init(struct mv98dx_priv *priv);
void mv98dx_fdb_start(struct mv98dx_priv *priv);
void mv98dx_fdb_stop(struct mv98dx_priv *priv);
int mv98dx_fdb_flush(struct mv98dx_priv *priv);
int mv98dx_fdb_flush_port(struct mv98dx_priv *priv, int port);
int mv98dx_fdb_write_mc(struct mv98dx_priv *priv, const unsigned char *addr,
			u16 vid, u16 vidx, bool del);
void mv98dx_port_apply_mtu(struct mv98dx_priv *priv, int port);
int mv98dx_port_change_mtu(struct mv98dx_priv *priv, int port, int new_mtu);
int mv98dx_fdb_set_ageing(struct mv98dx_priv *priv, unsigned int msecs);
int mv98dx_fdb_write(struct mv98dx_priv *priv, const unsigned char *addr,
		     u16 vid, int port, bool del);
typedef int mv98dx_fdb_dump_cb_t(const unsigned char *addr, u16 vid,
				 bool is_static, void *data);
int mv98dx_fdb_dump(struct mv98dx_priv *priv, int port, unsigned int trunk,
		    mv98dx_fdb_dump_cb_t *cb, void *data);

void mv98dx_sfp_pcs_setup(struct mv98dx_priv *priv);
int mv98dx_sfp_rx_train(struct mv98dx_priv *priv, int port, bool apply);
void mv98dx_sfp_link_up(struct mv98dx_priv *priv, int port,
			phy_interface_t interface);
void mv98dx_sfp_link_down(struct mv98dx_priv *priv, int port);
void mv98dx_sfp_stop(struct mv98dx_priv *priv);
void mv98dx_debugfs_init(struct mv98dx_priv *priv);
void mv98dx_debugfs_exit(struct mv98dx_priv *priv);
int mv98dx_sfp_port_init(struct mv98dx_priv *priv, int port,
			 phy_interface_t interface);

extern const struct phylink_mac_ops mv98dx_phylink_mac_ops;
void mv98dx_phylink_get_caps(int port, struct phylink_config *config);
void mv98dx_led_init(struct mv98dx_priv *priv);
void mv98dx_port_led(struct mv98dx_priv *priv, int port, bool on);
void mv98dx_port_led_10g(struct mv98dx_priv *priv, int port, bool on);
void mv98dx_port_speed_set(struct mv98dx_priv *priv, int port, int speed);
void mv98dx_led_start(struct mv98dx_priv *priv);
int mv98dx_stats_init(struct mv98dx_priv *priv);
u64 mv98dx_stats_poll(struct mv98dx_priv *priv, int port);
void mv98dx_get_stats64(struct mv98dx_priv *priv, int port,
			struct rtnl_link_stats64 *s);
void mv98dx_get_strings(u32 stringset, u8 *data);
void mv98dx_get_ethtool_stats(struct mv98dx_priv *priv, int port, u64 *data);
int mv98dx_get_sset_count(int sset);
void mv98dx_get_pause_stats(struct mv98dx_priv *priv, int port,
			    struct ethtool_pause_stats *pause_stats);
void mv98dx_led_stop(struct mv98dx_priv *priv);
void mv98dx_port_enable(struct mv98dx_priv *priv, int port);
void mv98dx_port_disable(struct mv98dx_priv *priv, int port);

/* switching state (mv98dx3236_main.c), called with the RTNL held */
void mv98dx_port_bridge_join(struct mv98dx_port *p, struct net_device *br);
void mv98dx_port_bridge_leave(struct mv98dx_port *p);
void mv98dx_port_stp_state_set(struct mv98dx_port *p, u8 state);
int mv98dx_port_vlan_filtering(struct mv98dx_port *p, bool vlan_filtering);
int mv98dx_port_vlan_protocol(struct mv98dx_port *p, u16 proto);
int mv98dx_port_vlan_add(struct mv98dx_port *p, u16 vid, u16 flags);
int mv98dx_port_vlan_del(struct mv98dx_port *p, u16 vid);
void mv98dx_host_vlan_set(struct mv98dx_priv *priv, int port, u16 vid,
			  bool host);
void mv98dx_port_vlan_upper(struct mv98dx_port *p, u16 vid, bool add);
int mv98dx_port_fdb_add(struct mv98dx_priv *priv, int port,
			const unsigned char *addr, u16 vid);
int mv98dx_port_fdb_del(struct mv98dx_priv *priv, int port,
			const unsigned char *addr, u16 vid);
int mv98dx_port_mdb_add(struct mv98dx_priv *priv, int port, bool host,
			const unsigned char *addr, u16 vid);
int mv98dx_port_mdb_del(struct mv98dx_priv *priv, int port, bool host,
			const unsigned char *addr, u16 vid);
int mv98dx_port_bridge_flags(struct mv98dx_port *p, unsigned long mask,
			     unsigned long val);
int mv98dx_port_fast_age(struct mv98dx_port *p);
int mv98dx_set_ageing_time(struct mv98dx_priv *priv, unsigned int msecs);
int mv98dx_lag_join(struct mv98dx_port *p, struct net_device *lag,
		    struct netdev_lag_upper_info *info,
		    struct netlink_ext_ack *extack);
void mv98dx_lag_leave(struct mv98dx_port *p);
void mv98dx_lag_change(struct mv98dx_port *p);
int mv98dx_lag_id(struct mv98dx_priv *priv, struct net_device *lag);
int mv98dx_port_mirror_add(struct mv98dx_priv *priv, int port, int to,
			   bool ingress, struct netlink_ext_ack *extack);
void mv98dx_port_mirror_del(struct mv98dx_priv *priv, int port, bool ingress);
int mv98dx_port_policer_add(struct mv98dx_priv *priv, int port,
			    const struct flow_action_police *policer,
			    struct netlink_ext_ack *extack);
void mv98dx_port_policer_del(struct mv98dx_priv *priv, int port);
int mv98dx_setup_tbf(struct mv98dx_priv *priv, int port,
		     struct tc_tbf_qopt_offload *qopt);
int mv98dx_hw_setup(struct mv98dx_priv *priv);
void mv98dx_hw_teardown(struct mv98dx_priv *priv);

/* CPU port (mv98dx3236_rxtx.c) */
int mv98dx_sdma_init(struct mv98dx_priv *priv, struct platform_device *pdev);
void mv98dx_sdma_exit(struct mv98dx_priv *priv);
int mv98dx_sdma_open(struct mv98dx_priv *priv);
void mv98dx_sdma_stop(struct mv98dx_priv *priv);
netdev_tx_t mv98dx_port_xmit(struct sk_buff *skb, struct net_device *ndev);
/* DSA tag on frames to and from the CPU */
#define MV98DX_TAG_LEN		8
/* largest frame the SDMA receives, with the tag */
#define MV98DX_RX_MAX_LEN	(10240 + 16)

/* port netdevs (mv98dx3236_netdev.c) */
int mv98dx_ports_create(struct mv98dx_priv *priv);
int mv98dx_ports_register(struct mv98dx_priv *priv);
void mv98dx_ports_destroy(struct mv98dx_priv *priv);
bool mv98dx_netdev_check(const struct net_device *dev);
struct mv98dx_port *mv98dx_port_of(const struct net_device *dev);
void mv98dx_ports_wake(struct mv98dx_priv *priv);
void mv98dx_ports_stop_queues(struct mv98dx_priv *priv);

/* switchdev (mv98dx3236_switchdev.c) */
int mv98dx_switchdev_init(struct mv98dx_priv *priv);
void mv98dx_switchdev_exit(struct mv98dx_priv *priv);

/* tc (mv98dx3236_tc.c) */
int mv98dx_port_setup_tc(struct net_device *ndev, enum tc_setup_type type,
			 void *type_data);

#endif
