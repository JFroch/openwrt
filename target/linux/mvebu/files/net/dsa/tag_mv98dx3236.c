// SPDX-License-Identifier: GPL-2.0-only
/*
 * Marvell Prestera 98DX3236 8 byte DSA tag
 *
 * The tag sits between the source MAC address and the ethertype (no
 * ethertype of its own) and always uses the extended two word form:
 *
 *   W0 31:30 CMD (0 TO_CPU, 1 FROM_CPU, 2 TO_ANALYZER, 3 FORWARD)
 *      29    frame is/was 802.1Q tagged
 *      28:24 device number
 *      23:19 port number (source for TO_CPU/FORWARD, target for FROM_CPU)
 *      15:13 user priority
 *      12    extend (1: word 1 follows)
 *      11:0  VID
 *   W1 31    extend (0: no further words)
 *      30    CFI (TO_CPU)
 *      11:10 port number bits 6:5 (TO_CPU; not needed for ports 0-27)
 *      7:0   CPU code (TO_CPU), e.g. 0x13 broadcast trapped, 0x14 broadcast
 *            mirrored, 0x16 non-IP multicast, 0x17/0x18 IPv4/IPv6 multicast
 *            mirrored, 0x19 unknown unicast mirrored, 0x41 host address
 *
 * The FROM_CPU encoding with W1 bit 15 (otherwise undocumented) was
 * observed on the CRS3xx boards.
 *
 * Why not one of the existing taggers:
 * - tag_dsa.c (DSA_TAG_PROTO_DSA/EDSA) handles the Link Street (mv88e6xxx)
 *   tag. Its word 0 looks alike, but bit 12 is CFI / part of a 3 bit TO_CPU
 *   code there, while here it announces word 1, and the 8 bit CPU code this
 *   driver needs to tell frames the switch also forwarded (flooding copies)
 *   from trapped ones only exists in word 1. EDSA adds an ethertype, which
 *   this switch does not send.
 * - The Prestera switchdev driver (drivers/net/ethernet/marvell/prestera)
 *   parses the 16 byte eDSA tag of the newer, firmware driven chips. Its
 *   words 0 and 1 match the layout above; the 16 byte form only adds wider
 *   device, port and VLAN fields (ePorts), which a 28 port switch does not
 *   need, at 8 more bytes per frame.
 *
 * Copyright (C) 2026 Jan Froch
 */

#include <linux/bitfield.h>
#include <linux/etherdevice.h>
#include <linux/if_bridge.h>
#include <linux/if_vlan.h>
#include <linux/unaligned.h>

#include "tag.h"

#define MV98DX_NAME		"mv98dx3236"
#define MV98DX_HLEN		8

#define MV98DX_W0_CMD		GENMASK(31, 30)
#define   MV98DX_CMD_TO_CPU	0
#define   MV98DX_CMD_FROM_CPU	1
#define   MV98DX_CMD_FORWARD	3
#define MV98DX_W0_TAGGED		BIT(29)
#define MV98DX_W0_DEV		GENMASK(28, 24)
#define MV98DX_W0_PORT		GENMASK(23, 19)
#define MV98DX_W0_UP		GENMASK(15, 13)
#define MV98DX_W0_EXT		BIT(12)
#define MV98DX_W0_VID		GENMASK(11, 0)
#define MV98DX_W1_CFI		BIT(30)
#define MV98DX_W1_CPU_CODE	GENMASK(7, 0)
/* CPU codes of copies of frames the hardware flooded (VLAN "mirror") */
#define   MV98DX_CODE_IP4_BC	0x13	/* IPv4 broadcast */
#define   MV98DX_CODE_MIRROR_BC	0x14	/* other broadcast */
#define   MV98DX_CODE_MIRROR_IP4MC 0x17	/* unregistered IPv4 multicast */
#define   MV98DX_CODE_MIRROR_IP6MC 0x18	/* unregistered IPv6 multicast */
#define   MV98DX_CODE_MIRROR_UC	0x19	/* unknown unicast */

/* must match the switch device number */
#define MV98DX_TX_DEV		16
/* FROM_CPU word 1 (observed, undocumented) */
#define MV98DX_TX_W1		BIT(15)
#define MV98DX_VID_NONE		0xfff

/*
 * Ports of an 802.1ad bridge take 0x88a8 as their VLAN tag (the switch
 * driver sets their TPIDs up so); everywhere else it is 0x8100.
 */
static u16 mv98dx_port_tpid(const struct dsa_port *dp)
{
	struct net_device *br = dsa_port_bridge_dev_get(dp);
	u16 proto = ETH_P_8021Q;

	if (br)
		br_vlan_get_proto(br, &proto);
	return proto;
}

static struct sk_buff *mv98dx_xmit(struct sk_buff *skb, struct net_device *dev)
{
	struct dsa_port *dp = dsa_user_to_port(dev);
	u32 w0, w1 = MV98DX_TX_W1;
	u8 *hdr;

	w0 = FIELD_PREP(MV98DX_W0_CMD, MV98DX_CMD_FROM_CPU) |
	     FIELD_PREP(MV98DX_W0_DEV, MV98DX_TX_DEV) |
	     FIELD_PREP(MV98DX_W0_PORT, dp->index) |
	     MV98DX_W0_EXT;

	/* other tags are sent as they are, as payload */
	if (skb->protocol == htons(ETH_P_8021Q) &&
	    mv98dx_port_tpid(dp) == ETH_P_8021Q) {
		u16 tci;

		/* Convert the 802.1Q header (4 bytes) into the tag: grow by
		 * the remaining 4 bytes and fill both words.
		 */
		skb_push(skb, MV98DX_HLEN - VLAN_HLEN);
		dsa_alloc_etype_header(skb, MV98DX_HLEN - VLAN_HLEN);
		hdr = dsa_etype_header_pos_tx(skb);
		tci = get_unaligned_be16(hdr + MV98DX_HLEN - VLAN_HLEN + 2);

		w0 |= MV98DX_W0_TAGGED |
		      FIELD_PREP(MV98DX_W0_UP, tci >> VLAN_PRIO_SHIFT) |
		      FIELD_PREP(MV98DX_W0_VID, tci & VLAN_VID_MASK);
		if (tci & VLAN_CFI_MASK)
			w1 |= MV98DX_W1_CFI;
	} else {
		skb_push(skb, MV98DX_HLEN);
		dsa_alloc_etype_header(skb, MV98DX_HLEN);
		hdr = dsa_etype_header_pos_tx(skb);

		w0 |= FIELD_PREP(MV98DX_W0_UP, min_t(u32, skb->priority, 7)) |
		      FIELD_PREP(MV98DX_W0_VID, MV98DX_VID_NONE);
	}

	put_unaligned_be32(w0, hdr);
	put_unaligned_be32(w1, hdr + 4);

	return skb;
}

/* the frame was (also) forwarded by the switch, not only trapped */
static bool mv98dx_hw_forwarded(u32 cmd, u32 w1)
{
	if (cmd == MV98DX_CMD_FORWARD)
		return true;

	switch (FIELD_GET(MV98DX_W1_CPU_CODE, w1)) {
	case MV98DX_CODE_IP4_BC:
	case MV98DX_CODE_MIRROR_BC:
	case MV98DX_CODE_MIRROR_IP4MC:
	case MV98DX_CODE_MIRROR_IP6MC:
	case MV98DX_CODE_MIRROR_UC:
		return true;
	default:
		return false;
	}
}

static struct sk_buff *mv98dx_rcv(struct sk_buff *skb, struct net_device *dev)
{
	unsigned int cmd, port, sdev;
	u32 w0, w1;
	u8 *hdr;

	if (unlikely(!pskb_may_pull(skb, MV98DX_HLEN)))
		return NULL;

	/* eth_type_trans() took the first two tag bytes as ethertype */
	hdr = dsa_etype_header_pos_rx(skb);
	w0 = get_unaligned_be32(hdr);
	w1 = get_unaligned_be32(hdr + 4);

	cmd = FIELD_GET(MV98DX_W0_CMD, w0);
	if (cmd != MV98DX_CMD_TO_CPU && cmd != MV98DX_CMD_FORWARD)
		return NULL;

	sdev = FIELD_GET(MV98DX_W0_DEV, w0);
	port = FIELD_GET(MV98DX_W0_PORT, w0);
	skb->dev = dsa_conduit_find_user(dev, 0, port);
	if (unlikely(!skb->dev)) {
		net_dbg_ratelimited("%s: no port %u (dev %u, w0 %08x w1 %08x)\n",
				    dev->name, port, sdev, w0, w1);
		return NULL;
	}

	if (w0 & MV98DX_W0_TAGGED) {
		u16 tci = FIELD_GET(MV98DX_W0_VID, w0) |
			  FIELD_GET(MV98DX_W0_UP, w0) << VLAN_PRIO_SHIFT;
		u8 vhdr[VLAN_HLEN];

		if (w1 & MV98DX_W1_CFI)
			tci |= VLAN_CFI_MASK;

		/* Turn the last 4 tag bytes into a VLAN header */
		put_unaligned_be16(mv98dx_port_tpid(dsa_user_to_port(skb->dev)),
				   vhdr);
		put_unaligned_be16(tci, vhdr + 2);
		memcpy(hdr + MV98DX_HLEN - VLAN_HLEN, vhdr, VLAN_HLEN);

		skb_pull_rcsum(skb, MV98DX_HLEN - VLAN_HLEN);
		dsa_strip_etype_header(skb, MV98DX_HLEN - VLAN_HLEN);
	} else {
		skb_pull_rcsum(skb, MV98DX_HLEN);
		dsa_strip_etype_header(skb, MV98DX_HLEN);
	}

	/*
	 * Frames FORWARDed to the CPU were already switched by hardware. So
	 * were the copies of broadcast, unknown unicast and unregistered IP
	 * multicast that the bridge VLANs flood in hardware ("mirror"); the
	 * helper only marks frames of offloaded bridge ports. Everything else
	 * (host addresses, non-IP multicast such as BPDUs/LLDP, standalone
	 * ports) was only trapped and is left to the software bridge.
	 */
	if (mv98dx_hw_forwarded(cmd, w1))
		dsa_default_offload_fwd_mark(skb);

	return skb;
}

static const struct dsa_device_ops mv98dx_netdev_ops = {
	.name			= MV98DX_NAME,
	.proto			= DSA_TAG_PROTO_MV98DX3236,
	.xmit			= mv98dx_xmit,
	.rcv			= mv98dx_rcv,
	.needed_headroom	= MV98DX_HLEN,
};

MODULE_DESCRIPTION("DSA tag driver for Marvell Prestera 98DX3236 switches");
MODULE_LICENSE("GPL");
MODULE_ALIAS_DSA_TAG_DRIVER(DSA_TAG_PROTO_MV98DX3236, MV98DX_NAME);

module_dsa_tag_driver(mv98dx_netdev_ops);
