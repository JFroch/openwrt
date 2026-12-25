// SPDX-License-Identifier: GPL-2.0-only
/*
 * Marvell Prestera 98DX3236 - CPU port (SDMA) and the DSA tag
 *
 * The integrated ARMv7 CPU exchanges frames with the switch core through the
 * packet processor's SDMA engine in the management (MG) unit. All front port
 * netdevs share one RX ring per queue and one TX ring; frames carry an 8 byte
 * DSA tag after the source MAC address that names the port:
 *
 *   W0 31:30 CMD (0 TO_CPU, 1 FROM_CPU, 2 TO_ANALYZER, 3 FORWARD)
 *      29    frame is/was VLAN tagged
 *      28:24 device number
 *      23:19 port number (source for TO_CPU/FORWARD, target for FROM_CPU)
 *      15:13 user priority
 *      12    extend (1: word 1 follows)
 *      11:0  VID
 *   W1 31    extend (0: no further words)
 *      30    CFI (TO_CPU)
 *      7:0   CPU code (TO_CPU), e.g. 0x13 broadcast trapped, 0x14 broadcast
 *            mirrored, 0x16 non-IP multicast, 0x17/0x18 IPv4/IPv6 multicast
 *            mirrored, 0x19 unknown unicast mirrored, 0x41 host address
 *
 * The FROM_CPU encoding with W1 bit 15 (otherwise undocumented) was observed
 * on the CRS3xx boards. Words 0 and 1 match the eDSA tag parsed by the
 * upstream prestera driver; the SDMA register layout and descriptor format
 * are the same as in its prestera_rxtx.c. The DMA decode windows are set up
 * as observed on the CRS3xx boards.
 *
 * Copyright (C) 2026 Jan Froch
 */

#include <linux/bitfield.h>
#include <linux/dma-mapping.h>
#include <linux/etherdevice.h>
#include <linux/hrtimer.h>
#include <linux/if_bridge.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/mbus.h>
#include <linux/netdevice.h>
#include <linux/platform_device.h>
#include <linux/unaligned.h>

#include "mv98dx3236.h"

/* MG unit registers */
#define MG_WIN_BASE(w)			(0x20c + (w) * 8)
#define   MG_WIN_BASE_ADDR		GENMASK(31, 16)
#define   MG_WIN_ATTR			GENMASK(15, 8)
#define   MG_WIN_TARGET			GENMASK(3, 0)
#define MG_WIN_SIZE(w)			(0x210 + (w) * 8)
/* (size - 1) in 64 KiB */
#define   MG_WIN_SIZE_MASK		GENMASK(31, 16)
/* bit w = 1: window w disabled */
#define MG_WIN_ENABLE			0x254
#define MG_WIN_NUM			6

#define MG_GLOBAL_INT_CAUSE		0x0030
#define MG_GLOBAL_INT_MASK		0x0034
/* summary of SDMA_TX_INT_CAUSE */
#define   MG_INT_TX_SDMA		BIT(8)
/* summary of SDMA_RX_INT_CAUSE */
#define   MG_INT_RX_SDMA		BIT(9)

/*
 * SDMA configuration. Reset value (flash boot, nothing ran before Linux) is
 * 0x81800008: bits 23/24 swap the bytes of every 16-bit word of RX/TX data,
 * so the DSA tags are unreadable. The boot loader's etherboot leaves
 * 0x800000c8, which is verified to work.
 */
#define SDMA_CFG			0x2800
/* other bits undocumented */
#define   SDMA_CFG_INIT			0x800000c8

#define SDMA_RX_DESC(q)			(0x260c + (q) * 16)
#define SDMA_RX_QUEUE_CMD		0x2680
#define SDMA_TX_DESC(q)			(0x26c0 + (q) * 4)
#define SDMA_TX_QUEUE_CMD		0x2868
/* queue command registers: write 1 to enable / disable a queue */
#define   SDMA_QUEUE_EN(q)		BIT(q)
#define   SDMA_QUEUE_DIS_ALL		GENMASK(15, 8)
#define SDMA_RX_INT_CAUSE		0x280c
#define SDMA_TX_INT_CAUSE		0x2810
#define SDMA_RX_INT_MASK		0x2814
#define SDMA_TX_INT_MASK		0x2818
#define   SDMA_RX_INT_BUF_ALL		GENMASK(9, 2)	/* queues 0..7 */
#define   SDMA_TX_INT_END(q)		BIT(17 + (q))	/* queue ran empty */

/* Descriptor words, little endian */
struct mv98dx_desc {
	__le32 cmd;	/* status / command */
	/* RX: [29:16] packet length, [15:0] buffer size
	 * TX: [30:16] byte count incl. FCS
	 */
	__le32 len;
	__le32 buf;
	__le32 next;
};

#define DESC_OWN_DMA			BIT(31)
#define DESC_RX_EI			BIT(29)	/* interrupt on completion */
#define DESC_RX_LEN			GENMASK(29, 16)
#define DESC_RX_BUFSZ			GENMASK(15, 0)
#define DESC_TX_FIRST			BIT(21)
#define DESC_TX_LAST			BIT(20)
#define DESC_TX_CRC			BIT(12)
#define DESC_TX_LEN			GENMASK(30, 16)

#define RX_BUF_SIZE			1544	/* multiple of 8 */
#define TX_MIN_LEN			(ETH_ZLEN + MV98DX_TAG_LEN)
#define POLL_NS				(1 * NSEC_PER_MSEC)
/*
 * In IRQ mode the timer still runs as a safety net (e.g. an RX queue that
 * stopped on a full ring raises no further interrupt).
 */
#define FALLBACK_NS			(100 * NSEC_PER_MSEC)

/* DSA tag */
#define TAG_W0_CMD			GENMASK(31, 30)
#define   TAG_CMD_TO_CPU		0
#define   TAG_CMD_FROM_CPU		1
#define   TAG_CMD_FORWARD		3
#define TAG_W0_TAGGED			BIT(29)
#define TAG_W0_DEV			GENMASK(28, 24)
#define TAG_W0_PORT			GENMASK(23, 19)
#define TAG_W0_UP			GENMASK(15, 13)
#define TAG_W0_EXT			BIT(12)
#define TAG_W0_VID			GENMASK(11, 0)
#define TAG_W1_CFI			BIT(30)
#define TAG_W1_CPU_CODE			GENMASK(7, 0)
/* CPU codes of copies of frames the hardware flooded (VLAN "mirror") */
#define   CODE_IP4_BC			0x13	/* IPv4 broadcast */
#define   CODE_MIRROR_BC		0x14	/* other broadcast */
#define   CODE_MIRROR_IP4MC		0x17	/* unregistered IPv4 multicast */
#define   CODE_MIRROR_IP6MC		0x18	/* unregistered IPv6 multicast */
#define   CODE_MIRROR_UC		0x19	/* unknown unicast */
/* FROM_CPU word 1 (observed, undocumented) */
#define TAG_TX_W1			BIT(15)
#define TAG_VID_NONE			0xfff

static bool poll_mode;
module_param(poll_mode, bool, 0444);
MODULE_PARM_DESC(poll_mode, "use a 1 ms poll timer instead of the interrupt");

static inline u32 sdma_rd(struct mv98dx_priv *priv, u32 reg)
{
	return readl(priv->regs + reg);
}

static inline void sdma_wr(struct mv98dx_priv *priv, u32 reg, u32 val)
{
	writel(val, priv->regs + reg);
}

/*
 * The SDMA reaches DRAM through the MG decode windows. Program one window
 * per DRAM chip select, like mvneta does for its own windows.
 */
static void mv98dx_setup_windows(struct mv98dx_priv *priv)
{
	const struct mbus_dram_target_info *dram = mv_mbus_dram_info();
	u32 enable = GENMASK(MG_WIN_NUM - 1, 0);
	int i;

	for (i = 0; i < MG_WIN_NUM; i++) {
		sdma_wr(priv, MG_WIN_BASE(i), 0);
		sdma_wr(priv, MG_WIN_SIZE(i), 0);
	}

	for (i = 0; dram && i < dram->num_cs && i < MG_WIN_NUM; i++) {
		const struct mbus_dram_window *cs = &dram->cs[i];

		sdma_wr(priv, MG_WIN_BASE(i),
			(cs->base & MG_WIN_BASE_ADDR) |
			FIELD_PREP(MG_WIN_ATTR, cs->mbus_attr) |
			FIELD_PREP(MG_WIN_TARGET, dram->mbus_dram_target_id));
		sdma_wr(priv, MG_WIN_SIZE(i), (cs->size - 1) & MG_WIN_SIZE_MASK);
		enable &= ~BIT(i);
	}
	sdma_wr(priv, MG_WIN_ENABLE, enable);
}

static int mv98dx_rx_refill(struct mv98dx_priv *priv, struct mv98dx_rx_ring *r,
			    unsigned int i)
{
	struct sk_buff *skb;
	dma_addr_t dma;

	skb = netdev_alloc_skb(priv->sdma.napi_dev, RX_BUF_SIZE);
	if (!skb)
		return -ENOMEM;

	dma = dma_map_single(priv->dev, skb->data, RX_BUF_SIZE,
			     DMA_FROM_DEVICE);
	if (dma_mapping_error(priv->dev, dma)) {
		dev_kfree_skb_any(skb);
		return -ENOMEM;
	}

	r->skb[i] = skb;
	r->dma[i] = dma;
	r->desc[i].buf = cpu_to_le32(dma);
	r->desc[i].len = cpu_to_le32(FIELD_PREP(DESC_RX_BUFSZ, RX_BUF_SIZE));
	dma_wmb();
	r->desc[i].cmd = cpu_to_le32(DESC_OWN_DMA | DESC_RX_EI);
	return 0;
}

/* give a buffer back to the DMA after its data was copied out */
static void mv98dx_rx_rearm(struct mv98dx_priv *priv, struct mv98dx_rx_ring *r,
			    unsigned int i)
{
	dma_sync_single_for_device(priv->dev, r->dma[i], RX_BUF_SIZE,
				   DMA_FROM_DEVICE);
	dma_wmb();
	r->desc[i].cmd = cpu_to_le32(DESC_OWN_DMA | DESC_RX_EI);
}

/* the frame was (also) forwarded by the switch, not only trapped */
static bool mv98dx_hw_forwarded(u32 cmd, u32 w1)
{
	if (cmd == TAG_CMD_FORWARD)
		return true;

	switch (FIELD_GET(TAG_W1_CPU_CODE, w1)) {
	case CODE_IP4_BC:
	case CODE_MIRROR_BC:
	case CODE_MIRROR_IP4MC:
	case CODE_MIRROR_IP6MC:
	case CODE_MIRROR_UC:
		return true;
	default:
		return false;
	}
}

/* VLAN tag ethertype of a port: 0x88a8 on ports of an 802.1ad bridge */
static u16 mv98dx_port_tpid(struct mv98dx_port *p)
{
	return test_bit(p->index, &p->priv->qinq) ? ETH_P_8021AD : ETH_P_8021Q;
}

/*
 * Hand a received frame (without FCS) to its port: the tag names the port,
 * a tag of a tagged frame becomes its VLAN header again.
 */
static void mv98dx_rx_deliver(struct mv98dx_priv *priv, struct sk_buff *skb,
			      u32 len)
{
	struct mv98dx_port *p;
	unsigned int cmd, port;
	bool upper = false;
	u32 w0, w1;
	u8 *hdr;

	skb_put(skb, len - ETH_FCS_LEN);
	if (unlikely(skb->len < 2 * ETH_ALEN + MV98DX_TAG_LEN + 2))
		goto drop;

	hdr = skb->data + 2 * ETH_ALEN;
	w0 = get_unaligned_be32(hdr);
	w1 = get_unaligned_be32(hdr + 4);
	cmd = FIELD_GET(TAG_W0_CMD, w0);
	port = FIELD_GET(TAG_W0_PORT, w0);
	if (unlikely(cmd != TAG_CMD_TO_CPU && cmd != TAG_CMD_FORWARD))
		goto drop;
	p = port < MV98DX_FRONT_PORTS ? priv->ports[port] : NULL;
	if (unlikely(!p || !netif_running(p->ndev))) {
		net_dbg_ratelimited("mv98dx: frame for port %u (w0 %08x w1 %08x)\n",
				    port, w0, w1);
		goto drop;
	}

	if (w0 & TAG_W0_TAGGED) {
		u16 tci = FIELD_GET(TAG_W0_VID, w0) |
			  FIELD_GET(TAG_W0_UP, w0) << VLAN_PRIO_SHIFT;

		if (w1 & TAG_W1_CFI)
			tci |= VLAN_CFI_MASK;
		/*
		 * Frames of a VID with an 802.1Q upper go to that upper, not to
		 * the bridge of the port. The upper may be the port of another,
		 * software bridge, which must forward them: no mark.
		 */
		upper = mv98dx_port_tpid(p) == ETH_P_8021Q &&
			READ_ONCE(priv->vlans[tci & VLAN_VID_MASK].uppers) &
			BIT(p->index);
		/* the last 4 tag bytes become the VLAN header */
		put_unaligned_be16(mv98dx_port_tpid(p), hdr + 4);
		put_unaligned_be16(tci, hdr + 6);
		memmove(skb->data + VLAN_HLEN, skb->data, 2 * ETH_ALEN);
		skb_pull(skb, VLAN_HLEN);
	} else {
		memmove(skb->data + MV98DX_TAG_LEN, skb->data, 2 * ETH_ALEN);
		skb_pull(skb, MV98DX_TAG_LEN);
	}

	skb->protocol = eth_type_trans(skb, p->ndev);
	/*
	 * Frames FORWARDed to the CPU were already switched by the hardware,
	 * and so were the copies of broadcast, unknown unicast and unregistered
	 * IP multicast that bridge VLANs flood. Everything else (host
	 * addresses, non-IP multicast such as BPDUs/LLDP, standalone ports)
	 * was only trapped and is left to the software bridge.
	 */
	if (p->bridge && mv98dx_hw_forwarded(cmd, w1) && !upper)
		skb->offload_fwd_mark = 1;
	napi_gro_receive(&priv->sdma.napi, skb);
	return;

drop:
	priv->sdma.napi_dev->stats.rx_dropped++;
	dev_kfree_skb_any(skb);
}

/* one buffer of a frame longer than RX_BUF_SIZE */
static void mv98dx_rx_jumbo(struct mv98dx_priv *priv, struct mv98dx_rx_ring *r,
			    unsigned int i, u32 len)
{
	struct mv98dx_sdma *sd = &priv->sdma;
	unsigned int n;

	if (!r->jumbo && !r->jumbo_drop) {
		/* first buffer */
		r->jumbo_left = len;
		if (len > MV98DX_RX_MAX_LEN) {
			sd->napi_dev->stats.rx_length_errors++;
			r->jumbo_drop = true;
		} else {
			r->jumbo = napi_alloc_skb(&sd->napi, len);
			if (!r->jumbo) {
				sd->napi_dev->stats.rx_dropped++;
				r->jumbo_drop = true;
			}
		}
	}

	n = min_t(unsigned int, r->jumbo_left, RX_BUF_SIZE);
	if (r->jumbo) {
		dma_sync_single_for_cpu(priv->dev, r->dma[i], n,
					DMA_FROM_DEVICE);
		skb_put_data(r->jumbo, r->skb[i]->data, n);
	}
	mv98dx_rx_rearm(priv, r, i);

	r->jumbo_left -= n;
	if (r->jumbo_left)
		return;

	if (r->jumbo) {
		len = r->jumbo->len;
		skb_trim(r->jumbo, 0);
		mv98dx_rx_deliver(priv, r->jumbo, len);
	}
	r->jumbo = NULL;
	r->jumbo_drop = false;
}

static int mv98dx_rx_poll(struct mv98dx_priv *priv, int budget)
{
	struct mv98dx_sdma *sd = &priv->sdma;
	int done = 0, q;
	bool progress = true;

	while (done < budget && progress) {
		progress = false;
		for (q = 0; q < MV98DX_RX_QUEUES && done < budget; q++) {
			struct mv98dx_rx_ring *r = &sd->rx[q];
			unsigned int i = r->next;
			struct mv98dx_desc *d = &r->desc[i];
			struct sk_buff *skb;
			u32 cmd, len;

			cmd = le32_to_cpu(READ_ONCE(d->cmd));
			if (cmd & DESC_OWN_DMA)
				continue;
			dma_rmb();

			len = FIELD_GET(DESC_RX_LEN, le32_to_cpu(d->len));
			if (r->jumbo || r->jumbo_drop || len > RX_BUF_SIZE) {
				mv98dx_rx_jumbo(priv, r, i, len);
				goto next;
			}

			skb = r->skb[i];
			dma_unmap_single(priv->dev, r->dma[i], RX_BUF_SIZE,
					 DMA_FROM_DEVICE);

			if (mv98dx_rx_refill(priv, r, i)) {
				/* keep the old buffer, drop the frame */
				r->skb[i] = skb;
				r->dma[i] = dma_map_single(priv->dev, skb->data,
							   RX_BUF_SIZE,
							   DMA_FROM_DEVICE);
				dma_wmb();
				d->cmd = cpu_to_le32(DESC_OWN_DMA | DESC_RX_EI);
				sd->napi_dev->stats.rx_dropped++;
			} else if (len > ETH_FCS_LEN) {
				mv98dx_rx_deliver(priv, skb, len);
			} else {
				sd->napi_dev->stats.rx_length_errors++;
				dev_kfree_skb_any(skb);
			}
next:
			r->next = (i + 1) % MV98DX_RX_RING;
			done++;
			progress = true;
		}
	}

	/* re-enable queues that stopped on a CPU owned descriptor */
	if (done)
		sdma_wr(priv, SDMA_RX_QUEUE_CMD,
			GENMASK(MV98DX_RX_QUEUES - 1, 0));

	return done;
}

/* called with tx_lock held */
static void __mv98dx_tx_reclaim(struct mv98dx_priv *priv)
{
	struct mv98dx_sdma *sd = &priv->sdma;
	unsigned int pkts = 0;

	while (sd->tx_tail != sd->tx_head) {
		unsigned int i = sd->tx_tail;
		struct sk_buff *skb = sd->tx_skb[i];

		if (le32_to_cpu(READ_ONCE(sd->tx_desc[i].cmd)) & DESC_OWN_DMA)
			break;

		dma_unmap_single(priv->dev, sd->tx_dma[i], skb->len,
				 DMA_TO_DEVICE);
		pkts++;
		dev_consume_skb_any(skb);
		sd->tx_skb[i] = NULL;
		sd->tx_tail = (i + 1) % MV98DX_TX_RING;
	}
	if (pkts)
		mv98dx_ports_wake(priv);
}

static void mv98dx_tx_reclaim(struct mv98dx_priv *priv)
{
	spin_lock(&priv->sdma.tx_lock);
	__mv98dx_tx_reclaim(priv);
	spin_unlock(&priv->sdma.tx_lock);
}

static int mv98dx_napi_poll(struct napi_struct *napi, int budget)
{
	struct mv98dx_sdma *sd = container_of(napi, struct mv98dx_sdma, napi);
	struct mv98dx_priv *priv = container_of(sd, struct mv98dx_priv, sdma);
	int done;

	mv98dx_tx_reclaim(priv);
	done = mv98dx_rx_poll(priv, budget);

	if (done < budget && napi_complete_done(napi, done) && !poll_mode) {
		sdma_wr(priv, SDMA_RX_INT_MASK, SDMA_RX_INT_BUF_ALL);
		/*
		 * Completed TX descriptors are also reclaimed from the xmit
		 * path; only ask for a "queue empty" interrupt while frames
		 * are still in flight.
		 */
		if (READ_ONCE(sd->tx_head) != READ_ONCE(sd->tx_tail))
			sdma_wr(priv, SDMA_TX_INT_MASK, SDMA_TX_INT_END(0));
	}

	return done;
}

static enum hrtimer_restart mv98dx_poll_timer(struct hrtimer *t)
{
	struct mv98dx_sdma *sd = container_of(t, struct mv98dx_sdma,
					      poll_timer);

	napi_schedule(&sd->napi);
	hrtimer_forward_now(t, ns_to_ktime(poll_mode ? POLL_NS : FALLBACK_NS));
	return HRTIMER_RESTART;
}

static irqreturn_t mv98dx_irq(int irq, void *dev_id)
{
	struct mv98dx_priv *priv = dev_id;
	u32 rx = sdma_rd(priv, SDMA_RX_INT_CAUSE);	/* read clears */
	u32 tx = sdma_rd(priv, SDMA_TX_INT_CAUSE);

	if (!(rx | tx))
		return IRQ_NONE;

	sdma_wr(priv, SDMA_RX_INT_MASK, 0);
	sdma_wr(priv, SDMA_TX_INT_MASK, 0);
	napi_schedule(&priv->sdma.napi);
	return IRQ_HANDLED;
}

/*
 * Put the FROM_CPU tag on a frame of a port. An 802.1Q header of a port that
 * takes 0x8100 tags becomes part of the tag (the port sends the frame
 * tagged); other headers are sent as they are, as payload.
 */
static int mv98dx_tag_push(struct mv98dx_port *p, struct sk_buff *skb)
{
	u32 w0, w1 = TAG_TX_W1;
	u8 *hdr;

	/* no VLAN TX offload: the core put any tag into the frame */
	if (skb_cow_head(skb, MV98DX_TAG_LEN))
		return -ENOMEM;

	w0 = FIELD_PREP(TAG_W0_CMD, TAG_CMD_FROM_CPU) |
	     FIELD_PREP(TAG_W0_DEV, MV98DX_DEV_NUM) |
	     FIELD_PREP(TAG_W0_PORT, p->index) |
	     TAG_W0_EXT;

	if (eth_hdr(skb)->h_proto == htons(ETH_P_8021Q) &&
	    mv98dx_port_tpid(p) == ETH_P_8021Q) {
		u16 tci;

		/* grow by 4 bytes, the 802.1Q header gives the other 4 */
		skb_push(skb, MV98DX_TAG_LEN - VLAN_HLEN);
		memmove(skb->data, skb->data + MV98DX_TAG_LEN - VLAN_HLEN,
			2 * ETH_ALEN);
		hdr = skb->data + 2 * ETH_ALEN;
		tci = get_unaligned_be16(hdr + MV98DX_TAG_LEN - VLAN_HLEN + 2);

		w0 |= TAG_W0_TAGGED |
		      FIELD_PREP(TAG_W0_UP, tci >> VLAN_PRIO_SHIFT) |
		      FIELD_PREP(TAG_W0_VID, tci & VLAN_VID_MASK);
		if (tci & VLAN_CFI_MASK)
			w1 |= TAG_W1_CFI;
	} else {
		skb_push(skb, MV98DX_TAG_LEN);
		memmove(skb->data, skb->data + MV98DX_TAG_LEN, 2 * ETH_ALEN);
		hdr = skb->data + 2 * ETH_ALEN;

		w0 |= FIELD_PREP(TAG_W0_UP, min_t(u32, skb->priority, 7)) |
		      FIELD_PREP(TAG_W0_VID, TAG_VID_NONE);
	}

	put_unaligned_be32(w0, hdr);
	put_unaligned_be32(w1, hdr + 4);
	return 0;
}

netdev_tx_t mv98dx_port_xmit(struct sk_buff *skb, struct net_device *ndev)
{
	struct mv98dx_port *p = netdev_priv(ndev);
	struct mv98dx_priv *priv = p->priv;
	struct mv98dx_sdma *sd = &priv->sdma;
	unsigned int i, len;
	dma_addr_t dma;

	skb_reset_mac_header(skb);
	if (mv98dx_tag_push(p, skb)) {
		dev_kfree_skb_any(skb);
		dev_core_stats_tx_dropped_inc(ndev);
		return NETDEV_TX_OK;
	}
	/* frees the skb on failure */
	if (skb_put_padto(skb, TX_MIN_LEN)) {
		dev_core_stats_tx_dropped_inc(ndev);
		return NETDEV_TX_OK;
	}

	spin_lock_bh(&sd->tx_lock);
	__mv98dx_tx_reclaim(priv);
	i = sd->tx_head;
	if ((i + 1) % MV98DX_TX_RING == sd->tx_tail) {
		/* the ring is shared: all ports wait for room */
		mv98dx_ports_stop_queues(priv);
		if (!poll_mode)
			sdma_wr(priv, SDMA_TX_INT_MASK, SDMA_TX_INT_END(0));
		spin_unlock_bh(&sd->tx_lock);
		dev_kfree_skb_any(skb);
		dev_core_stats_tx_dropped_inc(ndev);
		return NETDEV_TX_OK;
	}

	len = skb->len;
	dma = dma_map_single(priv->dev, skb->data, len, DMA_TO_DEVICE);
	if (dma_mapping_error(priv->dev, dma)) {
		spin_unlock_bh(&sd->tx_lock);
		dev_kfree_skb_any(skb);
		dev_core_stats_tx_dropped_inc(ndev);
		return NETDEV_TX_OK;
	}

	sd->tx_skb[i] = skb;
	sd->tx_dma[i] = dma;
	sd->tx_desc[i].buf = cpu_to_le32(dma);
	sd->tx_desc[i].len = cpu_to_le32(FIELD_PREP(DESC_TX_LEN,
						    len + ETH_FCS_LEN));
	dma_wmb();
	sd->tx_desc[i].cmd = cpu_to_le32(DESC_OWN_DMA | DESC_TX_FIRST |
					 DESC_TX_LAST | DESC_TX_CRC);
	sd->tx_head = (i + 1) % MV98DX_TX_RING;
	/* writel() orders the descriptor writes before the doorbell */
	sdma_wr(priv, SDMA_TX_QUEUE_CMD, SDMA_QUEUE_EN(0));

	if ((sd->tx_head + 1) % MV98DX_TX_RING == sd->tx_tail) {
		mv98dx_ports_stop_queues(priv);
		if (!poll_mode)
			sdma_wr(priv, SDMA_TX_INT_MASK, SDMA_TX_INT_END(0));
	}
	spin_unlock_bh(&sd->tx_lock);

	return NETDEV_TX_OK;
}

static void mv98dx_free_rings(struct mv98dx_priv *priv)
{
	struct mv98dx_sdma *sd = &priv->sdma;
	int q, i;

	for (q = 0; q < MV98DX_RX_QUEUES; q++) {
		struct mv98dx_rx_ring *r = &sd->rx[q];

		for (i = 0; i < MV98DX_RX_RING; i++) {
			if (!r->skb[i])
				continue;
			dma_unmap_single(priv->dev, r->dma[i], RX_BUF_SIZE,
					 DMA_FROM_DEVICE);
			dev_kfree_skb_any(r->skb[i]);
			r->skb[i] = NULL;
		}
		dev_kfree_skb_any(r->jumbo);
		r->jumbo = NULL;
		r->jumbo_drop = false;
	}
	for (i = 0; i < MV98DX_TX_RING; i++) {
		if (!sd->tx_skb[i])
			continue;
		dma_unmap_single(priv->dev, sd->tx_dma[i], sd->tx_skb[i]->len,
				 DMA_TO_DEVICE);
		dev_kfree_skb_any(sd->tx_skb[i]);
		sd->tx_skb[i] = NULL;
	}
}

/* start the rings with the first open port (RTNL held) */
int mv98dx_sdma_open(struct mv98dx_priv *priv)
{
	struct mv98dx_sdma *sd = &priv->sdma;
	unsigned int next;
	int q, i, ret;

	if (sd->users++)
		return 0;

	/* stop everything before touching the rings */
	sdma_wr(priv, SDMA_RX_QUEUE_CMD, SDMA_QUEUE_DIS_ALL);
	sdma_wr(priv, SDMA_TX_QUEUE_CMD, SDMA_QUEUE_DIS_ALL);
	mv98dx_setup_windows(priv);
	sdma_wr(priv, SDMA_CFG, SDMA_CFG_INIT);

	for (q = 0; q < MV98DX_RX_QUEUES; q++) {
		struct mv98dx_rx_ring *r = &sd->rx[q];

		r->next = 0;
		for (i = 0; i < MV98DX_RX_RING; i++) {
			next = (i + 1) % MV98DX_RX_RING;
			r->desc[i].next = cpu_to_le32(r->desc_dma +
						      next * sizeof(*r->desc));
			ret = mv98dx_rx_refill(priv, r, i);
			if (ret)
				goto err;
		}
		sdma_wr(priv, SDMA_RX_DESC(q), r->desc_dma);
	}

	for (i = 0; i < MV98DX_TX_RING; i++) {
		sd->tx_desc[i].cmd = 0;
		sd->tx_desc[i].len = 0;
		sd->tx_desc[i].next = cpu_to_le32(sd->tx_desc_dma +
			((i + 1) % MV98DX_TX_RING) * sizeof(struct mv98dx_desc));
	}
	sd->tx_head = 0;
	sd->tx_tail = 0;
	sdma_wr(priv, SDMA_TX_DESC(0), sd->tx_desc_dma);

	napi_enable(&sd->napi);
	sdma_wr(priv, SDMA_RX_QUEUE_CMD, GENMASK(MV98DX_RX_QUEUES - 1, 0));

	hrtimer_start(&sd->poll_timer,
		      ns_to_ktime(poll_mode ? POLL_NS : FALLBACK_NS),
		      HRTIMER_MODE_REL);
	if (!poll_mode) {
		sdma_rd(priv, SDMA_RX_INT_CAUSE);
		sdma_rd(priv, SDMA_TX_INT_CAUSE);
		sdma_wr(priv, SDMA_RX_INT_MASK, SDMA_RX_INT_BUF_ALL);
		sdma_wr(priv, SDMA_TX_INT_MASK, 0);	/* enabled on demand */
		sdma_wr(priv, MG_GLOBAL_INT_MASK,
			sdma_rd(priv, MG_GLOBAL_INT_MASK) |
			MG_INT_RX_SDMA | MG_INT_TX_SDMA);
	}
	sd->running = true;
	return 0;

err:
	mv98dx_free_rings(priv);
	sd->users--;
	return ret;
}

static void __mv98dx_sdma_stop(struct mv98dx_priv *priv)
{
	struct mv98dx_sdma *sd = &priv->sdma;

	if (!sd->running)
		return;
	sd->running = false;
	hrtimer_cancel(&sd->poll_timer);
	sdma_wr(priv, MG_GLOBAL_INT_MASK, sdma_rd(priv, MG_GLOBAL_INT_MASK) &
		~(MG_INT_RX_SDMA | MG_INT_TX_SDMA));
	sdma_wr(priv, SDMA_RX_INT_MASK, 0);
	sdma_wr(priv, SDMA_TX_INT_MASK, 0);
	sdma_wr(priv, SDMA_RX_QUEUE_CMD, SDMA_QUEUE_DIS_ALL);
	sdma_wr(priv, SDMA_TX_QUEUE_CMD, SDMA_QUEUE_DIS_ALL);
	napi_disable(&sd->napi);
	mv98dx_free_rings(priv);
}

/* stop the rings with the last port (RTNL held); also used at shutdown */
void mv98dx_sdma_stop(struct mv98dx_priv *priv)
{
	struct mv98dx_sdma *sd = &priv->sdma;

	if (sd->users && --sd->users)
		return;
	__mv98dx_sdma_stop(priv);
}

int mv98dx_sdma_init(struct mv98dx_priv *priv, struct platform_device *pdev)
{
	size_t desc_size = sizeof(struct mv98dx_desc);
	struct mv98dx_sdma *sd = &priv->sdma;
	struct device *dev = priv->dev;
	int q, ret;

	spin_lock_init(&sd->tx_lock);
	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (ret)
		return ret;

	for (q = 0; q < MV98DX_RX_QUEUES; q++) {
		sd->rx[q].desc = dmam_alloc_coherent(dev,
						     MV98DX_RX_RING * desc_size,
						     &sd->rx[q].desc_dma,
						     GFP_KERNEL);
		if (!sd->rx[q].desc)
			return -ENOMEM;
	}
	sd->tx_desc = dmam_alloc_coherent(dev, MV98DX_TX_RING * desc_size,
					  &sd->tx_desc_dma, GFP_KERNEL);
	if (!sd->tx_desc)
		return -ENOMEM;

	/* RX and TX of all ports share one NAPI context */
	sd->napi_dev = alloc_netdev_dummy(0);
	if (!sd->napi_dev)
		return -ENOMEM;
	netif_napi_add(sd->napi_dev, &sd->napi, mv98dx_napi_poll);
	hrtimer_setup(&sd->poll_timer, mv98dx_poll_timer, CLOCK_MONOTONIC,
		      HRTIMER_MODE_REL);

	if (!poll_mode) {
		/* first interrupt of the packet processor: MG global */
		sd->irq = platform_get_irq(pdev, 0);
		if (sd->irq < 0) {
			ret = sd->irq;
			goto err;
		}
		ret = devm_request_irq(dev, sd->irq, mv98dx_irq, IRQF_SHARED,
				       dev_name(dev), priv);
		if (ret)
			goto err;
	}
	dev_info(dev, "SDMA CPU port, %s mode\n", poll_mode ? "poll" : "irq");
	return 0;

err:
	netif_napi_del(&sd->napi);
	free_netdev(sd->napi_dev);
	sd->napi_dev = NULL;
	return ret;
}

void mv98dx_sdma_exit(struct mv98dx_priv *priv)
{
	struct mv98dx_sdma *sd = &priv->sdma;

	if (!sd->napi_dev)
		return;
	rtnl_lock();
	__mv98dx_sdma_stop(priv);
	sd->users = 0;
	rtnl_unlock();
	if (sd->irq > 0)
		devm_free_irq(priv->dev, sd->irq, priv);
	netif_napi_del(&sd->napi);
	free_netdev(sd->napi_dev);
	sd->napi_dev = NULL;
}
