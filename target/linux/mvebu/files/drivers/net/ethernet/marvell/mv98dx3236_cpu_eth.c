// SPDX-License-Identifier: GPL-2.0-only
/*
 * Marvell Prestera 98DX3236 CPU port Ethernet driver
 *
 * The integrated ARMv7 CPU exchanges frames with the switch core through the
 * packet processor's SDMA engine in the management (MG) unit. This driver
 * sets up the SDMA RX/TX descriptor rings and acts as DSA conduit for the
 * mv98dx3236 DSA switch driver. Frames are passed on including the 8 byte DSA
 * tag after the source MAC, which is handled by the "mv98dx3236" DSA tagger.
 *
 * The SDMA register layout and descriptor format are the same as in the
 * upstream prestera driver (prestera_rxtx.c); the DMA decode windows are
 * set up as observed on the CRS3xx boards.
 *
 * Copyright (C) 2026 Jan Froch
 */

#include <linux/bitfield.h>
#include <linux/dma-mapping.h>
#include <linux/etherdevice.h>
#include <linux/hrtimer.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/mbus.h>
#include <linux/module.h>
#include <linux/netdevice.h>
#include <linux/of.h>
#include <linux/of_net.h>
#include <linux/platform_device.h>

#define DRV_NAME			"mv98dx3236-cpu-eth"

/* MG unit registers (offsets from the start of the switch window) */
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
 * so the DSA tags are unreadable and nothing reaches the user ports.
 * The boot loader's etherboot leaves 0x800000c8, which is verified to work.
 */
#define SDMA_CFG			0x2800
/* reset value, see above */
#define   SDMA_CFG_BYTE_SWAP		(BIT(24) | BIT(23))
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
#define   SDMA_RX_INT_BUF(q)		BIT(2 + (q))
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

#define RX_QUEUES			8
#define RX_RING				128
#define TX_RING				256
#define RX_BUF_SIZE			1544	/* multiple of 8 */
/*
 * Larger frames are spread over several descriptors by the SDMA; the first
 * one carries the total length. They are copied into one skb.
 */
/* switch MRU + DSA tag */
#define RX_MAX_LEN			(10240 + 16)
#define TX_MIN_LEN			(ETH_ZLEN + 8)	/* incl. DSA tag */
#define POLL_NS				(1 * NSEC_PER_MSEC)
/*
 * In IRQ mode the timer still runs as a safety net (e.g. an RX queue that
 * stopped on a full ring raises no further interrupt).
 */
#define FALLBACK_NS			(100 * NSEC_PER_MSEC)

struct mv98dx_rx_ring {
	struct mv98dx_desc *desc;
	dma_addr_t desc_dma;
	struct sk_buff *skb[RX_RING];
	dma_addr_t dma[RX_RING];
	unsigned int next;
	struct sk_buff *jumbo;		/* multi descriptor frame in progress */
	unsigned int jumbo_left;	/* bytes still to come */
	bool jumbo_drop;		/* ... that is being dropped */
};

struct mv98dx_cpu_eth {
	struct device *dev;
	struct net_device *ndev;
	void __iomem *base;
	struct napi_struct napi;
	struct hrtimer poll_timer;
	int irq;

	struct mv98dx_rx_ring rx[RX_QUEUES];

	struct mv98dx_desc *tx_desc;
	dma_addr_t tx_desc_dma;
	struct sk_buff *tx_skb[TX_RING];
	dma_addr_t tx_dma[TX_RING];
	unsigned int tx_head, tx_tail;
	spinlock_t tx_lock;		/* TX ring head/tail and descriptors */
};

static bool poll_mode;
module_param(poll_mode, bool, 0444);
MODULE_PARM_DESC(poll_mode, "use a 1 ms poll timer instead of the interrupt");

static inline u32 mv98dx_rd(struct mv98dx_cpu_eth *p, u32 reg)
{
	return readl(p->base + reg);
}

static inline void mv98dx_wr(struct mv98dx_cpu_eth *p, u32 reg, u32 val)
{
	writel(val, p->base + reg);
}

/*
 * The SDMA reaches DRAM through the MG decode windows. Program one window
 * per DRAM chip select, like mvneta does for its own windows.
 */
static void mv98dx_setup_windows(struct mv98dx_cpu_eth *p)
{
	const struct mbus_dram_target_info *dram = mv_mbus_dram_info();
	u32 enable = GENMASK(MG_WIN_NUM - 1, 0);
	int i;

	for (i = 0; i < MG_WIN_NUM; i++) {
		mv98dx_wr(p, MG_WIN_BASE(i), 0);
		mv98dx_wr(p, MG_WIN_SIZE(i), 0);
	}

	for (i = 0; dram && i < dram->num_cs && i < MG_WIN_NUM; i++) {
		const struct mbus_dram_window *cs = &dram->cs[i];

		mv98dx_wr(p, MG_WIN_BASE(i),
			  (cs->base & MG_WIN_BASE_ADDR) |
			  FIELD_PREP(MG_WIN_ATTR, cs->mbus_attr) |
			  FIELD_PREP(MG_WIN_TARGET, dram->mbus_dram_target_id));
		mv98dx_wr(p, MG_WIN_SIZE(i), (cs->size - 1) & MG_WIN_SIZE_MASK);
		enable &= ~BIT(i);
		dev_info(p->dev,
			 "SDMA window %d: base %#llx size %#llx attr %#x\n",
			 i, (u64)cs->base, (u64)cs->size, cs->mbus_attr);
	}
	mv98dx_wr(p, MG_WIN_ENABLE, enable);
}

static int mv98dx_rx_refill(struct mv98dx_cpu_eth *p, struct mv98dx_rx_ring *r,
			    unsigned int i)
{
	struct sk_buff *skb;
	dma_addr_t dma;

	skb = netdev_alloc_skb(p->ndev, RX_BUF_SIZE);
	if (!skb)
		return -ENOMEM;

	dma = dma_map_single(p->dev, skb->data, RX_BUF_SIZE, DMA_FROM_DEVICE);
	if (dma_mapping_error(p->dev, dma)) {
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
static void mv98dx_rx_rearm(struct mv98dx_cpu_eth *p, struct mv98dx_rx_ring *r,
			    unsigned int i)
{
	dma_sync_single_for_device(p->dev, r->dma[i], RX_BUF_SIZE,
				   DMA_FROM_DEVICE);
	dma_wmb();
	r->desc[i].cmd = cpu_to_le32(DESC_OWN_DMA | DESC_RX_EI);
}

static void mv98dx_rx_deliver(struct mv98dx_cpu_eth *p, struct sk_buff *skb,
			      u32 len)
{
	struct net_device *ndev = p->ndev;

	skb_put(skb, len - ETH_FCS_LEN);
	skb->protocol = eth_type_trans(skb, ndev);
	ndev->stats.rx_packets++;
	ndev->stats.rx_bytes += len;
	napi_gro_receive(&p->napi, skb);
}

/* one buffer of a frame longer than RX_BUF_SIZE */
static void mv98dx_rx_jumbo(struct mv98dx_cpu_eth *p, struct mv98dx_rx_ring *r,
			    unsigned int i, u32 cmd, u32 len)
{
	struct net_device *ndev = p->ndev;
	unsigned int n;

	if (!r->jumbo && !r->jumbo_drop) {
		/* first buffer */
		netdev_dbg(ndev, "multi descriptor frame: len %u cmd %08x\n",
			   len, cmd);
		r->jumbo_left = len;
		if (len > RX_MAX_LEN) {
			ndev->stats.rx_length_errors++;
			r->jumbo_drop = true;
		} else {
			r->jumbo = napi_alloc_skb(&p->napi, len);
			if (!r->jumbo) {
				ndev->stats.rx_dropped++;
				r->jumbo_drop = true;
			}
		}
	}

	n = min_t(unsigned int, r->jumbo_left, RX_BUF_SIZE);
	if (r->jumbo) {
		dma_sync_single_for_cpu(p->dev, r->dma[i], n, DMA_FROM_DEVICE);
		skb_put_data(r->jumbo, r->skb[i]->data, n);
	}
	mv98dx_rx_rearm(p, r, i);

	r->jumbo_left -= n;
	if (r->jumbo_left)
		return;

	if (r->jumbo) {
		len = r->jumbo->len;
		skb_trim(r->jumbo, 0);
		mv98dx_rx_deliver(p, r->jumbo, len);
	}
	r->jumbo = NULL;
	r->jumbo_drop = false;
}

static int mv98dx_rx_poll(struct mv98dx_cpu_eth *p, int budget)
{
	struct net_device *ndev = p->ndev;
	int done = 0, q;
	bool progress = true;

	while (done < budget && progress) {
		progress = false;
		for (q = 0; q < RX_QUEUES && done < budget; q++) {
			struct mv98dx_rx_ring *r = &p->rx[q];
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
				mv98dx_rx_jumbo(p, r, i, cmd, len);
				goto next;
			}

			skb = r->skb[i];
			dma_unmap_single(p->dev, r->dma[i], RX_BUF_SIZE,
					 DMA_FROM_DEVICE);

			if (mv98dx_rx_refill(p, r, i)) {
				/* keep the old buffer, drop the frame */
				r->skb[i] = skb;
				r->dma[i] = dma_map_single(p->dev, skb->data,
							   RX_BUF_SIZE,
							   DMA_FROM_DEVICE);
				dma_wmb();
				d->cmd = cpu_to_le32(DESC_OWN_DMA | DESC_RX_EI);
				ndev->stats.rx_dropped++;
			} else if (len > ETH_FCS_LEN) {
				mv98dx_rx_deliver(p, skb, len);
			} else {
				ndev->stats.rx_length_errors++;
				dev_kfree_skb_any(skb);
			}
next:
			r->next = (i + 1) % RX_RING;
			done++;
			progress = true;
		}
	}

	/* re-enable queues that stopped on a CPU owned descriptor */
	if (done)
		mv98dx_wr(p, SDMA_RX_QUEUE_CMD, GENMASK(RX_QUEUES - 1, 0));

	return done;
}

/* called with tx_lock held */
static void __mv98dx_tx_reclaim(struct mv98dx_cpu_eth *p)
{
	struct net_device *ndev = p->ndev;
	unsigned int pkts = 0, bytes = 0;

	while (p->tx_tail != p->tx_head) {
		unsigned int i = p->tx_tail;
		struct sk_buff *skb = p->tx_skb[i];

		if (le32_to_cpu(READ_ONCE(p->tx_desc[i].cmd)) & DESC_OWN_DMA)
			break;

		dma_unmap_single(p->dev, p->tx_dma[i], skb->len, DMA_TO_DEVICE);
		pkts++;
		bytes += skb->len;
		dev_consume_skb_any(skb);
		p->tx_skb[i] = NULL;
		p->tx_tail = (i + 1) % TX_RING;
	}
	ndev->stats.tx_packets += pkts;
	ndev->stats.tx_bytes += bytes;
	netdev_completed_queue(ndev, pkts, bytes);
	if (pkts && netif_queue_stopped(ndev))
		netif_wake_queue(ndev);
}

static void mv98dx_tx_reclaim(struct mv98dx_cpu_eth *p)
{
	spin_lock(&p->tx_lock);
	__mv98dx_tx_reclaim(p);
	spin_unlock(&p->tx_lock);
}

static int mv98dx_napi_poll(struct napi_struct *napi, int budget)
{
	struct mv98dx_cpu_eth *p = container_of(napi, typeof(*p), napi);
	int done;

	mv98dx_tx_reclaim(p);
	done = mv98dx_rx_poll(p, budget);

	if (done < budget && napi_complete_done(napi, done) && !poll_mode) {
		mv98dx_wr(p, SDMA_RX_INT_MASK, SDMA_RX_INT_BUF_ALL);
		/*
		 * Completed TX descriptors are also reclaimed from the xmit
		 * path; only ask for a "queue empty" interrupt while frames
		 * are still in flight.
		 */
		if (READ_ONCE(p->tx_head) != READ_ONCE(p->tx_tail))
			mv98dx_wr(p, SDMA_TX_INT_MASK, SDMA_TX_INT_END(0));
	}

	return done;
}

static enum hrtimer_restart mv98dx_poll_timer(struct hrtimer *t)
{
	struct mv98dx_cpu_eth *p = container_of(t, typeof(*p), poll_timer);

	napi_schedule(&p->napi);
	hrtimer_forward_now(t, ns_to_ktime(poll_mode ? POLL_NS : FALLBACK_NS));
	return HRTIMER_RESTART;
}

static irqreturn_t mv98dx_irq(int irq, void *dev_id)
{
	struct mv98dx_cpu_eth *p = dev_id;
	u32 rx = mv98dx_rd(p, SDMA_RX_INT_CAUSE);	/* read clears */
	u32 tx = mv98dx_rd(p, SDMA_TX_INT_CAUSE);

	if (!(rx | tx))
		return IRQ_NONE;

	mv98dx_wr(p, SDMA_RX_INT_MASK, 0);
	mv98dx_wr(p, SDMA_TX_INT_MASK, 0);
	napi_schedule(&p->napi);
	return IRQ_HANDLED;
}

static netdev_tx_t mv98dx_xmit(struct sk_buff *skb, struct net_device *ndev)
{
	struct mv98dx_cpu_eth *p = netdev_priv(ndev);
	unsigned int i;
	dma_addr_t dma;

	if (skb_put_padto(skb, TX_MIN_LEN)) {
		ndev->stats.tx_dropped++;
		return NETDEV_TX_OK;
	}

	spin_lock_bh(&p->tx_lock);
	__mv98dx_tx_reclaim(p);
	i = p->tx_head;
	if ((i + 1) % TX_RING == p->tx_tail) {
		netif_stop_queue(ndev);
		if (!poll_mode)
			mv98dx_wr(p, SDMA_TX_INT_MASK, SDMA_TX_INT_END(0));
		spin_unlock_bh(&p->tx_lock);
		return NETDEV_TX_BUSY;
	}

	dma = dma_map_single(p->dev, skb->data, skb->len, DMA_TO_DEVICE);
	if (dma_mapping_error(p->dev, dma)) {
		spin_unlock_bh(&p->tx_lock);
		dev_kfree_skb_any(skb);
		ndev->stats.tx_dropped++;
		return NETDEV_TX_OK;
	}

	p->tx_skb[i] = skb;
	p->tx_dma[i] = dma;
	p->tx_desc[i].buf = cpu_to_le32(dma);
	p->tx_desc[i].len = cpu_to_le32(FIELD_PREP(DESC_TX_LEN,
						   skb->len + ETH_FCS_LEN));
	dma_wmb();
	p->tx_desc[i].cmd = cpu_to_le32(DESC_OWN_DMA | DESC_TX_FIRST |
					DESC_TX_LAST | DESC_TX_CRC);
	p->tx_head = (i + 1) % TX_RING;
	netdev_sent_queue(ndev, skb->len);
	/* writel() orders the descriptor writes before the doorbell */
	mv98dx_wr(p, SDMA_TX_QUEUE_CMD, SDMA_QUEUE_EN(0));

	if ((p->tx_head + 1) % TX_RING == p->tx_tail) {
		netif_stop_queue(ndev);
		if (!poll_mode)
			mv98dx_wr(p, SDMA_TX_INT_MASK, SDMA_TX_INT_END(0));
	}
	spin_unlock_bh(&p->tx_lock);

	return NETDEV_TX_OK;
}

static void mv98dx_free_rings(struct mv98dx_cpu_eth *p)
{
	int q, i;

	for (q = 0; q < RX_QUEUES; q++) {
		struct mv98dx_rx_ring *r = &p->rx[q];

		for (i = 0; i < RX_RING; i++) {
			if (!r->skb[i])
				continue;
			dma_unmap_single(p->dev, r->dma[i], RX_BUF_SIZE,
					 DMA_FROM_DEVICE);
			dev_kfree_skb_any(r->skb[i]);
			r->skb[i] = NULL;
		}
		dev_kfree_skb_any(r->jumbo);
		r->jumbo = NULL;
		r->jumbo_drop = false;
	}
	for (i = 0; i < TX_RING; i++) {
		if (!p->tx_skb[i])
			continue;
		dma_unmap_single(p->dev, p->tx_dma[i], p->tx_skb[i]->len,
				 DMA_TO_DEVICE);
		dev_kfree_skb_any(p->tx_skb[i]);
		p->tx_skb[i] = NULL;
	}
}

static int mv98dx_open(struct net_device *ndev)
{
	struct mv98dx_cpu_eth *p = netdev_priv(ndev);
	unsigned int next;
	int q, i, ret;

	/* stop everything before touching the rings */
	mv98dx_wr(p, SDMA_RX_QUEUE_CMD, SDMA_QUEUE_DIS_ALL);
	mv98dx_wr(p, SDMA_TX_QUEUE_CMD, SDMA_QUEUE_DIS_ALL);
	mv98dx_setup_windows(p);
	mv98dx_wr(p, SDMA_CFG, SDMA_CFG_INIT);

	for (q = 0; q < RX_QUEUES; q++) {
		struct mv98dx_rx_ring *r = &p->rx[q];

		r->next = 0;
		for (i = 0; i < RX_RING; i++) {
			next = (i + 1) % RX_RING;
			r->desc[i].next = cpu_to_le32(r->desc_dma +
						      next * sizeof(*r->desc));
			ret = mv98dx_rx_refill(p, r, i);
			if (ret)
				goto err;
		}
		mv98dx_wr(p, SDMA_RX_DESC(q), r->desc_dma);
	}

	for (i = 0; i < TX_RING; i++) {
		p->tx_desc[i].cmd = 0;
		p->tx_desc[i].len = 0;
		p->tx_desc[i].next = cpu_to_le32(p->tx_desc_dma +
			((i + 1) % TX_RING) * sizeof(struct mv98dx_desc));
	}
	p->tx_head = 0;
	p->tx_tail = 0;
	netdev_reset_queue(ndev);
	mv98dx_wr(p, SDMA_TX_DESC(0), p->tx_desc_dma);

	napi_enable(&p->napi);
	mv98dx_wr(p, SDMA_RX_QUEUE_CMD, GENMASK(RX_QUEUES - 1, 0));

	hrtimer_start(&p->poll_timer,
		      ns_to_ktime(poll_mode ? POLL_NS : FALLBACK_NS),
		      HRTIMER_MODE_REL);
	if (!poll_mode) {
		mv98dx_rd(p, SDMA_RX_INT_CAUSE);
		mv98dx_rd(p, SDMA_TX_INT_CAUSE);
		mv98dx_wr(p, SDMA_RX_INT_MASK, SDMA_RX_INT_BUF_ALL);
		mv98dx_wr(p, SDMA_TX_INT_MASK, 0);	/* enabled on demand */
		mv98dx_wr(p, MG_GLOBAL_INT_MASK,
			  mv98dx_rd(p, MG_GLOBAL_INT_MASK) |
			  MG_INT_RX_SDMA | MG_INT_TX_SDMA);
	}

	netif_start_queue(ndev);
	return 0;

err:
	mv98dx_free_rings(p);
	return ret;
}

static int mv98dx_stop(struct net_device *ndev)
{
	struct mv98dx_cpu_eth *p = netdev_priv(ndev);

	netif_stop_queue(ndev);
	hrtimer_cancel(&p->poll_timer);
	mv98dx_wr(p, MG_GLOBAL_INT_MASK, mv98dx_rd(p, MG_GLOBAL_INT_MASK) &
		~(MG_INT_RX_SDMA | MG_INT_TX_SDMA));
	mv98dx_wr(p, SDMA_RX_INT_MASK, 0);
	mv98dx_wr(p, SDMA_TX_INT_MASK, 0);
	mv98dx_wr(p, SDMA_RX_QUEUE_CMD, SDMA_QUEUE_DIS_ALL);
	mv98dx_wr(p, SDMA_TX_QUEUE_CMD, SDMA_QUEUE_DIS_ALL);
	napi_disable(&p->napi);
	mv98dx_free_rings(p);
	return 0;
}

static const struct net_device_ops mv98dx_netdev_ops = {
	.ndo_open		= mv98dx_open,
	.ndo_stop		= mv98dx_stop,
	.ndo_start_xmit		= mv98dx_xmit,
	.ndo_set_mac_address	= eth_mac_addr,
	.ndo_validate_addr	= eth_validate_addr,
};

static unsigned int mv98dx_mac_defers;

static int mv98dx_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct net_device *ndev;
	size_t desc_size = sizeof(struct mv98dx_desc);
	struct mv98dx_cpu_eth *p;
	struct resource *res;
	int q, ret;

	ndev = devm_alloc_etherdev(dev, sizeof(*p));
	if (!ndev)
		return -ENOMEM;
	SET_NETDEV_DEV(ndev, dev);

	p = netdev_priv(ndev);
	p->dev = dev;
	p->ndev = ndev;
	spin_lock_init(&p->tx_lock);

	/* the DSA switch driver maps the same window: no exclusive request */
	res = platform_get_resource(pdev, IORESOURCE_MEM, 0);
	if (!res)
		return -EINVAL;
	p->base = devm_ioremap(dev, res->start, resource_size(res));
	if (!p->base)
		return -ENOMEM;

	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (ret)
		return ret;

	for (q = 0; q < RX_QUEUES; q++) {
		p->rx[q].desc = dmam_alloc_coherent(dev, RX_RING * desc_size,
						    &p->rx[q].desc_dma,
						    GFP_KERNEL);
		if (!p->rx[q].desc)
			return -ENOMEM;
	}
	p->tx_desc = dmam_alloc_coherent(dev, TX_RING * desc_size,
					 &p->tx_desc_dma, GFP_KERNEL);
	if (!p->tx_desc)
		return -ENOMEM;

	if (!poll_mode) {
		p->irq = platform_get_irq(pdev, 0);
		if (p->irq < 0)
			return p->irq;
		ret = devm_request_irq(dev, p->irq, mv98dx_irq, IRQF_SHARED,
				       dev_name(dev), p);
		if (ret)
			return ret;
	}
	hrtimer_setup(&p->poll_timer, mv98dx_poll_timer, CLOCK_MONOTONIC,
		      HRTIMER_MODE_REL);

	/*
	 * The MAC address comes from an nvmem layout on the SPI flash, which
	 * may probe later. Depending on how far the layout got, the lookup
	 * fails with -ENOENT instead of -EPROBE_DEFER, so retry a few times.
	 */
	ret = of_get_ethdev_address(dev->of_node, ndev);
	if (ret && of_property_present(dev->of_node, "nvmem-cells") &&
	    (ret == -EPROBE_DEFER || mv98dx_mac_defers++ < 200))
		return -EPROBE_DEFER;
	if (ret) {
		dev_warn(dev, "no MAC address (%d), using a random one\n", ret);
		eth_hw_addr_random(ndev);
	}

	ndev->netdev_ops = &mv98dx_netdev_ops;
	ndev->min_mtu = ETH_MIN_MTU;
	ndev->max_mtu = RX_MAX_LEN - ETH_HLEN - ETH_FCS_LEN - 8;
	netif_napi_add(ndev, &p->napi, mv98dx_napi_poll);

	ret = devm_register_netdev(dev, ndev);
	if (ret)
		return ret;

	platform_set_drvdata(pdev, p);
	dev_info(dev, "SDMA CPU port, %s mode\n", poll_mode ? "poll" : "irq");
	return 0;
}

static const struct of_device_id mv98dx_of_match[] = {
	{ .compatible = "marvell,98dx3236-cpu-eth" },
	{ }
};
MODULE_DEVICE_TABLE(of, mv98dx_of_match);

static struct platform_driver mv98dx_driver = {
	.probe = mv98dx_probe,
	.driver = {
		.name = DRV_NAME,
		.of_match_table = mv98dx_of_match,
	},
};
module_platform_driver(mv98dx_driver);

MODULE_DESCRIPTION("Marvell Prestera 98DX3236 CPU port Ethernet driver");
MODULE_LICENSE("GPL");
