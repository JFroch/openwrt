// SPDX-License-Identifier: GPL-2.0-only
/*
 * Marvell Prestera 98DX3236 - port MIB counters
 *
 * Each MAC has 32 MIB words at MV98DX_MIB(mac) in the mvpp2 layout. Reading
 * word 0 snapshots the port's counters; they are cleared when all 32 words
 * were read in order. The LED work reads the ports with link every
 * led_poll_ms and accumulates here; a final read happens on link down.
 * get_stats64 only uses the accumulated values (no hardware access, it can
 * be called in atomic context), so it lags by up to one poll period.
 *
 * Copyright (C) 2026 Jan Froch
 */

#include <linux/ethtool.h>
#include <linux/if_link.h>
#include <linux/netdevice.h>

#include "mv98dx3236.h"

struct mv98dx_mib_desc {
	u8 offset;
	u8 size;		/* words */
	const char *name;
};

static const struct mv98dx_mib_desc mv98dx_mibs[] = {
	{ 0x00, 2, "rx_good_octets" },
	{ 0x08, 1, "rx_bad_octets" },
	{ 0x0c, 1, "tx_crc_errors" },
	{ 0x10, 1, "rx_unicast" },
	{ 0x18, 1, "rx_broadcast" },
	{ 0x1c, 1, "rx_multicast" },
	{ 0x20, 1, "frames_64" },
	{ 0x24, 1, "frames_65_127" },
	{ 0x28, 1, "frames_128_255" },
	{ 0x2c, 1, "frames_256_511" },
	{ 0x30, 1, "frames_512_1023" },
	{ 0x34, 1, "frames_1024_max" },
	{ 0x38, 2, "tx_good_octets" },
	{ 0x40, 1, "tx_unicast" },
	{ 0x48, 1, "tx_multicast" },
	{ 0x4c, 1, "tx_broadcast" },
	{ 0x54, 1, "tx_pause" },
	{ 0x58, 1, "rx_pause" },
	{ 0x5c, 1, "rx_fifo_overrun" },
	{ 0x60, 1, "rx_undersize" },
	{ 0x64, 1, "rx_fragments" },
	{ 0x68, 1, "rx_oversize" },
	{ 0x6c, 1, "rx_jabber" },
	{ 0x70, 1, "rx_mac_errors" },
	{ 0x74, 1, "rx_crc_errors" },
	{ 0x78, 1, "collisions" },
	{ 0x7c, 1, "late_collisions" },
};

/* counter index by word offset */
enum {
	MIB_RX_OCTETS, MIB_RX_BAD_OCTETS, MIB_TX_CRC, MIB_RX_UC, MIB_RX_BC,
	MIB_RX_MC, MIB_64, MIB_65, MIB_128, MIB_256, MIB_512, MIB_1024,
	MIB_TX_OCTETS, MIB_TX_UC, MIB_TX_MC, MIB_TX_BC, MIB_TX_PAUSE,
	MIB_RX_PAUSE, MIB_RX_OVERRUN, MIB_RX_UNDERSIZE, MIB_RX_FRAGMENTS,
	MIB_RX_OVERSIZE, MIB_RX_JABBER, MIB_RX_MAC_ERR, MIB_RX_CRC,
	MIB_COLLISIONS, MIB_LATE_COLLISIONS,
	MV98DX_NUM_MIBS
};

static_assert(ARRAY_SIZE(mv98dx_mibs) == MV98DX_NUM_MIBS);

struct mv98dx_port_stats {
	u64 cnt[MV98DX_NUM_MIBS];
};

int mv98dx_stats_init(struct mv98dx_priv *priv)
{
	priv->stats = devm_kcalloc(priv->dev, MV98DX_FRONT_PORTS,
				   sizeof(*priv->stats), GFP_KERNEL);
	if (!priv->stats)
		return -ENOMEM;
	spin_lock_init(&priv->stats_lock);
	mutex_init(&priv->mib_lock);
	return 0;
}

/*
 * Read (and thereby clear) all 32 MIB words of a port and add them to its
 * totals. Returns the bytes received and sent since the last read.
 */
u64 mv98dx_stats_poll(struct mv98dx_priv *priv, int port)
{
	u32 mib = MV98DX_MIB(mv98dx_port_to_mac(priv, port));
	u32 w[MV98DX_MIB_WORDS];
	struct mv98dx_port_stats *st;
	unsigned long flags;
	int i;

	if (port >= MV98DX_FRONT_PORTS)
		return 0;

	mutex_lock(&priv->mib_lock);
	for (i = 0; i < MV98DX_MIB_WORDS; i++)
		w[i] = mv98dx_read(priv, mib + i * 4);
	mutex_unlock(&priv->mib_lock);

	st = &priv->stats[port];
	spin_lock_irqsave(&priv->stats_lock, flags);
	for (i = 0; i < MV98DX_NUM_MIBS; i++) {
		u64 v = w[mv98dx_mibs[i].offset / 4];

		if (mv98dx_mibs[i].size == 2)
			v |= (u64)w[mv98dx_mibs[i].offset / 4 + 1] << 32;
		st->cnt[i] += v;
	}
	spin_unlock_irqrestore(&priv->stats_lock, flags);

	/* good octets received + sent since the last read */
	return ((u64)w[MIB_GOOD_OCTETS_RX / 4 + 1] << 32 |
		w[MIB_GOOD_OCTETS_RX / 4]) +
	       ((u64)w[MIB_GOOD_OCTETS_TX / 4 + 1] << 32 |
		w[MIB_GOOD_OCTETS_TX / 4]);
}

static void mv98dx_stats_copy(struct mv98dx_priv *priv, int port, u64 *cnt)
{
	unsigned long flags;

	spin_lock_irqsave(&priv->stats_lock, flags);
	memcpy(cnt, priv->stats[port].cnt, sizeof(priv->stats[port].cnt));
	spin_unlock_irqrestore(&priv->stats_lock, flags);
}

void mv98dx_get_stats64(struct dsa_switch *ds, int port,
			struct rtnl_link_stats64 *s)
{
	u64 c[MV98DX_NUM_MIBS];

	if (port >= MV98DX_FRONT_PORTS)
		return;
	mv98dx_stats_copy(ds->priv, port, c);

	s->rx_packets = c[MIB_RX_UC] + c[MIB_RX_MC] + c[MIB_RX_BC];
	s->tx_packets = c[MIB_TX_UC] + c[MIB_TX_MC] + c[MIB_TX_BC];
	s->rx_bytes = c[MIB_RX_OCTETS];
	s->tx_bytes = c[MIB_TX_OCTETS];
	s->multicast = c[MIB_RX_MC];
	s->collisions = c[MIB_COLLISIONS];
	s->rx_crc_errors = c[MIB_RX_CRC];
	s->rx_length_errors = c[MIB_RX_UNDERSIZE] + c[MIB_RX_OVERSIZE] +
			      c[MIB_RX_FRAGMENTS] + c[MIB_RX_JABBER];
	s->rx_fifo_errors = c[MIB_RX_OVERRUN];
	s->rx_errors = s->rx_crc_errors + s->rx_length_errors +
		       c[MIB_RX_MAC_ERR];
	s->rx_over_errors = c[MIB_RX_OVERRUN];
	s->tx_window_errors = c[MIB_LATE_COLLISIONS];
	s->tx_errors = c[MIB_TX_CRC] + c[MIB_LATE_COLLISIONS];
}

void mv98dx_get_strings(struct dsa_switch *ds, int port, u32 stringset,
			u8 *data)
{
	int i;

	if (stringset != ETH_SS_STATS || port >= MV98DX_FRONT_PORTS)
		return;
	for (i = 0; i < MV98DX_NUM_MIBS; i++)
		ethtool_puts(&data, mv98dx_mibs[i].name);
}

void mv98dx_get_ethtool_stats(struct dsa_switch *ds, int port, u64 *data)
{
	if (port >= MV98DX_FRONT_PORTS)
		return;
	mv98dx_stats_copy(ds->priv, port, data);
}

int mv98dx_get_sset_count(struct dsa_switch *ds, int port, int sset)
{
	if (sset != ETH_SS_STATS || port >= MV98DX_FRONT_PORTS)
		return 0;
	return MV98DX_NUM_MIBS;
}

void mv98dx_get_pause_stats(struct dsa_switch *ds, int port,
			    struct ethtool_pause_stats *pause_stats)
{
	u64 c[MV98DX_NUM_MIBS];

	if (port >= MV98DX_FRONT_PORTS)
		return;
	mv98dx_stats_copy(ds->priv, port, c);
	pause_stats->tx_pause_frames = c[MIB_TX_PAUSE];
	pause_stats->rx_pause_frames = c[MIB_RX_PAUSE];
}
