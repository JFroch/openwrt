// SPDX-License-Identifier: GPL-2.0-only
/*
 * Marvell Prestera 98DX3236 - front port netdevs
 *
 * One netdev per port node of the DT ("ethernet-ports"), named by its label,
 * with phylink for the PHY or SFP cage of the port. All ports send and
 * receive through the shared SDMA rings (mv98dx3236_rxtx.c).
 *
 * Copyright (C) 2026 Jan Froch
 */

#include <linux/etherdevice.h>
#include <linux/ethtool.h>
#include <linux/if_bridge.h>
#include <linux/of.h>
#include <linux/of_mdio.h>
#include <linux/of_net.h>
#include <linux/phylink.h>
#include <linux/rtnetlink.h>
#include <net/netlink.h>

#include "mv98dx3236.h"

static const struct net_device_ops mv98dx_netdev_ops;

bool mv98dx_netdev_check(const struct net_device *dev)
{
	return dev->netdev_ops == &mv98dx_netdev_ops;
}

struct mv98dx_port *mv98dx_port_of(const struct net_device *dev)
{
	return mv98dx_netdev_check(dev) ? netdev_priv(dev) : NULL;
}

/* the TX ring is shared: stop and wake all ports together */
void mv98dx_ports_stop_queues(struct mv98dx_priv *priv)
{
	int i;

	for (i = 0; i < MV98DX_FRONT_PORTS; i++)
		if (priv->ports[i] && netif_running(priv->ports[i]->ndev))
			netif_stop_queue(priv->ports[i]->ndev);
}

void mv98dx_ports_wake(struct mv98dx_priv *priv)
{
	int i;

	for (i = 0; i < MV98DX_FRONT_PORTS; i++) {
		struct mv98dx_port *p = priv->ports[i];

		if (p && netif_running(p->ndev) && netif_queue_stopped(p->ndev))
			netif_wake_queue(p->ndev);
	}
}

static int mv98dx_port_open(struct net_device *ndev)
{
	struct mv98dx_port *p = netdev_priv(ndev);
	struct mv98dx_priv *priv = p->priv;
	int ret;

	ret = phylink_of_phy_connect(p->pl, p->np, 0);
	if (ret) {
		netdev_err(ndev, "could not attach the PHY: %d\n", ret);
		return ret;
	}

	ret = mv98dx_sdma_open(priv);
	if (ret) {
		phylink_disconnect_phy(p->pl);
		return ret;
	}

	mv98dx_port_enable(priv, p->index);
	phylink_start(p->pl);
	netif_start_queue(ndev);
	return 0;
}

static int mv98dx_port_stop(struct net_device *ndev)
{
	struct mv98dx_port *p = netdev_priv(ndev);
	struct mv98dx_priv *priv = p->priv;

	netif_stop_queue(ndev);
	phylink_stop(p->pl);
	phylink_disconnect_phy(p->pl);
	mv98dx_port_disable(priv, p->index);
	mv98dx_sdma_stop(priv);
	return 0;
}

static void mv98dx_port_get_stats64(struct net_device *ndev,
				    struct rtnl_link_stats64 *s)
{
	struct mv98dx_port *p = netdev_priv(ndev);

	/* dev_get_stats() adds the drops counted by the core */
	mv98dx_get_stats64(p->priv, p->index, s);
}

static int mv98dx_port_change_mtu_ndo(struct net_device *ndev, int new_mtu)
{
	struct mv98dx_port *p = netdev_priv(ndev);
	int ret;

	ret = mv98dx_port_change_mtu(p->priv, p->index, new_mtu);
	if (!ret)
		WRITE_ONCE(ndev->mtu, new_mtu);
	return ret;
}

static int mv98dx_port_ioctl(struct net_device *ndev, struct ifreq *ifr,
			     int cmd)
{
	struct mv98dx_port *p = netdev_priv(ndev);

	return phylink_mii_ioctl(p->pl, ifr, cmd);
}

static int mv98dx_port_parent_id(struct net_device *ndev,
				 struct netdev_phys_item_id *ppid)
{
	struct mv98dx_port *p = netdev_priv(ndev);

	ppid->id_len = sizeof(p->priv->switch_id);
	memcpy(ppid->id, p->priv->switch_id, ppid->id_len);
	return 0;
}

static int mv98dx_port_phys_name(struct net_device *ndev, char *name,
				 size_t len)
{
	struct mv98dx_port *p = netdev_priv(ndev);

	if (snprintf(name, len, "p%d", p->index) >= len)
		return -EINVAL;
	return 0;
}

/* 802.1Q uppers; VID 0 (added for every device that comes up) needs nothing */
static int mv98dx_port_vlan_rx_add_vid(struct net_device *ndev, __be16 proto,
				       u16 vid)
{
	struct mv98dx_port *p = netdev_priv(ndev);

	if (proto == htons(ETH_P_8021Q))
		mv98dx_port_vlan_upper(p, vid, true);
	return 0;
}

static int mv98dx_port_vlan_rx_kill_vid(struct net_device *ndev, __be16 proto,
					u16 vid)
{
	struct mv98dx_port *p = netdev_priv(ndev);

	if (proto == htons(ETH_P_8021Q))
		mv98dx_port_vlan_upper(p, vid, false);
	return 0;
}

/* hardware FDB entries of the port ("bridge fdb show ... self") */
struct mv98dx_fdb_dump_ctx {
	struct net_device *dev;
	struct sk_buff *skb;
	struct netlink_callback *cb;
	int idx;
};

static int mv98dx_fdb_dump_one(const unsigned char *addr, u16 vid,
			       bool is_static, void *data)
{
	struct mv98dx_fdb_dump_ctx *dump = data;
	struct ndo_fdb_dump_context *ctx = (void *)dump->cb->ctx;
	u32 portid = NETLINK_CB(dump->cb->skb).portid;
	u32 seq = dump->cb->nlh->nlmsg_seq;
	struct nlmsghdr *nlh;
	struct ndmsg *ndm;

	if (dump->idx < ctx->fdb_idx)
		goto skip;

	nlh = nlmsg_put(dump->skb, portid, seq, RTM_NEWNEIGH, sizeof(*ndm),
			NLM_F_MULTI);
	if (!nlh)
		return -EMSGSIZE;

	ndm = nlmsg_data(nlh);
	memset(ndm, 0, sizeof(*ndm));
	ndm->ndm_family = AF_BRIDGE;
	ndm->ndm_flags = NTF_SELF;
	ndm->ndm_ifindex = dump->dev->ifindex;
	ndm->ndm_state = is_static ? NUD_NOARP : NUD_REACHABLE;

	if (nla_put(dump->skb, NDA_LLADDR, ETH_ALEN, addr) ||
	    (vid && nla_put_u16(dump->skb, NDA_VLAN, vid))) {
		nlmsg_cancel(dump->skb, nlh);
		return -EMSGSIZE;
	}
	nlmsg_end(dump->skb, nlh);
skip:
	dump->idx++;
	return 0;
}

/* entries learned on a LAG are reported once, for its first member port */
static int mv98dx_port_fdb_dump(struct sk_buff *skb, struct netlink_callback *cb,
				struct net_device *ndev,
				struct net_device *filter_dev, int *idx)
{
	struct mv98dx_port *p = netdev_priv(ndev);
	struct mv98dx_priv *priv = p->priv;
	struct mv98dx_fdb_dump_ctx dump = {
		.dev = ndev,
		.skb = skb,
		.cb = cb,
		.idx = *idx,
	};
	unsigned int trunk = 0;
	int i, ret;

	if (p->lag) {
		for (i = 0; i < MV98DX_FRONT_PORTS; i++)
			if (priv->ports[i] && priv->ports[i]->lag == p->lag)
				break;
		if (i == p->index)
			trunk = mv98dx_lag_id(priv, p->lag);
	}

	ret = mv98dx_fdb_dump(priv, p->index, trunk, mv98dx_fdb_dump_one, &dump);
	*idx = dump.idx;
	return ret;
}

static const struct net_device_ops mv98dx_netdev_ops = {
	.ndo_open		= mv98dx_port_open,
	.ndo_stop		= mv98dx_port_stop,
	.ndo_start_xmit		= mv98dx_port_xmit,
	.ndo_get_stats64	= mv98dx_port_get_stats64,
	.ndo_change_mtu		= mv98dx_port_change_mtu_ndo,
	.ndo_set_mac_address	= eth_mac_addr,
	.ndo_validate_addr	= eth_validate_addr,
	.ndo_eth_ioctl		= mv98dx_port_ioctl,
	.ndo_get_port_parent_id	= mv98dx_port_parent_id,
	.ndo_get_phys_port_name	= mv98dx_port_phys_name,
	.ndo_setup_tc		= mv98dx_port_setup_tc,
	.ndo_vlan_rx_add_vid	= mv98dx_port_vlan_rx_add_vid,
	.ndo_vlan_rx_kill_vid	= mv98dx_port_vlan_rx_kill_vid,
	.ndo_fdb_dump		= mv98dx_port_fdb_dump,
};

static void mv98dx_port_get_drvinfo(struct net_device *ndev,
				    struct ethtool_drvinfo *info)
{
	struct mv98dx_port *p = netdev_priv(ndev);

	strscpy(info->driver, "mv98dx3236", sizeof(info->driver));
	strscpy(info->bus_info, dev_name(p->priv->dev), sizeof(info->bus_info));
}

static int mv98dx_port_get_ksettings(struct net_device *ndev,
				     struct ethtool_link_ksettings *cmd)
{
	struct mv98dx_port *p = netdev_priv(ndev);

	return phylink_ethtool_ksettings_get(p->pl, cmd);
}

static int mv98dx_port_set_ksettings(struct net_device *ndev,
				     const struct ethtool_link_ksettings *cmd)
{
	struct mv98dx_port *p = netdev_priv(ndev);

	return phylink_ethtool_ksettings_set(p->pl, cmd);
}

static int mv98dx_port_nway_reset(struct net_device *ndev)
{
	struct mv98dx_port *p = netdev_priv(ndev);

	return phylink_ethtool_nway_reset(p->pl);
}

static void mv98dx_port_get_pauseparam(struct net_device *ndev,
				       struct ethtool_pauseparam *pause)
{
	struct mv98dx_port *p = netdev_priv(ndev);

	phylink_ethtool_get_pauseparam(p->pl, pause);
}

static int mv98dx_port_set_pauseparam(struct net_device *ndev,
				      struct ethtool_pauseparam *pause)
{
	struct mv98dx_port *p = netdev_priv(ndev);

	return phylink_ethtool_set_pauseparam(p->pl, pause);
}

static void mv98dx_port_get_strings(struct net_device *ndev, u32 sset,
				    u8 *data)
{
	mv98dx_get_strings(sset, data);
}

static int mv98dx_port_get_sset_count(struct net_device *ndev, int sset)
{
	return mv98dx_get_sset_count(sset);
}

static void mv98dx_port_get_ethtool_stats(struct net_device *ndev,
					  struct ethtool_stats *stats,
					  u64 *data)
{
	struct mv98dx_port *p = netdev_priv(ndev);

	mv98dx_get_ethtool_stats(p->priv, p->index, data);
}

static void mv98dx_port_get_pause_stats(struct net_device *ndev,
					struct ethtool_pause_stats *stats)
{
	struct mv98dx_port *p = netdev_priv(ndev);

	mv98dx_get_pause_stats(p->priv, p->index, stats);
}

static const struct ethtool_ops mv98dx_ethtool_ops = {
	.get_drvinfo		= mv98dx_port_get_drvinfo,
	.get_link		= ethtool_op_get_link,
	.get_link_ksettings	= mv98dx_port_get_ksettings,
	.set_link_ksettings	= mv98dx_port_set_ksettings,
	.nway_reset		= mv98dx_port_nway_reset,
	.get_pauseparam		= mv98dx_port_get_pauseparam,
	.set_pauseparam		= mv98dx_port_set_pauseparam,
	.get_strings		= mv98dx_port_get_strings,
	.get_sset_count		= mv98dx_port_get_sset_count,
	.get_ethtool_stats	= mv98dx_port_get_ethtool_stats,
	.get_pause_stats	= mv98dx_port_get_pause_stats,
};

/*
 * The MAC addresses come from an nvmem layout on the SPI flash, which may
 * probe later. Depending on how far the layout got, the lookup fails with
 * -ENOENT instead of -EPROBE_DEFER, so retry a few times.
 */
static unsigned int mv98dx_mac_defers;

static int mv98dx_port_create(struct mv98dx_priv *priv, struct device_node *np,
			      int index)
{
	struct mv98dx_port *p;
	struct net_device *ndev;
	phy_interface_t iface;
	const char *label;
	int ret;

	ndev = alloc_etherdev(sizeof(*p));
	if (!ndev)
		return -ENOMEM;
	SET_NETDEV_DEV(ndev, priv->dev);
	ndev->dev.of_node = np;

	p = netdev_priv(ndev);
	p->priv = priv;
	p->ndev = ndev;
	p->np = np;
	p->index = index;
	p->stp_state = BR_STATE_FORWARDING;

	if (!of_property_read_string(np, "label", &label))
		strscpy(ndev->name, label, IFNAMSIZ);
	else
		snprintf(ndev->name, IFNAMSIZ, "p%d", index + 1);

	ret = of_get_ethdev_address(np, ndev);
	if (ret && of_property_present(np, "nvmem-cells") &&
	    (ret == -EPROBE_DEFER || mv98dx_mac_defers++ < 200)) {
		ret = -EPROBE_DEFER;
		goto err_free;
	}
	if (ret) {
		dev_warn(priv->dev, "%s: no MAC address (%d), using a random one\n",
			 ndev->name, ret);
		eth_hw_addr_random(ndev);
	}

	ndev->netdev_ops = &mv98dx_netdev_ops;
	ndev->ethtool_ops = &mv98dx_ethtool_ops;
	ndev->needed_headroom = MV98DX_TAG_LEN;
	ndev->min_mtu = ETH_MIN_MTU;
	ndev->max_mtu = MV98DX_MAX_MTU;
	ndev->lltx = true;
	ndev->features |= NETIF_F_HW_TC | NETIF_F_HW_VLAN_CTAG_FILTER;
	ndev->hw_features |= NETIF_F_HW_TC;

	ret = of_get_phy_mode(np, &iface);
	if (ret) {
		dev_err(priv->dev, "%s: no phy-mode\n", ndev->name);
		goto err_free;
	}
	p->pl_config.dev = &ndev->dev;
	p->pl_config.type = PHYLINK_NETDEV;
	mv98dx_phylink_get_caps(index, &p->pl_config);
	if (!test_bit(iface, p->pl_config.supported_interfaces)) {
		dev_err(priv->dev, "%s: phy-mode %s not supported\n",
			ndev->name, phy_modes(iface));
		ret = -EINVAL;
		goto err_free;
	}
	p->pl = phylink_create(&p->pl_config, of_fwnode_handle(np), iface,
			       &mv98dx_phylink_mac_ops);
	if (IS_ERR(p->pl)) {
		ret = PTR_ERR(p->pl);
		goto err_free;
	}

	priv->ports[index] = p;
	return 0;

err_free:
	free_netdev(ndev);
	return ret;
}

static struct device_node *mv98dx_ports_node(struct mv98dx_priv *priv)
{
	struct device_node *ports;

	ports = of_get_child_by_name(priv->dev->of_node, "ethernet-ports");
	if (!ports)
		ports = of_get_child_by_name(priv->dev->of_node, "ports");
	return ports;
}

/* port objects and phylink; the netdevs are registered later */
int mv98dx_ports_create(struct mv98dx_priv *priv)
{
	struct device_node *ports, *np;
	int ret = 0, n = 0;
	u32 reg;

	ports = mv98dx_ports_node(priv);
	if (!ports)
		return dev_err_probe(priv->dev, -ENODEV, "no ethernet-ports\n");

	for_each_available_child_of_node(ports, np) {
		if (of_property_read_u32(np, "reg", &reg) ||
		    reg >= priv->info->num_ports || priv->ports[reg])
			continue;
		ret = mv98dx_port_create(priv, np, reg);
		if (ret) {
			of_node_put(np);
			break;
		}
		n++;
	}
	of_node_put(ports);
	if (ret) {
		mv98dx_ports_destroy(priv);
		return dev_err_probe(priv->dev, ret, "port setup failed\n");
	}

	/* the switch ID: the first port's MAC address */
	for (reg = 0; reg < MV98DX_FRONT_PORTS; reg++)
		if (priv->ports[reg]) {
			ether_addr_copy(priv->switch_id,
					priv->ports[reg]->ndev->dev_addr);
			break;
		}
	dev_info(priv->dev, "%d front ports\n", n);
	return 0;
}

int mv98dx_ports_register(struct mv98dx_priv *priv)
{
	int i, ret;

	for (i = 0; i < MV98DX_FRONT_PORTS; i++) {
		struct mv98dx_port *p = priv->ports[i];

		if (!p)
			continue;
		ret = register_netdev(p->ndev);
		if (ret) {
			dev_err(priv->dev, "%s: register failed: %d\n",
				p->ndev->name, ret);
			return ret;
		}
	}
	return 0;
}

void mv98dx_ports_destroy(struct mv98dx_priv *priv)
{
	int i;

	for (i = 0; i < MV98DX_FRONT_PORTS; i++) {
		struct mv98dx_port *p = priv->ports[i];

		if (!p)
			continue;
		if (p->ndev->reg_state == NETREG_REGISTERED)
			unregister_netdev(p->ndev);
		phylink_destroy(p->pl);
		priv->ports[i] = NULL;
		free_netdev(p->ndev);
	}
}
