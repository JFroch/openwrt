// SPDX-License-Identifier: GPL-2.0-only
/*
 * Marvell Prestera 98DX3236 - switchdev glue
 *
 * Translates the bridge and bonding events into the switching state of
 * mv98dx3236_main.c:
 *
 *  - netdev notifier: a port (or a bond of ports) joining or leaving a
 *    bridge, a port joining or leaving a bond, bond members becoming active
 *    or inactive (CHANGELOWERSTATE).
 *  - switchdev blocking notifier: port attributes (STP state, bridge flags,
 *    ageing time, VLAN filtering and protocol) and objects (VLANs, MDB
 *    entries, host MDB entries).
 *  - switchdev atomic notifier: static FDB entries and host addresses, which
 *    are written from an ordered workqueue.
 *
 * Copyright (C) 2026 Jan Froch
 */

#include <linux/etherdevice.h>
#include <linux/if_bridge.h>
#include <linux/netdevice.h>
#include <linux/rtnetlink.h>
#include <linux/slab.h>
#include <net/switchdev.h>

#include "mv98dx3236.h"

/* the bridge port of a port: its offloaded bond, or the port itself */
static struct net_device *mv98dx_brport_dev(struct mv98dx_port *p)
{
	return p->lag ? p->lag : p->ndev;
}

static int mv98dx_bridge_join(struct mv98dx_port *p, struct net_device *br,
			      struct netlink_ext_ack *extack)
{
	struct mv98dx_priv *priv = p->priv;
	int ret;

	mv98dx_port_bridge_join(p, br);
	/*
	 * Replays the VLANs, FDB and MDB entries of the bridge port. The
	 * context is the port: replayed entries of the bridge itself are
	 * fanned out to all its ports, and only this one must take them.
	 */
	ret = switchdev_bridge_port_offload(mv98dx_brport_dev(p), p->ndev, p,
					    &priv->switchdev_nb,
					    &priv->switchdev_blocking_nb,
					    false, extack);
	if (ret)
		mv98dx_port_bridge_leave(p);
	return ret;
}

static void mv98dx_bridge_unoffload(struct mv98dx_port *p)
{
	struct mv98dx_priv *priv = p->priv;

	if (p->bridge)
		switchdev_bridge_port_unoffload(mv98dx_brport_dev(p), p,
						&priv->switchdev_nb,
						&priv->switchdev_blocking_nb);
}

static void mv98dx_bridge_leave(struct mv98dx_port *p)
{
	if (p->bridge)
		mv98dx_port_bridge_leave(p);
}

/* events on one of our ports */
static int mv98dx_port_changeupper(struct mv98dx_port *p, unsigned long event,
				   struct netdev_notifier_changeupper_info *info)
{
	struct netlink_ext_ack *extack = netdev_notifier_info_to_extack(&info->info);
	struct net_device *upper = info->upper_dev;
	int ret;

	if (netif_is_bridge_master(upper)) {
		if (event == NETDEV_PRECHANGEUPPER) {
			if (!info->linking)
				mv98dx_bridge_unoffload(p);
			return 0;
		}
		if (info->linking)
			return mv98dx_bridge_join(p, upper, extack);
		mv98dx_bridge_leave(p);
		return 0;
	}

	if (netif_is_lag_master(upper)) {
		if (event == NETDEV_PRECHANGEUPPER) {
			if (!info->linking && p->lag == upper)
				mv98dx_bridge_unoffload(p);
			return 0;
		}
		if (info->linking) {
			struct net_device *br;

			/* not offloadable: the port stays a software member */
			if (mv98dx_lag_join(p, upper, info->upper_info, extack))
				return 0;
			br = netdev_master_upper_dev_get(upper);
			if (br && netif_is_bridge_master(br)) {
				ret = mv98dx_bridge_join(p, br, extack);
				if (ret) {
					mv98dx_lag_leave(p);
					return ret;
				}
			}
			return 0;
		}
		if (p->lag == upper) {
			mv98dx_bridge_leave(p);
			mv98dx_lag_leave(p);
		}
	}
	return 0;
}

/* a bond with our ports joins or leaves a bridge */
static int mv98dx_lag_changeupper(struct mv98dx_priv *priv,
				  struct net_device *lag, unsigned long event,
				  struct netdev_notifier_changeupper_info *info)
{
	struct netlink_ext_ack *extack = netdev_notifier_info_to_extack(&info->info);
	struct net_device *upper = info->upper_dev;
	int i, ret;

	if (!netif_is_bridge_master(upper))
		return 0;

	for (i = 0; i < MV98DX_FRONT_PORTS; i++) {
		struct mv98dx_port *p = priv->ports[i];

		if (!p || p->lag != lag)
			continue;
		if (event == NETDEV_PRECHANGEUPPER) {
			if (!info->linking)
				mv98dx_bridge_unoffload(p);
		} else if (info->linking) {
			ret = mv98dx_bridge_join(p, upper, extack);
			if (ret)
				return ret;
		} else {
			mv98dx_bridge_leave(p);
		}
	}
	return 0;
}

static int mv98dx_netdev_event(struct notifier_block *nb, unsigned long event,
			       void *ptr)
{
	struct mv98dx_priv *priv = container_of(nb, struct mv98dx_priv,
						netdev_nb);
	struct net_device *dev = netdev_notifier_info_to_dev(ptr);
	struct mv98dx_port *p = mv98dx_port_of(dev);
	int ret = 0;

	if (p && p->priv != priv)
		return NOTIFY_DONE;

	switch (event) {
	case NETDEV_PRECHANGEUPPER:
	case NETDEV_CHANGEUPPER:
		if (p)
			ret = mv98dx_port_changeupper(p, event, ptr);
		else if (netif_is_lag_master(dev) && mv98dx_lag_id(priv, dev))
			ret = mv98dx_lag_changeupper(priv, dev, event, ptr);
		break;
	case NETDEV_CHANGELOWERSTATE: {
		struct netdev_notifier_changelowerstate_info *info = ptr;
		struct netdev_lag_lower_state_info *state;

		if (!p || !p->lag)
			break;
		state = info->lower_state_info;
		p->lag_tx_enabled = state->link_up && state->tx_enabled;
		mv98dx_lag_change(p);
		break;
	}
	}

	return notifier_from_errno(ret);
}

static int mv98dx_port_attr_set(struct net_device *dev, const void *ctx,
				const struct switchdev_attr *attr,
				struct netlink_ext_ack *extack)
{
	struct mv98dx_port *p = netdev_priv(dev);

	if (ctx && ctx != p)
		return 0;
	/* e.g. a member of a bond that is not offloaded */
	if (!p->bridge)
		return -EOPNOTSUPP;

	switch (attr->id) {
	case SWITCHDEV_ATTR_ID_PORT_STP_STATE:
		mv98dx_port_stp_state_set(p, attr->u.stp_state);
		return 0;
	case SWITCHDEV_ATTR_ID_PORT_PRE_BRIDGE_FLAGS:
		/* only port isolation is offloaded */
		return attr->u.brport_flags.mask & ~BR_ISOLATED ? -EINVAL : 0;
	case SWITCHDEV_ATTR_ID_PORT_BRIDGE_FLAGS:
		return mv98dx_port_bridge_flags(p, attr->u.brport_flags.mask,
						attr->u.brport_flags.val);
	case SWITCHDEV_ATTR_ID_BRIDGE_AGEING_TIME:
		return mv98dx_set_ageing_time(p->priv,
				jiffies_to_msecs(clock_t_to_jiffies(attr->u.ageing_time)));
	case SWITCHDEV_ATTR_ID_BRIDGE_VLAN_FILTERING:
		return mv98dx_port_vlan_filtering(p, attr->u.vlan_filtering);
	case SWITCHDEV_ATTR_ID_BRIDGE_VLAN_PROTOCOL:
		return mv98dx_port_vlan_protocol(p, attr->u.vlan_protocol);
	default:
		return -EOPNOTSUPP;
	}
}

static int mv98dx_port_obj_add(struct net_device *dev, const void *ctx,
			       const struct switchdev_obj *obj,
			       struct netlink_ext_ack *extack)
{
	struct mv98dx_port *p = netdev_priv(dev);
	struct mv98dx_priv *priv = p->priv;
	const struct switchdev_obj_port_vlan *vlan;
	const struct switchdev_obj_port_mdb *mdb;

	if ((ctx && ctx != p) || !p->bridge)
		return 0;

	switch (obj->id) {
	case SWITCHDEV_OBJ_ID_PORT_VLAN:
		vlan = SWITCHDEV_OBJ_PORT_VLAN(obj);
		/* a VLAN of the bridge itself */
		if (netif_is_bridge_master(obj->orig_dev)) {
			mv98dx_host_vlan_set(priv, p->index, vlan->vid, true);
			return 0;
		}
		return mv98dx_port_vlan_add(p, vlan->vid, vlan->flags);
	case SWITCHDEV_OBJ_ID_PORT_MDB:
		mdb = SWITCHDEV_OBJ_PORT_MDB(obj);
		return mv98dx_port_mdb_add(priv, p->index, false, mdb->addr,
					   mdb->vid);
	case SWITCHDEV_OBJ_ID_HOST_MDB:
		mdb = SWITCHDEV_OBJ_PORT_MDB(obj);
		return mv98dx_port_mdb_add(priv, p->index, true, mdb->addr,
					   mdb->vid);
	default:
		return -EOPNOTSUPP;
	}
}

static int mv98dx_port_obj_del(struct net_device *dev, const void *ctx,
			       const struct switchdev_obj *obj)
{
	struct mv98dx_port *p = netdev_priv(dev);
	struct mv98dx_priv *priv = p->priv;
	const struct switchdev_obj_port_vlan *vlan;
	const struct switchdev_obj_port_mdb *mdb;

	if ((ctx && ctx != p) || !p->bridge)
		return 0;

	switch (obj->id) {
	case SWITCHDEV_OBJ_ID_PORT_VLAN:
		vlan = SWITCHDEV_OBJ_PORT_VLAN(obj);
		if (netif_is_bridge_master(obj->orig_dev)) {
			mv98dx_host_vlan_set(priv, p->index, vlan->vid, false);
			return 0;
		}
		return mv98dx_port_vlan_del(p, vlan->vid);
	case SWITCHDEV_OBJ_ID_PORT_MDB:
		mdb = SWITCHDEV_OBJ_PORT_MDB(obj);
		return mv98dx_port_mdb_del(priv, p->index, false, mdb->addr,
					   mdb->vid);
	case SWITCHDEV_OBJ_ID_HOST_MDB:
		mdb = SWITCHDEV_OBJ_PORT_MDB(obj);
		return mv98dx_port_mdb_del(priv, p->index, true, mdb->addr,
					   mdb->vid);
	default:
		return -EOPNOTSUPP;
	}
}

static int mv98dx_switchdev_blocking_event(struct notifier_block *nb,
					   unsigned long event, void *ptr)
{
	struct net_device *dev = switchdev_notifier_info_to_dev(ptr);
	int ret;

	switch (event) {
	case SWITCHDEV_PORT_OBJ_ADD:
		ret = switchdev_handle_port_obj_add(dev, ptr,
						    mv98dx_netdev_check,
						    mv98dx_port_obj_add);
		return notifier_from_errno(ret);
	case SWITCHDEV_PORT_OBJ_DEL:
		ret = switchdev_handle_port_obj_del(dev, ptr,
						    mv98dx_netdev_check,
						    mv98dx_port_obj_del);
		return notifier_from_errno(ret);
	case SWITCHDEV_PORT_ATTR_SET:
		ret = switchdev_handle_port_attr_set(dev, ptr,
						     mv98dx_netdev_check,
						     mv98dx_port_attr_set);
		return notifier_from_errno(ret);
	}
	return NOTIFY_DONE;
}

/* FDB events come in atomic context; the hardware is written from a work */
struct mv98dx_fdb_work {
	struct work_struct work;
	struct mv98dx_priv *priv;
	struct net_device *dev;		/* our port, held */
	unsigned long event;
	unsigned char addr[ETH_ALEN];
	u16 vid;
	int hw_port;			/* front port or the CPU */
	bool offloaded_notify;		/* tell the bridge it is offloaded */
};

static void mv98dx_fdb_work_fn(struct work_struct *work)
{
	struct mv98dx_fdb_work *w = container_of(work, struct mv98dx_fdb_work,
						 work);
	struct switchdev_notifier_fdb_info info = {};
	int ret;

	rtnl_lock();
	if (w->event == SWITCHDEV_FDB_ADD_TO_DEVICE)
		ret = mv98dx_port_fdb_add(w->priv, w->hw_port, w->addr, w->vid);
	else
		ret = mv98dx_port_fdb_del(w->priv, w->hw_port, w->addr, w->vid);

	if (!ret && w->offloaded_notify &&
	    w->event == SWITCHDEV_FDB_ADD_TO_DEVICE) {
		info.addr = w->addr;
		info.vid = w->vid;
		info.offloaded = true;
		call_switchdev_notifiers(SWITCHDEV_FDB_OFFLOADED, w->dev,
					 &info.info, NULL);
	}
	rtnl_unlock();

	dev_put(w->dev);
	kfree(w);
}

static bool mv98dx_foreign_dev_check(const struct net_device *dev,
				     const struct net_device *foreign_dev)
{
	struct mv98dx_port *p = netdev_priv(dev);

	if (mv98dx_netdev_check(foreign_dev))
		return false;
	if (netif_is_lag_master(foreign_dev) &&
	    mv98dx_lag_id(p->priv, (struct net_device *)foreign_dev))
		return false;
	return true;
}

static int mv98dx_fdb_event(struct net_device *dev, struct net_device *orig_dev,
			    unsigned long event, const void *ctx,
			    const struct switchdev_notifier_fdb_info *fdb_info)
{
	struct mv98dx_port *p = netdev_priv(dev);
	struct mv98dx_priv *priv = p->priv;
	struct mv98dx_fdb_work *w;
	int hw_port;

	if ((ctx && ctx != p) || !p->bridge)
		return 0;

	if (fdb_info->is_local || orig_dev != dev) {
		/*
		 * Host address (the bridge's, a port's own or one behind a
		 * foreign bridge port); entries of our bonds are not
		 * offloaded.
		 */
		if (netif_is_lag_master(orig_dev) && !fdb_info->is_local)
			return 0;
		hw_port = MV98DX_CPU_PORT;
	} else {
		/* addresses the software bridge learned are not offloaded */
		if (!fdb_info->added_by_user)
			return 0;
		hw_port = p->index;
	}

	w = kzalloc(sizeof(*w), GFP_ATOMIC);
	if (!w)
		return -ENOMEM;
	INIT_WORK(&w->work, mv98dx_fdb_work_fn);
	w->priv = priv;
	w->dev = dev;
	w->event = event;
	ether_addr_copy(w->addr, fdb_info->addr);
	w->vid = fdb_info->vid;
	w->hw_port = hw_port;
	w->offloaded_notify = hw_port != MV98DX_CPU_PORT;
	dev_hold(dev);
	queue_work(priv->wq, &w->work);
	return 0;
}

static int mv98dx_switchdev_event(struct notifier_block *nb,
				  unsigned long event, void *ptr)
{
	struct net_device *dev = switchdev_notifier_info_to_dev(ptr);
	int ret;

	/* attributes only come through the blocking notifier */
	switch (event) {
	case SWITCHDEV_FDB_ADD_TO_DEVICE:
	case SWITCHDEV_FDB_DEL_TO_DEVICE:
		ret = switchdev_handle_fdb_event_to_device(dev, event, ptr,
							   mv98dx_netdev_check,
							   mv98dx_foreign_dev_check,
							   mv98dx_fdb_event);
		return notifier_from_errno(ret);
	}
	return NOTIFY_DONE;
}

int mv98dx_switchdev_init(struct mv98dx_priv *priv)
{
	int ret;

	priv->wq = alloc_ordered_workqueue("mv98dx_fdb", 0);
	if (!priv->wq)
		return -ENOMEM;

	priv->switchdev_nb.notifier_call = mv98dx_switchdev_event;
	ret = register_switchdev_notifier(&priv->switchdev_nb);
	if (ret)
		goto err_wq;

	priv->switchdev_blocking_nb.notifier_call =
		mv98dx_switchdev_blocking_event;
	ret = register_switchdev_blocking_notifier(&priv->switchdev_blocking_nb);
	if (ret)
		goto err_atomic;

	priv->netdev_nb.notifier_call = mv98dx_netdev_event;
	ret = register_netdevice_notifier(&priv->netdev_nb);
	if (ret)
		goto err_blocking;

	return 0;

err_blocking:
	unregister_switchdev_blocking_notifier(&priv->switchdev_blocking_nb);
err_atomic:
	unregister_switchdev_notifier(&priv->switchdev_nb);
err_wq:
	destroy_workqueue(priv->wq);
	return ret;
}

void mv98dx_switchdev_exit(struct mv98dx_priv *priv)
{
	unregister_netdevice_notifier(&priv->netdev_nb);
	unregister_switchdev_blocking_notifier(&priv->switchdev_blocking_nb);
	unregister_switchdev_notifier(&priv->switchdev_nb);
	flush_workqueue(priv->wq);
	destroy_workqueue(priv->wq);
}
