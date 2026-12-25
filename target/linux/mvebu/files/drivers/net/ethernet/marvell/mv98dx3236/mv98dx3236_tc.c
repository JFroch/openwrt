// SPDX-License-Identifier: GPL-2.0-only
/*
 * Marvell Prestera 98DX3236 - tc offload
 *
 *  - flower on ingress: policy (TCAM) rules, mv98dx3236_tcam.c
 *  - matchall with one action: mirred egress mirror to another front port
 *    (ingress or egress, one analyzer port for all), police on ingress
 *    (the port's ingress rate limiter)
 *  - tbf as root qdisc: the port's egress shaper
 *
 * Copyright (C) 2026 Jan Froch
 */

#include <linux/if_ether.h>
#include <linux/netdevice.h>
#include <net/flow_offload.h>
#include <net/pkt_cls.h>
#include <net/tc_act/tc_mirred.h>

#include "mv98dx3236.h"

static LIST_HEAD(mv98dx_block_cb_list);
/* matchall state of all ports (mirror target, cookies) */
static DEFINE_MUTEX(mv98dx_tc_lock);

static int mv98dx_matchall_add(struct mv98dx_port *p,
			       struct tc_cls_matchall_offload *cls,
			       bool ingress)
{
	struct netlink_ext_ack *extack = cls->common.extack;
	struct mv98dx_priv *priv = p->priv;
	const struct flow_action_entry *act;
	struct mv98dx_port *to;
	int ret;

	if (cls->common.chain_index) {
		NL_SET_ERR_MSG_MOD(extack, "only chain 0 is offloaded");
		return -EOPNOTSUPP;
	}
	/* the hardware mirrors or polices all frames, not one protocol */
	if (cls->common.protocol != htons(ETH_P_ALL)) {
		NL_SET_ERR_MSG_MOD(extack, "only protocol all is offloaded");
		return -EOPNOTSUPP;
	}
	if (!flow_offload_has_one_action(&cls->rule->action)) {
		NL_SET_ERR_MSG_MOD(extack, "only one action is offloaded");
		return -EOPNOTSUPP;
	}
	if (!flow_action_basic_hw_stats_check(&cls->rule->action, extack))
		return -EOPNOTSUPP;
	act = &cls->rule->action.entries[0];

	switch (act->id) {
	case FLOW_ACTION_MIRRED:
		to = act->dev ? mv98dx_port_of(act->dev) : NULL;
		if (!to || to->priv != priv || to == p) {
			NL_SET_ERR_MSG_MOD(extack,
					   "can only mirror to another port of the switch");
			return -EOPNOTSUPP;
		}
		if (p->mirror_cookie) {
			NL_SET_ERR_MSG_MOD(extack, "port is already mirrored");
			return -EBUSY;
		}
		ret = mv98dx_port_mirror_add(priv, p->index, to->index, ingress,
					     extack);
		if (ret)
			return ret;
		p->mirror_cookie = cls->cookie;
		p->mirror_ingress = ingress;
		return 0;
	case FLOW_ACTION_POLICE:
		if (!ingress) {
			NL_SET_ERR_MSG_MOD(extack, "police only on ingress");
			return -EOPNOTSUPP;
		}
		if (p->police_cookie) {
			NL_SET_ERR_MSG_MOD(extack, "port already has a policer");
			return -EBUSY;
		}
		ret = mv98dx_port_policer_add(priv, p->index, &act->police,
					      extack);
		if (ret)
			return ret;
		p->police_cookie = cls->cookie;
		return 0;
	default:
		NL_SET_ERR_MSG_MOD(extack,
				   "only mirred mirror and police are offloaded");
		return -EOPNOTSUPP;
	}
}

static void mv98dx_matchall_del(struct mv98dx_port *p,
				struct tc_cls_matchall_offload *cls)
{
	if (p->mirror_cookie && p->mirror_cookie == cls->cookie) {
		mv98dx_port_mirror_del(p->priv, p->index, p->mirror_ingress);
		p->mirror_cookie = 0;
	} else if (p->police_cookie && p->police_cookie == cls->cookie) {
		mv98dx_port_policer_del(p->priv, p->index);
		p->police_cookie = 0;
	}
}

static int mv98dx_setup_matchall(struct mv98dx_port *p,
				 struct tc_cls_matchall_offload *cls,
				 bool ingress)
{
	int ret = 0;

	mutex_lock(&mv98dx_tc_lock);
	switch (cls->command) {
	case TC_CLSMATCHALL_REPLACE:
		ret = mv98dx_matchall_add(p, cls, ingress);
		break;
	case TC_CLSMATCHALL_DESTROY:
		mv98dx_matchall_del(p, cls);
		break;
	default:
		ret = -EOPNOTSUPP;
	}
	mutex_unlock(&mv98dx_tc_lock);
	return ret;
}

static int mv98dx_setup_flower(struct mv98dx_port *p,
			       struct flow_cls_offload *cls)
{
	switch (cls->command) {
	case FLOW_CLS_REPLACE:
		return mv98dx_cls_flower_add(p->priv, p->index, cls);
	case FLOW_CLS_DESTROY:
		return mv98dx_cls_flower_del(p->priv, p->index, cls);
	case FLOW_CLS_STATS:
		return mv98dx_cls_flower_stats(p->priv, p->index, cls);
	default:
		return -EOPNOTSUPP;
	}
}

static int mv98dx_block_cb_ingress(enum tc_setup_type type, void *type_data,
				   void *cb_priv)
{
	struct mv98dx_port *p = cb_priv;

	switch (type) {
	case TC_SETUP_CLSFLOWER:
		return mv98dx_setup_flower(p, type_data);
	case TC_SETUP_CLSMATCHALL:
		return mv98dx_setup_matchall(p, type_data, true);
	default:
		return -EOPNOTSUPP;
	}
}

static int mv98dx_block_cb_egress(enum tc_setup_type type, void *type_data,
				  void *cb_priv)
{
	struct mv98dx_port *p = cb_priv;

	if (type != TC_SETUP_CLSMATCHALL)
		return -EOPNOTSUPP;
	return mv98dx_setup_matchall(p, type_data, false);
}

static int mv98dx_setup_block(struct mv98dx_port *p,
			      struct flow_block_offload *f)
{
	flow_setup_cb_t *cb;

	switch (f->binder_type) {
	case FLOW_BLOCK_BINDER_TYPE_CLSACT_INGRESS:
		cb = mv98dx_block_cb_ingress;
		break;
	case FLOW_BLOCK_BINDER_TYPE_CLSACT_EGRESS:
		cb = mv98dx_block_cb_egress;
		break;
	default:
		return -EOPNOTSUPP;
	}
	return flow_block_cb_setup_simple(f, &mv98dx_block_cb_list, cb, p, p,
					  false);
}

int mv98dx_port_setup_tc(struct net_device *ndev, enum tc_setup_type type,
			 void *type_data)
{
	struct mv98dx_port *p = netdev_priv(ndev);

	switch (type) {
	case TC_SETUP_BLOCK:
		return mv98dx_setup_block(p, type_data);
	case TC_SETUP_QDISC_TBF:
		return mv98dx_setup_tbf(p->priv, p->index, type_data);
	default:
		return -EOPNOTSUPP;
	}
}
