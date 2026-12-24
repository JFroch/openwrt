// SPDX-License-Identifier: GPL-2.0-only
/*
 * Marvell Prestera 98DX3236 - ingress policy (TCAM) rules for tc flower
 *
 * The policy engine matches a 384 bit key built from each received frame
 * against TCAM rules; the first matching rule (lowest line) applies its
 * action. Layout and fields come from reverse engineering for
 * interoperability (vendor firmware of the MikroTik CRS3xx boards) and were
 * verified on the hardware, each with a control:
 *
 *  - TCAM entries of 24 key bytes at MV98DX_TCAM_ENTRY(n). Each entry is
 *    4 groups of 48 bits, a group is two words (low word = bits 31:0, high
 *    word [15:0] = bits 47:32, [19:16] control). X words at +0x00, Y words
 *    at +0x20, with X = value & mask and Y = ~value & mask (both 0 = don't
 *    care). Writing the last Y word makes the entry valid.
 *  - A rule uses two entries (the 384 bit key): entries are arranged in
 *    blocks of 12, rule line g (0..3) of a block uses entries 2g and 2g + 1;
 *    entries 8..11 of a block are left unused (the vendor firmware uses them
 *    for longer keys).
 *  - The action of a line is 4 words at MV98DX_TCAM_ACTION(first entry).
 *  - The rules are in the first of the policy lookups, as in the vendor
 *    firmware. It is enabled per port (port VLAN entry bit, lookup
 *    configuration with the policy ID of the port) and globally.
 *  - Each rule counts its matches in a counter of its own: the action names
 *    the counter, the counter unit (block 0 set up for the first lookup)
 *    keeps packets and bytes. Reading a counter clears it, the driver adds
 *    the values up.
 *
 * tc priorities map to line order, so the hardware evaluates rules in the
 * same order as tc. Only actions with a verified hardware command are
 * offloaded: drop, pass (stop further rule matching, normal forwarding) and
 * VLAN modify. The VLAN action reassigns the VID the frame is forwarded in
 * (and leaves with, if tagged); it takes effect only while the port VLAN
 * entry gives the PVID soft precedence (the boot loader sets it hard).
 *
 * Copyright (C) 2026 Jan Froch
 */

#include <linux/bitfield.h>
#include <linux/bitops.h>
#include <linux/etherdevice.h>
#include <linux/slab.h>
#include <linux/swab.h>
#include <net/flow_offload.h>
#include <net/inet_ecn.h>
#include <net/pkt_cls.h>

#include "mv98dx3236.h"

#define MV98DX_TCAM_ENTRY(n)	(0x1a040000 + (n) * 0x40)
#define   TCAM_ENTRY_Y		0x20
#define   TCAM_ENTRY_GROUPS	4
/* high word control bits: valid + key size of the vendor firmware */
#define   TCAM_CTRL_X		0x00090000
#define   TCAM_CTRL_Y		0x00040000
/* written to the last Y word: entry invalid */
#define   TCAM_INVALIDATE	0x000d0000
#define MV98DX_TCAM_ACTION(n)	(0x1a0b0000 + (n) * 0x10)
#define   TCAM_ACT_CMD		GENMASK(2, 0)
#define   TCAM_CMD_FORWARD	0
#define   TCAM_CMD_DROP		3
/* action word 1: count the match, in counter TCAM_ACT1_COUNTER */
#define   TCAM_ACT1_COUNT	BIT(12)
#define   TCAM_ACT1_COUNTER	GENMASK(26, 13)
/*
 * action words 2/3: VLAN command and new VID (VID [7:0] in word 2, [11:8]
 * in word 3). Verified on untagged frames: 1 and 3 reassign them, 0 and 2
 * do not; 2 is taken as "tagged frames only", as tc vlan modify does.
 */
#define   TCAM_ACT2_VLAN_CMD	GENMASK(23, 22)
#define   TCAM_VLAN_CMD_TAGGED	2
#define   TCAM_ACT2_VID_LO	GENMASK(31, 24)
#define   TCAM_ACT3_VID_HI	GENMASK(3, 0)

/*
 * Counter unit: block 0 counts for the first policy lookup with the value
 * of the vendor firmware. A counter is two words, packets in word 0
 * [28:0], bytes in word 1; reading clears it.
 */
#define MV98DX_CNC_BLOCK_CFG(n)	(0x10001080 + (n) * 0x100)
#define   CNC_BLOCK_PCL_LOOKUP0	0x6000
#define MV98DX_CNC_COUNTER(i)	(0x10080000 + (i) * 8)
#define   CNC_PACKETS		GENMASK(28, 0)
/*
 * Collection interval: the byte count of a counter must not wrap in
 * between, 32 bits last 3.4 s at 10 Gbit/s.
 */
#define TCAM_STATS_INTERVAL	HZ

/* entries per block, rule lines per block */
#define TCAM_BLOCK_ENTRIES	12
#define TCAM_BLOCK_LINES	4

/* global policy control: bit 1 enables the lookup, bit 0 must stay set */
#define MV98DX_PCL_GLOBAL	0x15000000
#define   PCL_GLOBAL_EN		BIT(1)
/*
 * Per port configuration of the first lookup, two words: in word 0 bits
 * [22:13] are the policy ID that rules match on (key bits [9:0]), the low
 * bits the value of the vendor firmware (undocumented, lookup enable and key
 * format). Writing word 1 commits the entry.
 */
#define MV98DX_PCL_LOOKUP0(p)	(0x15018000 + (p) * 8)
#define   PCL_LOOKUP_ID		GENMASK(22, 13)
#define   PCL_LOOKUP_FW		0x5b
#define   PCL_LOOKUP_W1		4
/* policy enable in word 0 of the port VLAN entry */
#define   PORT_VLAN_POLICY_EN	BIT(10)
/* PVID precedence hard: later stages (the policy VLAN action) keep the VID */
#define   PORT_VLAN_PVID_HARD	BIT(29)

/*
 * Key fields: first bit and width. Policy ID = one bit per port within its
 * group of 8 ports, bits 9:8 clear (first lookup); the group is in
 * KEY_PORT_GROUP. The L4 source port is stored byte swapped.
 */
#define KEY_PCL_ID		0, 10
#define   PCL_ID_LOOKUP_MASK	GENMASK(9, 8)
#define KEY_PORT_GROUP		14, 2
#define KEY_TAGGED		17, 1
#define KEY_VID			18, 12
#define KEY_PCP			30, 3
#define KEY_DSCP		33, 6
#define KEY_IPV4		41, 1
#define KEY_IP_PROTO		42, 8
#define KEY_L4_DST		64, 16
#define KEY_L4_SRC		80, 16
#define KEY_IP_SRC		112, 32
#define KEY_IP_DST		144, 32
#define KEY_MAC_SA		176, 48
#define KEY_MAC_DA		224, 48
#define KEY_ETHERTYPE		272, 16
#define KEY_BITS		384

struct mv98dx_flow {
	unsigned long cookie;
	u32 prio;
	int port;
	unsigned long key[BITS_TO_LONGS(KEY_BITS)];
	unsigned long mask[BITS_TO_LONGS(KEY_BITS)];
	u32 action[4];
	/* counter, and the counts not yet reported to tc */
	unsigned int counter;
	u64 packets;
	u64 bytes;
	unsigned long lastused;
};

static void mv98dx_key_set(struct mv98dx_flow *f, unsigned int first,
			   unsigned int width, u64 val, u64 mask)
{
	unsigned int i;

	for (i = 0; i < width; i++) {
		if (!(mask & BIT_ULL(i)))
			continue;
		__set_bit(first + i, f->mask);
		__assign_bit(first + i, f->key, val & BIT_ULL(i));
	}
}

static u64 mv98dx_mac_to_u64(const u8 *addr)
{
	return ether_addr_to_u64(addr);
}

static int mv98dx_flow_parse_basic(struct mv98dx_flow *f,
				   struct flow_rule *rule,
				   struct netlink_ext_ack *extack)
{
	struct flow_match_basic m;
	u16 proto;

	flow_rule_match_basic(rule, &m);
	proto = ntohs(m.key->n_proto);
	if (m.mask->n_proto) {
		if (m.mask->n_proto != htons(0xffff)) {
			NL_SET_ERR_MSG_MOD(extack, "partial protocol mask");
			return -EOPNOTSUPP;
		}
		mv98dx_key_set(f, KEY_ETHERTYPE, proto, 0xffff);
	}

	if (m.mask->ip_proto) {
		if (proto != ETH_P_IP) {
			NL_SET_ERR_MSG_MOD(extack,
					   "IP protocol only offloaded for IPv4");
			return -EOPNOTSUPP;
		}
		mv98dx_key_set(f, KEY_IPV4, 1, 1);
		mv98dx_key_set(f, KEY_IP_PROTO, m.key->ip_proto,
			       m.mask->ip_proto);
	}

	return 0;
}

static int mv98dx_flow_parse_vlan(struct mv98dx_priv *priv,
				  struct mv98dx_flow *f, struct flow_rule *rule,
				  struct netlink_ext_ack *extack)
{
	struct flow_match_vlan m;

	flow_rule_match_vlan(rule, &m);
	if (m.mask->vlan_tpid && m.key->vlan_tpid != htons(ETH_P_8021Q)) {
		NL_SET_ERR_MSG_MOD(extack, "only 802.1Q tags are matched");
		return -EOPNOTSUPP;
	}
	if (m.mask->vlan_dei) {
		NL_SET_ERR_MSG_MOD(extack, "DEI is not matched");
		return -EOPNOTSUPP;
	}
	/*
	 * The key holds the VID the frame was classified to. That is the
	 * VID of the tag only on ports of a VLAN aware bridge; elsewhere the
	 * port forces an internal VID onto tagged frames.
	 */
	if (m.mask->vlan_id && !test_bit(f->port, &priv->vlan_aware)) {
		NL_SET_ERR_MSG_MOD(extack,
				   "VLAN ID is only matched on ports of a VLAN aware bridge");
		return -EOPNOTSUPP;
	}

	/* the rule matches tagged frames only, as in software */
	mv98dx_key_set(f, KEY_TAGGED, 1, 1);
	mv98dx_key_set(f, KEY_VID, m.key->vlan_id, m.mask->vlan_id);
	mv98dx_key_set(f, KEY_PCP, m.key->vlan_priority,
		       m.mask->vlan_priority);
	/* vlan_eth_type is the protocol of the basic key, already set */
	return 0;
}

static int mv98dx_flow_parse(struct mv98dx_priv *priv, struct mv98dx_flow *f,
			     struct flow_cls_offload *cls)
{
	struct flow_rule *rule = flow_cls_offload_flow_rule(cls);
	struct netlink_ext_ack *extack = cls->common.extack;
	struct flow_dissector *d = rule->match.dissector;
	struct flow_match_control control;
	int err;

	if (d->used_keys &
	    ~(BIT_ULL(FLOW_DISSECTOR_KEY_CONTROL) |
	      BIT_ULL(FLOW_DISSECTOR_KEY_BASIC) |
	      BIT_ULL(FLOW_DISSECTOR_KEY_ETH_ADDRS) |
	      BIT_ULL(FLOW_DISSECTOR_KEY_VLAN) |
	      BIT_ULL(FLOW_DISSECTOR_KEY_IPV4_ADDRS) |
	      BIT_ULL(FLOW_DISSECTOR_KEY_IPV6_ADDRS) |
	      BIT_ULL(FLOW_DISSECTOR_KEY_PORTS) |
	      BIT_ULL(FLOW_DISSECTOR_KEY_IP))) {
		NL_SET_ERR_MSG_MOD(extack, "unsupported match key");
		return -EOPNOTSUPP;
	}

	if (flow_rule_match_has_control_flags(rule, extack))
		return -EOPNOTSUPP;

	/* the frames of this port only (policy ID and port group) */
	mv98dx_key_set(f, KEY_PCL_ID, BIT(f->port % 8),
		       PCL_ID_LOOKUP_MASK | BIT(f->port % 8));
	mv98dx_key_set(f, KEY_PORT_GROUP, f->port / 8, 3);

	if (flow_rule_match_key(rule, FLOW_DISSECTOR_KEY_BASIC)) {
		err = mv98dx_flow_parse_basic(f, rule, extack);
		if (err)
			return err;
	}

	if (flow_rule_match_key(rule, FLOW_DISSECTOR_KEY_ETH_ADDRS)) {
		struct flow_match_eth_addrs m;

		flow_rule_match_eth_addrs(rule, &m);
		mv98dx_key_set(f, KEY_MAC_DA, mv98dx_mac_to_u64(m.key->dst),
			       mv98dx_mac_to_u64(m.mask->dst));
		mv98dx_key_set(f, KEY_MAC_SA, mv98dx_mac_to_u64(m.key->src),
			       mv98dx_mac_to_u64(m.mask->src));
	}

	if (flow_rule_match_key(rule, FLOW_DISSECTOR_KEY_VLAN)) {
		err = mv98dx_flow_parse_vlan(priv, f, rule, extack);
		if (err)
			return err;
	}

	/*
	 * cls_flower keeps IPv4 and IPv6 addresses in one union, so every
	 * rule with addresses shows both keys in use: the address type tells
	 * which one it holds.
	 */
	flow_rule_match_control(rule, &control);
	if (control.key->addr_type == FLOW_DISSECTOR_KEY_IPV6_ADDRS) {
		NL_SET_ERR_MSG_MOD(extack, "IPv6 addresses are not matched");
		return -EOPNOTSUPP;
	}

	if (control.key->addr_type == FLOW_DISSECTOR_KEY_IPV4_ADDRS &&
	    flow_rule_match_key(rule, FLOW_DISSECTOR_KEY_IPV4_ADDRS)) {
		struct flow_match_ipv4_addrs m;

		flow_rule_match_ipv4_addrs(rule, &m);
		if (m.mask->src || m.mask->dst) {
			mv98dx_key_set(f, KEY_IPV4, 1, 1);
			mv98dx_key_set(f, KEY_IP_SRC, ntohl(m.key->src),
				       ntohl(m.mask->src));
			mv98dx_key_set(f, KEY_IP_DST, ntohl(m.key->dst),
				       ntohl(m.mask->dst));
		}
	}

	if (flow_rule_match_key(rule, FLOW_DISSECTOR_KEY_PORTS)) {
		struct flow_match_ports m;

		flow_rule_match_ports(rule, &m);
		mv98dx_key_set(f, KEY_L4_DST, ntohs(m.key->dst),
			       ntohs(m.mask->dst));
		mv98dx_key_set(f, KEY_L4_SRC, swab16(ntohs(m.key->src)),
			       swab16(ntohs(m.mask->src)));
	}

	if (flow_rule_match_key(rule, FLOW_DISSECTOR_KEY_IP)) {
		struct flow_match_ip m;

		flow_rule_match_ip(rule, &m);
		if (m.mask->ttl || (m.mask->tos & INET_ECN_MASK)) {
			NL_SET_ERR_MSG_MOD(extack,
					   "only the DSCP of the TOS is matched");
			return -EOPNOTSUPP;
		}
		if (m.mask->tos) {
			mv98dx_key_set(f, KEY_IPV4, 1, 1);
			mv98dx_key_set(f, KEY_DSCP, m.key->tos >> 2,
				       m.mask->tos >> 2);
		}
	}

	return 0;
}

static int mv98dx_flow_parse_vlan_mangle(struct mv98dx_priv *priv,
					 struct mv98dx_flow *f,
					 const struct flow_action_entry *act,
					 struct netlink_ext_ack *extack)
{
	u16 vid = act->vlan.vid;

	/* elsewhere the port forces an internal VID onto all frames */
	if (!test_bit(f->port, &priv->vlan_aware) ||
	    test_bit(f->port, &priv->qinq)) {
		NL_SET_ERR_MSG_MOD(extack,
				   "VLAN modify is only offloaded on ports of a VLAN aware 802.1Q bridge");
		return -EOPNOTSUPP;
	}
	if (act->vlan.proto != htons(ETH_P_8021Q)) {
		NL_SET_ERR_MSG_MOD(extack, "only 802.1Q tags are modified");
		return -EOPNOTSUPP;
	}
	/* the priority would need the QoS profile; 0 = not given, kept */
	if (act->vlan.prio) {
		NL_SET_ERR_MSG_MOD(extack, "VLAN priority is not modified");
		return -EOPNOTSUPP;
	}
	if (!vid || vid >= VLAN_N_VID - 1) {
		NL_SET_ERR_MSG_MOD(extack, "invalid VLAN ID");
		return -EINVAL;
	}

	f->action[0] = FIELD_PREP(TCAM_ACT_CMD, TCAM_CMD_FORWARD);
	f->action[2] = FIELD_PREP(TCAM_ACT2_VLAN_CMD, TCAM_VLAN_CMD_TAGGED) |
		       FIELD_PREP(TCAM_ACT2_VID_LO, vid & 0xff);
	f->action[3] = FIELD_PREP(TCAM_ACT3_VID_HI, vid >> 8);
	return 0;
}

static int mv98dx_flow_parse_actions(struct mv98dx_priv *priv,
				     struct mv98dx_flow *f,
				     struct flow_cls_offload *cls)
{
	struct flow_rule *rule = flow_cls_offload_flow_rule(cls);
	struct netlink_ext_ack *extack = cls->common.extack;
	const struct flow_action_entry *act;
	u8 stats;

	if (!flow_action_has_entries(&rule->action) ||
	    !flow_offload_has_one_action(&rule->action)) {
		NL_SET_ERR_MSG_MOD(extack, "exactly one action is offloaded");
		return -EOPNOTSUPP;
	}

	/* the counters are read on request: immediate statistics */
	act = &rule->action.entries[0];
	stats = act->hw_stats;
	if (!(stats & (FLOW_ACTION_HW_STATS_IMMEDIATE |
		       FLOW_ACTION_HW_STATS_DISABLED))) {
		NL_SET_ERR_MSG_MOD(extack,
				   "only immediate rule statistics are offloaded");
		return -EOPNOTSUPP;
	}

	switch (act->id) {
	case FLOW_ACTION_DROP:
		f->action[0] = FIELD_PREP(TCAM_ACT_CMD, TCAM_CMD_DROP);
		return 0;
	case FLOW_ACTION_ACCEPT:
		f->action[0] = FIELD_PREP(TCAM_ACT_CMD, TCAM_CMD_FORWARD);
		return 0;
	case FLOW_ACTION_VLAN_MANGLE:
		return mv98dx_flow_parse_vlan_mangle(priv, f, act, extack);
	default:
		NL_SET_ERR_MSG_MOD(extack,
				   "only drop, pass and VLAN modify are offloaded");
		return -EOPNOTSUPP;
	}
}

static unsigned int mv98dx_tcam_line_entry(unsigned int line)
{
	return (line / TCAM_BLOCK_LINES) * TCAM_BLOCK_ENTRIES +
	       (line % TCAM_BLOCK_LINES) * 2;
}

static void mv98dx_tcam_entry_invalidate(struct mv98dx_priv *priv,
					 unsigned int entry)
{
	mv98dx_write(priv, MV98DX_TCAM_ENTRY(entry) + TCAM_ENTRY_Y +
		     (TCAM_ENTRY_GROUPS - 1) * 8 + 4, TCAM_INVALIDATE);
}

static void mv98dx_tcam_line_clear(struct mv98dx_priv *priv, unsigned int line)
{
	unsigned int e = mv98dx_tcam_line_entry(line);

	mv98dx_tcam_entry_invalidate(priv, e);
	mv98dx_tcam_entry_invalidate(priv, e + 1);
}

/* 48 bit group @g of key half @half (0: bits 0-191, 1: bits 192-383) */
static u64 mv98dx_key_group(const unsigned long *bits, unsigned int half,
			    unsigned int g)
{
	unsigned int first = half * 192 + g * 48, i;
	u64 v = 0;

	for (i = 0; i < 48; i++)
		if (test_bit(first + i, bits))
			v |= BIT_ULL(i);
	return v;
}

static void mv98dx_tcam_line_write(struct mv98dx_priv *priv,
				   unsigned int line,
				   const struct mv98dx_flow *f)
{
	unsigned int e = mv98dx_tcam_line_entry(line), half, g, i;

	mv98dx_tcam_line_clear(priv, line);
	for (i = 0; i < 4; i++)
		mv98dx_write(priv, MV98DX_TCAM_ACTION(e) + i * 4, f->action[i]);

	for (half = 0; half < 2; half++) {
		u32 base = MV98DX_TCAM_ENTRY(e + half);

		for (g = 0; g < TCAM_ENTRY_GROUPS; g++) {
			u64 v = mv98dx_key_group(f->key, half, g);
			u64 m = mv98dx_key_group(f->mask, half, g);
			u64 x = v & m;

			mv98dx_write(priv, base + g * 8, lower_32_bits(x));
			mv98dx_write(priv, base + g * 8 + 4,
				     TCAM_CTRL_X | upper_32_bits(x));
		}
		/* the last Y word validates the entry */
		for (g = 0; g < TCAM_ENTRY_GROUPS; g++) {
			u64 v = mv98dx_key_group(f->key, half, g);
			u64 m = mv98dx_key_group(f->mask, half, g);
			u64 y = ~v & m;

			mv98dx_write(priv, base + TCAM_ENTRY_Y + g * 8,
				     lower_32_bits(y));
			mv98dx_write(priv, base + TCAM_ENTRY_Y + g * 8 + 4,
				     TCAM_CTRL_Y | upper_32_bits(y));
		}
	}
}

static void mv98dx_tcam_lookup_cfg(struct mv98dx_priv *priv, int port,
				   u32 val)
{
	mv98dx_write(priv, MV98DX_PCL_LOOKUP0(port), val);
	mv98dx_write(priv, MV98DX_PCL_LOOKUP0(port) + PCL_LOOKUP_W1, 0);
}

/* lookup on/off for a port with its first/without its last rule */
static void mv98dx_tcam_port_enable(struct mv98dx_priv *priv, int port,
				    bool en)
{
	if (en) {
		mv98dx_tcam_lookup_cfg(priv, port,
				       FIELD_PREP(PCL_LOOKUP_ID, BIT(port % 8)) |
				       PCL_LOOKUP_FW);
		mv98dx_port_vlan_rmw(priv, port, PORT_VLAN_PVID_HARD,
				     PORT_VLAN_POLICY_EN);
		/* never write this register as a whole: bit 0 cleared
		 * stalls the whole ingress pipeline
		 */
		mv98dx_rmw(priv, MV98DX_PCL_GLOBAL, 0, PCL_GLOBAL_EN);
	} else {
		mv98dx_port_vlan_rmw(priv, port, PORT_VLAN_POLICY_EN,
				     PORT_VLAN_PVID_HARD);
		mv98dx_tcam_lookup_cfg(priv, port, 0);
	}
}

/* add the counts since the last read (which cleared them) to the rule */
static void mv98dx_tcam_counter_collect(struct mv98dx_priv *priv,
					struct mv98dx_flow *f)
{
	u32 packets, bytes;

	packets = mv98dx_read(priv, MV98DX_CNC_COUNTER(f->counter));
	bytes = mv98dx_read(priv, MV98DX_CNC_COUNTER(f->counter) + 4);
	packets = FIELD_GET(CNC_PACKETS, packets);
	if (packets) {
		f->packets += packets;
		f->bytes += bytes;
		f->lastused = jiffies;
	}
}

static void mv98dx_tcam_counter_clear(struct mv98dx_priv *priv,
				      unsigned int counter)
{
	mv98dx_read(priv, MV98DX_CNC_COUNTER(counter));
	mv98dx_read(priv, MV98DX_CNC_COUNTER(counter) + 4);
}

static void mv98dx_tcam_work(struct work_struct *work)
{
	struct mv98dx_priv *priv = container_of(to_delayed_work(work),
						struct mv98dx_priv, tcam_work);
	unsigned int i;

	mutex_lock(&priv->tcam_lock);
	for (i = 0; i < priv->tcam_used; i++)
		mv98dx_tcam_counter_collect(priv, priv->tcam[i]);
	if (priv->tcam_used)
		schedule_delayed_work(&priv->tcam_work, TCAM_STATS_INTERVAL);
	mutex_unlock(&priv->tcam_lock);
}

static int mv98dx_tcam_find(struct mv98dx_priv *priv, unsigned long cookie)
{
	unsigned int i;

	for (i = 0; i < priv->tcam_used; i++)
		if (priv->tcam[i]->cookie == cookie)
			return i;
	return -ENOENT;
}

int mv98dx_cls_flower_add(struct dsa_switch *ds, int port,
			  struct flow_cls_offload *cls, bool ingress)
{
	struct netlink_ext_ack *extack = cls->common.extack;
	struct mv98dx_priv *priv = ds->priv;
	struct mv98dx_flow *f;
	unsigned int pos, i;
	int err;

	if (!ingress || port >= MV98DX_FRONT_PORTS) {
		NL_SET_ERR_MSG_MOD(extack, "only ingress rules are offloaded");
		return -EOPNOTSUPP;
	}
	/* no goto chains in hardware */
	if (cls->common.chain_index) {
		NL_SET_ERR_MSG_MOD(extack, "only chain 0 is offloaded");
		return -EOPNOTSUPP;
	}

	f = kzalloc(sizeof(*f), GFP_KERNEL);
	if (!f)
		return -ENOMEM;
	f->cookie = cls->cookie;
	f->prio = cls->common.prio;
	f->port = port;

	err = mv98dx_flow_parse_actions(priv, f, cls);
	if (err)
		goto out_free;

	mutex_lock(&priv->tcam_lock);
	err = mv98dx_flow_parse(priv, f, cls);
	if (err)
		goto out_unlock;
	if (mv98dx_tcam_find(priv, f->cookie) >= 0) {
		err = -EEXIST;
		goto out_unlock;
	}
	if (priv->tcam_used == MV98DX_TCAM_LINES) {
		NL_SET_ERR_MSG_MOD(extack, "no free policy rule");
		err = -ENOSPC;
		goto out_unlock;
	}

	/* a counter of its own, which stays with the rule when it moves */
	f->counter = find_first_zero_bit(priv->tcam_counters,
					 MV98DX_TCAM_LINES);
	__set_bit(f->counter, priv->tcam_counters);
	mv98dx_tcam_counter_clear(priv, f->counter);
	f->action[1] |= TCAM_ACT1_COUNT |
			FIELD_PREP(TCAM_ACT1_COUNTER, f->counter);

	/* after the rules of the same or a better (lower) priority */
	for (pos = 0; pos < priv->tcam_used; pos++)
		if (priv->tcam[pos]->prio > f->prio)
			break;

	/*
	 * Move the later rules down one line, from the end so that every
	 * rule stays in place until its copy below exists.
	 */
	for (i = priv->tcam_used; i > pos; i--) {
		priv->tcam[i] = priv->tcam[i - 1];
		mv98dx_tcam_line_write(priv, i, priv->tcam[i]);
	}
	priv->tcam[pos] = f;
	priv->tcam_used++;
	mv98dx_tcam_line_write(priv, pos, f);

	if (!priv->tcam_port_rules[port]++)
		mv98dx_tcam_port_enable(priv, port, true);
	if (priv->tcam_used == 1)
		schedule_delayed_work(&priv->tcam_work, TCAM_STATS_INTERVAL);

	mutex_unlock(&priv->tcam_lock);
	return 0;

out_unlock:
	mutex_unlock(&priv->tcam_lock);
out_free:
	kfree(f);
	return err;
}

int mv98dx_cls_flower_del(struct dsa_switch *ds, int port,
			  struct flow_cls_offload *cls, bool ingress)
{
	struct mv98dx_priv *priv = ds->priv;
	struct mv98dx_flow *f;
	unsigned int i;
	int idx;

	mutex_lock(&priv->tcam_lock);
	idx = mv98dx_tcam_find(priv, cls->cookie);
	if (idx < 0) {
		mutex_unlock(&priv->tcam_lock);
		return 0;
	}
	f = priv->tcam[idx];

	/* move the later rules up, each overwriting the one before it */
	for (i = idx; i + 1 < priv->tcam_used; i++) {
		priv->tcam[i] = priv->tcam[i + 1];
		mv98dx_tcam_line_write(priv, i, priv->tcam[i]);
	}
	priv->tcam_used--;
	priv->tcam[priv->tcam_used] = NULL;
	mv98dx_tcam_line_clear(priv, priv->tcam_used);

	if (!--priv->tcam_port_rules[f->port])
		mv98dx_tcam_port_enable(priv, f->port, false);
	__clear_bit(f->counter, priv->tcam_counters);
	mutex_unlock(&priv->tcam_lock);

	kfree(f);
	return 0;
}

int mv98dx_cls_flower_stats(struct dsa_switch *ds, int port,
			    struct flow_cls_offload *cls, bool ingress)
{
	struct mv98dx_priv *priv = ds->priv;
	struct mv98dx_flow *f;
	int idx;

	mutex_lock(&priv->tcam_lock);
	idx = mv98dx_tcam_find(priv, cls->cookie);
	if (idx < 0) {
		mutex_unlock(&priv->tcam_lock);
		return -ENOENT;
	}
	f = priv->tcam[idx];
	mv98dx_tcam_counter_collect(priv, f);
	flow_stats_update(&cls->stats, f->bytes, f->packets, 0, f->lastused,
			  FLOW_ACTION_HW_STATS_IMMEDIATE);
	f->packets = 0;
	f->bytes = 0;
	mutex_unlock(&priv->tcam_lock);
	return 0;
}

/* no rules, lookup off on all ports (also after a driver reload) */
void mv98dx_tcam_init(struct mv98dx_priv *priv)
{
	unsigned int line, port;

	for (line = 0; line < MV98DX_TCAM_LINES; line++)
		mv98dx_tcam_line_clear(priv, line);
	for (port = 0; port < MV98DX_FRONT_PORTS; port++) {
		priv->tcam_port_rules[port] = 0;
		mv98dx_tcam_port_enable(priv, port, false);
	}
	mv98dx_rmw(priv, MV98DX_PCL_GLOBAL, PCL_GLOBAL_EN, 0);
	priv->tcam_used = 0;

	bitmap_zero(priv->tcam_counters, MV98DX_TCAM_LINES);
	mv98dx_write(priv, MV98DX_CNC_BLOCK_CFG(0), CNC_BLOCK_PCL_LOOKUP0);
	for (line = 0; line < MV98DX_TCAM_LINES; line++)
		mv98dx_tcam_counter_clear(priv, line);
	INIT_DELAYED_WORK(&priv->tcam_work, mv98dx_tcam_work);
}

void mv98dx_tcam_cleanup(struct mv98dx_priv *priv)
{
	cancel_delayed_work_sync(&priv->tcam_work);
	mutex_lock(&priv->tcam_lock);
	while (priv->tcam_used) {
		priv->tcam_used--;
		kfree(priv->tcam[priv->tcam_used]);
		priv->tcam[priv->tcam_used] = NULL;
	}
	mutex_unlock(&priv->tcam_lock);
}
