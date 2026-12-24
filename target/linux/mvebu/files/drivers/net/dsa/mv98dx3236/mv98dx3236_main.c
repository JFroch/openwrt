// SPDX-License-Identifier: GPL-2.0-only
/*
 * Marvell Prestera 98DX3236 DSA switch driver
 *
 * The packet processor is integrated with an ARMv7 (Armada XP class) CPU.
 * The CPU reaches the switch through the SDMA based CPU port, which is
 * driven by the mv98dx3236-cpu-eth conduit driver. Frames to/from the CPU carry
 * an 8 byte DSA tag handled by the "mv98dx3236" DSA tagger.
 *
 * Register names and fields follow public Marvell sources where they exist
 * (mvpp2, TF-A COMPHY, the Prestera switchdev driver). Everything else comes
 * from reverse engineering the vendor firmware of the MikroTik CRS3xx boards
 * for interoperability (register accesses logged in an emulator, disassembly)
 * and from tests on the hardware. Values without a public description are
 * marked undocumented.
 *
 * Copyright (C) 2026 Jan Froch
 */

#include <linux/bitfield.h>
#include <linux/delay.h>
#include <linux/etherdevice.h>
#include <linux/if_bridge.h>
#include <linux/if_vlan.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/pci_ids.h>
#include <linux/platform_device.h>
#include <linux/property.h>
#include <linux/refcount.h>
#include <linux/slab.h>
#include <net/pkt_cls.h>
#include <net/pkt_sched.h>

#include <dt-bindings/leds/common.h>

#include "mv98dx3236.h"

/*
 * Map a switch address above the linear MG range into region 1 of the
 * window: the address completion register supplies address bits 31:24.
 * Called with compl_lock held.
 */
static void __iomem *mv98dx_region1(struct mv98dx_priv *priv, u32 addr)
{
	writel(FIELD_PREP(MG_ADDR_COMPL_REGION1,
			  FIELD_GET(MV98DX_REGION_SEL, addr)),
	       priv->regs + MG_ADDR_COMPL);

	return priv->regs + MV98DX_REGION1 + (addr & MV98DX_REGION_OFFS);
}

u32 mv98dx_read(struct mv98dx_priv *priv, u32 addr)
{
	unsigned long flags;
	u32 val;

	if (addr < MV98DX_REGION1)
		return readl(priv->regs + addr);

	spin_lock_irqsave(&priv->compl_lock, flags);
	val = readl(mv98dx_region1(priv, addr));
	spin_unlock_irqrestore(&priv->compl_lock, flags);

	return val;
}

void mv98dx_write(struct mv98dx_priv *priv, u32 addr, u32 val)
{
	unsigned long flags;

	if (addr < MV98DX_REGION1) {
		writel(val, priv->regs + addr);
		return;
	}

	spin_lock_irqsave(&priv->compl_lock, flags);
	writel(val, mv98dx_region1(priv, addr));
	spin_unlock_irqrestore(&priv->compl_lock, flags);
}

void mv98dx_rmw(struct mv98dx_priv *priv, u32 addr, u32 clr, u32 set)
{
	unsigned long flags;
	void __iomem *p;

	spin_lock_irqsave(&priv->compl_lock, flags);
	if (addr < MV98DX_REGION1)
		p = priv->regs + addr;
	else
		p = mv98dx_region1(priv, addr);
	writel((readl(p) & ~clr) | set, p);
	spin_unlock_irqrestore(&priv->compl_lock, flags);
}

/*
 * Change word 0 of a port VLAN entry. The entry is rewritten as a whole
 * (writing word 2 commits it); the lock keeps the tc flower path, which
 * does not hold the RTNL, from interleaving with the bridge callbacks.
 */
void mv98dx_port_vlan_rmw(struct mv98dx_priv *priv, int port, u32 clr, u32 set)
{
	u32 addr = MV98DX_PORT_VLAN(port);
	u32 w0, w1, w2;

	mutex_lock(&priv->port_vlan_lock);
	w0 = mv98dx_read(priv, addr);
	w1 = mv98dx_read(priv, addr + 4);
	w2 = mv98dx_read(priv, addr + 8);
	mv98dx_write(priv, addr, (w0 & ~clr) | set);
	mv98dx_write(priv, addr + 4, w1);
	mv98dx_write(priv, addr + 8, w2);	/* commits the entry */
	mutex_unlock(&priv->port_vlan_lock);
}

/*
 * Write one VLAN table entry. @members/@tagged are bitmaps of front ports;
 * each port has a 2 bit field (bit 0 member, bit 1 tagged) starting at bit
 * 24 of word 0. @flags are the word 0 control bits (MV98DX_VLAN_FLAGS).
 */
static void mv98dx_vlan_write(struct mv98dx_priv *priv, u16 vid, u32 flags,
			      u32 members, u32 tagged, u32 w2_extra, u32 w3)
{
	u32 w[3] = { flags, 0, w2_extra };
	int port;

	for (port = 0; port < MV98DX_FRONT_PORTS; port++) {
		unsigned int bit = 24 + 2 * port;
		u32 f = 0;

		if (members & BIT(port))
			f = BIT(0) | ((tagged & BIT(port)) ? BIT(1) : 0);
		w[bit / 32] |= f << (bit % 32);
	}

	mv98dx_write(priv, MV98DX_VLAN_ENTRY(vid) + 0x0, w[0]);
	mv98dx_write(priv, MV98DX_VLAN_ENTRY(vid) + 0x4, w[1]);
	mv98dx_write(priv, MV98DX_VLAN_ENTRY(vid) + 0x8, w[2]);
	mv98dx_write(priv, MV98DX_VLAN_ENTRY(vid) + 0xc, w3);
}

/*
 * What happens to frames that would be flooded: trapped to the CPU only
 * (standalone ports), flooded by the hardware with a copy to the CPU (bridge
 * VLANs with the CPU as member; the tagger marks those copies as forwarded so
 * the software bridge does not flood them again) or without one (bridge
 * VLANs without it, see mv98dx_vid_sync()). Non-IP multicast stays trapped in
 * bridge VLANs: it includes the IEEE reserved addresses (BPDUs, LLDP, LACP)
 * that must not be flooded.
 *
 * Bits 1 and 2 are set as by the boot loader. Bit 2 looks like a CPU member
 * bit, but the CPU copy of flooded frames depends only on the command
 * (MIRROR vs FORWARD, measured).
 */
#define MV98DX_VLAN_FLAGS(cmd, ipmc_cmd, mc_cmd) \
	(VLAN_W0_VALID | BIT(1) | BIT(2) | \
	 FIELD_PREP(VLAN_W0_UNREG_MC, mc_cmd) | \
	 FIELD_PREP(VLAN_W0_UNREG_IP4MC, ipmc_cmd) | \
	 FIELD_PREP(VLAN_W0_UNREG_IP6MC, ipmc_cmd) | \
	 FIELD_PREP(VLAN_W0_UNKNOWN_UC, cmd))
#define MV98DX_VLAN_W2(cmd) \
	(FIELD_PREP(VLAN_W2_BC_A, cmd) | FIELD_PREP(VLAN_W2_BC_B, cmd))

static enum dsa_tag_protocol
mv98dx_get_tag_protocol(struct dsa_switch *ds, int port,
			enum dsa_tag_protocol mprot)
{
	return DSA_TAG_PROTO_MV98DX3236;
}

/*
 * @force: assign the PVID to tagged frames as well (standalone ports and VLAN
 * unaware bridges); otherwise tagged frames keep their VID.
 */
static void mv98dx_port_set_pvid(struct mv98dx_priv *priv, int port, u16 pvid,
				 bool force)
{
	u32 set = FIELD_PREP(PORT_VLAN_PVID, pvid);

	if (force)
		set |= PORT_VLAN_FORCE_PVID;
	if (test_bit(port, &priv->mirr_in))
		set |= PORT_VLAN_INGRESS_MIRROR;
	mv98dx_port_vlan_rmw(priv, port, PORT_VLAN_PVID | PORT_VLAN_FORCE_PVID |
			     PORT_VLAN_INGRESS_MIRROR, set);
}

/* hardware learning only on bridged ports in learning/forwarding state */
static void mv98dx_port_learning(struct mv98dx_priv *priv, int port, bool learn)
{
	mv98dx_rmw(priv, MV98DX_PORT_BRG_CFG(port), PORT_BRG_LEARN_DIS,
		   learn ? 0 : PORT_BRG_LEARN_DIS);
}

/*
 * Port modes and VLANs. The hardware puts every frame into a VLAN; only one
 * bridge is offloaded (further bridges are left to software by DSA), so the
 * driver needs no VIDs a user could want:
 *
 *  - standalone ports share one VID that is not used otherwise
 *    (priv->standalone_vid, normally 4093; it moves when the bridge starts
 *    using it as a VLAN). Learning is off on them, so that VLAN only holds
 *    host addresses and everything else is trapped to the CPU: no
 *    forwarding between standalone ports.
 *  - the bridge, while VLAN unaware, uses VID 4094 internally (no bridge
 *    VLANs are in use then).
 *  - the bridge, while VLAN aware, uses its VLANs 1-4094 as configured;
 *    ports without PVID get 4095, which the hardware drops.
 *
 * Standalone and VLAN unaware ports force their PVID onto tagged frames as
 * well; VLAN aware ports classify tagged frames by their VID. A VLAN's
 * hardware members are its ports in any STP state (the STP state lives in
 * the span state group, see mv98dx_port_stg_set(), so that BPDUs received
 * on blocked ports pass the ingress filter and get trapped); the hardware
 * learns and forwards known unicast between them and floods broadcast,
 * unknown unicast and unregistered multicast, with a copy to the CPU that
 * the tagger marks as already forwarded. Host addresses
 * are static FDB entries pointing to the CPU port, FDB lookups use MAC + VID
 * (FDB_GLOBAL_IVL). FROM_CPU frames ignore VLAN membership.
 */
static void mv98dx_standalone_vid_update(struct mv98dx_priv *priv);
static void mv98dx_src_masks_sync(struct mv98dx_priv *priv);
static void mv98dx_port_stg_set(struct mv98dx_priv *priv, int port, u8 state);

static bool mv98dx_port_aware(struct mv98dx_priv *priv, struct dsa_port *dp)
{
	return dp->bridge && test_bit(dp->index, &priv->vlan_aware);
}

/* recompute and write the hardware entry of one VLAN */
static void mv98dx_vid_sync(struct mv98dx_priv *priv, u16 vid)
{
	struct mv98dx_vlan *v = &priv->vlans[vid];
	struct dsa_switch *ds = priv->ds;
	u32 members = 0, tagged = 0, w0 = 0, w2 = 0, cmd, ipmc_cmd;
	struct dsa_port *dp;

	dsa_switch_for_each_user_port(dp, ds) {
		u32 bit = BIT(dp->index);

		if (dp->index >= MV98DX_FRONT_PORTS)
			continue;
		if (!dp->bridge) {
			if (vid == priv->standalone_vid)
				members |= bit;
		} else if (mv98dx_port_aware(priv, dp)) {
			if (vid < VLAN_N_VID && (v->members & bit)) {
				members |= bit;
				if (!(v->untagged & bit))
					tagged |= bit;
			}
		} else if (vid == MV98DX_VID_UNAWARE) {
			members |= bit;
		}
	}

	/*
	 * Bridge VLANs without the CPU as member (netifd "local 0") are flooded
	 * without a copy to the CPU: the flood command decides that, not the
	 * possible CPU member bit (w0 bit 2; measured live).
	 * Unregistered IP multicast keeps its copy: IGMP/MLD snooping and IPv6
	 * neighbour discovery need it.
	 */
	if (vid == priv->standalone_vid) {
		cmd = VLAN_CMD_TRAP;
		ipmc_cmd = VLAN_CMD_TRAP;
	} else if (vid < VLAN_N_VID && !v->host && vid != MV98DX_VID_UNAWARE) {
		cmd = VLAN_CMD_FORWARD;
		ipmc_cmd = VLAN_CMD_MIRROR;
	} else {
		cmd = VLAN_CMD_MIRROR;
		ipmc_cmd = VLAN_CMD_MIRROR;
	}
	if (members) {
		w0 = MV98DX_VLAN_FLAGS(cmd, ipmc_cmd, VLAN_CMD_TRAP);
		w2 = MV98DX_VLAN_W2(cmd);
	}
	mv98dx_vlan_write(priv, vid, w0, members, tagged, w2,
			  VLAN_W3_FLOOD_ALL);
}

/* all VLANs a port can be a hardware member of */
static void mv98dx_port_vids_sync(struct mv98dx_priv *priv, int port)
{
	u16 vid;

	mv98dx_vid_sync(priv, priv->standalone_vid);
	mv98dx_vid_sync(priv, MV98DX_VID_UNAWARE);
	for (vid = 1; vid < MV98DX_VID_UNAWARE; vid++)
		if ((priv->vlans[vid].members & BIT(port)) &&
		    vid != priv->standalone_vid)
			mv98dx_vid_sync(priv, vid);
}

/* PVID, PVID forcing and ingress filtering for the port's current mode */
static void mv98dx_port_apply_mode(struct mv98dx_priv *priv, int port)
{
	struct dsa_port *dp = dsa_to_port(priv->ds, port);
	bool aware = mv98dx_port_aware(priv, dp);
	u16 pvid;

	if (!dp->bridge) {
		pvid = priv->standalone_vid;
	} else if (!aware) {
		pvid = MV98DX_VID_UNAWARE;
	} else {
		pvid = priv->pvid[port];
		if (!pvid || !(priv->vlans[pvid].members & BIT(port)))
			pvid = MV98DX_VID_NO_PVID;
	}
	mv98dx_port_set_pvid(priv, port, pvid, !aware);
	mv98dx_rmw(priv, MV98DX_PORT_BRG_CFG(port), PORT_BRG_INGRESS_FILTER,
		   aware ? PORT_BRG_INGRESS_FILTER : 0);
}

/*
 * 802.1ad bridges: their ports take 0x88a8 as the (outer) VLAN tag on ingress
 * and egress, an 802.1Q tag stays payload. The 802.1ad TPID entry is set up
 * when the first port needs it, after all ports stopped selecting that
 * entry, so that 802.1Q ports keep their reset behaviour.
 */
static void mv98dx_port_set_tpid(struct mv98dx_priv *priv, int port, bool ad)
{
	int p;

	if (ad == test_bit(port, &priv->qinq))
		return;

	if (ad && !priv->tpid_8021ad) {
		for (p = 0; p < MV98DX_NUM_PORTS; p++)
			mv98dx_rmw(priv, MV98DX_TPID_IN_SEL(p), TPID_HALF(p),
				   TPID_HALF_VAL(p, TPID_SEL_8021Q));
		mv98dx_rmw(priv, MV98DX_TPID_IN(MV98DX_TPID_8021AD),
			   TPID_HALF(MV98DX_TPID_8021AD),
			   TPID_HALF_VAL(MV98DX_TPID_8021AD, ETH_P_8021AD));
		mv98dx_rmw(priv, MV98DX_TPID_EG(MV98DX_TPID_8021AD),
			   TPID_HALF(MV98DX_TPID_8021AD),
			   TPID_HALF_VAL(MV98DX_TPID_8021AD, ETH_P_8021AD));
		priv->tpid_8021ad = true;
	}

	mv98dx_rmw(priv, MV98DX_TPID_IN_SEL(port), TPID_HALF(port),
		   TPID_HALF_VAL(port, ad ? TPID_SEL_8021AD : TPID_SEL_8021Q));
	mv98dx_rmw(priv, MV98DX_TPID_EG_OUTER(port), TPID_EG_IDX(port, 7),
		   TPID_EG_IDX(port, ad ? MV98DX_TPID_8021AD : 0));
	assign_bit(port, &priv->qinq, ad);
}

static int mv98dx_port_vlan_protocol(struct dsa_switch *ds, int port,
				     u16 proto, struct netlink_ext_ack *extack)
{
	if (proto != ETH_P_8021Q && proto != ETH_P_8021AD)
		return -EOPNOTSUPP;
	mv98dx_port_set_tpid(ds->priv, port, proto == ETH_P_8021AD);
	return 0;
}

static int mv98dx_port_bridge_join(struct dsa_switch *ds, int port,
				   struct dsa_bridge bridge,
				 bool *tx_fwd_offload,
				 struct netlink_ext_ack *extack)
{
	struct mv98dx_priv *priv = ds->priv;
	u16 proto = ETH_P_8021Q;

	br_vlan_get_proto(bridge.dev, &proto);
	mv98dx_port_set_tpid(priv, port, proto == ETH_P_8021AD);

	/* dp->bridge is already set */
	mv98dx_port_apply_mode(priv, port);
	mv98dx_port_vids_sync(priv, port);
	mv98dx_standalone_vid_update(priv);
	mv98dx_src_masks_sync(priv);

	return 0;
}

static void mv98dx_port_bridge_leave(struct dsa_switch *ds, int port,
				     struct dsa_bridge bridge)
{
	struct mv98dx_priv *priv = ds->priv;
	u16 vid;

	/* dp->bridge is already cleared */
	clear_bit(port, &priv->vlan_aware);
	priv->pvid[port] = 0;
	for (vid = 1; vid < VLAN_N_VID; vid++) {
		struct mv98dx_vlan *v = &priv->vlans[vid];

		if (!(v->members & BIT(port)))
			continue;
		v->members &= ~BIT(port);
		v->untagged &= ~BIT(port);
		mv98dx_vid_sync(priv, vid);
	}

	mv98dx_port_set_tpid(priv, port, false);
	mv98dx_port_learning(priv, port, false);
	mv98dx_port_stg_set(priv, port, BR_STATE_FORWARDING);
	mv98dx_standalone_vid_update(priv);
	mv98dx_port_apply_mode(priv, port);
	mv98dx_port_vids_sync(priv, port);
	clear_bit(port, &priv->isolated);
	mv98dx_src_masks_sync(priv);
	mv98dx_fdb_flush_port(priv, port);
}

/*
 * Span state group 0 (all VLANs use it): 2 bits per port, 0 = STP disabled
 * (forwarding), 1 = blocking/listening, 2 = learning, 3 = forwarding.
 * Blocked ports drop everything except trapped control frames (BPDUs);
 * FROM_CPU frames are sent regardless.
 */
/*
 * A member that the bond does not use (no LACP partner, link monitoring off,
 * other aggregator) must not forward received frames: the bond drops them in
 * software, the switch would forward them and can close a loop. Blocking
 * keeps LACP and BPDU frames trapped to the CPU.
 */
static bool mv98dx_port_lag_inactive(const struct dsa_port *dp)
{
	return dp->lag && !dp->lag_tx_enabled;
}

static void mv98dx_port_stg_set(struct mv98dx_priv *priv, int port, u8 state)
{
	u32 val;

	switch (state) {
	case BR_STATE_FORWARDING:
		val = STG_FORWARDING;
		break;
	case BR_STATE_LEARNING:
		val = STG_LEARNING;
		break;
	default:
		val = STG_BLOCKING;
		break;
	}
	if (!dsa_to_port(priv->ds, port)->bridge)
		val = STG_DISABLED;
	else if (mv98dx_port_lag_inactive(dsa_to_port(priv->ds, port)))
		val = STG_BLOCKING;

	priv->stg &= ~((u64)3 << (2 * port));
	priv->stg |= (u64)val << (2 * port);
	mv98dx_write(priv, MV98DX_STG_ENTRY(0), lower_32_bits(priv->stg));
	mv98dx_write(priv, MV98DX_STG_ENTRY(0) + 4, upper_32_bits(priv->stg));
}

static void mv98dx_port_stp_state_set(struct dsa_switch *ds, int port, u8 state)
{
	struct dsa_port *dp = dsa_to_port(ds, port);
	struct mv98dx_priv *priv = ds->priv;

	mv98dx_port_learning(priv, port, dp->bridge &&
			     !mv98dx_port_lag_inactive(dp) &&
			   (state == BR_STATE_LEARNING ||
			    state == BR_STATE_FORWARDING));
	mv98dx_port_stg_set(priv, port, state);
}

static void mv98dx_port_fast_age(struct dsa_switch *ds, int port)
{
	mv98dx_fdb_flush_port(ds->priv, port);
}

static int mv98dx_set_ageing_time(struct dsa_switch *ds, unsigned int msecs)
{
	return mv98dx_fdb_set_ageing(ds->priv, msecs);
}

static int mv98dx_port_vlan_filtering(struct dsa_switch *ds, int port,
				      bool vlan_filtering,
				    struct netlink_ext_ack *extack)
{
	struct mv98dx_priv *priv = ds->priv;

	if (vlan_filtering == test_bit(port, &priv->vlan_aware))
		return 0;

	if (vlan_filtering)
		set_bit(port, &priv->vlan_aware);
	else
		clear_bit(port, &priv->vlan_aware);

	mv98dx_port_apply_mode(priv, port);
	mv98dx_port_vids_sync(priv, port);
	mv98dx_standalone_vid_update(priv);
	/* learned entries belong to the old VIDs */
	mv98dx_fdb_flush(priv);

	return 0;
}

static int mv98dx_port_vlan_add(struct dsa_switch *ds, int port,
				const struct switchdev_obj_port_vlan *vlan,
			      struct netlink_ext_ack *extack)
{
	struct mv98dx_priv *priv = ds->priv;
	struct mv98dx_vlan *v;

	if (!vlan->vid || vlan->vid >= VLAN_N_VID - 1)
		return 0;
	v = &priv->vlans[vlan->vid];
	/* host VLAN (DSA refcounts it): flood copies for the CPU */
	if (dsa_is_cpu_port(ds, port)) {
		v->host = true;
		mv98dx_vid_sync(priv, vlan->vid);
		return 0;
	}
	if (port >= MV98DX_FRONT_PORTS)
		return 0;

	v->members |= BIT(port);
	if (vlan->flags & BRIDGE_VLAN_INFO_UNTAGGED)
		v->untagged |= BIT(port);
	else
		v->untagged &= ~BIT(port);

	if (vlan->flags & BRIDGE_VLAN_INFO_PVID)
		priv->pvid[port] = vlan->vid;
	else if (priv->pvid[port] == vlan->vid)
		priv->pvid[port] = 0;

	mv98dx_standalone_vid_update(priv);
	mv98dx_vid_sync(priv, vlan->vid);
	mv98dx_port_apply_mode(priv, port);

	return 0;
}

static int mv98dx_port_vlan_del(struct dsa_switch *ds, int port,
				const struct switchdev_obj_port_vlan *vlan)
{
	struct mv98dx_priv *priv = ds->priv;
	struct mv98dx_vlan *v;

	if (!vlan->vid || vlan->vid >= VLAN_N_VID - 1)
		return 0;
	v = &priv->vlans[vlan->vid];
	if (dsa_is_cpu_port(ds, port)) {
		v->host = false;
		mv98dx_vid_sync(priv, vlan->vid);
		return 0;
	}
	if (port >= MV98DX_FRONT_PORTS)
		return 0;

	v->members &= ~BIT(port);
	v->untagged &= ~BIT(port);
	if (priv->pvid[port] == vlan->vid)
		priv->pvid[port] = 0;

	mv98dx_vid_sync(priv, vlan->vid);
	mv98dx_port_apply_mode(priv, port);
	mv98dx_standalone_vid_update(priv);

	return 0;
}

/*
 * Hardware VID of an FDB entry, independent of the bridge's current VLAN
 * mode (DSA does not replay entries when vlan_filtering changes): VID 0
 * entries go to the internal VID of the VLAN unaware bridge, all others to
 * their own VID.
 */
static bool mv98dx_db_vid(struct mv98dx_priv *priv, struct dsa_db db, u16 vid,
			  u16 *hw_vid)
{
	switch (db.type) {
	case DSA_DB_PORT:
		*hw_vid = priv->standalone_vid;
		return true;
	case DSA_DB_BRIDGE:
		*hw_vid = vid ? vid : MV98DX_VID_UNAWARE;
		return vid < VLAN_N_VID - 1;
	default:
		return false;
	}
}

/*
 * Several DSA databases can map to one hardware entry (all standalone ports
 * share priv->standalone_vid and the same MAC address), so hardware entries are
 * reference counted per (address, VID, port).
 */
struct mv98dx_fdb_ref {
	struct list_head list;
	unsigned char addr[ETH_ALEN];
	u16 vid;
	int port;
	bool standalone;	/* follows priv->standalone_vid */
	refcount_t refcount;
};

/* @standalone < 0: match either kind */
static struct mv98dx_fdb_ref *mv98dx_fdb_ref_find(struct mv98dx_priv *priv,
						  const unsigned char *addr,
					      u16 vid, int port, int standalone)
{
	struct mv98dx_fdb_ref *r;

	list_for_each_entry(r, &priv->fdb_refs, list)
		if (r->vid == vid && r->port == port &&
		    (standalone < 0 || r->standalone == standalone) &&
		    ether_addr_equal(r->addr, addr))
			return r;
	return NULL;
}

static int mv98dx_port_fdb_add(struct dsa_switch *ds, int port,
			       const unsigned char *addr, u16 vid,
			     struct dsa_db db)
{
	struct mv98dx_priv *priv = ds->priv;
	struct mv98dx_fdb_ref *r;
	u16 hw_vid;
	int ret = 0;

	if (!mv98dx_db_vid(priv, db, vid, &hw_vid))
		return 0;

	mutex_lock(&priv->fdb_refs_lock);
	r = mv98dx_fdb_ref_find(priv, addr, hw_vid, port,
				db.type == DSA_DB_PORT);
	if (r) {
		refcount_inc(&r->refcount);
		goto out;
	}
	r = kzalloc(sizeof(*r), GFP_KERNEL);
	if (!r) {
		ret = -ENOMEM;
		goto out;
	}
	ret = mv98dx_fdb_write(priv, addr, hw_vid, port, false);
	if (ret) {
		kfree(r);
		goto out;
	}
	ether_addr_copy(r->addr, addr);
	r->vid = hw_vid;
	r->port = port;
	r->standalone = db.type == DSA_DB_PORT;
	refcount_set(&r->refcount, 1);
	list_add(&r->list, &priv->fdb_refs);
out:
	mutex_unlock(&priv->fdb_refs_lock);
	return ret;
}

static int mv98dx_port_fdb_del(struct dsa_switch *ds, int port,
			       const unsigned char *addr, u16 vid,
			     struct dsa_db db)
{
	struct mv98dx_priv *priv = ds->priv;
	struct mv98dx_fdb_ref *r;
	u16 hw_vid;
	int ret = 0;

	if (!mv98dx_db_vid(priv, db, vid, &hw_vid))
		return 0;

	mutex_lock(&priv->fdb_refs_lock);
	r = mv98dx_fdb_ref_find(priv, addr, hw_vid, port,
				db.type == DSA_DB_PORT);
	if (r) {
		if (!refcount_dec_and_test(&r->refcount))
			goto out;
		list_del(&r->list);
		kfree(r);
	}
	/* the hardware entry may still be needed by the other kind */
	if (!mv98dx_fdb_ref_find(priv, addr, hw_vid, port, -1))
		ret = mv98dx_fdb_write(priv, addr, hw_vid, port, true);
out:
	mutex_unlock(&priv->fdb_refs_lock);
	return ret;
}

/* entries learned on a LAG are reported once, for its first member port */
static int mv98dx_port_fdb_dump(struct dsa_switch *ds, int port,
				dsa_fdb_dump_cb_t *cb, void *data)
{
	struct dsa_port *dp, *first = NULL;
	struct dsa_lag *lag = dsa_to_port(ds, port)->lag;

	if (lag) {
		dsa_lag_foreach_port(dp, ds->dst, lag) {
			first = dp;
			break;
		}
	}
	return mv98dx_fdb_dump(ds->priv, port,
			       first && first->ds == ds && first->index == port ?
			       lag->id : 0,
			       cb, data);
}

/*
 * Multicast database: every group (address, hardware VID) of the bridge gets
 * a VIDX with its member ports (and the CPU for host joins) and a static
 * FDB entry pointing to it. Standalone ports trap all multicast to the CPU
 * anyway, so only bridge groups are offloaded.
 */
struct mv98dx_mdb {
	struct list_head list;
	unsigned char addr[ETH_ALEN];
	u16 vid;
	u16 vidx;
	u32 ports;		/* VIDX entry: bit 0 CPU, bit p + 1 port p */
};

static u32 mv98dx_vidx_bit(int port)
{
	return port == MV98DX_CPU_PORT ? BIT(0) : BIT(port + 1);
}

static int mv98dx_port_mdb_add(struct dsa_switch *ds, int port,
			       const struct switchdev_obj_port_mdb *mdb,
			     struct dsa_db db)
{
	struct mv98dx_priv *priv = ds->priv;
	struct mv98dx_mdb *m;
	u16 hw_vid;
	int ret = 0;

	if (db.type != DSA_DB_BRIDGE ||
	    !mv98dx_db_vid(priv, db, mdb->vid, &hw_vid))
		return 0;

	mutex_lock(&priv->fdb_refs_lock);
	list_for_each_entry(m, &priv->mdbs, list)
		if (m->vid == hw_vid && ether_addr_equal(m->addr, mdb->addr))
			goto found;

	m = kzalloc(sizeof(*m), GFP_KERNEL);
	if (!m) {
		ret = -ENOMEM;
		goto out;
	}
	m->vidx = find_next_zero_bit(priv->vidx_used,
				     MV98DX_VIDX_FIRST + MV98DX_VIDX_COUNT,
				     MV98DX_VIDX_FIRST);
	if (m->vidx >= MV98DX_VIDX_FIRST + MV98DX_VIDX_COUNT) {
		kfree(m);
		ret = -ENOSPC;
		goto out;
	}
	ether_addr_copy(m->addr, mdb->addr);
	m->vid = hw_vid;
	m->ports = mv98dx_vidx_bit(port);
	mv98dx_write(priv, MV98DX_VIDX_ENTRY(m->vidx), m->ports);
	ret = mv98dx_fdb_write_mc(priv, m->addr, m->vid, m->vidx, false);
	if (ret) {
		mv98dx_write(priv, MV98DX_VIDX_ENTRY(m->vidx), 0);
		kfree(m);
		goto out;
	}
	set_bit(m->vidx, priv->vidx_used);
	list_add(&m->list, &priv->mdbs);
	goto out;

found:
	m->ports |= mv98dx_vidx_bit(port);
	mv98dx_write(priv, MV98DX_VIDX_ENTRY(m->vidx), m->ports);
out:
	mutex_unlock(&priv->fdb_refs_lock);
	return ret;
}

static int mv98dx_port_mdb_del(struct dsa_switch *ds, int port,
			       const struct switchdev_obj_port_mdb *mdb,
			     struct dsa_db db)
{
	struct mv98dx_priv *priv = ds->priv;
	struct mv98dx_mdb *m;
	u16 hw_vid;
	int ret = 0;

	if (db.type != DSA_DB_BRIDGE ||
	    !mv98dx_db_vid(priv, db, mdb->vid, &hw_vid))
		return 0;

	mutex_lock(&priv->fdb_refs_lock);
	list_for_each_entry(m, &priv->mdbs, list) {
		if (m->vid != hw_vid || !ether_addr_equal(m->addr, mdb->addr))
			continue;
		m->ports &= ~mv98dx_vidx_bit(port);
		if (m->ports) {
			mv98dx_write(priv, MV98DX_VIDX_ENTRY(m->vidx),
				     m->ports);
			break;
		}
		/*
		 * The deleted entry stays until the next ageing pass and is
		 * still matched: point it to the flood group meanwhile.
		 */
		ret = mv98dx_fdb_write_mc(priv, m->addr, m->vid,
					  MV98DX_VIDX_FLOOD, true);
		mv98dx_write(priv, MV98DX_VIDX_ENTRY(m->vidx), 0);
		clear_bit(m->vidx, priv->vidx_used);
		list_del(&m->list);
		kfree(m);
		break;
	}
	mutex_unlock(&priv->fdb_refs_lock);
	return ret;
}

/* highest VID that neither the bridge (as VLAN) nor its unaware mode uses */
static u16 mv98dx_pick_standalone_vid(struct mv98dx_priv *priv)
{
	struct dsa_port *dp;
	bool aware = false;
	u16 vid;

	dsa_switch_for_each_user_port(dp, priv->ds)
		if (mv98dx_port_aware(priv, dp))
			aware = true;

	for (vid = MV98DX_VID_UNAWARE - 1; vid > 0; vid--)
		if (!aware || !priv->vlans[vid].members)
			return vid;
	return MV98DX_VID_UNAWARE - 1;	/* all 4093 VLANs in use */
}

/*
 * Move the standalone ports to a free VID when the bridge starts using
 * theirs as a VLAN (or back when it is free again).
 */
static void mv98dx_standalone_vid_update(struct mv98dx_priv *priv)
{
	u16 old = priv->standalone_vid, new = mv98dx_pick_standalone_vid(priv);
	struct mv98dx_fdb_ref *r;
	struct dsa_port *dp;

	if (new == old)
		return;

	priv->standalone_vid = new;
	dsa_switch_for_each_user_port(dp, priv->ds)
		if (dp->index < MV98DX_FRONT_PORTS && !dp->bridge)
			mv98dx_port_apply_mode(priv, dp->index);
	mv98dx_vid_sync(priv, new);
	mv98dx_vid_sync(priv, old);

	mutex_lock(&priv->fdb_refs_lock);
	list_for_each_entry(r, &priv->fdb_refs, list) {
		if (!r->standalone)
			continue;
		r->vid = new;
		mv98dx_fdb_write(priv, r->addr, new, r->port, false);
		/* the old VID may now be a bridge VLAN with its own entry */
		if (!mv98dx_fdb_ref_find(priv, r->addr, old, r->port, -1))
			mv98dx_fdb_write(priv, r->addr, old, r->port, true);
	}
	mutex_unlock(&priv->fdb_refs_lock);
}

static void mv98dx_lag_init(struct mv98dx_priv *priv);
static void mv98dx_port_tb_set(struct mv98dx_priv *priv, int port,
			       u64 rate_bytes_ps);

static int mv98dx_setup(struct dsa_switch *ds)
{
	struct mv98dx_priv *priv = ds->priv;
	struct dsa_port *dp;
	int port, i;

	/* own device number, used in the DSA tags */
	mv98dx_rmw(priv, MG_GLOBAL_CTRL, MG_GLOBAL_CTRL_DEVNUM,
		   FIELD_PREP(MG_GLOBAL_CTRL_DEVNUM, MV98DX_DEV_NUM));

	for (port = 0; port < MV98DX_FRONT_PORTS; port++)
		mv98dx_write(priv, MV98DX_EGRESS_PORT_EN(port),
			     EGRESS_PORT_EN_ALL);

	mv98dx_write(priv, MV98DX_EGR_SRC_ID_EN, ~0U);
	mv98dx_write(priv, MV98DX_SRC_ID_PORTS(0), ~0U);
	priv->isolated = 0;
	mv98dx_src_masks_sync(priv);
	/* no ingress rate limits; all GE ports in the 1G speed class */
	mv98dx_write(priv, MV98DX_RL_SPEED_1G, GENMASK(23, 0));
	mv98dx_write(priv, MV98DX_RL_SPEED_100M, RL_SPEED_100M_B25);
	for (port = 0; port < MV98DX_FRONT_PORTS; port++) {
		priv->police_rate[port] = 0;
		priv->speed[port] = port < 24 ? SPEED_1000 : SPEED_10000;
		mv98dx_rmw(priv, MV98DX_PORT_BRG_CFG(port), PORT_BRG_LIMIT_ALL,
			   0);
		mv98dx_rmw(priv, MV98DX_PORT_BRG_LIMIT(port), PORT_BRG_LIMIT,
			   PORT_BRG_LIMIT);
	}

	mv98dx_lag_init(priv);
	mv98dx_write(priv, MV98DX_TXQ_PROFILE0, TXQ_LIMITS(100, 200));
	mv98dx_write(priv, MV98DX_TXQ_PROFILE0_TC0, TXQ_LIMITS(100, 200));

	/* refill first: switching off a shaper left from before needs it */
	mv98dx_rmw(priv, MV98DX_TXQ_CTRL1, 0, TXQ_CTRL1_TB_UPDATE);
	mv98dx_rmw(priv, MV98DX_TXQ_CTRL3, TXQ_CTRL3_TB_XG,
		   TXQ_CTRL3_TB_XG_FW);
	priv->shaped = 0;
	for (port = 0; port < MV98DX_FRONT_PORTS; port++)
		mv98dx_port_tb_set(priv, port, 0);

	/* no mirroring (the boot loader leaves the ingress bits set) */
	mv98dx_write(priv, MV98DX_MIRR_GLOBAL, 0);
	mv98dx_rmw(priv, MV98DX_MIRR_ANALYZER, MIRR_ANALYZER_MASK,
		   MIRR_ANALYZER_B20);
	mv98dx_write(priv, MV98DX_MIRR_EGRESS_PORTS, 0);
	for (i = 0; i < 3; i++) {
		mv98dx_write(priv, MV98DX_MIRR_IN_IDX(i * 10), 0);
		mv98dx_write(priv, MV98DX_MIRR_OUT_IDX(i * 10), 0);
	}

	mv98dx_tcam_init(priv);

	/* VLAN tag TPIDs at their reset values: 0x8100 only, see qinq */
	for (i = 0; i < MV98DX_TPID_ENTRIES; i += 2) {
		mv98dx_write(priv, MV98DX_TPID_IN(i),
			     TPID_HALF_VAL(0, ETH_P_8021Q) |
			     TPID_HALF_VAL(1, ETH_P_8021Q));
		mv98dx_write(priv, MV98DX_TPID_EG(i),
			     TPID_HALF_VAL(0, ETH_P_8021Q) |
			     TPID_HALF_VAL(1, ETH_P_8021Q));
	}
	for (port = 0; port < MV98DX_NUM_PORTS; port += 2)
		mv98dx_write(priv, MV98DX_TPID_IN_SEL(port), ~0U);
	for (port = 0; port < MV98DX_FRONT_PORTS; port += 8)
		mv98dx_write(priv, MV98DX_TPID_EG_OUTER(port), 0);
	priv->qinq = 0;
	priv->tpid_8021ad = false;

	mv98dx_debugfs_init(priv);
	mv98dx_led_start(priv);
	mv98dx_fdb_start(priv);
	mv98dx_fdb_flush(priv);
	mv98dx_fdb_set_ageing(priv, 300000);

	for (port = 0; port < 4; port++)
		mv98dx_write(priv, MV98DX_MRU_PROFILES(port),
			     MV98DX_MAX_FRAME << 16 | MV98DX_MAX_FRAME);
	for (port = 0; port < MV98DX_FRONT_PORTS; port++)
		priv->mtu[port] = ETH_DATA_LEN;

	mv98dx_write(priv, MV98DX_IEEE_RSVD_CMD, IEEE_RSVD_DEFAULT);
	mv98dx_rmw(priv, MV98DX_BRG_GLOBAL0, 0, BRG_GLOBAL0_IEEE_TRAP);

	/* no STP enforcement until a bridge sets port states */
	priv->stg = 0;
	mv98dx_write(priv, MV98DX_STG_ENTRY(0), 0);
	mv98dx_write(priv, MV98DX_STG_ENTRY(0) + 4, 0);

	/* all user ports start standalone */
	dsa_switch_for_each_user_port(dp, ds)
		if (dp->index < MV98DX_FRONT_PORTS) {
			mv98dx_port_learning(priv, dp->index, false);
			mv98dx_port_apply_mode(priv, dp->index);
		}
	mv98dx_vid_sync(priv, priv->standalone_vid);
	mv98dx_vid_sync(priv, MV98DX_VID_UNAWARE);

	return 0;
}

static void mv98dx_teardown(struct dsa_switch *ds)
{
	struct mv98dx_priv *priv = ds->priv;
	struct mv98dx_fdb_ref *r, *tmp;

	list_for_each_entry_safe(r, tmp, &priv->fdb_refs, list) {
		list_del(&r->list);
		kfree(r);
	}
	mv98dx_tcam_cleanup(priv);
	mv98dx_debugfs_exit(priv);
	mv98dx_led_stop(ds->priv);
	mv98dx_fdb_stop(ds->priv);
}

static void mv98dx_port_vlan_mirror(struct mv98dx_priv *priv, int port, bool en)
{
	mv98dx_port_vlan_rmw(priv, port, PORT_VLAN_INGRESS_MIRROR,
			     en ? PORT_VLAN_INGRESS_MIRROR : 0);
}

/* the hardware has one analyzer here: all sessions must share the target */
static int mv98dx_port_mirror_add(struct dsa_switch *ds, int port,
				  struct dsa_mall_mirror_tc_entry *mirror,
				bool ingress, struct netlink_ext_ack *extack)
{
	struct mv98dx_priv *priv = ds->priv;
	unsigned long *mask = ingress ? &priv->mirr_in : &priv->mirr_out;
	int to = mirror->to_local_port;

	if (priv->mirr_to >= 0 && priv->mirr_to != to) {
		NL_SET_ERR_MSG_MOD(extack,
				   "Only one mirror destination port is supported");
		return -EBUSY;
	}
	if (test_bit(port, mask)) {
		NL_SET_ERR_MSG_MOD(extack, "Port is already mirrored");
		return -EBUSY;
	}

	if (priv->mirr_to < 0) {
		mv98dx_rmw(priv, MV98DX_MIRR_ANALYZER, MIRR_ANALYZER_MASK,
			   MIRR_ANALYZER_B20 |
			 FIELD_PREP(MIRR_ANALYZER_PORT, to) |
			 FIELD_PREP(MIRR_ANALYZER_DEV, MV98DX_DEV_NUM));
		mv98dx_write(priv, MV98DX_MIRR_GLOBAL, MIRR_GLOBAL_EN);
		priv->mirr_to = to;
	}
	set_bit(port, mask);

	if (ingress) {
		mv98dx_rmw(priv, MV98DX_MIRR_IN_IDX(port), MIRR_IDX(port, 7),
			   MIRR_IDX(port, 1));
		mv98dx_port_vlan_mirror(priv, port, true);
	} else {
		mv98dx_rmw(priv, MV98DX_MIRR_OUT_IDX(port), MIRR_IDX(port, 7),
			   MIRR_IDX(port, 1));
		mv98dx_rmw(priv, MV98DX_MIRR_EGRESS_PORTS, 0, BIT(port));
		mv98dx_rmw(priv, MV98DX_EGRESS_PORT_EN(port), 0,
			   EGRESS_PORT_MIRROR);
	}
	return 0;
}

static void mv98dx_port_mirror_del(struct dsa_switch *ds, int port,
				   struct dsa_mall_mirror_tc_entry *mirror)
{
	struct mv98dx_priv *priv = ds->priv;

	if (mirror->ingress) {
		if (!test_and_clear_bit(port, &priv->mirr_in))
			return;
		mv98dx_port_vlan_mirror(priv, port, false);
		mv98dx_rmw(priv, MV98DX_MIRR_IN_IDX(port), MIRR_IDX(port, 7),
			   0);
	} else {
		if (!test_and_clear_bit(port, &priv->mirr_out))
			return;
		mv98dx_rmw(priv, MV98DX_EGRESS_PORT_EN(port),
			   EGRESS_PORT_MIRROR, 0);
		mv98dx_rmw(priv, MV98DX_MIRR_EGRESS_PORTS, BIT(port), 0);
		mv98dx_rmw(priv, MV98DX_MIRR_OUT_IDX(port), MIRR_IDX(port, 7),
			   0);
	}

	if (!priv->mirr_in && !priv->mirr_out) {
		mv98dx_write(priv, MV98DX_MIRR_GLOBAL, 0);
		mv98dx_rmw(priv, MV98DX_MIRR_ANALYZER, MIRR_ANALYZER_MASK,
			   MIRR_ANALYZER_B20);
		priv->mirr_to = -1;
	}
}

/*
 * Shaper value: tokens per update for the rate, with the slow update
 * interval (finer steps) where its token range reaches the rate.
 */
static u32 mv98dx_port_tb_value(int port, u64 rate_bytes_ps)
{
	u64 kbps = min_t(u64, div_u64(rate_bytes_ps, 125), MV98DX_TB_MAX_KBPS);
	u32 fast = port < 24 ? 128 : 64, slow = port < 24 ? 640 : 64;
	u32 mode = PORT_TB_SLOW;
	u64 tokens;

	if (kbps * slow > (u64)FIELD_MAX(PORT_TB_TOKENS) * MV98DX_CORE_KHZ) {
		slow = fast;
		mode = 0;
	}
	tokens = DIV_ROUND_CLOSEST_ULL(kbps * slow, MV98DX_CORE_KHZ);
	tokens = clamp_t(u64, tokens, 1, FIELD_MAX(PORT_TB_TOKENS));

	return PORT_TB_EN | mode | FIELD_PREP(PORT_TB_TOKENS, tokens) |
	       FIELD_PREP(PORT_TB_SIZE, PORT_TB_SIZE_DEFAULT);
}

/* rate 0 switches the shaper off */
static void mv98dx_port_tb_set(struct mv98dx_priv *priv, int port,
			       u64 rate_bytes_ps)
{
	u32 addr = MV98DX_PORT_TB(port);
	u32 old = mv98dx_read(priv, addr);

	if (rate_bytes_ps) {
		mv98dx_write(priv, addr,
			     mv98dx_port_tb_value(port, rate_bytes_ps));
		return;
	}
	if (!old)
		return;
	/* fill the bucket at the highest rate, then switch it off */
	mv98dx_write(priv, addr, (old & ~PORT_TB_SLOW) | PORT_TB_EN |
		     PORT_TB_TOKENS | PORT_TB_SIZE);
	msleep(50);
	mv98dx_write(priv, addr, 0);
}

static int mv98dx_setup_tbf(struct mv98dx_priv *priv, int port,
			    struct tc_tbf_qopt_offload *qopt)
{
	const struct psched_ratecfg *rate = &qopt->replace_params.rate;

	if (qopt->parent != TC_H_ROOT)
		return -EOPNOTSUPP;

	switch (qopt->command) {
	case TC_TBF_REPLACE:
		/* the shaper knows no overhead, minimum size or ATM cells */
		if (rate->overhead || rate->mpu ||
		    rate->linklayer == TC_LINKLAYER_ATM) {
			if (test_and_clear_bit(port, &priv->shaped))
				mv98dx_port_tb_set(priv, port, 0);
			return -EOPNOTSUPP;
		}
		mv98dx_port_tb_set(priv, port, rate->rate_bytes_ps);
		set_bit(port, &priv->shaped);
		return 0;
	case TC_TBF_DESTROY:
		if (test_and_clear_bit(port, &priv->shaped))
			mv98dx_port_tb_set(priv, port, 0);
		return 0;
	case TC_TBF_STATS:
		return test_bit(port, &priv->shaped) ? 0 : -EOPNOTSUPP;
	default:
		return -EOPNOTSUPP;
	}
}

static int mv98dx_port_setup_tc(struct dsa_switch *ds, int port,
				enum tc_setup_type type, void *type_data)
{
	if (port >= MV98DX_FRONT_PORTS)
		return -EOPNOTSUPP;

	switch (type) {
	case TC_SETUP_QDISC_TBF:
		return mv98dx_setup_tbf(ds->priv, port, type_data);
	default:
		return -EOPNOTSUPP;
	}
}

/* limit register value for the policer rate at the current speed class */
static void mv98dx_police_limit_write(struct mv98dx_priv *priv, int port)
{
	u64 window_us = 1024, limit = FIELD_MAX(PORT_BRG_LIMIT);

	if (port < 24) {
		if (priv->speed[port] == SPEED_100)
			window_us = 102400;
		else if (priv->speed[port] == SPEED_10)
			window_us = 1024000;
		else
			window_us = 10240;
	}
	if (priv->police_rate[port]) {
		limit = div_u64(priv->police_rate[port] * window_us,
				64 * USEC_PER_SEC);
		limit = clamp_t(u64, limit, 1, FIELD_MAX(PORT_BRG_LIMIT));
	}
	mv98dx_rmw(priv, MV98DX_PORT_BRG_LIMIT(port), PORT_BRG_LIMIT,
		   FIELD_PREP(PORT_BRG_LIMIT, limit));
}

void mv98dx_port_speed_set(struct mv98dx_priv *priv, int port, int speed)
{
	if (port >= 24)
		return;

	mutex_lock(&priv->police_lock);
	priv->speed[port] = speed;
	mv98dx_rmw(priv, MV98DX_RL_SPEED_1G, BIT(port),
		   speed == SPEED_1000 ? BIT(port) : 0);
	mv98dx_rmw(priv, MV98DX_RL_SPEED_100M, BIT(port + 1),
		   speed == SPEED_100 ? BIT(port + 1) : 0);
	if (priv->police_rate[port])
		mv98dx_police_limit_write(priv, port);
	mutex_unlock(&priv->police_lock);
}

/* tc matchall police on ingress: the bridge rate limiter for all frame kinds */
static int mv98dx_port_policer_add(struct dsa_switch *ds, int port,
				   const struct flow_action_police *policer,
				 struct netlink_ext_ack *extack)
{
	struct mv98dx_priv *priv = ds->priv;

	if (port >= MV98DX_FRONT_PORTS)
		return -EOPNOTSUPP;
	if (!policer->rate_bytes_ps || policer->rate_pkt_ps ||
	    policer->exceed.act_id != FLOW_ACTION_DROP ||
	    policer->notexceed.act_id != FLOW_ACTION_ACCEPT) {
		NL_SET_ERR_MSG_MOD(extack,
				   "Only a byte rate that drops what exceeds it can be offloaded");
		return -EOPNOTSUPP;
	}

	mutex_lock(&priv->police_lock);
	priv->police_rate[port] = policer->rate_bytes_ps;
	mv98dx_police_limit_write(priv, port);
	mv98dx_rmw(priv, MV98DX_PORT_BRG_CFG(port), 0, PORT_BRG_LIMIT_ALL);
	mutex_unlock(&priv->police_lock);
	return 0;
}

static void mv98dx_port_policer_del(struct dsa_switch *ds, int port)
{
	struct mv98dx_priv *priv = ds->priv;

	if (port >= MV98DX_FRONT_PORTS)
		return;

	mutex_lock(&priv->police_lock);
	mv98dx_rmw(priv, MV98DX_PORT_BRG_CFG(port), PORT_BRG_LIMIT_ALL, 0);
	priv->police_rate[port] = 0;
	mv98dx_police_limit_write(priv, port);
	mutex_unlock(&priv->police_lock);
}

/* trunk number of a port, 0 = none; both places must match */
static void mv98dx_port_set_trunk(struct mv98dx_priv *priv, int port, int trunk)
{
	mv98dx_port_vlan_rmw(priv, port, PORT_VLAN_TRUNK,
			     FIELD_PREP(PORT_VLAN_TRUNK, trunk));
	mv98dx_rmw(priv, MV98DX_TRUNK_PORT_ID(port), TRUNK_PORT_ID(port, 0x7f),
		   TRUNK_PORT_ID(port, trunk));
}

/*
 * The member of a LAG that sends a frame is entry (hash % count) of its
 * member list, and the designated table does the same for flooded frames.
 * The hash is XOR-like, so its lowest bit is the XOR of the lowest bits of
 * its inputs, and Linux connect() uses even source ports: with two members,
 * all TCP connections from one host to a service would take the same link.
 * Where the member list has room, every member is listed twice in a row so
 * that hash bit 1 picks the member (like the "hash >> 1" of the bonding
 * driver for layer3+4). Verified: UDP flows from even source ports now
 * alternate between the links, unicast and broadcast.
 */
static void mv98dx_lag_sync(struct mv98dx_priv *priv, const struct dsa_lag *lag)
{
	int t = lag->id, n = 0, rep, i, act[MV98DX_LAG_MEMBERS];
	struct dsa_port *dp;
	u32 members = 0;

	dsa_lag_foreach_port(dp, priv->ds->dst, lag) {
		if (dp->ds != priv->ds)
			continue;
		members |= BIT(dp->index);
		if (dp->lag_tx_enabled && n < MV98DX_LAG_MEMBERS)
			act[n++] = dp->index;
	}
	rep = 2 * n <= MV98DX_LAG_MEMBERS ? 2 : 1;

	for (i = 0; i < MV98DX_LAG_MEMBERS; i++)
		mv98dx_write(priv, MV98DX_TRUNK_MEMBER(t, i),
			     i < n * rep ? TRUNK_MEMBER(act[i / rep]) :
					   TRUNK_MEMBER_NONE);
	mv98dx_write(priv, MV98DX_TRUNK_NON_MEMBERS(t),
		     TRUNK_ALL_PORTS & ~members);
	mv98dx_rmw(priv, MV98DX_TRUNK_COUNT(t), TRUNK_COUNT(t, 0xf),
		   TRUNK_COUNT(t, n * rep));
	for (i = 0; i < 8; i++) {
		u32 set = n ? BIT(act[(i / rep) % n]) : 0;

		mv98dx_rmw(priv, MV98DX_TRUNK_DESIGNATED(i), members, set);
		mv98dx_rmw(priv, MV98DX_TRUNK_DESIGNATED(i + 8), members, set);
	}
}

static void mv98dx_lag_init(struct mv98dx_priv *priv)
{
	int i, t;

	mv98dx_rmw(priv, MV98DX_TRUNK_HASH, 0, TRUNK_HASH_ALL);
	for (i = 0; i < 16; i++)
		mv98dx_write(priv, MV98DX_TRUNK_DESIGNATED(i), TRUNK_ALL_PORTS);
	for (i = 0; i < MV98DX_FRONT_PORTS; i += 4)
		mv98dx_write(priv, MV98DX_TRUNK_PORT_ID(i), 0);
	mv98dx_write(priv, MV98DX_TRUNK_COUNT(1), 0);
	for (t = 1; t <= MV98DX_MAX_LAGS; t++) {
		mv98dx_write(priv, MV98DX_TRUNK_NON_MEMBERS(t),
			     TRUNK_ALL_PORTS);
		for (i = 0; i < MV98DX_LAG_MEMBERS; i++)
			mv98dx_write(priv, MV98DX_TRUNK_MEMBER(t, i),
				     TRUNK_MEMBER_NONE);
	}
	for (i = 0; i < MV98DX_FRONT_PORTS; i++)
		mv98dx_port_set_trunk(priv, i, 0);
}

static int mv98dx_port_lag_change(struct dsa_switch *ds, int port)
{
	struct dsa_port *dp = dsa_to_port(ds, port);

	if (dp->lag) {
		mv98dx_lag_sync(ds->priv, dp->lag);
		mv98dx_port_stp_state_set(ds, port, dp->stp_state);
	}
	return 0;
}

static int mv98dx_port_lag_join(struct dsa_switch *ds, int port,
				struct dsa_lag lag,
			      struct netdev_lag_upper_info *info,
			      struct netlink_ext_ack *extack)
{
	struct mv98dx_priv *priv = ds->priv;
	struct dsa_port *dp;
	int n = 0;
	u32 hash;

	if (!lag.id || lag.id > MV98DX_MAX_LAGS)
		return -EOPNOTSUPP;
	if (info->tx_type != NETDEV_LAG_TX_TYPE_HASH) {
		NL_SET_ERR_MSG_MOD(extack,
				   "Can only offload LAG using hash TX type");
		return -EOPNOTSUPP;
	}
	dsa_lag_foreach_port(dp, ds->dst, &lag)
		n++;
	if (n > MV98DX_LAG_MEMBERS) {
		NL_SET_ERR_MSG_MOD(extack, "Too many LAG members");
		return -EOPNOTSUPP;
	}

	/* MAC stays on: non-IP frames must be spread, too */
	switch (info->hash_type) {
	case NETDEV_LAG_HASH_L2:
		hash = TRUNK_HASH_MAC;
		break;
	case NETDEV_LAG_HASH_L23:
		hash = TRUNK_HASH_MAC | TRUNK_HASH_IP;
		break;
	case NETDEV_LAG_HASH_L34:
		hash = TRUNK_HASH_ALL;
		break;
	default:
		NL_SET_ERR_MSG_MOD(extack,
				   "Can only offload the layer2, layer2+3 and layer3+4 hash");
		return -EOPNOTSUPP;
	}
	if (priv->lag_members && priv->lag_hash != hash) {
		NL_SET_ERR_MSG_MOD(extack,
				   "All LAGs must use the same hash policy");
		return -EOPNOTSUPP;
	}
	priv->lag_hash = hash;
	priv->lag_members++;
	mv98dx_rmw(priv, MV98DX_TRUNK_HASH, TRUNK_HASH_ALL, hash);

	mv98dx_lag_sync(priv, &lag);
	mv98dx_port_set_trunk(priv, port, lag.id);
	mv98dx_port_stp_state_set(ds, port, dsa_to_port(ds, port)->stp_state);
	return 0;
}

static int mv98dx_port_lag_leave(struct dsa_switch *ds, int port,
				 struct dsa_lag lag)
{
	struct mv98dx_priv *priv = ds->priv;
	int i;

	if (priv->lag_members)
		priv->lag_members--;
	mv98dx_port_set_trunk(priv, port, 0);
	for (i = 0; i < 16; i++)
		mv98dx_rmw(priv, MV98DX_TRUNK_DESIGNATED(i), 0, BIT(port));
	mv98dx_lag_sync(priv, &lag);	/* the port is no longer in the list */
	mv98dx_port_stp_state_set(ds, port, dsa_to_port(ds, port)->stp_state);
	mv98dx_fdb_flush(priv);		/* entries point to the trunk */
	return 0;
}

/*
 * Port isolation matrix: a front port may only send to the other ports of
 * its bridge, isolated ports not to each other (BR_ISOLATED). Standalone
 * ports reach no other port in hardware at all.
 */
static void mv98dx_src_masks_sync(struct mv98dx_priv *priv)
{
	struct dsa_port *dp, *other;

	dsa_switch_for_each_user_port(dp, priv->ds) {
		u32 mask = MV98DX_SRC_ID_CPU_BIT;
		int port = dp->index;

		if (port >= MV98DX_FRONT_PORTS)
			continue;
		dsa_switch_for_each_user_port(other, priv->ds) {
			int o = other->index;

			if (o == port || o >= MV98DX_FRONT_PORTS ||
			    !dp->bridge || !dsa_port_bridge_same(dp, other))
				continue;
			if (test_bit(port, &priv->isolated) &&
			    test_bit(o, &priv->isolated))
				continue;
			mask |= BIT(o);
		}
		mv98dx_write(priv, MV98DX_SRC_ID_PORTS(MV98DX_SRC_ID(port)),
			     mask);
		mv98dx_rmw(priv, MV98DX_PORT_BRG_CFG(port), PORT_BRG_SRC_ID,
			   FIELD_PREP(PORT_BRG_SRC_ID, MV98DX_SRC_ID(port)));
	}
}

static int mv98dx_port_pre_bridge_flags(struct dsa_switch *ds, int port,
					struct switchdev_brport_flags flags,
				      struct netlink_ext_ack *extack)
{
	return flags.mask & ~BR_ISOLATED ? -EINVAL : 0;
}

static int mv98dx_port_bridge_flags(struct dsa_switch *ds, int port,
				    struct switchdev_brport_flags flags,
				  struct netlink_ext_ack *extack)
{
	struct mv98dx_priv *priv = ds->priv;

	if (flags.mask & BR_ISOLATED) {
		if (flags.val & BR_ISOLATED)
			set_bit(port, &priv->isolated);
		else
			clear_bit(port, &priv->isolated);
		mv98dx_src_masks_sync(priv);
	}
	return 0;
}

static const struct dsa_switch_ops mv98dx_switch_ops = {
	.get_tag_protocol	= mv98dx_get_tag_protocol,
	.setup			= mv98dx_setup,
	.teardown		= mv98dx_teardown,
	.phylink_get_caps	= mv98dx_phylink_get_caps,
	.port_enable		= mv98dx_port_enable,
	.port_disable		= mv98dx_port_disable,
	.port_bridge_join	= mv98dx_port_bridge_join,
	.port_bridge_leave	= mv98dx_port_bridge_leave,
	.port_pre_bridge_flags	= mv98dx_port_pre_bridge_flags,
	.port_bridge_flags	= mv98dx_port_bridge_flags,
	.port_stp_state_set	= mv98dx_port_stp_state_set,
	.port_fast_age		= mv98dx_port_fast_age,
	.set_ageing_time	= mv98dx_set_ageing_time,
	.port_change_mtu	= mv98dx_port_change_mtu,
	.port_max_mtu		= mv98dx_port_max_mtu,
	.port_vlan_filtering	= mv98dx_port_vlan_filtering,
	.port_vlan_protocol	= mv98dx_port_vlan_protocol,
	.port_vlan_add		= mv98dx_port_vlan_add,
	.port_vlan_del		= mv98dx_port_vlan_del,
	.port_fdb_add		= mv98dx_port_fdb_add,
	.port_fdb_del		= mv98dx_port_fdb_del,
	.port_fdb_dump		= mv98dx_port_fdb_dump,
	.port_mdb_add		= mv98dx_port_mdb_add,
	.port_mdb_del		= mv98dx_port_mdb_del,
	.port_lag_change	= mv98dx_port_lag_change,
	.port_lag_join		= mv98dx_port_lag_join,
	.port_lag_leave		= mv98dx_port_lag_leave,
	.port_mirror_add	= mv98dx_port_mirror_add,
	.port_mirror_del	= mv98dx_port_mirror_del,
	.port_setup_tc		= mv98dx_port_setup_tc,
	.port_policer_add	= mv98dx_port_policer_add,
	.port_policer_del	= mv98dx_port_policer_del,
	.cls_flower_add		= mv98dx_cls_flower_add,
	.cls_flower_del		= mv98dx_cls_flower_del,
	.cls_flower_stats	= mv98dx_cls_flower_stats,
	.get_stats64		= mv98dx_get_stats64,
	.get_strings		= mv98dx_get_strings,
	.get_ethtool_stats	= mv98dx_get_ethtool_stats,
	.get_sset_count		= mv98dx_get_sset_count,
	.get_pause_stats	= mv98dx_get_pause_stats,
};

/*
 * Board specific SERDES receiver tuning, until RX training replaces it.
 * CRS326 cage 1 (MAC 24, lane 6) needs a higher FFE resistor than the
 * vendor default 3 at 10G: CRC errors per million frames with 3: ~215,
 * 4: 52, 5: 11, 6: 0.45, 7: 0.23. Its cage 2 (MAC 28) has none with 3.
 */
static const struct mv98dx_board {
	const char *compatible;
	unsigned int mac;
	u8 rx_ffe_res;
} mv98dx_boards[] = {
	{ "mikrotik,crs326-24g-2s", 24, 6 },
};

static void mv98dx_board_quirks(struct mv98dx_priv *priv)
{
	int i;

	for (i = 0; i < ARRAY_SIZE(mv98dx_boards); i++)
		if (of_machine_is_compatible(mv98dx_boards[i].compatible))
			priv->rx_ffe_res[mv98dx_boards[i].mac - 24] =
				mv98dx_boards[i].rx_ffe_res;
}

/*
 * Port LEDs driven by the LED stream: "leds" child nodes of a port, reg =
 * position on the stream; function "speed-lan" marks the LED that shows a
 * 10G link, any other LED shows the link.
 */
static void mv98dx_parse_port_leds(struct mv98dx_priv *priv,
				   struct device_node *port_np, int port)
{
	struct device_node *leds, *led;
	const char *function;
	u32 idx;

	leds = of_get_child_by_name(port_np, "leds");
	if (!leds)
		return;

	for_each_available_child_of_node(leds, led) {
		if (of_property_read_u32(led, "reg", &idx) ||
		    idx > MV98DX_LED_MAX)
			continue;
		if (!of_property_read_string(led, "function", &function) &&
		    !strcmp(function, LED_FUNCTION_SPEED_LAN))
			priv->led_speed_idx[port] = idx;
		else
			priv->led_idx[port] = idx;
		priv->led_last = max_t(int, priv->led_last, idx);
	}
	of_node_put(leds);
}

/*
 * Board wiring from the DT port nodes: the MAC of a port (default the port
 * number; "marvell,mac" e.g. 28 for the second CRS326 SFP+ cage), its LEDs
 * (see above). The RX polarity of the SFP SERDES lanes ("rx-polarity") is
 * read at lane setup.
 */
static int mv98dx_parse_ports(struct mv98dx_priv *priv)
{
	struct device_node *ports, *np;
	u32 reg, mac;
	int i;

	for (i = 0; i < MV98DX_FRONT_PORTS; i++) {
		priv->port_mac[i] = i;
		priv->led_idx[i] = -1;
		priv->led_speed_idx[i] = -1;
	}
	priv->led_last = -1;

	ports = of_get_child_by_name(priv->dev->of_node, "ethernet-ports");
	if (!ports)
		ports = of_get_child_by_name(priv->dev->of_node, "ports");
	if (!ports)
		return 0;

	for_each_available_child_of_node(ports, np) {
		if (of_property_read_u32(np, "reg", &reg) ||
		    reg >= priv->info->num_ports)
			continue;
		mac = reg;
		of_property_read_u32(np, "marvell,mac", &mac);
		if (mac > priv->info->max_mac || (reg < 24) != (mac < 24)) {
			of_node_put(np);
			of_node_put(ports);
			return dev_err_probe(priv->dev, -EINVAL,
					     "port %u: invalid MAC %u\n",
					     reg, mac);
		}
		priv->port_mac[reg] = mac;
		if (mac == 28)
			priv->mac28 = true;
		mv98dx_parse_port_leds(priv, np, reg);
	}
	of_node_put(ports);
	return 0;
}

static int mv98dx_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct mv98dx_priv *priv;
	struct resource *res;
	struct dsa_switch *ds;
	u32 vendor, devid;
	int ret;

	priv = devm_kzalloc(dev, sizeof(*priv), GFP_KERNEL);
	if (!priv)
		return -ENOMEM;
	priv->dev = dev;
	priv->info = device_get_match_data(dev);
	if (!priv->info)
		return -ENODEV;
	spin_lock_init(&priv->compl_lock);
	INIT_LIST_HEAD(&priv->fdb_refs);
	INIT_LIST_HEAD(&priv->mdbs);
	priv->mirr_to = -1;
	priv->standalone_vid = MV98DX_VID_UNAWARE - 1;
	mutex_init(&priv->fdb_refs_lock);
	mutex_init(&priv->police_lock);
	mutex_init(&priv->port_vlan_lock);
	mutex_init(&priv->tcam_lock);
	priv->vlans = devm_kcalloc(dev, VLAN_N_VID, sizeof(*priv->vlans),
				   GFP_KERNEL);
	if (!priv->vlans)
		return -ENOMEM;
	mutex_init(&priv->smi_lock);
	ret = mv98dx_parse_ports(priv);
	if (ret)
		return ret;
	mv98dx_board_quirks(priv);
	mv98dx_sfp_pcs_setup(priv);
	mv98dx_fdb_init(priv);

	/* shared with the conduit driver: no exclusive request */
	res = platform_get_resource(pdev, IORESOURCE_MEM, 0);
	if (!res || resource_size(res) < 2 * MV98DX_REGION1)
		return dev_err_probe(dev, -EINVAL, "switch window too small\n");
	priv->regs = devm_ioremap(dev, res->start, resource_size(res));
	if (!priv->regs)
		return -ENOMEM;

	vendor = mv98dx_read(priv, MG_VENDOR_ID);
	devid = mv98dx_read(priv, MG_DEVICE_ID);
	if (FIELD_GET(MG_VENDOR_ID_VENDOR, vendor) != PCI_VENDOR_ID_MARVELL)
		return dev_err_probe(dev, -ENODEV, "unexpected vendor %#x\n",
				     vendor);
	dev_info(dev, "Marvell Prestera %s, device %#06x rev %u\n",
		 priv->info->name,
		 (u32)FIELD_GET(MG_DEVICE_ID_DEV, devid),
		 (u32)FIELD_GET(MG_DEVICE_ID_REV, devid));

	ret = mv98dx_mdio_register(priv);
	if (ret)
		return ret;

	ret = mv98dx_stats_init(priv);
	if (ret)
		return ret;

	ds = devm_kzalloc(dev, sizeof(*ds), GFP_KERNEL);
	if (!ds)
		return -ENOMEM;
	ds->dev = dev;
	ds->num_ports = MV98DX_NUM_PORTS;
	ds->num_lag_ids = MV98DX_MAX_LAGS;
	ds->ageing_time_min = MV98DX_AGEING_MIN_MS;
	ds->ageing_time_max = MV98DX_AGEING_MAX_MS;
	ds->fdb_isolation = true;
	ds->ops = &mv98dx_switch_ops;
	ds->phylink_mac_ops = &mv98dx_phylink_mac_ops;
	ds->priv = priv;
	priv->ds = ds;
	platform_set_drvdata(pdev, priv);

	return dsa_register_switch(ds);
}

static void mv98dx_remove(struct platform_device *pdev)
{
	struct mv98dx_priv *priv = platform_get_drvdata(pdev);

	if (priv)
		dsa_unregister_switch(priv->ds);
}

static void mv98dx_shutdown(struct platform_device *pdev)
{
	struct mv98dx_priv *priv = platform_get_drvdata(pdev);

	if (priv)
		dsa_switch_shutdown(priv->ds);
	platform_set_drvdata(pdev, NULL);
}

static const struct mv98dx_chip_info mv98dx3236_info = {
	.name = "98DX3236",
	.num_ports = 28,
	.max_mac = 28,
	.lane_offset = 18,
};

static const struct of_device_id mv98dx_of_match[] = {
	{ .compatible = "marvell,prestera-98dx3236", .data = &mv98dx3236_info },
	{ }
};
MODULE_DEVICE_TABLE(of, mv98dx_of_match);

static struct platform_driver mv98dx_driver = {
	.probe = mv98dx_probe,
	.remove = mv98dx_remove,
	.shutdown = mv98dx_shutdown,
	.driver = {
		.name = "mv98dx3236-switch",
		.of_match_table = mv98dx_of_match,
	},
};
module_platform_driver(mv98dx_driver);

MODULE_DESCRIPTION("Marvell Prestera 98DX3236 DSA switch driver");
MODULE_LICENSE("GPL");
