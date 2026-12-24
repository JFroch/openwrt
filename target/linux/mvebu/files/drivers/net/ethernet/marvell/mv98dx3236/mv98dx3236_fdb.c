// SPDX-License-Identifier: GPL-2.0-only
/*
 * Marvell Prestera 98DX3236 FDB handling
 *
 * Copyright (C) 2026 Jan Froch
 */

#include <linux/bitfield.h>
#include <linux/delay.h>
#include <linux/etherdevice.h>
#include <linux/sched.h>

#include "mv98dx3236.h"

#define MV98DX_AU_POLL		msecs_to_jiffies(500)
#define MV98DX_AU_MAX_MSGS	256

/*
 * Nothing consumes the AU messages yet (the hardware learns by itself), but
 * the FIFO has to be kept from filling up.
 */
static void mv98dx_au_work(struct work_struct *work)
{
	struct mv98dx_priv *priv = container_of(to_delayed_work(work),
					      struct mv98dx_priv, au_work);
	int i, n;

	mutex_lock(&priv->fdb_lock);
	for (n = 0; n < MV98DX_AU_MAX_MSGS; n++) {
		if (mv98dx_read(priv, MV98DX_FDB_AU_FIFO) == AU_FIFO_EMPTY)
			break;
		for (i = 1; i < 4; i++)
			mv98dx_read(priv, MV98DX_FDB_AU_FIFO);
	}
	mutex_unlock(&priv->fdb_lock);

	schedule_delayed_work(&priv->au_work, MV98DX_AU_POLL);
}

/*
 * Delete the dynamic entries (of one port, or all with port < 0) with a
 * triggered FDB action. The ageing period is kept in the action register.
 */
static int mv98dx_fdb_flush_by(struct mv98dx_priv *priv, int port)
{
	int i, ret = -ETIMEDOUT;
	u32 age, val;

	mutex_lock(&priv->fdb_lock);
	age = FIELD_PREP(FDB_ACTION_AGE, priv->fdb_age);
	if (port >= 0)
		mv98dx_write(priv, MV98DX_FDB_ACTION_PORT,
			     FIELD_PREP(FDB_ACT_PORT, port) |
			     FDB_ACTION_PORT_MATCH);
	mv98dx_write(priv, MV98DX_FDB_ACTION, age | FDB_ACTION_FLUSH);
	mv98dx_write(priv, MV98DX_FDB_ACTION,
		     age | FDB_ACTION_FLUSH | FDB_ACTION_TRIGGER);
	for (i = 0; i < 1000; i++) {
		val = mv98dx_read(priv, MV98DX_FDB_ACTION);
		if (!(val & FDB_ACTION_TRIGGER)) {
			ret = 0;
			break;
		}
		/* the action can only finish while the AU FIFO has room */
		if (mv98dx_read(priv, MV98DX_FDB_AU_FIFO) != AU_FIFO_EMPTY) {
			mv98dx_read(priv, MV98DX_FDB_AU_FIFO);
			mv98dx_read(priv, MV98DX_FDB_AU_FIFO);
			mv98dx_read(priv, MV98DX_FDB_AU_FIFO);
		}
		udelay(10);
	}
	mv98dx_write(priv, MV98DX_FDB_ACTION_PORT, 0);
	mv98dx_write(priv, MV98DX_FDB_ACTION, age | FDB_ACTION_EN);
	mutex_unlock(&priv->fdb_lock);

	if (ret)
		dev_warn(priv->dev, "FDB flush timeout\n");
	return ret;
}

int mv98dx_fdb_flush(struct mv98dx_priv *priv)
{
	return mv98dx_fdb_flush_by(priv, -1);
}

int mv98dx_fdb_flush_port(struct mv98dx_priv *priv, int port)
{
	return mv98dx_fdb_flush_by(priv, port);
}

int mv98dx_fdb_set_ageing(struct mv98dx_priv *priv, unsigned int msecs)
{
	u32 age = DIV_ROUND_CLOSEST(msecs, MV98DX_AGEING_UNIT_MS);

	age = clamp(age, 1U, 63U);

	mutex_lock(&priv->fdb_lock);
	priv->fdb_age = age;
	mv98dx_write(priv, MV98DX_FDB_ACTION,
		     FIELD_PREP(FDB_ACTION_AGE, age) | FDB_ACTION_EN);
	mutex_unlock(&priv->fdb_lock);
	return 0;
}

static int mv98dx_fdb_msg(struct mv98dx_priv *priv, const unsigned char *addr,
			  u32 w2, bool del)
{
	u32 w3 = FIELD_PREP(FDB_MSG_W3_DEV, MV98DX_DEV_NUM) | FDB_MSG_W3_BASE;
	u32 ctrl;
	int i, ret = -ETIMEDOUT;

	w3 |= del ? FDB_MSG_W3_DELETE : FDB_MSG_W3_STATIC;

	mutex_lock(&priv->fdb_lock);
	mv98dx_write(priv, MV98DX_FDB_MSG(0), addr[4] << 24 | addr[5] << 16);
	mv98dx_write(priv, MV98DX_FDB_MSG(1), addr[0] << 24 | addr[1] << 16 |
					  addr[2] << 8 | addr[3]);
	mv98dx_write(priv, MV98DX_FDB_MSG(2), w2);
	mv98dx_write(priv, MV98DX_FDB_MSG(3), w3);
	mv98dx_write(priv, MV98DX_FDB_MSG_CTRL, FDB_MSG_START);
	for (i = 0; i < 1000; i++) {
		ctrl = mv98dx_read(priv, MV98DX_FDB_MSG_CTRL);
		if (!(ctrl & FDB_MSG_START)) {
			ret = (ctrl & FDB_MSG_OK) || del ? 0 : -EIO;
			break;
		}
		udelay(1);
	}
	mutex_unlock(&priv->fdb_lock);

	if (ret)
		dev_dbg(priv->dev, "FDB %s %pM w2 %08x failed: %d\n",
			del ? "del" : "add", addr, w2, ret);
	return ret;
}

/* Add (static) or delete a unicast FDB entry through the message from CPU */
int mv98dx_fdb_write(struct mv98dx_priv *priv, const unsigned char *addr,
		     u16 vid, int port, bool del)
{
	return mv98dx_fdb_msg(priv, addr,
			      vid | FIELD_PREP(FDB_MSG_W2_PORT, port), del);
}

/* the same for a multicast address forwarded to a VIDX port group */
int mv98dx_fdb_write_mc(struct mv98dx_priv *priv, const unsigned char *addr,
			u16 vid, u16 vidx, bool del)
{
	return mv98dx_fdb_msg(priv, addr,
			      vid | FIELD_PREP(FDB_MSG_W2_VIDX, vidx), del);
}

/*
 * Report the unicast entries of one port, learned by the hardware or static,
 * by walking the whole table. Multicast entries point to a VIDX instead of a
 * port and belong to the MDB. Entries in the VID shared by VLAN unaware
 * bridges are reported as VID 0, entries of standalone ports not at all.
 * Entries learned on a trunk carry its number instead of a port; they are
 * reported for the port that passes that trunk number (0: none).
 */
int mv98dx_fdb_dump(struct mv98dx_priv *priv, int port, unsigned int trunk,
		    mv98dx_fdb_dump_cb_t *cb, void *data)
{
	unsigned char addr[ETH_ALEN];
	u32 w0, w1, w2, w3;
	u64 mac;
	u16 vid;
	int i, id, ret;

	for (i = 0; i < MV98DX_FDB_ENTRIES; i++) {
		if (!(i % 64))
			cond_resched();

		w0 = mv98dx_read(priv, MV98DX_FDB_ENTRY(i, 0));
		if (!(w0 & FDB_ENT_W0_VALID))
			continue;
		w1 = mv98dx_read(priv, MV98DX_FDB_ENTRY(i, 1));
		w2 = mv98dx_read(priv, MV98DX_FDB_ENTRY(i, 2));
		w3 = mv98dx_read(priv, MV98DX_FDB_ENTRY(i, 3));

		mac = (u64)FIELD_GET(FDB_ENT_W2_MAC_HI, w2) << 47 |
		      (u64)w1 << 15 | FIELD_GET(FDB_ENT_W0_MAC_LO, w0);
		u64_to_ether_addr(mac, addr);

		if (w3 & FDB_ENT_W3_SKIP || is_multicast_ether_addr(addr))
			continue;
		id = FIELD_GET(FDB_ENT_W2_PORT, w2);
		if (w2 & FDB_ENT_W2_TRUNK ? !trunk || id != trunk : id != port)
			continue;

		vid = FIELD_GET(FDB_ENT_W0_VID, w0);
		if (vid == MV98DX_VID_UNAWARE)
			vid = 0;
		else if (vid == priv->standalone_vid ||
			 vid == MV98DX_VID_NO_PVID)
			continue;

		ret = cb(addr, vid, w2 & FDB_ENT_W2_STATIC, data);
		if (ret)
			return ret;
	}

	return 0;
}

void mv98dx_fdb_init(struct mv98dx_priv *priv)
{
	mutex_init(&priv->fdb_lock);
	INIT_DELAYED_WORK(&priv->au_work, mv98dx_au_work);
}

void mv98dx_fdb_start(struct mv98dx_priv *priv)
{
	/*
	 * With the boot loader's value (bits 20:19 set) the AU messages do not
	 * show up in the FIFO. Lookup by MAC + VID; CFG_68 bit 1 undocumented.
	 */
	mv98dx_rmw(priv, MV98DX_FDB_GLOBAL, FDB_GLOBAL_FW_CLR,
		   FDB_GLOBAL_FW_SET | FDB_GLOBAL_IVL);
	mv98dx_rmw(priv, MV98DX_FDB_CFG_68, 0, BIT(1));

	schedule_delayed_work(&priv->au_work, 0);
}

void mv98dx_fdb_stop(struct mv98dx_priv *priv)
{
	cancel_delayed_work_sync(&priv->au_work);
}
