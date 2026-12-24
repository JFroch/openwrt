// SPDX-License-Identifier: GPL-2.0-only
/*
 * Marvell Prestera 98DX3236 SMI masters
 *
 * The switch has two SMI (MDIO) masters, one per LMS unit. On the CRS3xx
 * boards SMI0 serves the PHYs at addresses 0-15 and SMI1 those at 0-7.
 *
 * Copyright (C) 2026 Jan Froch
 */

#include <linux/bitfield.h>
#include <linux/iopoll.h>
#include <linux/of.h>
#include <linux/of_mdio.h>
#include <linux/phy.h>

#include "mv98dx3236.h"

struct mv98dx_smi {
	struct mv98dx_priv *priv;
	int bus;
};

static int mv98dx_smi_wait(struct mv98dx_priv *priv, int bus, u32 mask,
			   bool set, u32 *val)
{
	u32 v;
	int i;

	for (i = 0; i < 10000; i++) {
		v = mv98dx_read(priv, MV98DX_SMI_MGMT(bus));
		if (!!(v & mask) == set) {
			if (val)
				*val = v;
			return 0;
		}
		udelay(1);
	}
	return -ETIMEDOUT;
}

static int mv98dx_smi_read(struct mii_bus *bus, int addr, int reg)
{
	struct mv98dx_smi *smi = bus->priv;
	struct mv98dx_priv *priv = smi->priv;
	u32 v;
	int ret;

	mutex_lock(&priv->smi_lock);
	ret = mv98dx_smi_wait(priv, smi->bus, SMI_BUSY, false, NULL);
	if (ret)
		goto out;
	mv98dx_write(priv, MV98DX_SMI_MGMT(smi->bus), SMI_OP_READ |
		   FIELD_PREP(SMI_REG, reg) | FIELD_PREP(SMI_PHY, addr));
	ret = mv98dx_smi_wait(priv, smi->bus, SMI_READ_VALID, true, &v);
	if (!ret)
		ret = FIELD_GET(SMI_DATA, v);
out:
	mutex_unlock(&priv->smi_lock);
	return ret;
}

static int mv98dx_smi_write(struct mii_bus *bus, int addr, int reg, u16 val)
{
	struct mv98dx_smi *smi = bus->priv;
	struct mv98dx_priv *priv = smi->priv;
	int ret;

	mutex_lock(&priv->smi_lock);
	ret = mv98dx_smi_wait(priv, smi->bus, SMI_BUSY, false, NULL);
	if (ret)
		goto out;
	mv98dx_write(priv, MV98DX_SMI_MGMT(smi->bus), FIELD_PREP(SMI_REG, reg) |
		   FIELD_PREP(SMI_PHY, addr) | FIELD_PREP(SMI_DATA, val));
	ret = mv98dx_smi_wait(priv, smi->bus, SMI_BUSY, false, NULL);
out:
	mutex_unlock(&priv->smi_lock);
	return ret;
}

int mv98dx_mdio_register(struct mv98dx_priv *priv)
{
	static const char * const names[] = { "mdio0", "mdio1" };
	int i, ret;

	for (i = 0; i < 2; i++) {
		struct device_node *np;
		struct mv98dx_smi *smi;
		struct mii_bus *bus;

		np = of_get_child_by_name(priv->dev->of_node, names[i]);
		if (!np)
			continue;

		bus = devm_mdiobus_alloc_size(priv->dev, sizeof(*smi));
		if (!bus) {
			of_node_put(np);
			return -ENOMEM;
		}
		smi = bus->priv;
		smi->priv = priv;
		smi->bus = i;

		bus->name = "mv98dx3236-smi";
		snprintf(bus->id, MII_BUS_ID_SIZE, "%s-smi%d",
			 dev_name(priv->dev), i);
		bus->parent = priv->dev;
		bus->read = mv98dx_smi_read;
		bus->write = mv98dx_smi_write;

		ret = devm_of_mdiobus_register(priv->dev, bus, np);
		of_node_put(np);
		if (ret)
			return dev_err_probe(priv->dev, ret,
					     "failed to register SMI%d\n", i);
		priv->smi[i] = bus;
	}

	return 0;
}
