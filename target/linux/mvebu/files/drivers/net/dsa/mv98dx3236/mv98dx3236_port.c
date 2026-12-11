// SPDX-License-Identifier: GPL-2.0-only
/*
 * Marvell Prestera 98DX3236 port MAC handling
 *
 * The 24 copper ports use GigE MACs connected to octal QSGMII PHYs. The GOP
 * GigE MAC is the same GMAC block as in mvpp2/mvneta (CRS305: one SGMII PHY
 * on port 0). The SFP+ cages (CRS326: MACs 24 and 28, CRS305: 24-27) are
 * handled in mv98dx3236_sfp.c.
 *
 * Copyright (C) 2026 Jan Froch
 */

#include <linux/module.h>
#include <linux/phy.h>
#include <linux/phylink.h>

#include "mv98dx3236.h"

static void mv98dx_gmac_rmw(struct mv98dx_priv *priv, int port, u32 reg,
			    u32 clr, u32 set)
{
	int mac = mv98dx_port_to_mac(priv, port);

	mv98dx_rmw(priv, GMAC_BASE(mac) + reg, clr, set);
}

/*
 * Data register and bit of LED stream position n: positions 0-24 are in
 * MV98DX_LED_DATA_LO, 25-31 in MV98DX_LED_DATA_HI (from 0); within a
 * register positions 0-11 use bits 0-11, higher ones bit n + 4.
 */
static int mv98dx_led_bit(int n, u32 *reg)
{
	*reg = MV98DX_LED_DATA_LO;
	if (n > 24) {
		*reg = MV98DX_LED_DATA_HI;
		n -= 24;
	}
	return n > 11 ? n + 4 : n;
}

static void mv98dx_led_set(u32 *lo, u32 *hi, int n)
{
	u32 reg;
	int bit;

	if (n < 0)
		return;
	bit = mv98dx_led_bit(n, &reg);
	if (reg == MV98DX_LED_DATA_LO)
		*lo |= BIT(bit);
	else
		*hi |= BIT(bit);
}

static void mv98dx_led_update(struct mv98dx_priv *priv)
{
	unsigned long on = priv->led_link & ~priv->led_blank;
	unsigned long tg = priv->led_link & priv->led_10g;
	u32 lo = LED_DATA_INIT, hi = LED_DATA_INIT;
	int port;

	for_each_set_bit(port, &on, MV98DX_FRONT_PORTS)
		mv98dx_led_set(&lo, &hi, priv->led_idx[port]);
	/* the 10G LED of an SFP+ cage shows the link, without activity */
	for_each_set_bit(port, &tg, MV98DX_FRONT_PORTS)
		mv98dx_led_set(&lo, &hi, priv->led_speed_idx[port]);
	mv98dx_write(priv, MV98DX_LED_DATA_LO, lo);
	mv98dx_write(priv, MV98DX_LED_DATA_HI, hi);
}

void mv98dx_led_init(struct mv98dx_priv *priv)
{
	if (priv->led_last < 0)
		return;		/* no LEDs on the stream */

	mv98dx_rmw(priv, MV98DX_LED_UNIT_CFG, 0, LED_UNIT_CFG_EN);
	mv98dx_write(priv, MV98DX_LED_CTRL0, LED_CTRL0_FW |
		     FIELD_PREP(LED_CTRL0_LAST, priv->led_last));
	mv98dx_write(priv, MV98DX_LED_CTRL1, MV98DX_LED_CTRL1_INIT);
	mv98dx_write(priv, MV98DX_LED_DATA_LO, LED_DATA_INIT);	/* all off */
	mv98dx_write(priv, MV98DX_LED_DATA_HI, LED_DATA_INIT);
	mv98dx_write(priv, MV98DX_LED_DATA2_LO, LED_DATA_INIT);
	mv98dx_write(priv, MV98DX_LED_DATA2_HI, LED_DATA_INIT);
}

void mv98dx_port_led(struct mv98dx_priv *priv, int port, bool on)
{
	unsigned long flags;

	if (port >= MV98DX_FRONT_PORTS)
		return;

	spin_lock_irqsave(&priv->led_lock, flags);
	if (on)
		__set_bit(port, &priv->led_link);
	else
		__clear_bit(port, &priv->led_link);
	mv98dx_led_update(priv);
	spin_unlock_irqrestore(&priv->led_lock, flags);
}

void mv98dx_port_led_10g(struct mv98dx_priv *priv, int port, bool on)
{
	unsigned long flags;

	spin_lock_irqsave(&priv->led_lock, flags);
	if (on)
		__set_bit(port, &priv->led_10g);
	else
		__clear_bit(port, &priv->led_10g);
	mv98dx_led_update(priv);
	spin_unlock_irqrestore(&priv->led_lock, flags);
}

/*
 * Activity: a link LED goes off for one tick (led_blink_ms) per
 * led_blink_bytes of traffic (received + sent), at most every second tick.
 * Background traffic of a few KB/s gives an occasional blink, a busy port a
 * continuous flicker. The byte counts come from the MIB, read every
 * led_poll_ms (clear-on-read, accumulated for the port statistics).
 */
static unsigned int led_poll_ms = 100;
module_param(led_poll_ms, uint, 0644);
MODULE_PARM_DESC(led_poll_ms, "MIB poll period for LED activity in ms");
static unsigned int led_blink_ms = 20;
module_param(led_blink_ms, uint, 0644);
MODULE_PARM_DESC(led_blink_ms, "LED activity off pulse length in ms");
static unsigned int led_blink_bytes = 16384;
module_param(led_blink_bytes, uint, 0644);
MODULE_PARM_DESC(led_blink_bytes, "Traffic in bytes per LED activity pulse");

/* pulses a port may owe after a burst (keeps the flicker from lagging) */
#define LED_CREDIT_PULSES	5

static void mv98dx_led_work(struct work_struct *work)
{
	struct mv98dx_priv *priv = container_of(to_delayed_work(work),
						struct mv98dx_priv, led_work);
	unsigned int blink = clamp(READ_ONCE(led_blink_ms), 10U, 500U);
	unsigned int poll = clamp(READ_ONCE(led_poll_ms), blink, 2000U);
	u64 bytes = max(READ_ONCE(led_blink_bytes), 64U);
	unsigned long link = READ_ONCE(priv->led_link);
	unsigned long blank = 0, flags;
	int port;

	priv->led_elapsed += blink;
	if (priv->led_elapsed >= poll) {
		priv->led_elapsed = 0;
		for (port = 0; port < MV98DX_FRONT_PORTS; port++) {
			if (!test_bit(port, &link)) {
				priv->led_credit[port] = 0;
				continue;
			}
			priv->led_credit[port] =
				min(priv->led_credit[port] +
				    mv98dx_stats_poll(priv, port),
				    LED_CREDIT_PULSES * bytes);
		}
	}

	for_each_set_bit(port, &link, MV98DX_FRONT_PORTS) {
		/* after an off pulse the LED is on for at least one tick */
		if (test_bit(port, &priv->led_blank) ||
		    priv->led_credit[port] < bytes)
			continue;
		priv->led_credit[port] -= bytes;
		__set_bit(port, &blank);
	}

	spin_lock_irqsave(&priv->led_lock, flags);
	if (blank != priv->led_blank) {
		priv->led_blank = blank;
		mv98dx_led_update(priv);
	}
	spin_unlock_irqrestore(&priv->led_lock, flags);

	schedule_delayed_work(&priv->led_work, msecs_to_jiffies(blink));
}

void mv98dx_led_start(struct mv98dx_priv *priv)
{
	spin_lock_init(&priv->led_lock);
	INIT_DELAYED_WORK(&priv->led_work, mv98dx_led_work);
	mv98dx_led_init(priv);
	schedule_delayed_work(&priv->led_work, msecs_to_jiffies(led_blink_ms));
}

void mv98dx_led_stop(struct mv98dx_priv *priv)
{
	cancel_delayed_work_sync(&priv->led_work);
}

void mv98dx_phylink_get_caps(struct dsa_switch *ds, int port,
			     struct phylink_config *config)
{
	if (port == MV98DX_CPU_PORT) {
		__set_bit(PHY_INTERFACE_MODE_INTERNAL,
			  config->supported_interfaces);
		config->mac_capabilities = MAC_1000FD;
		return;
	}

	if (port < 24) {
		/* octal QSGMII PHYs (CRS326), SGMII PHY on port 0 (CRS305) */
		__set_bit(PHY_INTERFACE_MODE_QSGMII,
			  config->supported_interfaces);
		__set_bit(PHY_INTERFACE_MODE_SGMII,
			  config->supported_interfaces);
		config->mac_capabilities = MAC_10 | MAC_100 | MAC_1000FD |
					   MAC_SYM_PAUSE | MAC_ASYM_PAUSE;
	} else if (port < MV98DX_FRONT_PORTS) {
		/* SFP+ cages: 1000BASE-X (GMAC) or 10GBASE-R (XLG MAC) */
		__set_bit(PHY_INTERFACE_MODE_1000BASEX,
			  config->supported_interfaces);
		__set_bit(PHY_INTERFACE_MODE_10GBASER,
			  config->supported_interfaces);
		config->mac_capabilities = MAC_1000FD | MAC_10000FD |
					   MAC_SYM_PAUSE | MAC_ASYM_PAUSE;
	}
}

static struct phylink_pcs *mv98dx_mac_select_pcs(struct phylink_config *config,
						 phy_interface_t interface)
{
	struct dsa_port *dp = dsa_phylink_to_port(config);
	struct mv98dx_priv *priv = dp->ds->priv;

	if (dp->index < 24 || dp->index >= MV98DX_FRONT_PORTS)
		return NULL;

	return &priv->sfp_pcs[dp->index - 24].pcs;
}

static void mv98dx_mac_config(struct phylink_config *config, unsigned int mode,
			      const struct phylink_link_state *state)
{
	struct dsa_port *dp = dsa_phylink_to_port(config);
	struct mv98dx_priv *priv = dp->ds->priv;
	int mac;

	if (dp->index == MV98DX_CPU_PORT || dp->index >= 24)
		return;
	mac = mv98dx_port_to_mac(priv, dp->index);

	/* (Q)SGMII: PCS on, in-band status from the PHY, MAC out of reset */
	mv98dx_gmac_rmw(priv, dp->index, GMAC_CTRL2, GMAC_CTRL2_PORT_RESET,
			GMAC_CTRL2_PCS_EN | GMAC_CTRL2_INBAND_AN);
	mv98dx_write(priv, GMAC_BASE(mac) + GMAC_AN_CTRL,
		     GMAC_AN_CTRL_QSGMII | GMAC_AN_FORCE_DOWN);
}

static void mv98dx_mac_link_down(struct phylink_config *config,
				 unsigned int mode, phy_interface_t interface)
{
	struct dsa_port *dp = dsa_phylink_to_port(config);
	struct mv98dx_priv *priv = dp->ds->priv;

	/* collect the counters accumulated since the last poll */
	mv98dx_stats_poll(priv, dp->index);

	if (dp->index == MV98DX_CPU_PORT)
		return;
	if (dp->index >= 24) {
		mv98dx_port_led(priv, dp->index, false);
		return;
	}

	mv98dx_gmac_rmw(priv, dp->index, GMAC_AN_CTRL, 0, GMAC_AN_FORCE_DOWN);
	mv98dx_port_led(priv, dp->index, false);
}

/* flow control as resolved by phylink (autoneg or ethtool -A) */
static void mv98dx_port_set_pause(struct mv98dx_priv *priv, int port,
				  phy_interface_t interface, bool tx, bool rx)
{
	int mac = mv98dx_port_to_mac(priv, port);

	if (interface == PHY_INTERFACE_MODE_10GBASER)
		mv98dx_rmw(priv, XLG_BASE(mac) + XLG_MAC_CTRL0,
			   XLG_CTRL0_RX_FC_EN | XLG_CTRL0_TX_FC_EN,
			 (rx ? XLG_CTRL0_RX_FC_EN : 0) |
			 (tx ? XLG_CTRL0_TX_FC_EN : 0));
	else
		mv98dx_rmw(priv, GMAC_BASE(mac) + GMAC_CTRL4,
			   GMAC_CTRL4_RX_FC_EN | GMAC_CTRL4_TX_FC_EN,
			 (rx ? GMAC_CTRL4_RX_FC_EN : 0) |
			 (tx ? GMAC_CTRL4_TX_FC_EN : 0));
}

static void mv98dx_mac_link_up(struct phylink_config *config,
			       struct phy_device *phydev, unsigned int mode,
			     phy_interface_t interface, int speed, int duplex,
			     bool tx_pause, bool rx_pause)
{
	struct dsa_port *dp = dsa_phylink_to_port(config);
	struct mv98dx_priv *priv = dp->ds->priv;

	if (dp->index == MV98DX_CPU_PORT)
		return;
	mv98dx_port_set_pause(priv, dp->index, interface, tx_pause, rx_pause);
	mv98dx_port_speed_set(priv, dp->index, speed);
	if (dp->index >= 24) {
		mv98dx_port_led_10g(priv, dp->index, speed == SPEED_10000);
		mv98dx_port_led(priv, dp->index, true);
		return;
	}

	/* speed/duplex follow the QSGMII in-band status */
	mv98dx_gmac_rmw(priv, dp->index, GMAC_AN_CTRL, GMAC_AN_FORCE_DOWN, 0);
	mv98dx_port_led(priv, dp->index, true);
}

const struct phylink_mac_ops mv98dx_phylink_mac_ops = {
	.mac_select_pcs	= mv98dx_mac_select_pcs,
	.mac_config	= mv98dx_mac_config,
	.mac_link_down	= mv98dx_mac_link_down,
	.mac_link_up	= mv98dx_mac_link_up,
};

/* MAC frame size limit from the port MTU (also after an SFP MAC init) */
void mv98dx_port_apply_mtu(struct mv98dx_priv *priv, int port)
{
	u32 half = (priv->mtu[port] + MV98DX_FRAME_OVERHEAD + 1) / 2;

	mv98dx_gmac_rmw(priv, port, GMAC_CTRL0, GMAC_CTRL0_MAX_RX,
			FIELD_PREP(GMAC_CTRL0_MAX_RX, half));
	if (port >= 24)
		mv98dx_rmw(priv, XLG_BASE(mv98dx_port_to_mac(priv, port)) +
			   XLG_MAC_CTRL1, XLG_MAC_CTRL1_MAX_RX,
			   FIELD_PREP(XLG_MAC_CTRL1_MAX_RX, half));
}

int mv98dx_port_change_mtu(struct dsa_switch *ds, int port, int new_mtu)
{
	struct mv98dx_priv *priv = ds->priv;

	/* the CPU port (SDMA) is limited by the MRU profiles only */
	if (port >= MV98DX_FRONT_PORTS)
		return 0;

	priv->mtu[port] = new_mtu;
	/* an SFP MAC that is not initialised gets it from the SFP init */
	if (port < 24 || test_bit(port, &priv->sfp_up))
		mv98dx_port_apply_mtu(priv, port);
	return 0;
}

int mv98dx_port_max_mtu(struct dsa_switch *ds, int port)
{
	return MV98DX_MAX_MTU;
}

int mv98dx_port_enable(struct dsa_switch *ds, int port, struct phy_device *phy)
{
	struct mv98dx_priv *priv = ds->priv;

	if (port == MV98DX_CPU_PORT || port >= MV98DX_FRONT_PORTS)
		return 0;
	if (port >= 24 && !test_bit(port, &priv->sfp_up))
		return 0;	/* enabled by the SFP init */

	mv98dx_gmac_rmw(priv, port, GMAC_CTRL0, 0,
			GMAC_CTRL0_PORT_EN | GMAC_CTRL0_MIB_EN);
	return 0;
}

void mv98dx_port_disable(struct dsa_switch *ds, int port)
{
	struct mv98dx_priv *priv = ds->priv;

	if (port == MV98DX_CPU_PORT || port >= MV98DX_FRONT_PORTS)
		return;

	/* never touch the MAC of an SFP port that was not initialised */
	if (port >= 24 && !test_bit(port, &priv->sfp_up))
		return;

	if (port < 24)
		mv98dx_gmac_rmw(priv, port, GMAC_AN_CTRL, 0,
				GMAC_AN_FORCE_DOWN);
	mv98dx_gmac_rmw(priv, port, GMAC_CTRL0, GMAC_CTRL0_PORT_EN, 0);
	mv98dx_port_led(priv, port, false);
}
