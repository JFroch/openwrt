// SPDX-License-Identifier: GPL-2.0-only
/*
 * Marvell Prestera 98DX3236 die temperature sensor
 *
 * The switch core and the ARM CPU share one die. Its temperature sensor
 * is read from the DFX server: a 10 bit value, linear with about 0.464 C
 * per step and 0 = -276 C. The sensor needs no setup.
 *
 * Copyright (C) 2026 Jan Froch
 */

#include <linux/bitfield.h>
#include <linux/io.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/thermal.h>

#include "thermal_hwmon.h"

#define TEMP_RAW		GENMASK(9, 0)
/* T = raw * slope - 276 C, slope = 10^6 * SLOPE / 2^SHIFT = 464.25 mC */
#define TEMP_SLOPE		0x79b37623ULL
#define TEMP_SLOPE_SHIFT	42
#define TEMP_OFFSET_MC		276000

static int mv98dx_thermal_get_temp(struct thermal_zone_device *tz, int *temp)
{
	void __iomem *reg = thermal_zone_device_priv(tz);
	u64 raw = FIELD_GET(TEMP_RAW, readl(reg));

	*temp = (int)((raw * 1000000ULL * TEMP_SLOPE) >> TEMP_SLOPE_SHIFT) -
		TEMP_OFFSET_MC;

	return 0;
}

static const struct thermal_zone_device_ops mv98dx_thermal_ops = {
	.get_temp = mv98dx_thermal_get_temp,
};

static int mv98dx_thermal_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct thermal_zone_device *tz;
	void __iomem *reg;

	reg = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(reg))
		return PTR_ERR(reg);

	tz = devm_thermal_of_zone_register(dev, 0, (void __force *)reg,
					   &mv98dx_thermal_ops);
	if (IS_ERR(tz))
		return dev_err_probe(dev, PTR_ERR(tz),
				     "failed to register thermal zone\n");

	/* "cpu_thermal" hwmon device for htop and LuCI */
	if (devm_thermal_add_hwmon_sysfs(dev, tz))
		dev_warn(dev, "failed to add hwmon sysfs attributes\n");

	return 0;
}

static const struct of_device_id mv98dx_thermal_of_match[] = {
	{ .compatible = "marvell,98dx3236-thermal" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, mv98dx_thermal_of_match);

static struct platform_driver mv98dx_thermal_driver = {
	.probe = mv98dx_thermal_probe,
	.driver = {
		.name = "mv98dx3236-thermal",
		.of_match_table = mv98dx_thermal_of_match,
	},
};
module_platform_driver(mv98dx_thermal_driver);

MODULE_DESCRIPTION("Marvell Prestera 98DX3236 die temperature sensor");
MODULE_LICENSE("GPL");
