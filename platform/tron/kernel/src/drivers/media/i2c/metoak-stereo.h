/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Metoak stereo camera module of the Airseekers Tron: one module with three drivers that bring it up in the
 * vendor's order and timing: power (and the heartbeat line of the module), then the Simor out of reset, then the
 * XC9080 bridge. Each later step defers its probe until the one before has settled.
 */
#ifndef METOAK_STEREO_H
#define METOAK_STEREO_H

#include <linux/i2c.h>
#include <linux/platform_device.h>
#include <media/v4l2-mediabus.h>
#include <media/v4l2-subdev.h>

/* Both outputs use two CSI-2 data lanes, the only setup user space writes. */
#define METOAK_LANES	2

extern struct platform_driver metoak_power_driver;
extern struct i2c_driver mosimor_driver;
extern struct i2c_driver xc9080_driver;

/* Written once with smp_store_release, read with smp_load_acquire. */
extern bool metoak_powered;
extern bool metoak_simor_ready;

/* Name of the subdev as rkcif and user space know it: m<index>_<b|f>_<driver> <i2c device>. */
int metoak_subdev_name(struct v4l2_subdev *sd, struct device *dev, const char *driver);

/* CSI-2 bus of the device's one endpoint; fails unless it has METOAK_LANES data lanes. */
int metoak_parse_endpoint(struct device *dev, struct v4l2_mbus_config_mipi_csi2 *bus);

/* Reports that bus to the D-PHY and rkcif; neither streams without it. */
int metoak_get_mbus_config(const struct v4l2_mbus_config_mipi_csi2 *bus, unsigned int pad,
			   struct v4l2_mbus_config *config);

#endif
