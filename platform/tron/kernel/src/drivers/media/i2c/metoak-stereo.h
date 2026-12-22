/* SPDX-License-Identifier: GPL-2.0 */
/* Metoak stereo camera module of the Airseekers Tron: what its drivers share. metoak-power.c starts them in order. */
#ifndef METOAK_STEREO_H
#define METOAK_STEREO_H

#include <linux/i2c.h>
#include <media/v4l2-mediabus.h>
#include <media/v4l2-subdev.h>

/* Both outputs use two CSI-2 data lanes, the only setup user space writes. */
#define METOAK_LANES	2

extern struct i2c_driver mosimor_driver;
extern struct i2c_driver xc9080_driver;

/* Name of the subdev as rkcif and user space know it: m<index>_<b|f>_<driver> <i2c device>. */
int metoak_subdev_name(struct v4l2_subdev *sd, struct device *dev, const char *driver);

/* CSI-2 bus of the device's one endpoint; fails unless it has METOAK_LANES data lanes. */
int metoak_parse_endpoint(struct device *dev, struct v4l2_mbus_config_mipi_csi2 *bus);

/* Reports that bus to the D-PHY and rkcif; neither streams without it. */
int metoak_get_mbus_config(const struct v4l2_mbus_config_mipi_csi2 *bus, unsigned int pad,
			   struct v4l2_mbus_config *config);

#endif
