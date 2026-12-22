// SPDX-License-Identifier: GPL-2.0
/* What the two camera drivers of the Metoak stereo camera module share (see metoak-stereo.h). */

#include <linux/of.h>
#include <linux/property.h>
#include <linux/rk-camera-module.h>
#include <media/v4l2-fwnode.h>

#include "metoak-stereo.h"

int metoak_subdev_name(struct v4l2_subdev *sd, struct device *dev, const char *driver)
{
	const char *facing;
	u32 index;

	if (of_property_read_u32(dev->of_node, RKMODULE_CAMERA_MODULE_INDEX, &index) ||
	    of_property_read_string(dev->of_node, RKMODULE_CAMERA_MODULE_FACING, &facing))
		return -EINVAL;
	snprintf(sd->name, sizeof(sd->name), "m%02u_%s_%s %s", index,
		 strcmp(facing, "back") ? "f" : "b", driver, dev_name(dev));
	return 0;
}

int metoak_parse_endpoint(struct device *dev, struct v4l2_mbus_config_mipi_csi2 *bus)
{
	struct v4l2_fwnode_endpoint ep = { .bus_type = V4L2_MBUS_CSI2_DPHY };
	struct fwnode_handle *fw;
	int ret;

	fw = fwnode_graph_get_next_endpoint(dev_fwnode(dev), NULL);
	if (!fw)
		return -EINVAL;
	ret = v4l2_fwnode_endpoint_parse(fw, &ep);
	fwnode_handle_put(fw);
	if (ret)
		return ret;
	if (ep.bus.mipi_csi2.num_data_lanes != METOAK_LANES)
		return -EINVAL;
	*bus = ep.bus.mipi_csi2;
	return 0;
}

int metoak_get_mbus_config(const struct v4l2_mbus_config_mipi_csi2 *bus, unsigned int pad,
			   struct v4l2_mbus_config *config)
{
	if (pad)
		return -EINVAL;
	memset(config, 0, sizeof(*config));
	config->type = V4L2_MBUS_CSI2_DPHY;
	config->bus.mipi_csi2 = *bus;
	return 0;
}
