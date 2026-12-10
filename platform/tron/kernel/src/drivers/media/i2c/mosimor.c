// SPDX-License-Identifier: GPL-2.0
/*
 * Simor stereo processor of the Metoak camera module in the Airseekers Tron (i2c-8 0x06 in the device tree).
 *
 * The driver takes the Simor out of reset with the vendor's sequence and timing and reports its one output (1920x360
 * SBGGR8 over two CSI-2 lanes) to rkcif; it never talks to the chip over i2c, user space does. Setting a format
 * changes nothing.
 */

#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/pm_runtime.h>
#include <linux/rk-camera-module.h>
#include <media/media-entity.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-subdev.h>

#include "metoak-stereo.h"

#define MOSIMOR_NAME		"mosimor"
#define MOSIMOR_WIDTH		1920
#define MOSIMOR_HEIGHT		360
#define MOSIMOR_CODE		MEDIA_BUS_FMT_SBGGR8_1X8
#define MOSIMOR_FPS		30
#define MOSIMOR_LINK_FREQ	480000000
#define MOSIMOR_PIXEL_RATE	720000000
/* After the reset the Simor needs its time before the bridge behind it is touched (vendor: 4 s plus 2 s). */
#define MOSIMOR_SETTLE_MS	6000

static const s64 mosimor_link_freqs[] = { MOSIMOR_LINK_FREQ };

struct mosimor {
	struct v4l2_subdev sd;
	struct media_pad pad;
	struct v4l2_ctrl_handler ctrls;
	struct v4l2_mbus_config_mipi_csi2 bus;
	struct gpio_desc *reset;
	struct mutex lock; /* serialises stream start and stop */
	bool streaming;
};

static inline struct mosimor *to_mosimor(struct v4l2_subdev *sd)
{
	return container_of(sd, struct mosimor, sd);
}

static void mosimor_fill_fmt(struct v4l2_mbus_framefmt *fmt)
{
	memset(fmt, 0, sizeof(*fmt));
	fmt->width = MOSIMOR_WIDTH;
	fmt->height = MOSIMOR_HEIGHT;
	fmt->code = MOSIMOR_CODE;
	fmt->field = V4L2_FIELD_NONE;
	fmt->colorspace = V4L2_COLORSPACE_RAW;
}

static int mosimor_get_fmt(struct v4l2_subdev *sd, struct v4l2_subdev_state *state,
			   struct v4l2_subdev_format *format)
{
	if (format->pad)
		return -EINVAL;
	mosimor_fill_fmt(&format->format);
	return 0;
}

static int mosimor_enum_mbus_code(struct v4l2_subdev *sd, struct v4l2_subdev_state *state,
				  struct v4l2_subdev_mbus_code_enum *code)
{
	if (code->pad || code->index)
		return -EINVAL;
	code->code = MOSIMOR_CODE;
	return 0;
}

static int mosimor_enum_frame_size(struct v4l2_subdev *sd, struct v4l2_subdev_state *state,
				   struct v4l2_subdev_frame_size_enum *fse)
{
	if (fse->pad || fse->index || fse->code != MOSIMOR_CODE)
		return -EINVAL;
	fse->min_width = MOSIMOR_WIDTH;
	fse->max_width = MOSIMOR_WIDTH;
	fse->min_height = MOSIMOR_HEIGHT;
	fse->max_height = MOSIMOR_HEIGHT;
	return 0;
}

static int mosimor_enum_frame_interval(struct v4l2_subdev *sd, struct v4l2_subdev_state *state,
				       struct v4l2_subdev_frame_interval_enum *fie)
{
	if (fie->pad || fie->index || fie->code != MOSIMOR_CODE ||
	    fie->width != MOSIMOR_WIDTH || fie->height != MOSIMOR_HEIGHT)
		return -EINVAL;
	fie->interval.numerator = 1;
	fie->interval.denominator = MOSIMOR_FPS;
	return 0;
}

static int mosimor_get_frame_interval(struct v4l2_subdev *sd, struct v4l2_subdev_state *state,
				      struct v4l2_subdev_frame_interval *fi)
{
	if (fi->pad)
		return -EINVAL;
	fi->interval.numerator = 1;
	fi->interval.denominator = MOSIMOR_FPS;
	return 0;
}

static int mosimor_get_mbus_config(struct v4l2_subdev *sd, unsigned int pad, struct v4l2_mbus_config *config)
{
	return metoak_get_mbus_config(&to_mosimor(sd)->bus, pad, config);
}

static long mosimor_ioctl(struct v4l2_subdev *sd, unsigned int cmd, void *arg)
{
	struct device *dev = sd->dev;
	struct rkmodule_inf *inf = arg;
	const char *module, *lens;

	if (cmd != RKMODULE_GET_MODULE_INFO)
		return -ENOIOCTLCMD;
	if (of_property_read_string(dev->of_node, RKMODULE_CAMERA_MODULE_NAME, &module) ||
	    of_property_read_string(dev->of_node, RKMODULE_CAMERA_LENS_NAME, &lens))
		return -EINVAL;
	memset(inf, 0, sizeof(*inf));
	strscpy(inf->base.sensor, MOSIMOR_NAME, sizeof(inf->base.sensor));
	strscpy(inf->base.module, module, sizeof(inf->base.module));
	strscpy(inf->base.lens, lens, sizeof(inf->base.lens));
	return 0;
}

/* Nothing to switch on the chip: the Simor streams on its own once set up. Keeps the power domain while streaming. */
static int mosimor_s_stream(struct v4l2_subdev *sd, int on)
{
	struct mosimor *ms = to_mosimor(sd);
	int ret = 0;

	mutex_lock(&ms->lock);
	if (!!on != ms->streaming) {
		if (on)
			ret = pm_runtime_resume_and_get(sd->dev);
		else
			pm_runtime_put(sd->dev);
		if (!ret)
			ms->streaming = on;
	}
	mutex_unlock(&ms->lock);
	return ret;
}

static const struct v4l2_subdev_core_ops mosimor_core_ops = {
	.ioctl = mosimor_ioctl,
};

static const struct v4l2_subdev_video_ops mosimor_video_ops = {
	.s_stream = mosimor_s_stream,
};

static const struct v4l2_subdev_pad_ops mosimor_pad_ops = {
	.enum_mbus_code = mosimor_enum_mbus_code,
	.enum_frame_size = mosimor_enum_frame_size,
	.enum_frame_interval = mosimor_enum_frame_interval,
	.get_fmt = mosimor_get_fmt,
	.set_fmt = mosimor_get_fmt,
	.get_frame_interval = mosimor_get_frame_interval,
	.get_mbus_config = mosimor_get_mbus_config,
};

static const struct v4l2_subdev_ops mosimor_subdev_ops = {
	.core = &mosimor_core_ops,
	.video = &mosimor_video_ops,
	.pad = &mosimor_pad_ops,
};

static int mosimor_init_controls(struct mosimor *ms)
{
	struct v4l2_ctrl_handler *h = &ms->ctrls;
	struct v4l2_ctrl *ctrl;

	v4l2_ctrl_handler_init(h, 2);
	ctrl = v4l2_ctrl_new_int_menu(h, NULL, V4L2_CID_LINK_FREQ, 0, 0, mosimor_link_freqs);
	if (ctrl)
		ctrl->flags |= V4L2_CTRL_FLAG_READ_ONLY;
	v4l2_ctrl_new_std(h, NULL, V4L2_CID_PIXEL_RATE, 0, MOSIMOR_PIXEL_RATE, 1, MOSIMOR_PIXEL_RATE);
	if (h->error) {
		int ret = h->error;

		v4l2_ctrl_handler_free(h);
		return ret;
	}
	ms->sd.ctrl_handler = h;
	return 0;
}

/* Vendor sequence: reset asserted, 4 ms, released, 1 ms, asserted for 10 ms, released. Ends released (high). */
static void mosimor_reset(struct mosimor *ms)
{
	usleep_range(4000, 5000);
	gpiod_set_value_cansleep(ms->reset, 1);
	usleep_range(1000, 2000);
	gpiod_set_value_cansleep(ms->reset, 0);
	usleep_range(10000, 11000);
	gpiod_set_value_cansleep(ms->reset, 1);
	usleep_range(500, 1000);
}

static int mosimor_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct mosimor *ms;
	int ret;

	if (!smp_load_acquire(&metoak_powered)) /* pairs with metoak_power_probe() */
		return -EPROBE_DEFER;

	ms = devm_kzalloc(dev, sizeof(*ms), GFP_KERNEL);
	if (!ms)
		return -ENOMEM;
	mutex_init(&ms->lock);
	ret = metoak_parse_endpoint(dev, &ms->bus);
	if (ret)
		return dev_err_probe(dev, ret, "endpoint without two data lanes\n");
	/* The line is active high in the device tree although high means running: 0 holds the Simor in reset. */
	ms->reset = devm_gpiod_get(dev, "reset", GPIOD_OUT_LOW);
	if (IS_ERR(ms->reset))
		return dev_err_probe(dev, PTR_ERR(ms->reset), "no reset line\n");

	v4l2_i2c_subdev_init(&ms->sd, client, &mosimor_subdev_ops);
	ret = metoak_subdev_name(&ms->sd, dev, MOSIMOR_NAME);
	if (ret)
		return dev_err_probe(dev, ret, "camera module properties missing\n");
	ret = mosimor_init_controls(ms);
	if (ret)
		return ret;
	ms->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	ms->sd.entity.function = MEDIA_ENT_F_CAM_SENSOR;
	ms->pad.flags = MEDIA_PAD_FL_SOURCE;
	ret = media_entity_pads_init(&ms->sd.entity, 1, &ms->pad);
	if (ret)
		goto err_ctrls;

	mosimor_reset(ms);

	pm_runtime_set_active(dev);
	pm_runtime_enable(dev);
	pm_runtime_idle(dev);
	ret = v4l2_async_register_subdev_sensor(&ms->sd);
	if (ret)
		goto err_pm;

	msleep(MOSIMOR_SETTLE_MS);
	smp_store_release(&metoak_simor_ready, true); /* pairs with xc9080_probe() */
	dev_info(dev, "Simor out of reset\n");
	return 0;

err_pm:
	pm_runtime_disable(dev);
	media_entity_cleanup(&ms->sd.entity);
err_ctrls:
	v4l2_ctrl_handler_free(&ms->ctrls);
	return ret;
}

static void mosimor_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct mosimor *ms = to_mosimor(sd);

	v4l2_async_unregister_subdev(sd);
	media_entity_cleanup(&sd->entity);
	v4l2_ctrl_handler_free(&ms->ctrls);
	pm_runtime_disable(&client->dev);
}

static const struct of_device_id mosimor_of_match[] = {
	{ .compatible = "metoak,simor" },
	{}
};
MODULE_DEVICE_TABLE(of, mosimor_of_match);

struct i2c_driver mosimor_driver = {
	.driver = {
		.name = MOSIMOR_NAME,
		.of_match_table = mosimor_of_match,
	},
	.probe = mosimor_probe,
	.remove = mosimor_remove,
};

#if IS_ENABLED(CONFIG_VIDEO_METOAK_STEREO_KUNIT_TEST)
#include "mosimor-test.c"
#endif
