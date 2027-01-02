// SPDX-License-Identifier: GPL-2.0
/*
 * XC9080 bridge of the Metoak stereo camera module (two SC132GS behind it) in the Airseekers Tron.
 *
 * User space sets the bridge up over i2c with its full register table. This driver keeps the bridge clocked,
 * reports the one output that setup produces (1280x480 YUV 4:2:2, both eyes side by side, two CSI-2 lanes) and
 * starts and stops the MIPI output with the vendor's register writes. Setting a format never writes to the chip, so
 * it cannot undo the setup. Lanes and clock mode of the link come from the device tree endpoint.
 *
 * Registers: 16 bit address, 8 bit value; 0xfffd/0xfffe select the page (high/low) of the address.
 */

#include <linux/clk.h>
#include <linux/compat.h>
#include <linux/delay.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/pm_runtime.h>
#include <linux/rk-camera-module.h>
#include <linux/slab.h>
#include <linux/uaccess.h>
#include <media/media-entity.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-subdev.h>

#include "metoak-stereo.h"

#define XC9080_REG_PAGE_HI	0xfffd
#define XC9080_REG_PAGE_LO	0xfffe
#define XC9080_PAGE_HI		0x80
/* Outside the paged range. */
#define XC9080_REG_ID_HI	0xfffb
#define XC9080_REG_ID_LO	0xfffc
#define XC9080_ID		0x7160
#define XC9080_ID_TRIES		10
#define XC9080_ID_WAIT_MS	500

#define XC9080_PAGE_MIPI	0x26
#define XC9080_REG_MIPI_CTRL	0x8010
#define XC9080_MIPI_ON		0x0d
#define XC9080_MIPI_OFF		0x09
#define XC9080_PAGE_OUT		0x30
#define XC9080_REG_OUT_EN	0x0004
#define XC9080_OUT_EN		0x10
#define XC9080_REG_OUT_MASK	0x2300
#define XC9080_OUT_MASK		0xfc

#define XC9080_XVCLK_HZ		24000000
#define XC9080_WIDTH		1280
#define XC9080_HEIGHT		480
#define XC9080_CODE		MEDIA_BUS_FMT_YVYU8_2X8
#define XC9080_LINK_FREQ	480000000
/* The values the vendor's driver reported. */
#define XC9080_PIXEL_RATE	240000000
#define XC9080_FPS		30

#define XC9080_NAME		"xc9080"

static const s64 xc9080_link_freqs[] = { XC9080_LINK_FREQ };

struct xc9080 {
	struct i2c_client *client;
	struct clk *xvclk;
	struct v4l2_subdev sd;
	struct media_pad pad;
	struct v4l2_ctrl_handler ctrls;
	struct v4l2_mbus_config_mipi_csi2 bus;
	/* Serialises stream start and stop. */
	struct mutex lock;
	bool streaming;
};

static inline struct xc9080 *to_xc9080(struct v4l2_subdev *sd)
{
	return container_of(sd, struct xc9080, sd);
}

static int xc9080_write(struct xc9080 *xc, u16 reg, u8 val)
{
	u8 buf[3] = { reg >> 8, reg & 0xff, val };
	int ret = i2c_master_send(xc->client, buf, sizeof(buf));

	if (ret == sizeof(buf))
		return 0;
	dev_err(&xc->client->dev, "write %04x=%02x failed: %d\n", reg, val, ret);
	return ret < 0 ? ret : -EIO;
}

static int xc9080_read(struct xc9080 *xc, u16 reg, u8 *val)
{
	u8 addr[2] = { reg >> 8, reg & 0xff };
	struct i2c_msg msgs[2] = {
		{ .addr = xc->client->addr, .flags = 0, .len = sizeof(addr), .buf = addr },
		{ .addr = xc->client->addr, .flags = I2C_M_RD, .len = 1, .buf = val },
	};
	int ret = i2c_transfer(xc->client->adapter, msgs, ARRAY_SIZE(msgs));

	if (ret == ARRAY_SIZE(msgs))
		return 0;
	return ret < 0 ? ret : -EIO;
}

struct xc9080_reg {
	u16 reg;
	u8 val;
};

/* The vendor's sequences, page register included; the page stays where they leave it. */
static const struct xc9080_reg xc9080_mipi_on[] = {
	{ XC9080_REG_PAGE_HI, XC9080_PAGE_HI },
	{ XC9080_REG_PAGE_LO, XC9080_PAGE_MIPI },
	{ XC9080_REG_MIPI_CTRL, XC9080_MIPI_ON },
	{ XC9080_REG_PAGE_LO, XC9080_PAGE_OUT },
	{ XC9080_REG_OUT_EN, XC9080_OUT_EN },
	{ XC9080_REG_OUT_MASK, XC9080_OUT_MASK },
};

static const struct xc9080_reg xc9080_mipi_off[] = {
	{ XC9080_REG_PAGE_HI, XC9080_PAGE_HI },
	{ XC9080_REG_PAGE_LO, XC9080_PAGE_MIPI },
	{ XC9080_REG_MIPI_CTRL, XC9080_MIPI_OFF },
};

static int xc9080_write_seq(struct xc9080 *xc, const struct xc9080_reg *seq, size_t n)
{
	size_t i;
	int ret;

	for (i = 0; i < n; i++) {
		ret = xc9080_write(xc, seq[i].reg, seq[i].val);
		if (ret)
			return ret;
	}
	return 0;
}

static int xc9080_mipi(struct xc9080 *xc, bool on)
{
	if (on)
		return xc9080_write_seq(xc, xc9080_mipi_on, ARRAY_SIZE(xc9080_mipi_on));
	return xc9080_write_seq(xc, xc9080_mipi_off, ARRAY_SIZE(xc9080_mipi_off));
}

static void xc9080_fill_fmt(struct v4l2_mbus_framefmt *fmt)
{
	memset(fmt, 0, sizeof(*fmt));
	fmt->width = XC9080_WIDTH;
	fmt->height = XC9080_HEIGHT;
	fmt->code = XC9080_CODE;
	fmt->field = V4L2_FIELD_NONE;
	fmt->colorspace = V4L2_COLORSPACE_SRGB;
}

/* Get and set both report the fixed output; neither touches the chip. */
static int xc9080_get_fmt(struct v4l2_subdev *sd, struct v4l2_subdev_state *state,
			  struct v4l2_subdev_format *format)
{
	if (format->pad)
		return -EINVAL;
	xc9080_fill_fmt(&format->format);
	return 0;
}

static int xc9080_enum_mbus_code(struct v4l2_subdev *sd, struct v4l2_subdev_state *state,
				 struct v4l2_subdev_mbus_code_enum *code)
{
	if (code->pad || code->index)
		return -EINVAL;
	code->code = XC9080_CODE;
	return 0;
}

static int xc9080_enum_frame_size(struct v4l2_subdev *sd, struct v4l2_subdev_state *state,
				  struct v4l2_subdev_frame_size_enum *fse)
{
	if (fse->pad || fse->index || fse->code != XC9080_CODE)
		return -EINVAL;
	fse->min_width = XC9080_WIDTH;
	fse->max_width = XC9080_WIDTH;
	fse->min_height = XC9080_HEIGHT;
	fse->max_height = XC9080_HEIGHT;
	return 0;
}

static int xc9080_enum_frame_interval(struct v4l2_subdev *sd, struct v4l2_subdev_state *state,
				      struct v4l2_subdev_frame_interval_enum *fie)
{
	if (fie->pad || fie->index || fie->code != XC9080_CODE ||
	    fie->width != XC9080_WIDTH || fie->height != XC9080_HEIGHT)
		return -EINVAL;
	fie->interval.numerator = 1;
	fie->interval.denominator = XC9080_FPS;
	return 0;
}

static int xc9080_get_frame_interval(struct v4l2_subdev *sd, struct v4l2_subdev_state *state,
				     struct v4l2_subdev_frame_interval *fi)
{
	if (fi->pad)
		return -EINVAL;
	fi->interval.numerator = 1;
	fi->interval.denominator = XC9080_FPS;
	return 0;
}

static int xc9080_get_mbus_config(struct v4l2_subdev *sd, unsigned int pad, struct v4l2_mbus_config *config)
{
	return metoak_get_mbus_config(&to_xc9080(sd)->bus, pad, config);
}

static long xc9080_ioctl(struct v4l2_subdev *sd, unsigned int cmd, void *arg)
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
	strscpy(inf->base.sensor, XC9080_NAME, sizeof(inf->base.sensor));
	strscpy(inf->base.module, module, sizeof(inf->base.module));
	strscpy(inf->base.lens, lens, sizeof(inf->base.lens));
	return 0;
}

#ifdef CONFIG_COMPAT
static long xc9080_compat_ioctl32(struct v4l2_subdev *sd, unsigned int cmd, unsigned long arg)
{
	struct rkmodule_inf *inf;
	long ret;

	if (cmd != RKMODULE_GET_MODULE_INFO)
		return -ENOIOCTLCMD;
	inf = kzalloc(sizeof(*inf), GFP_KERNEL);
	if (!inf)
		return -ENOMEM;
	ret = xc9080_ioctl(sd, cmd, inf);
	if (!ret && copy_to_user(compat_ptr(arg), inf, sizeof(*inf)))
		ret = -EFAULT;
	kfree(inf);
	return ret;
}
#endif

static int xc9080_s_stream(struct v4l2_subdev *sd, int on)
{
	struct xc9080 *xc = to_xc9080(sd);
	struct device *dev = &xc->client->dev;
	int ret = 0;

	mutex_lock(&xc->lock);
	if (!!on == xc->streaming)
		goto out;
	if (on) {
		ret = pm_runtime_resume_and_get(dev);
		if (ret)
			goto out;
		ret = xc9080_mipi(xc, true);
		if (ret) {
			/* Leave the output off rather than half started. */
			xc9080_mipi(xc, false);
			pm_runtime_put(dev);
			goto out;
		}
	} else {
		ret = xc9080_mipi(xc, false);
		pm_runtime_put(dev);
	}
	xc->streaming = on;
out:
	mutex_unlock(&xc->lock);
	return ret;
}

static const struct v4l2_subdev_core_ops xc9080_core_ops = {
	.ioctl = xc9080_ioctl,
#ifdef CONFIG_COMPAT
	.compat_ioctl32 = xc9080_compat_ioctl32,
#endif
};

static const struct v4l2_subdev_video_ops xc9080_video_ops = {
	.s_stream = xc9080_s_stream,
};

static const struct v4l2_subdev_pad_ops xc9080_pad_ops = {
	.enum_mbus_code = xc9080_enum_mbus_code,
	.enum_frame_size = xc9080_enum_frame_size,
	.enum_frame_interval = xc9080_enum_frame_interval,
	.get_fmt = xc9080_get_fmt,
	.set_fmt = xc9080_get_fmt,
	.get_frame_interval = xc9080_get_frame_interval,
	.get_mbus_config = xc9080_get_mbus_config,
};

static const struct v4l2_subdev_ops xc9080_subdev_ops = {
	.core = &xc9080_core_ops,
	.video = &xc9080_video_ops,
	.pad = &xc9080_pad_ops,
};

static int xc9080_init_controls(struct xc9080 *xc)
{
	struct v4l2_ctrl_handler *h = &xc->ctrls;
	struct v4l2_ctrl *ctrl;

	v4l2_ctrl_handler_init(h, 2);
	ctrl = v4l2_ctrl_new_int_menu(h, NULL, V4L2_CID_LINK_FREQ, 0, 0, xc9080_link_freqs);
	if (ctrl)
		ctrl->flags |= V4L2_CTRL_FLAG_READ_ONLY;
	v4l2_ctrl_new_std(h, NULL, V4L2_CID_PIXEL_RATE, 0, XC9080_PIXEL_RATE, 1, XC9080_PIXEL_RATE);
	if (h->error) {
		int ret = h->error;

		v4l2_ctrl_handler_free(h);
		return ret;
	}
	xc->sd.ctrl_handler = h;
	return 0;
}

/*
 * The bridge may need longer than its time after the power, and a probe that failed is never tried again: the stereo
 * camera would stay away until the next boot.
 */
static int xc9080_identify(struct xc9080 *xc)
{
	struct device *dev = &xc->client->dev;
	unsigned int try;
	u8 hi = 0, lo = 0;
	int ret;

	for (try = 1; ; try++) {
		ret = xc9080_read(xc, XC9080_REG_ID_HI, &hi);
		ret = ret ?: xc9080_read(xc, XC9080_REG_ID_LO, &lo);
		if (!ret && (hi << 8 | lo) == XC9080_ID) {
			if (try > 1)
				dev_warn(dev, "answered at try %u\n", try);
			return 0;
		}
		if (try == XC9080_ID_TRIES)
			break;
		msleep(XC9080_ID_WAIT_MS);
	}
	if (ret) {
		dev_err(dev, "no answer: %d\n", ret);
		return ret;
	}
	dev_err(dev, "unexpected chip id %02x%02x\n", hi, lo);
	return -ENODEV;
}

static int xc9080_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct xc9080 *xc;
	int ret;

	xc = devm_kzalloc(dev, sizeof(*xc), GFP_KERNEL);
	if (!xc)
		return -ENOMEM;
	xc->client = client;
	mutex_init(&xc->lock);
	ret = metoak_parse_endpoint(dev, &xc->bus);
	if (ret)
		return dev_err_probe(dev, ret, "endpoint without two data lanes\n");

	/* The clock stays on: user space sets the bridge up at any time, not only while streaming. */
	xc->xvclk = devm_clk_get(dev, "xvclk");
	if (IS_ERR(xc->xvclk))
		return dev_err_probe(dev, PTR_ERR(xc->xvclk), "no xvclk\n");
	ret = clk_set_rate(xc->xvclk, XC9080_XVCLK_HZ);
	if (ret)
		return dev_err_probe(dev, ret, "xvclk rate\n");
	ret = clk_prepare_enable(xc->xvclk);
	if (ret)
		return ret;
	usleep_range(2000, 3000);

	ret = xc9080_identify(xc);
	if (ret)
		goto err_clk;

	v4l2_i2c_subdev_init(&xc->sd, client, &xc9080_subdev_ops);
	ret = metoak_subdev_name(&xc->sd, dev, XC9080_NAME);
	if (ret) {
		dev_err(dev, "camera module properties missing\n");
		goto err_clk;
	}
	ret = xc9080_init_controls(xc);
	if (ret)
		goto err_clk;
	xc->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	xc->sd.entity.function = MEDIA_ENT_F_CAM_SENSOR;
	xc->pad.flags = MEDIA_PAD_FL_SOURCE;
	ret = media_entity_pads_init(&xc->sd.entity, 1, &xc->pad);
	if (ret)
		goto err_ctrls;

	pm_runtime_set_active(dev);
	pm_runtime_enable(dev);
	pm_runtime_idle(dev);
	ret = v4l2_async_register_subdev_sensor(&xc->sd);
	if (ret)
		goto err_pm;
	dev_info(dev, "chip id %04x, set up by user space\n", XC9080_ID);
	return 0;

err_pm:
	pm_runtime_disable(dev);
	media_entity_cleanup(&xc->sd.entity);
err_ctrls:
	v4l2_ctrl_handler_free(&xc->ctrls);
err_clk:
	clk_disable_unprepare(xc->xvclk);
	return ret;
}

static void xc9080_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct xc9080 *xc = to_xc9080(sd);

	v4l2_async_unregister_subdev(sd);
	media_entity_cleanup(&sd->entity);
	v4l2_ctrl_handler_free(&xc->ctrls);
	pm_runtime_disable(&client->dev);
	clk_disable_unprepare(xc->xvclk);
	mutex_destroy(&xc->lock);
}

static const struct of_device_id xc9080_of_match[] = {
	{ .compatible = "metoak,xc9080" },
	{}
};
MODULE_DEVICE_TABLE(of, xc9080_of_match);

struct i2c_driver xc9080_driver = {
	.driver = {
		.name = XC9080_NAME,
		.of_match_table = xc9080_of_match,
	},
	.probe = xc9080_probe,
	.remove = xc9080_remove,
};

#if IS_ENABLED(CONFIG_VIDEO_METOAK_STEREO_KUNIT_TEST)
#include "xc9080-test.c"
#endif
