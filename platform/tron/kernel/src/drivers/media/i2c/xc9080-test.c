// SPDX-License-Identifier: GPL-2.0
/*
 * Unit tests of the XC9080 driver, compiled into xc9080.c (CONFIG_VIDEO_METOAK_STEREO_KUNIT_TEST): the enumerations
 * refuse every index but 0 (the vendor's driver read past its table there), setting a format writes nothing, the bus
 * and frame interval rkcif asks for before a stream are reported, and a stream start and stop write exactly the
 * vendor's sequences, on a fake i2c bus that records every write. The chip id is read again until the bridge answers.
 */

#include <kunit/test.h>

struct xc9080_test_bus {
	struct i2c_adapter adap;
	struct xc9080_reg log[32];
	unsigned int writes;
	/* 1-based number of the write that fails, 0 for none. */
	unsigned int fail_at;
	/* Reads of a register, and how many of the first get no answer or a wrong one. */
	unsigned int reads;
	unsigned int silent;
	unsigned int wrong;
};

static int xc9080_test_xfer(struct i2c_adapter *adap, struct i2c_msg *msgs, int num)
{
	struct xc9080_test_bus *bus = i2c_get_adapdata(adap);

	if (num == 1 && !(msgs[0].flags & I2C_M_RD) && msgs[0].len == 3) {
		if (bus->fail_at && bus->writes + 1 == bus->fail_at) {
			bus->fail_at = 0;
			return -EIO;
		}
		if (bus->writes < ARRAY_SIZE(bus->log)) {
			bus->log[bus->writes].reg = msgs[0].buf[0] << 8 | msgs[0].buf[1];
			bus->log[bus->writes].val = msgs[0].buf[2];
		}
		bus->writes++;
		return 1;
	}
	if (num == 2 && msgs[0].len == 2 && (msgs[1].flags & I2C_M_RD) && msgs[1].len == 1) {
		u16 reg = msgs[0].buf[0] << 8 | msgs[0].buf[1];

		if (++bus->reads <= bus->silent)
			return -ENXIO;
		msgs[1].buf[0] = reg == XC9080_REG_ID_HI ? XC9080_ID >> 8 : XC9080_ID & 0xff;
		if (bus->reads <= bus->wrong)
			msgs[1].buf[0] = 0;
		return 2;
	}
	return -EOPNOTSUPP;
}

static u32 xc9080_test_func(struct i2c_adapter *adap)
{
	return I2C_FUNC_I2C;
}

static const struct i2c_algorithm xc9080_test_algo = {
	.xfer = xc9080_test_xfer,
	.functionality = xc9080_test_func,
};

struct xc9080_test_ctx {
	struct xc9080_test_bus *bus;
	struct xc9080 *xc;
};

static int xc9080_test_init(struct kunit *test)
{
	struct xc9080_test_ctx *ctx = kunit_kzalloc(test, sizeof(*ctx), GFP_KERNEL);
	struct i2c_client *client;

	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, ctx);
	ctx->bus = kunit_kzalloc(test, sizeof(*ctx->bus), GFP_KERNEL);
	ctx->xc = kunit_kzalloc(test, sizeof(*ctx->xc), GFP_KERNEL);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, ctx->bus);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, ctx->xc);

	ctx->bus->adap.owner = THIS_MODULE;
	ctx->bus->adap.algo = &xc9080_test_algo;
	strscpy(ctx->bus->adap.name, "xc9080-test", sizeof(ctx->bus->adap.name));
	i2c_set_adapdata(&ctx->bus->adap, ctx->bus);
	KUNIT_ASSERT_EQ(test, i2c_add_adapter(&ctx->bus->adap), 0);
	client = i2c_new_dummy_device(&ctx->bus->adap, 0x1b);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, client);

	ctx->xc->client = client;
	mutex_init(&ctx->xc->lock);
	v4l2_i2c_subdev_init(&ctx->xc->sd, client, &xc9080_subdev_ops);
	pm_runtime_set_active(&client->dev);
	pm_runtime_enable(&client->dev);
	test->priv = ctx;
	return 0;
}

static void xc9080_test_exit(struct kunit *test)
{
	struct xc9080_test_ctx *ctx = test->priv;

	pm_runtime_disable(&ctx->xc->client->dev);
	i2c_unregister_device(ctx->xc->client);
	i2c_del_adapter(&ctx->bus->adap);
}

static const u32 xc9080_test_bad_index[] = { 1, 5, 6, 7, 255, 1000, U32_MAX };

static void xc9080_test_enum_index(struct kunit *test)
{
	struct xc9080_test_ctx *ctx = test->priv;
	struct v4l2_subdev *sd = &ctx->xc->sd;
	struct v4l2_subdev_mbus_code_enum code = {};
	struct v4l2_subdev_frame_size_enum fse = { .code = XC9080_CODE };
	struct v4l2_subdev_frame_interval_enum fie = {
		.code = XC9080_CODE, .width = XC9080_WIDTH, .height = XC9080_HEIGHT,
	};
	unsigned int i;

	KUNIT_EXPECT_EQ(test, xc9080_enum_mbus_code(sd, NULL, &code), 0);
	KUNIT_EXPECT_EQ(test, code.code, (u32)XC9080_CODE);
	KUNIT_EXPECT_EQ(test, xc9080_enum_frame_size(sd, NULL, &fse), 0);
	KUNIT_EXPECT_EQ(test, fse.max_width, (u32)XC9080_WIDTH);
	KUNIT_EXPECT_EQ(test, fse.max_height, (u32)XC9080_HEIGHT);
	KUNIT_EXPECT_EQ(test, xc9080_enum_frame_interval(sd, NULL, &fie), 0);
	KUNIT_EXPECT_EQ(test, fie.interval.denominator, (u32)XC9080_FPS);

	for (i = 0; i < ARRAY_SIZE(xc9080_test_bad_index); i++) {
		code.index = xc9080_test_bad_index[i];
		fse.index = xc9080_test_bad_index[i];
		fie.index = xc9080_test_bad_index[i];
		KUNIT_EXPECT_EQ(test, xc9080_enum_mbus_code(sd, NULL, &code), -EINVAL);
		KUNIT_EXPECT_EQ(test, xc9080_enum_frame_size(sd, NULL, &fse), -EINVAL);
		KUNIT_EXPECT_EQ(test, xc9080_enum_frame_interval(sd, NULL, &fie), -EINVAL);
	}
	code.index = 0;
	code.pad = 1;
	KUNIT_EXPECT_EQ(test, xc9080_enum_mbus_code(sd, NULL, &code), -EINVAL);
	KUNIT_EXPECT_EQ(test, ctx->bus->writes, 0u);
}

static void xc9080_test_set_fmt(struct kunit *test)
{
	struct xc9080_test_ctx *ctx = test->priv;
	struct v4l2_subdev_format fmt = { .which = V4L2_SUBDEV_FORMAT_ACTIVE };

	fmt.format.width = 640;
	fmt.format.height = 480;
	fmt.format.code = MEDIA_BUS_FMT_UYVY8_2X8;
	KUNIT_EXPECT_EQ(test, xc9080_get_fmt(&ctx->xc->sd, NULL, &fmt), 0);
	KUNIT_EXPECT_EQ(test, fmt.format.width, (u32)XC9080_WIDTH);
	KUNIT_EXPECT_EQ(test, fmt.format.height, (u32)XC9080_HEIGHT);
	KUNIT_EXPECT_EQ(test, fmt.format.code, (u32)XC9080_CODE);
	KUNIT_EXPECT_EQ(test, v4l2_subdev_call(&ctx->xc->sd, pad, set_fmt, NULL, &fmt), 0);
	KUNIT_EXPECT_EQ(test, ctx->bus->writes, 0u);
}

/* As rkcif and the D-PHY call them before every stream: through the core, on the active state. */
static void xc9080_test_bus(struct kunit *test)
{
	struct xc9080_test_ctx *ctx = test->priv;
	struct v4l2_subdev *sd = &ctx->xc->sd;
	struct v4l2_subdev_frame_interval fi = { .which = V4L2_SUBDEV_FORMAT_ACTIVE };
	struct v4l2_mbus_config cfg;

	ctx->xc->bus.num_data_lanes = METOAK_LANES;
	ctx->xc->bus.flags = V4L2_MBUS_CSI2_NONCONTINUOUS_CLOCK;
	memset(&cfg, 0xff, sizeof(cfg));
	KUNIT_EXPECT_EQ(test, v4l2_subdev_call(sd, pad, get_mbus_config, 0, &cfg), 0);
	KUNIT_EXPECT_EQ(test, (int)cfg.type, (int)V4L2_MBUS_CSI2_DPHY);
	KUNIT_EXPECT_EQ(test, (int)cfg.bus.mipi_csi2.num_data_lanes, METOAK_LANES);
	KUNIT_EXPECT_EQ(test, cfg.bus.mipi_csi2.flags, (unsigned int)V4L2_MBUS_CSI2_NONCONTINUOUS_CLOCK);
	KUNIT_EXPECT_EQ(test, v4l2_subdev_call(sd, pad, get_mbus_config, 1, &cfg), -EINVAL);

	KUNIT_EXPECT_EQ(test, v4l2_subdev_call_state_active(sd, pad, get_frame_interval, &fi), 0);
	KUNIT_EXPECT_EQ(test, fi.interval.numerator, 1u);
	KUNIT_EXPECT_EQ(test, fi.interval.denominator, (u32)XC9080_FPS);
	fi.pad = 1;
	KUNIT_EXPECT_EQ(test, xc9080_get_frame_interval(sd, NULL, &fi), -EINVAL);
	KUNIT_EXPECT_EQ(test, ctx->bus->writes, 0u);
}

static void xc9080_test_expect_log(struct kunit *test, const struct xc9080_reg *log,
				   const struct xc9080_reg *seq, size_t n)
{
	size_t i;

	for (i = 0; i < n; i++) {
		KUNIT_EXPECT_EQ(test, log[i].reg, seq[i].reg);
		KUNIT_EXPECT_EQ(test, log[i].val, seq[i].val);
	}
}

static void xc9080_test_stream(struct kunit *test)
{
	struct xc9080_test_ctx *ctx = test->priv;
	struct xc9080_test_bus *bus = ctx->bus;
	struct device *dev = &ctx->xc->client->dev;
	size_t on = ARRAY_SIZE(xc9080_mipi_on), off = ARRAY_SIZE(xc9080_mipi_off);

	KUNIT_EXPECT_EQ(test, xc9080_s_stream(&ctx->xc->sd, 1), 0);
	KUNIT_ASSERT_EQ(test, bus->writes, (unsigned int)on);
	xc9080_test_expect_log(test, bus->log, xc9080_mipi_on, on);
	KUNIT_EXPECT_EQ(test, atomic_read(&dev->power.usage_count), 1);

	/* A second start changes nothing. */
	KUNIT_EXPECT_EQ(test, xc9080_s_stream(&ctx->xc->sd, 1), 0);
	KUNIT_EXPECT_EQ(test, bus->writes, (unsigned int)on);

	KUNIT_EXPECT_EQ(test, xc9080_s_stream(&ctx->xc->sd, 0), 0);
	KUNIT_ASSERT_EQ(test, bus->writes, (unsigned int)(on + off));
	xc9080_test_expect_log(test, bus->log + on, xc9080_mipi_off, off);
	KUNIT_EXPECT_EQ(test, atomic_read(&dev->power.usage_count), 0);
	KUNIT_EXPECT_FALSE(test, ctx->xc->streaming);
}

/* A failed write during the start leaves the output off, the power reference released and the state stopped. */
static void xc9080_test_stream_error(struct kunit *test)
{
	struct xc9080_test_ctx *ctx = test->priv;
	struct xc9080_test_bus *bus = ctx->bus;
	struct device *dev = &ctx->xc->client->dev;
	size_t off = ARRAY_SIZE(xc9080_mipi_off);

	bus->fail_at = 4;
	KUNIT_EXPECT_EQ(test, xc9080_s_stream(&ctx->xc->sd, 1), -EIO);
	KUNIT_EXPECT_FALSE(test, ctx->xc->streaming);
	KUNIT_ASSERT_EQ(test, bus->writes, (unsigned int)(3 + off));
	xc9080_test_expect_log(test, bus->log + 3, xc9080_mipi_off, off);
	KUNIT_EXPECT_EQ(test, atomic_read(&dev->power.usage_count), 0);

	/* Stopping a stream that never started writes nothing. */
	KUNIT_EXPECT_EQ(test, xc9080_s_stream(&ctx->xc->sd, 0), 0);
	KUNIT_EXPECT_EQ(test, bus->writes, (unsigned int)(3 + off));
}

/* A bridge that comes up late or answers wrongly at first is found; one that never answers ends after all tries. */
static void xc9080_test_identify(struct kunit *test)
{
	struct xc9080_test_ctx *ctx = test->priv;
	struct xc9080_test_bus *bus = ctx->bus;

	KUNIT_EXPECT_EQ(test, xc9080_identify(ctx->xc), 0);
	KUNIT_EXPECT_EQ(test, bus->reads, 2u);

	bus->reads = 0;
	bus->silent = 3;
	KUNIT_EXPECT_EQ(test, xc9080_identify(ctx->xc), 0);
	KUNIT_EXPECT_EQ(test, bus->reads, 5u);

	bus->reads = 0;
	bus->silent = 0;
	bus->wrong = 2;
	KUNIT_EXPECT_EQ(test, xc9080_identify(ctx->xc), 0);
	KUNIT_EXPECT_EQ(test, bus->reads, 4u);

	bus->reads = 0;
	bus->silent = UINT_MAX;
	KUNIT_EXPECT_EQ(test, xc9080_identify(ctx->xc), -ENXIO);
	KUNIT_EXPECT_EQ(test, bus->reads, (unsigned int)XC9080_ID_TRIES);

	bus->reads = 0;
	bus->silent = 0;
	bus->wrong = UINT_MAX;
	KUNIT_EXPECT_EQ(test, xc9080_identify(ctx->xc), -ENODEV);
	KUNIT_EXPECT_EQ(test, ctx->bus->writes, 0u);
}

static struct kunit_case xc9080_test_cases[] = {
	KUNIT_CASE(xc9080_test_enum_index),
	KUNIT_CASE(xc9080_test_set_fmt),
	KUNIT_CASE(xc9080_test_bus),
	KUNIT_CASE(xc9080_test_stream),
	KUNIT_CASE(xc9080_test_stream_error),
	KUNIT_CASE(xc9080_test_identify),
	{}
};

static struct kunit_suite xc9080_test_suite = {
	.name = "metoak-xc9080",
	.init = xc9080_test_init,
	.exit = xc9080_test_exit,
	.test_cases = xc9080_test_cases,
};

kunit_test_suites(&xc9080_test_suite);
