// SPDX-License-Identifier: GPL-2.0
/*
 * Unit tests of the Simor driver, compiled into mosimor.c (CONFIG_VIDEO_METOAK_STEREO_KUNIT_TEST): the enumerations
 * refuse every index but 0 (the vendor's driver read past its table there), setting a format changes nothing, and
 * the bus and frame interval rkcif asks for before a stream are reported.
 */

#include <kunit/test.h>

static const u32 mosimor_test_bad_index[] = { 1, 9, 10, 11, 255, 1000, U32_MAX };

static void mosimor_test_enum_index(struct kunit *test)
{
	struct v4l2_subdev sd = {};
	struct v4l2_subdev_mbus_code_enum code = {};
	struct v4l2_subdev_frame_size_enum fse = { .code = MOSIMOR_CODE };
	struct v4l2_subdev_frame_interval_enum fie = {
		.code = MOSIMOR_CODE, .width = MOSIMOR_WIDTH, .height = MOSIMOR_HEIGHT,
	};
	unsigned int i;

	KUNIT_EXPECT_EQ(test, mosimor_enum_mbus_code(&sd, NULL, &code), 0);
	KUNIT_EXPECT_EQ(test, code.code, (u32)MOSIMOR_CODE);
	KUNIT_EXPECT_EQ(test, mosimor_enum_frame_size(&sd, NULL, &fse), 0);
	KUNIT_EXPECT_EQ(test, fse.min_width, (u32)MOSIMOR_WIDTH);
	KUNIT_EXPECT_EQ(test, fse.min_height, (u32)MOSIMOR_HEIGHT);
	KUNIT_EXPECT_EQ(test, mosimor_enum_frame_interval(&sd, NULL, &fie), 0);
	KUNIT_EXPECT_EQ(test, fie.interval.denominator, (u32)MOSIMOR_FPS);

	for (i = 0; i < ARRAY_SIZE(mosimor_test_bad_index); i++) {
		code.index = mosimor_test_bad_index[i];
		fse.index = mosimor_test_bad_index[i];
		fie.index = mosimor_test_bad_index[i];
		KUNIT_EXPECT_EQ(test, mosimor_enum_mbus_code(&sd, NULL, &code), -EINVAL);
		KUNIT_EXPECT_EQ(test, mosimor_enum_frame_size(&sd, NULL, &fse), -EINVAL);
		KUNIT_EXPECT_EQ(test, mosimor_enum_frame_interval(&sd, NULL, &fie), -EINVAL);
	}
}

static void mosimor_test_set_fmt(struct kunit *test)
{
	struct v4l2_subdev sd = {};
	struct v4l2_subdev_format fmt = { .which = V4L2_SUBDEV_FORMAT_ACTIVE };

	fmt.format.width = 1080;
	fmt.format.height = 540;
	KUNIT_EXPECT_EQ(test, mosimor_get_fmt(&sd, NULL, &fmt), 0);
	KUNIT_EXPECT_EQ(test, fmt.format.width, (u32)MOSIMOR_WIDTH);
	KUNIT_EXPECT_EQ(test, fmt.format.height, (u32)MOSIMOR_HEIGHT);
	KUNIT_EXPECT_EQ(test, fmt.format.code, (u32)MOSIMOR_CODE);
	fmt.pad = 1;
	KUNIT_EXPECT_EQ(test, mosimor_get_fmt(&sd, NULL, &fmt), -EINVAL);
}

static void mosimor_test_bus(struct kunit *test)
{
	struct mosimor *ms = kunit_kzalloc(test, sizeof(*ms), GFP_KERNEL);
	struct v4l2_subdev_frame_interval fi = {};
	struct v4l2_mbus_config cfg;

	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, ms);
	ms->bus.num_data_lanes = METOAK_LANES;
	KUNIT_EXPECT_EQ(test, mosimor_get_mbus_config(&ms->sd, 0, &cfg), 0);
	KUNIT_EXPECT_EQ(test, (int)cfg.type, (int)V4L2_MBUS_CSI2_DPHY);
	KUNIT_EXPECT_EQ(test, (int)cfg.bus.mipi_csi2.num_data_lanes, METOAK_LANES);
	KUNIT_EXPECT_EQ(test, mosimor_get_mbus_config(&ms->sd, 1, &cfg), -EINVAL);

	KUNIT_EXPECT_EQ(test, mosimor_get_frame_interval(&ms->sd, NULL, &fi), 0);
	KUNIT_EXPECT_EQ(test, fi.interval.numerator, 1u);
	KUNIT_EXPECT_EQ(test, fi.interval.denominator, (u32)MOSIMOR_FPS);
	fi.pad = 1;
	KUNIT_EXPECT_EQ(test, mosimor_get_frame_interval(&ms->sd, NULL, &fi), -EINVAL);
}

static struct kunit_case mosimor_test_cases[] = {
	KUNIT_CASE(mosimor_test_enum_index),
	KUNIT_CASE(mosimor_test_set_fmt),
	KUNIT_CASE(mosimor_test_bus),
	{}
};

static struct kunit_suite mosimor_test_suite = {
	.name = "metoak-mosimor",
	.test_cases = mosimor_test_cases,
};

kunit_test_suites(&mosimor_test_suite);
