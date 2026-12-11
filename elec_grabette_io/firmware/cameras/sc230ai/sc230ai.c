// SPDX-License-Identifier: GPL-2.0
/*
 * SmartSens SC230AI 2 MP MIPI CSI-2 sensor driver, for Raspberry Pi (unicam).
 *
 * Register settings, gain table and sync registers taken from the Rockchip
 * vendor driver (drivers/media/i2c/sc230ai.c, Copyright (C) 2022 Rockchip
 * Electronics Co., Ltd., GPL-2.0). Rewritten on the CCI / subdev-state API.
 *
 * Mode: 1920x1080 RAW10 (SBGGR10), 2 lanes. The Rockchip settings assume a
 * 27 MHz xclk; the D-Robotics module has its own 24 MHz oscillator, so every
 * rate is scaled by 24/27: 330 Mbps/lane, pixel rate 66 MHz, line length
 * 2200 px (33.3 us). Frame length 1200 lines = 25 fps by default, down to
 * 1125 lines = 26.7 fps max.
 */
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/pm_runtime.h>
#include <linux/regulator/consumer.h>
#include <media/v4l2-cci.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-fwnode.h>
#include <media/v4l2-subdev.h>

#define SC230AI_REG_CHIP_ID		CCI_REG16(0x3107)
#define SC230AI_CHIP_ID			0xcb34
#define SC230AI_REG_RESET		CCI_REG8(0x0103)
#define SC230AI_REG_MODE_SELECT		CCI_REG8(0x0100)
#define SC230AI_REG_EXPOSURE		CCI_REG24(0x3e00)	/* half lines, <<4 */
#define SC230AI_REG_DIG_GAIN		CCI_REG8(0x3e06)
#define SC230AI_REG_DIG_FINE_GAIN	CCI_REG8(0x3e07)
#define SC230AI_REG_ANA_GAIN		CCI_REG8(0x3e09)
#define SC230AI_REG_VTS			CCI_REG16(0x320e)
#define SC230AI_REG_FLIP_MIRROR		CCI_REG8(0x3221)
#define SC230AI_REG_TEST_PATTERN	CCI_REG8(0x4501)

#define SC230AI_WIDTH			1920
#define SC230AI_HEIGHT			1080
#define SC230AI_HTS			2200
#define SC230AI_VTS_DEF			1200	/* 25 fps */
#define SC230AI_VTS_MIN			1125	/* 26.7 fps */
#define SC230AI_VTS_MAX			0x7fff
#define SC230AI_EXPOSURE_MIN		1
#define SC230AI_EXPOSURE_OFFSET		5
#define SC230AI_EXPOSURE_DEF		1000
/*
 * External trigger (slave) mode: the sensor starts a frame on each EFSYNC
 * pulse, but only if exposure + readout fit in the trigger period. Measured
 * at 25 Hz: 900 lines follow every pulse, 1000 lines skip one in two.
 */
#define SC230AI_SLAVE_VTS		1124
#define SC230AI_SLAVE_EXPOSURE_MAX	880
#define SC230AI_LINK_FREQ		165000000ULL	/* 330 Mbps/lane */
#define SC230AI_PIXEL_RATE		66000000ULL	/* link*2*2lanes/10 */

/* ANALOGUE_GAIN is the total gain x1000 (analog coarse + digital fine). */
#define SC230AI_GAIN_MIN		1000
#define SC230AI_GAIN_MAX		49600
#define SC230AI_GAIN_DEF		1000

enum { SC230AI_SYNC_NONE, SC230AI_SYNC_MASTER, SC230AI_SYNC_SLAVE };

static const char * const sc230ai_supply_names[] = { "avdd", "dovdd", "dvdd" };
#define SC230AI_NUM_SUPPLIES ARRAY_SIZE(sc230ai_supply_names)

static const s64 sc230ai_link_freq_menu[] = { SC230AI_LINK_FREQ };

static const char * const sc230ai_test_pattern_menu[] = {
	"Disabled", "Colour Bars",
};

static const struct cci_reg_sequence sc230ai_1080p_regs[] = {
	{ CCI_REG8(0x36e9), 0x80 },
	{ CCI_REG8(0x37f9), 0x80 },
	{ CCI_REG8(0x301f), 0x01 },
	{ CCI_REG8(0x320e), 0x05 },
	{ CCI_REG8(0x320f), 0x46 },
	{ CCI_REG8(0x3301), 0x07 },
	{ CCI_REG8(0x3304), 0x50 },
	{ CCI_REG8(0x3306), 0x70 },
	{ CCI_REG8(0x3308), 0x18 },
	{ CCI_REG8(0x3309), 0x68 },
	{ CCI_REG8(0x330a), 0x01 },
	{ CCI_REG8(0x330b), 0x20 },
	{ CCI_REG8(0x3314), 0x15 },
	{ CCI_REG8(0x331e), 0x41 },
	{ CCI_REG8(0x331f), 0x59 },
	{ CCI_REG8(0x3333), 0x10 },
	{ CCI_REG8(0x3334), 0x40 },
	{ CCI_REG8(0x335d), 0x60 },
	{ CCI_REG8(0x335e), 0x06 },
	{ CCI_REG8(0x335f), 0x08 },
	{ CCI_REG8(0x3364), 0x5e },
	{ CCI_REG8(0x337c), 0x02 },
	{ CCI_REG8(0x337d), 0x0a },
	{ CCI_REG8(0x3390), 0x01 },
	{ CCI_REG8(0x3391), 0x0b },
	{ CCI_REG8(0x3392), 0x0f },
	{ CCI_REG8(0x3393), 0x09 },
	{ CCI_REG8(0x3394), 0x0d },
	{ CCI_REG8(0x3395), 0x60 },
	{ CCI_REG8(0x3396), 0x48 },
	{ CCI_REG8(0x3397), 0x49 },
	{ CCI_REG8(0x3398), 0x4b },
	{ CCI_REG8(0x3399), 0x06 },
	{ CCI_REG8(0x339a), 0x0a },
	{ CCI_REG8(0x339b), 0x0d },
	{ CCI_REG8(0x339c), 0x60 },
	{ CCI_REG8(0x33a2), 0x04 },
	{ CCI_REG8(0x33ad), 0x2c },
	{ CCI_REG8(0x33af), 0x40 },
	{ CCI_REG8(0x33b1), 0x80 },
	{ CCI_REG8(0x33b3), 0x40 },
	{ CCI_REG8(0x33b9), 0x0a },
	{ CCI_REG8(0x33f9), 0x78 },
	{ CCI_REG8(0x33fb), 0xa0 },
	{ CCI_REG8(0x33fc), 0x4f },
	{ CCI_REG8(0x33fd), 0x5f },
	{ CCI_REG8(0x349f), 0x03 },
	{ CCI_REG8(0x34a6), 0x4b },
	{ CCI_REG8(0x34a7), 0x5f },
	{ CCI_REG8(0x34a8), 0x30 },
	{ CCI_REG8(0x34a9), 0x20 },
	{ CCI_REG8(0x34aa), 0x01 },
	{ CCI_REG8(0x34ab), 0x28 },
	{ CCI_REG8(0x34ac), 0x01 },
	{ CCI_REG8(0x34ad), 0x58 },
	{ CCI_REG8(0x34f8), 0x7f },
	{ CCI_REG8(0x34f9), 0x10 },
	{ CCI_REG8(0x3630), 0xc0 },
	{ CCI_REG8(0x3632), 0x54 },
	{ CCI_REG8(0x3633), 0x44 },
	{ CCI_REG8(0x363b), 0x20 },
	{ CCI_REG8(0x363c), 0x08 },
	{ CCI_REG8(0x3670), 0x09 },
	{ CCI_REG8(0x3674), 0xb0 },
	{ CCI_REG8(0x3675), 0x80 },
	{ CCI_REG8(0x3676), 0x88 },
	{ CCI_REG8(0x367c), 0x40 },
	{ CCI_REG8(0x367d), 0x49 },
	{ CCI_REG8(0x3690), 0x33 },
	{ CCI_REG8(0x3691), 0x33 },
	{ CCI_REG8(0x3692), 0x43 },
	{ CCI_REG8(0x369c), 0x49 },
	{ CCI_REG8(0x369d), 0x4f },
	{ CCI_REG8(0x36ae), 0x4b },
	{ CCI_REG8(0x36af), 0x4f },
	{ CCI_REG8(0x36b0), 0x87 },
	{ CCI_REG8(0x36b1), 0x9b },
	{ CCI_REG8(0x36b2), 0xb7 },
	{ CCI_REG8(0x36d0), 0x01 },
	{ CCI_REG8(0x3722), 0x97 },
	{ CCI_REG8(0x3724), 0x22 },
	{ CCI_REG8(0x3728), 0x90 },
	{ CCI_REG8(0x3901), 0x02 },
	{ CCI_REG8(0x3902), 0xc5 },
	{ CCI_REG8(0x3904), 0x04 },
	{ CCI_REG8(0x3907), 0x00 },
	{ CCI_REG8(0x3908), 0x41 },
	{ CCI_REG8(0x3909), 0x00 },
	{ CCI_REG8(0x390a), 0x00 },
	{ CCI_REG8(0x3933), 0x84 },
	{ CCI_REG8(0x3934), 0x0a },
	{ CCI_REG8(0x3940), 0x64 },
	{ CCI_REG8(0x3941), 0x00 },
	{ CCI_REG8(0x3942), 0x04 },
	{ CCI_REG8(0x3943), 0x0b },
	{ CCI_REG8(0x3e00), 0x00 },
	{ CCI_REG8(0x3e01), 0x8c },
	{ CCI_REG8(0x3e02), 0x10 },
	{ CCI_REG8(0x440e), 0x02 },
	{ CCI_REG8(0x450d), 0x11 },
	{ CCI_REG8(0x5010), 0x01 },
	{ CCI_REG8(0x5787), 0x08 },
	{ CCI_REG8(0x5788), 0x03 },
	{ CCI_REG8(0x5789), 0x00 },
	{ CCI_REG8(0x578a), 0x10 },
	{ CCI_REG8(0x578b), 0x08 },
	{ CCI_REG8(0x578c), 0x00 },
	{ CCI_REG8(0x5790), 0x08 },
	{ CCI_REG8(0x5791), 0x04 },
	{ CCI_REG8(0x5792), 0x00 },
	{ CCI_REG8(0x5793), 0x10 },
	{ CCI_REG8(0x5794), 0x08 },
	{ CCI_REG8(0x5795), 0x00 },
	{ CCI_REG8(0x5799), 0x06 },
	{ CCI_REG8(0x57ad), 0x00 },
	{ CCI_REG8(0x5ae0), 0xfe },
	{ CCI_REG8(0x5ae1), 0x40 },
	{ CCI_REG8(0x5ae2), 0x3f },
	{ CCI_REG8(0x5ae3), 0x38 },
	{ CCI_REG8(0x5ae4), 0x28 },
	{ CCI_REG8(0x5ae5), 0x3f },
	{ CCI_REG8(0x5ae6), 0x38 },
	{ CCI_REG8(0x5ae7), 0x28 },
	{ CCI_REG8(0x5ae8), 0x3f },
	{ CCI_REG8(0x5ae9), 0x3c },
	{ CCI_REG8(0x5aea), 0x2c },
	{ CCI_REG8(0x5aeb), 0x3f },
	{ CCI_REG8(0x5aec), 0x3c },
	{ CCI_REG8(0x5aed), 0x2c },
	{ CCI_REG8(0x5af4), 0x3f },
	{ CCI_REG8(0x5af5), 0x38 },
	{ CCI_REG8(0x5af6), 0x28 },
	{ CCI_REG8(0x5af7), 0x3f },
	{ CCI_REG8(0x5af8), 0x38 },
	{ CCI_REG8(0x5af9), 0x28 },
	{ CCI_REG8(0x5afa), 0x3f },
	{ CCI_REG8(0x5afb), 0x3c },
	{ CCI_REG8(0x5afc), 0x2c },
	{ CCI_REG8(0x5afd), 0x3f },
	{ CCI_REG8(0x5afe), 0x3c },
	{ CCI_REG8(0x5aff), 0x2c },
	{ CCI_REG8(0x36e9), 0x20 },
	{ CCI_REG8(0x37f9), 0x27 },
};

static const struct cci_reg_sequence sc230ai_sync_master_regs[] = {
	{ CCI_REG8(0x300a), 0x24 },	/* FSYNC pad as output */
	{ CCI_REG8(0x3032), 0xa0 },
	{ CCI_REG8(0x3222), 0x00 },	/* master */
};

/*
 * External trigger on EFSYNC, from the D-Robotics RDK X5 sensor library
 * (x5-libcam-sensor, sc230ai_setting.h). On the RDK stereo module EFSYNC is
 * wired to pin 18 (CAM_IO1) of each FPC; 0x3224 = 0x92 would select the
 * FSYNC pad instead, which is not connected.
 */
static const struct cci_reg_sequence sc230ai_sync_slave_regs[] = {
	{ CCI_REG8(0x3222), 0x00 },
	{ CCI_REG8(0x300a), 0x20 },	/* sync pads as inputs */
	{ CCI_REG8(0x3032), 0x20 },
	{ CCI_REG8(0x3614), 0x01 },
	{ CCI_REG8(0x3230), 0x00 },
	{ CCI_REG8(0x3231), 0x04 },
	{ CCI_REG8(0x3224), 0x82 },	/* trigger on EFSYNC */
	{ CCI_REG8(0x3222), 0x01 },	/* slave mode */
};

struct sc230ai {
	struct v4l2_subdev sd;
	struct media_pad pad;
	struct regmap *regmap;
	struct clk *xclk;
	struct regulator_bulk_data supplies[SC230AI_NUM_SUPPLIES];

	struct v4l2_ctrl_handler ctrl_handler;
	struct v4l2_ctrl *exposure;
	struct v4l2_ctrl *vblank;
	struct v4l2_ctrl *hflip;
	struct v4l2_ctrl *vflip;

	u32 sync_mode;
};

static inline struct sc230ai *to_sc230ai(struct v4l2_subdev *sd)
{
	return container_of(sd, struct sc230ai, sd);
}

/* Total gain (x1000) -> analog coarse, digital coarse, digital fine. */
static void sc230ai_gain_regs(u32 gain, u32 *again, u32 *dgain, u32 *dfine)
{
	gain = clamp_t(u32, gain, SC230AI_GAIN_MIN, SC230AI_GAIN_MAX);
	*dgain = 0;
	if (gain < 2000) {
		*again = 0x00; *dfine = gain * 128 / 1000;
	} else if (gain < 3100) {
		*again = 0x01; *dfine = gain * 128 / 2000;
	} else if (gain < 3100 * 2) {
		*again = 0x40; *dfine = gain * 128 / 3100;
	} else if (gain < 3100 * 4) {
		*again = 0x48; *dfine = gain * 128 / 6200;
	} else if (gain < 3100 * 8) {
		*again = 0x49; *dfine = gain * 128 / 12400;
	} else {
		*again = 0x4b; *dfine = gain * 128 / 24800;
	}
	*dfine = min_t(u32, *dfine, 0xfe);
}

static int sc230ai_set_ctrl(struct v4l2_ctrl *ctrl)
{
	struct sc230ai *s = container_of(ctrl->handler, struct sc230ai,
					 ctrl_handler);
	struct i2c_client *client = v4l2_get_subdevdata(&s->sd);
	u32 again, dgain, dfine;
	int val, ret = 0;

	if (ctrl->id == V4L2_CID_VBLANK) {
		int exp_max = SC230AI_HEIGHT + ctrl->val - SC230AI_EXPOSURE_OFFSET;

		if (s->sync_mode == SC230AI_SYNC_SLAVE)
			exp_max = min(exp_max, SC230AI_SLAVE_EXPOSURE_MAX);

		__v4l2_ctrl_modify_range(s->exposure, s->exposure->minimum,
					 exp_max, s->exposure->step,
					 min(exp_max, SC230AI_EXPOSURE_DEF));
	}

	if (pm_runtime_get_if_in_use(&client->dev) == 0)
		return 0;

	switch (ctrl->id) {
	case V4L2_CID_EXPOSURE:
		val = ctrl->val;
		if (s->sync_mode == SC230AI_SYNC_SLAVE)
			val = min(val, SC230AI_SLAVE_EXPOSURE_MAX);
		cci_write(s->regmap, SC230AI_REG_EXPOSURE, (val * 2) << 4, &ret);
		break;
	case V4L2_CID_ANALOGUE_GAIN:
		sc230ai_gain_regs(ctrl->val, &again, &dgain, &dfine);
		cci_write(s->regmap, SC230AI_REG_ANA_GAIN, again, &ret);
		cci_write(s->regmap, SC230AI_REG_DIG_GAIN, dgain, &ret);
		cci_write(s->regmap, SC230AI_REG_DIG_FINE_GAIN, dfine, &ret);
		break;
	case V4L2_CID_VBLANK:
		/* In slave mode the frame rate comes from the trigger. */
		val = s->sync_mode == SC230AI_SYNC_SLAVE ? SC230AI_SLAVE_VTS :
			SC230AI_HEIGHT + ctrl->val;
		cci_write(s->regmap, SC230AI_REG_VTS, val, &ret);
		break;
	case V4L2_CID_HFLIP:
		cci_update_bits(s->regmap, SC230AI_REG_FLIP_MIRROR, 0x06,
				ctrl->val ? 0x06 : 0, &ret);
		break;
	case V4L2_CID_VFLIP:
		cci_update_bits(s->regmap, SC230AI_REG_FLIP_MIRROR, 0x60,
				ctrl->val ? 0x60 : 0, &ret);
		break;
	case V4L2_CID_TEST_PATTERN:
		cci_update_bits(s->regmap, SC230AI_REG_TEST_PATTERN, BIT(3),
				ctrl->val ? BIT(3) : 0, &ret);
		break;
	default:
		break;
	}

	pm_runtime_put(&client->dev);
	return ret;
}

static const struct v4l2_ctrl_ops sc230ai_ctrl_ops = {
	.s_ctrl = sc230ai_set_ctrl,
};

static int sc230ai_init_controls(struct sc230ai *s)
{
	struct i2c_client *client = v4l2_get_subdevdata(&s->sd);
	struct v4l2_ctrl_handler *hdl = &s->ctrl_handler;
	struct v4l2_fwnode_device_properties props;
	struct v4l2_ctrl *c;
	int ret;

	v4l2_ctrl_handler_init(hdl, 12);

	v4l2_ctrl_new_std(hdl, NULL, V4L2_CID_PIXEL_RATE, SC230AI_PIXEL_RATE,
			  SC230AI_PIXEL_RATE, 1, SC230AI_PIXEL_RATE);
	c = v4l2_ctrl_new_int_menu(hdl, NULL, V4L2_CID_LINK_FREQ, 0, 0,
				   sc230ai_link_freq_menu);
	if (c)
		c->flags |= V4L2_CTRL_FLAG_READ_ONLY;
	c = v4l2_ctrl_new_std(hdl, NULL, V4L2_CID_HBLANK,
			      SC230AI_HTS - SC230AI_WIDTH,
			      SC230AI_HTS - SC230AI_WIDTH, 1,
			      SC230AI_HTS - SC230AI_WIDTH);
	if (c)
		c->flags |= V4L2_CTRL_FLAG_READ_ONLY;
	s->vblank = v4l2_ctrl_new_std(hdl, &sc230ai_ctrl_ops, V4L2_CID_VBLANK,
				      SC230AI_VTS_MIN - SC230AI_HEIGHT,
				      SC230AI_VTS_MAX - SC230AI_HEIGHT, 1,
				      SC230AI_VTS_DEF - SC230AI_HEIGHT);
	s->exposure = v4l2_ctrl_new_std(hdl, &sc230ai_ctrl_ops,
					V4L2_CID_EXPOSURE, SC230AI_EXPOSURE_MIN,
					SC230AI_VTS_DEF - SC230AI_EXPOSURE_OFFSET,
					1, SC230AI_EXPOSURE_DEF);
	v4l2_ctrl_new_std(hdl, &sc230ai_ctrl_ops, V4L2_CID_ANALOGUE_GAIN,
			  SC230AI_GAIN_MIN, SC230AI_GAIN_MAX, 1,
			  SC230AI_GAIN_DEF);
	s->hflip = v4l2_ctrl_new_std(hdl, &sc230ai_ctrl_ops, V4L2_CID_HFLIP,
				     0, 1, 1, 0);
	s->vflip = v4l2_ctrl_new_std(hdl, &sc230ai_ctrl_ops, V4L2_CID_VFLIP,
				     0, 1, 1, 0);
	v4l2_ctrl_new_std_menu_items(hdl, &sc230ai_ctrl_ops,
				     V4L2_CID_TEST_PATTERN,
				     ARRAY_SIZE(sc230ai_test_pattern_menu) - 1,
				     0, 0, sc230ai_test_pattern_menu);

	ret = v4l2_fwnode_device_parse(&client->dev, &props);
	if (!ret)
		v4l2_ctrl_new_fwnode_properties(hdl, &sc230ai_ctrl_ops, &props);

	if (hdl->error) {
		ret = hdl->error;
		v4l2_ctrl_handler_free(hdl);
		return dev_err_probe(&client->dev, ret, "control init failed\n");
	}
	s->sd.ctrl_handler = hdl;
	return 0;
}

static void sc230ai_fill_fmt(struct v4l2_mbus_framefmt *fmt)
{
	fmt->code = MEDIA_BUS_FMT_SBGGR10_1X10;
	fmt->width = SC230AI_WIDTH;
	fmt->height = SC230AI_HEIGHT;
	fmt->field = V4L2_FIELD_NONE;
	fmt->colorspace = V4L2_COLORSPACE_RAW;
	fmt->ycbcr_enc = V4L2_YCBCR_ENC_601;
	fmt->quantization = V4L2_QUANTIZATION_FULL_RANGE;
	fmt->xfer_func = V4L2_XFER_FUNC_NONE;
}

static int sc230ai_enable_streams(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state, u32 pad,
				  u64 streams_mask)
{
	struct sc230ai *s = to_sc230ai(sd);
	struct device *dev = sd->dev;
	int ret;

	ret = pm_runtime_resume_and_get(dev);
	if (ret < 0)
		return ret;

	ret = cci_write(s->regmap, SC230AI_REG_RESET, 0x01, NULL);
	usleep_range(5000, 6000);
	if (!ret)
		ret = cci_multi_reg_write(s->regmap, sc230ai_1080p_regs,
					  ARRAY_SIZE(sc230ai_1080p_regs), NULL);
	if (!ret && s->sync_mode == SC230AI_SYNC_MASTER)
		ret = cci_multi_reg_write(s->regmap, sc230ai_sync_master_regs,
					  ARRAY_SIZE(sc230ai_sync_master_regs),
					  NULL);
	if (!ret && s->sync_mode == SC230AI_SYNC_SLAVE)
		ret = cci_multi_reg_write(s->regmap, sc230ai_sync_slave_regs,
					  ARRAY_SIZE(sc230ai_sync_slave_regs),
					  NULL);
	if (!ret)
		ret = __v4l2_ctrl_handler_setup(sd->ctrl_handler);
	if (!ret)
		ret = cci_write(s->regmap, SC230AI_REG_MODE_SELECT, 0x01, NULL);
	if (ret) {
		dev_err(dev, "failed to start streaming: %d\n", ret);
		pm_runtime_put_autosuspend(dev);
		return ret;
	}

	__v4l2_ctrl_grab(s->hflip, true);
	__v4l2_ctrl_grab(s->vflip, true);
	return 0;
}

static int sc230ai_disable_streams(struct v4l2_subdev *sd,
				   struct v4l2_subdev_state *state, u32 pad,
				   u64 streams_mask)
{
	struct sc230ai *s = to_sc230ai(sd);
	int ret;

	ret = cci_write(s->regmap, SC230AI_REG_MODE_SELECT, 0x00, NULL);
	__v4l2_ctrl_grab(s->hflip, false);
	__v4l2_ctrl_grab(s->vflip, false);
	pm_runtime_put_autosuspend(sd->dev);
	return ret;
}

static int sc230ai_enum_mbus_code(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state,
				  struct v4l2_subdev_mbus_code_enum *code)
{
	if (code->index)
		return -EINVAL;
	code->code = MEDIA_BUS_FMT_SBGGR10_1X10;
	return 0;
}

static int sc230ai_enum_frame_size(struct v4l2_subdev *sd,
				   struct v4l2_subdev_state *state,
				   struct v4l2_subdev_frame_size_enum *fse)
{
	if (fse->index || fse->code != MEDIA_BUS_FMT_SBGGR10_1X10)
		return -EINVAL;
	fse->min_width = fse->max_width = SC230AI_WIDTH;
	fse->min_height = fse->max_height = SC230AI_HEIGHT;
	return 0;
}

static int sc230ai_set_fmt(struct v4l2_subdev *sd,
			   struct v4l2_subdev_state *state,
			   struct v4l2_subdev_format *fmt)
{
	sc230ai_fill_fmt(&fmt->format);
	*v4l2_subdev_state_get_format(state, 0) = fmt->format;
	return 0;
}

static int sc230ai_get_selection(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state,
				 struct v4l2_subdev_selection *sel)
{
	switch (sel->target) {
	case V4L2_SEL_TGT_CROP:
	case V4L2_SEL_TGT_CROP_DEFAULT:
	case V4L2_SEL_TGT_CROP_BOUNDS:
	case V4L2_SEL_TGT_NATIVE_SIZE:
		sel->r.left = 0;
		sel->r.top = 0;
		sel->r.width = SC230AI_WIDTH;
		sel->r.height = SC230AI_HEIGHT;
		return 0;
	}
	return -EINVAL;
}

static int sc230ai_init_state(struct v4l2_subdev *sd,
			      struct v4l2_subdev_state *state)
{
	sc230ai_fill_fmt(v4l2_subdev_state_get_format(state, 0));
	return 0;
}

static const struct v4l2_subdev_video_ops sc230ai_video_ops = {
	.s_stream = v4l2_subdev_s_stream_helper,
};

static const struct v4l2_subdev_pad_ops sc230ai_pad_ops = {
	.enum_mbus_code = sc230ai_enum_mbus_code,
	.get_fmt = v4l2_subdev_get_fmt,
	.set_fmt = sc230ai_set_fmt,
	.get_selection = sc230ai_get_selection,
	.enum_frame_size = sc230ai_enum_frame_size,
	.enable_streams = sc230ai_enable_streams,
	.disable_streams = sc230ai_disable_streams,
};

static const struct v4l2_subdev_ops sc230ai_subdev_ops = {
	.video = &sc230ai_video_ops,
	.pad = &sc230ai_pad_ops,
};

static const struct v4l2_subdev_internal_ops sc230ai_internal_ops = {
	.init_state = sc230ai_init_state,
};

static int sc230ai_power_on(struct device *dev)
{
	struct sc230ai *s = to_sc230ai(dev_get_drvdata(dev));
	int ret;

	ret = regulator_bulk_enable(SC230AI_NUM_SUPPLIES, s->supplies);
	if (ret)
		return ret;
	ret = clk_prepare_enable(s->xclk);
	if (ret) {
		regulator_bulk_disable(SC230AI_NUM_SUPPLIES, s->supplies);
		return ret;
	}
	usleep_range(10000, 12000);	/* module LDOs + sensor reset release */
	return 0;
}

static int sc230ai_power_off(struct device *dev)
{
	struct sc230ai *s = to_sc230ai(dev_get_drvdata(dev));

	clk_disable_unprepare(s->xclk);
	regulator_bulk_disable(SC230AI_NUM_SUPPLIES, s->supplies);
	return 0;
}

static int sc230ai_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct sc230ai *s;
	u64 id;
	unsigned int i;
	int ret;

	s = devm_kzalloc(dev, sizeof(*s), GFP_KERNEL);
	if (!s)
		return -ENOMEM;

	v4l2_i2c_subdev_init(&s->sd, client, &sc230ai_subdev_ops);
	s->sd.internal_ops = &sc230ai_internal_ops;

	s->regmap = devm_cci_regmap_init_i2c(client, 16);
	if (IS_ERR(s->regmap))
		return dev_err_probe(dev, PTR_ERR(s->regmap), "CCI init\n");

	s->xclk = devm_clk_get_optional(dev, NULL);
	if (IS_ERR(s->xclk))
		return dev_err_probe(dev, PTR_ERR(s->xclk), "xclk\n");

	for (i = 0; i < SC230AI_NUM_SUPPLIES; i++)
		s->supplies[i].supply = sc230ai_supply_names[i];
	ret = devm_regulator_bulk_get(dev, SC230AI_NUM_SUPPLIES, s->supplies);
	if (ret)
		return dev_err_probe(dev, ret, "regulators\n");

	of_property_read_u32(dev->of_node, "smartsens,sync-mode", &s->sync_mode);

	ret = sc230ai_power_on(dev);
	if (ret)
		return ret;

	ret = cci_read(s->regmap, SC230AI_REG_CHIP_ID, &id, NULL);
	if (ret || id != SC230AI_CHIP_ID) {
		ret = dev_err_probe(dev, ret ?: -ENODEV,
				    "chip id 0x%llx (expected 0x%x)\n", id,
				    SC230AI_CHIP_ID);
		goto err_power_off;
	}
	dev_info(dev, "SC230AI found, sync mode %u\n", s->sync_mode);

	ret = sc230ai_init_controls(s);
	if (ret)
		goto err_power_off;

	s->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	s->sd.entity.function = MEDIA_ENT_F_CAM_SENSOR;
	s->pad.flags = MEDIA_PAD_FL_SOURCE;
	ret = media_entity_pads_init(&s->sd.entity, 1, &s->pad);
	if (ret)
		goto err_ctrls;

	s->sd.state_lock = s->ctrl_handler.lock;
	ret = v4l2_subdev_init_finalize(&s->sd);
	if (ret)
		goto err_entity;

	pm_runtime_set_active(dev);
	pm_runtime_enable(dev);

	ret = v4l2_async_register_subdev_sensor(&s->sd);
	if (ret)
		goto err_pm;

	pm_runtime_idle(dev);
	pm_runtime_set_autosuspend_delay(dev, 1000);
	pm_runtime_use_autosuspend(dev);
	return 0;

err_pm:
	pm_runtime_disable(dev);
	pm_runtime_set_suspended(dev);
	v4l2_subdev_cleanup(&s->sd);
err_entity:
	media_entity_cleanup(&s->sd.entity);
err_ctrls:
	v4l2_ctrl_handler_free(&s->ctrl_handler);
err_power_off:
	sc230ai_power_off(dev);
	return ret;
}

static void sc230ai_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct sc230ai *s = to_sc230ai(sd);

	v4l2_async_unregister_subdev(sd);
	v4l2_subdev_cleanup(sd);
	media_entity_cleanup(&sd->entity);
	v4l2_ctrl_handler_free(&s->ctrl_handler);
	pm_runtime_disable(&client->dev);
	if (!pm_runtime_status_suspended(&client->dev)) {
		sc230ai_power_off(&client->dev);
		pm_runtime_set_suspended(&client->dev);
	}
}

static const struct of_device_id sc230ai_of_match[] = {
	{ .compatible = "smartsens,sc230ai" },
	{ }
};
MODULE_DEVICE_TABLE(of, sc230ai_of_match);

static const struct dev_pm_ops sc230ai_pm_ops = {
	SET_RUNTIME_PM_OPS(sc230ai_power_off, sc230ai_power_on, NULL)
};

static struct i2c_driver sc230ai_driver = {
	.driver = {
		.name = "sc230ai",
		.of_match_table = sc230ai_of_match,
		.pm = &sc230ai_pm_ops,
	},
	.probe = sc230ai_probe,
	.remove = sc230ai_remove,
};
module_i2c_driver(sc230ai_driver);

MODULE_DESCRIPTION("SmartSens SC230AI sensor driver (Raspberry Pi port)");
MODULE_LICENSE("GPL");
