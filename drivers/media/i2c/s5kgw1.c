// SPDX-License-Identifier: GPL-2.0-only
/*
 * Samsung S5KGW1 64 MP image sensor, connected through a 3 trio C-PHY link.
 */

#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/pm_runtime.h>
#include <linux/regulator/consumer.h>
#include <linux/unaligned.h>

#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-fwnode.h>
#include <media/v4l2-subdev.h>

#define S5KGW1_REG_CHIP_ID		0x0000
#define S5KGW1_CHIP_ID			0x0971
#define S5KGW1_REG_STREAM		0x0100
#define S5KGW1_REG_HOLD			0x0104
#define S5KGW1_REG_EXPOSURE		0x0202
#define S5KGW1_REG_GAIN			0x0204
#define S5KGW1_REG_VTS			0x0340
#define S5KGW1_REG_PAGE			0x6028
#define S5KGW1_PAGE_REGS		0x4000

#define S5KGW1_MCLK			24000000
#define S5KGW1_PIXEL_RATE		1920000000ULL
#define S5KGW1_TRIOS			3
#define S5KGW1_VTS_MAX			0xffff
#define S5KGW1_EXPOSURE_MIN		4
#define S5KGW1_EXPOSURE_MARGIN		10
#define S5KGW1_GAIN_MIN			0x20	/* 1x */
#define S5KGW1_GAIN_MAX			0x200	/* 16x */
#define S5KGW1_GAIN_DEFAULT		0x80
#define S5KGW1_NATIVE_WIDTH		9280
#define S5KGW1_NATIVE_HEIGHT		6944
#define S5KGW1_CODE			MEDIA_BUS_FMT_SGRBG10_1X10

struct s5kgw1_reg {
	u16 addr;
	u16 val;
	u32 delay_us;
};

#include "s5kgw1-regs.h"

struct s5kgw1_mode {
	u32 width;
	u32 height;
	u32 hts;
	u32 vts_min;
	u32 vts_def;	/* 30 frames per second */
	const struct s5kgw1_reg *regs;
	u32 num_regs;
};

/* Half the symbol rate of each trio, one entry per mode */
static const s64 s5kgw1_link_freqs[] = {
	528000000,
	600000000,
};

static const struct s5kgw1_mode s5kgw1_modes[] = {
	{
		.width = 2320,
		.height = 1736,
		.hts = 8192,
		.vts_min = 1950,
		.vts_def = 7812,
		.regs = s5kgw1_2320x1736_regs,
		.num_regs = ARRAY_SIZE(s5kgw1_2320x1736_regs),
	}, {
		.width = 4640,
		.height = 3472,
		.hts = 16448,
		.vts_min = 3888,
		.vts_def = 3891,
		.regs = s5kgw1_4640x3472_regs,
		.num_regs = ARRAY_SIZE(s5kgw1_4640x3472_regs),
	},
};

/* In power-up order */
static const char * const s5kgw1_supply_names[] = { "vana", "vdig", "vio" };

struct s5kgw1 {
	struct device *dev;
	struct i2c_client *client;
	struct clk *mclk;
	struct gpio_desc *reset;
	struct regulator_bulk_data supplies[ARRAY_SIZE(s5kgw1_supply_names)];

	struct v4l2_subdev sd;
	struct media_pad pad;
	struct v4l2_ctrl_handler ctrls;
	struct v4l2_ctrl *link_freq;
	struct v4l2_ctrl *hblank;
	struct v4l2_ctrl *vblank;
	struct v4l2_ctrl *exposure;
	const struct s5kgw1_mode *mode;
};

static inline struct s5kgw1 *to_s5kgw1(struct v4l2_subdev *sd)
{
	return container_of(sd, struct s5kgw1, sd);
}

static int s5kgw1_send(struct s5kgw1 *gw1, const u8 *buf, int len)
{
	int ret = i2c_master_send(gw1->client, buf, len);

	if (ret == len)
		return 0;

	dev_err(gw1->dev, "write to 0x%04x failed: %d\n",
		get_unaligned_be16(buf), ret);
	return ret < 0 ? ret : -EIO;
}

static int s5kgw1_write8(struct s5kgw1 *gw1, u16 addr, u8 val)
{
	u8 buf[3] = { addr >> 8, addr & 0xff, val };

	return s5kgw1_send(gw1, buf, sizeof(buf));
}

static int s5kgw1_write16(struct s5kgw1 *gw1, u16 addr, u16 val)
{
	u8 buf[4] = { addr >> 8, addr & 0xff, val >> 8, val & 0xff };

	return s5kgw1_send(gw1, buf, sizeof(buf));
}

static int s5kgw1_write_regs(struct s5kgw1 *gw1, const struct s5kgw1_reg *regs,
			     u32 num)
{
	int ret;
	u32 i;

	for (i = 0; i < num; i++) {
		ret = s5kgw1_write16(gw1, regs[i].addr, regs[i].val);
		if (ret)
			return ret;
		if (regs[i].delay_us)
			fsleep(regs[i].delay_us);
	}

	return 0;
}

static int s5kgw1_identify(struct s5kgw1 *gw1)
{
	u8 addr[2] = { S5KGW1_REG_CHIP_ID >> 8, S5KGW1_REG_CHIP_ID & 0xff };
	u8 val[2];
	struct i2c_msg msgs[] = {
		{ .addr = gw1->client->addr, .len = 2, .buf = addr },
		{ .addr = gw1->client->addr, .flags = I2C_M_RD, .len = 2, .buf = val },
	};
	int ret;

	ret = i2c_transfer(gw1->client->adapter, msgs, ARRAY_SIZE(msgs));
	if (ret != ARRAY_SIZE(msgs))
		return dev_err_probe(gw1->dev, ret < 0 ? ret : -EIO,
				     "cannot read the chip id\n");

	if (get_unaligned_be16(val) != S5KGW1_CHIP_ID)
		return dev_err_probe(gw1->dev, -ENODEV, "unexpected chip id 0x%04x\n",
				     get_unaligned_be16(val));

	dev_info(gw1->dev, "detected S5KGW1 sensor\n");
	return 0;
}

static int s5kgw1_power_on(struct device *dev)
{
	struct s5kgw1 *gw1 = to_s5kgw1(dev_get_drvdata(dev));
	int i, ret;

	gpiod_set_value_cansleep(gw1->reset, 1);
	fsleep(1000);

	ret = clk_prepare_enable(gw1->mclk);
	if (ret)
		return ret;

	for (i = 0; i < ARRAY_SIZE(gw1->supplies); i++) {
		ret = regulator_enable(gw1->supplies[i].consumer);
		if (ret)
			goto err_supplies;
	}
	fsleep(1000);

	gpiod_set_value_cansleep(gw1->reset, 0);
	fsleep(10000);

	return 0;

err_supplies:
	while (i--)
		regulator_disable(gw1->supplies[i].consumer);
	clk_disable_unprepare(gw1->mclk);
	return ret;
}

static int s5kgw1_power_off(struct device *dev)
{
	struct s5kgw1 *gw1 = to_s5kgw1(dev_get_drvdata(dev));

	clk_disable_unprepare(gw1->mclk);
	gpiod_set_value_cansleep(gw1->reset, 1);
	fsleep(1000);
	regulator_bulk_disable(ARRAY_SIZE(gw1->supplies), gw1->supplies);

	return 0;
}

static int s5kgw1_set_ctrl(struct v4l2_ctrl *ctrl)
{
	struct s5kgw1 *gw1 = container_of(ctrl->handler, struct s5kgw1, ctrls);
	int ret, err;
	u16 reg, val = ctrl->val;

	if (ctrl->id == V4L2_CID_VBLANK) {
		s64 max = gw1->mode->height + ctrl->val - S5KGW1_EXPOSURE_MARGIN;

		ret = __v4l2_ctrl_modify_range(gw1->exposure, S5KGW1_EXPOSURE_MIN,
					       max, 1, max);
		if (ret)
			return ret;
	}

	switch (ctrl->id) {
	case V4L2_CID_VBLANK:
		reg = S5KGW1_REG_VTS;
		val = gw1->mode->height + ctrl->val;
		break;
	case V4L2_CID_EXPOSURE:
		reg = S5KGW1_REG_EXPOSURE;
		break;
	case V4L2_CID_ANALOGUE_GAIN:
		reg = S5KGW1_REG_GAIN;
		break;
	default:
		return -EINVAL;
	}

	if (!pm_runtime_get_if_in_use(gw1->dev))
		return 0;

	ret = s5kgw1_write8(gw1, S5KGW1_REG_HOLD, 1);
	if (!ret)
		ret = s5kgw1_write16(gw1, reg, val);
	err = s5kgw1_write8(gw1, S5KGW1_REG_HOLD, 0);

	pm_runtime_put_autosuspend(gw1->dev);

	return ret ?: err;
}

static const struct v4l2_ctrl_ops s5kgw1_ctrl_ops = {
	.s_ctrl = s5kgw1_set_ctrl,
};

static int s5kgw1_start(struct s5kgw1 *gw1)
{
	int ret;

	ret = pm_runtime_resume_and_get(gw1->dev);
	if (ret)
		return ret;

	ret = s5kgw1_write_regs(gw1, s5kgw1_init_regs, ARRAY_SIZE(s5kgw1_init_regs));
	if (!ret)
		ret = s5kgw1_write_regs(gw1, gw1->mode->regs, gw1->mode->num_regs);
	/* The sequences leave another page selected */
	if (!ret)
		ret = s5kgw1_write16(gw1, S5KGW1_REG_PAGE, S5KGW1_PAGE_REGS);
	if (!ret)
		ret = __v4l2_ctrl_handler_setup(&gw1->ctrls);
	if (!ret)
		ret = s5kgw1_write8(gw1, S5KGW1_REG_STREAM, 1);
	if (ret)
		pm_runtime_put_autosuspend(gw1->dev);

	return ret;
}

static void s5kgw1_stop(struct s5kgw1 *gw1)
{
	s5kgw1_write8(gw1, S5KGW1_REG_STREAM, 0);
	fsleep(30000);
	pm_runtime_put_autosuspend(gw1->dev);
}

static int s5kgw1_s_stream(struct v4l2_subdev *sd, int on)
{
	struct s5kgw1 *gw1 = to_s5kgw1(sd);
	struct v4l2_subdev_state *state;
	int ret = 0;

	state = v4l2_subdev_lock_and_get_active_state(sd);
	if (on)
		ret = s5kgw1_start(gw1);
	else
		s5kgw1_stop(gw1);
	v4l2_subdev_unlock_state(state);

	return ret;
}

static int s5kgw1_enum_mbus_code(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state,
				 struct v4l2_subdev_mbus_code_enum *code)
{
	if (code->index)
		return -EINVAL;

	code->code = S5KGW1_CODE;
	return 0;
}

static int s5kgw1_enum_frame_size(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state,
				  struct v4l2_subdev_frame_size_enum *fse)
{
	if (fse->index >= ARRAY_SIZE(s5kgw1_modes) || fse->code != S5KGW1_CODE)
		return -EINVAL;

	fse->min_width = s5kgw1_modes[fse->index].width;
	fse->max_width = fse->min_width;
	fse->min_height = s5kgw1_modes[fse->index].height;
	fse->max_height = fse->min_height;
	return 0;
}

static int s5kgw1_update_mode(struct s5kgw1 *gw1, const struct s5kgw1_mode *mode)
{
	u32 vblank = mode->vts_def - mode->height;
	u32 hblank = mode->hts - mode->width;
	int ret;

	gw1->mode = mode;

	ret = __v4l2_ctrl_s_ctrl(gw1->link_freq, mode - s5kgw1_modes);
	if (!ret)
		ret = __v4l2_ctrl_modify_range(gw1->hblank, hblank, hblank, 1, hblank);
	if (!ret)
		ret = __v4l2_ctrl_modify_range(gw1->vblank, mode->vts_min - mode->height,
					       S5KGW1_VTS_MAX - mode->height, 1, vblank);
	if (!ret)
		ret = __v4l2_ctrl_s_ctrl(gw1->vblank, vblank);

	return ret;
}

static int s5kgw1_set_fmt(struct v4l2_subdev *sd, struct v4l2_subdev_state *state,
			  struct v4l2_subdev_format *fmt)
{
	struct s5kgw1 *gw1 = to_s5kgw1(sd);
	const struct s5kgw1_mode *mode;

	if (fmt->which == V4L2_SUBDEV_FORMAT_ACTIVE && v4l2_subdev_is_streaming(sd))
		return -EBUSY;

	mode = v4l2_find_nearest_size(s5kgw1_modes, ARRAY_SIZE(s5kgw1_modes),
				      width, height, fmt->format.width,
				      fmt->format.height);

	fmt->format.width = mode->width;
	fmt->format.height = mode->height;
	fmt->format.code = S5KGW1_CODE;
	fmt->format.field = V4L2_FIELD_NONE;
	fmt->format.colorspace = V4L2_COLORSPACE_RAW;
	fmt->format.ycbcr_enc = V4L2_YCBCR_ENC_601;
	fmt->format.quantization = V4L2_QUANTIZATION_FULL_RANGE;
	fmt->format.xfer_func = V4L2_XFER_FUNC_NONE;
	*v4l2_subdev_state_get_format(state, 0) = fmt->format;

	if (fmt->which == V4L2_SUBDEV_FORMAT_TRY)
		return 0;

	return s5kgw1_update_mode(gw1, mode);
}

static int s5kgw1_get_selection(struct v4l2_subdev *sd,
				struct v4l2_subdev_state *state,
				struct v4l2_subdev_selection *sel)
{
	switch (sel->target) {
	case V4L2_SEL_TGT_CROP:
	case V4L2_SEL_TGT_CROP_DEFAULT:
	case V4L2_SEL_TGT_CROP_BOUNDS:
	case V4L2_SEL_TGT_NATIVE_SIZE:
		/* Every mode reads the whole array, with binning */
		sel->r.left = 0;
		sel->r.top = 0;
		sel->r.width = S5KGW1_NATIVE_WIDTH;
		sel->r.height = S5KGW1_NATIVE_HEIGHT;
		return 0;
	default:
		return -EINVAL;
	}
}

static int s5kgw1_init_state(struct v4l2_subdev *sd, struct v4l2_subdev_state *state)
{
	struct v4l2_subdev_format fmt = {
		.which = V4L2_SUBDEV_FORMAT_TRY,
		.format = {
			.width = s5kgw1_modes[0].width,
			.height = s5kgw1_modes[0].height,
		},
	};

	return s5kgw1_set_fmt(sd, state, &fmt);
}

static const struct v4l2_subdev_video_ops s5kgw1_video_ops = {
	.s_stream = s5kgw1_s_stream,
};

static const struct v4l2_subdev_pad_ops s5kgw1_pad_ops = {
	.enum_mbus_code = s5kgw1_enum_mbus_code,
	.enum_frame_size = s5kgw1_enum_frame_size,
	.get_fmt = v4l2_subdev_get_fmt,
	.set_fmt = s5kgw1_set_fmt,
	.get_selection = s5kgw1_get_selection,
};

static const struct v4l2_subdev_ops s5kgw1_subdev_ops = {
	.video = &s5kgw1_video_ops,
	.pad = &s5kgw1_pad_ops,
};

static const struct v4l2_subdev_internal_ops s5kgw1_internal_ops = {
	.init_state = s5kgw1_init_state,
};

static int s5kgw1_init_controls(struct s5kgw1 *gw1)
{
	const struct s5kgw1_mode *mode = gw1->mode;
	struct v4l2_ctrl_handler *hdl = &gw1->ctrls;
	struct v4l2_fwnode_device_properties props;
	u32 hblank = mode->hts - mode->width;
	u32 exposure = mode->vts_def - S5KGW1_EXPOSURE_MARGIN;
	int ret;

	ret = v4l2_fwnode_device_parse(gw1->dev, &props);
	if (ret)
		return ret;

	v4l2_ctrl_handler_init(hdl, 8);

	gw1->link_freq = v4l2_ctrl_new_int_menu(hdl, NULL, V4L2_CID_LINK_FREQ,
						ARRAY_SIZE(s5kgw1_link_freqs) - 1, 0,
						s5kgw1_link_freqs);
	if (gw1->link_freq)
		gw1->link_freq->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	v4l2_ctrl_new_std(hdl, NULL, V4L2_CID_PIXEL_RATE, S5KGW1_PIXEL_RATE,
			  S5KGW1_PIXEL_RATE, 1, S5KGW1_PIXEL_RATE);

	gw1->hblank = v4l2_ctrl_new_std(hdl, NULL, V4L2_CID_HBLANK, hblank, hblank,
					1, hblank);
	if (gw1->hblank)
		gw1->hblank->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	gw1->vblank = v4l2_ctrl_new_std(hdl, &s5kgw1_ctrl_ops, V4L2_CID_VBLANK,
					mode->vts_min - mode->height,
					S5KGW1_VTS_MAX - mode->height, 1,
					mode->vts_def - mode->height);
	gw1->exposure = v4l2_ctrl_new_std(hdl, &s5kgw1_ctrl_ops, V4L2_CID_EXPOSURE,
					  S5KGW1_EXPOSURE_MIN, exposure, 1, exposure);
	v4l2_ctrl_new_std(hdl, &s5kgw1_ctrl_ops, V4L2_CID_ANALOGUE_GAIN,
			  S5KGW1_GAIN_MIN, S5KGW1_GAIN_MAX, 1, S5KGW1_GAIN_DEFAULT);
	v4l2_ctrl_new_fwnode_properties(hdl, &s5kgw1_ctrl_ops, &props);

	if (hdl->error) {
		ret = hdl->error;
		v4l2_ctrl_handler_free(hdl);
		return ret;
	}

	gw1->sd.ctrl_handler = hdl;
	return 0;
}

static int s5kgw1_check_endpoint(struct s5kgw1 *gw1)
{
	struct v4l2_fwnode_endpoint vep = { .bus_type = V4L2_MBUS_CSI2_CPHY };
	struct fwnode_handle *ep;
	int ret;

	ep = fwnode_graph_get_next_endpoint(dev_fwnode(gw1->dev), NULL);
	if (!ep)
		return dev_err_probe(gw1->dev, -EINVAL, "no endpoint\n");

	ret = v4l2_fwnode_endpoint_parse(ep, &vep);
	fwnode_handle_put(ep);
	if (ret)
		return dev_err_probe(gw1->dev, ret, "invalid endpoint\n");

	if (vep.bus.mipi_csi2.num_data_lanes != S5KGW1_TRIOS)
		return dev_err_probe(gw1->dev, -EINVAL, "only 3 trios are supported\n");

	return 0;
}

static int s5kgw1_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct s5kgw1 *gw1;
	unsigned long rate;
	int i, ret;

	gw1 = devm_kzalloc(dev, sizeof(*gw1), GFP_KERNEL);
	if (!gw1)
		return -ENOMEM;

	gw1->dev = dev;
	gw1->client = client;
	gw1->mode = &s5kgw1_modes[0];

	ret = s5kgw1_check_endpoint(gw1);
	if (ret)
		return ret;

	gw1->mclk = devm_clk_get(dev, NULL);
	if (IS_ERR(gw1->mclk))
		return dev_err_probe(dev, PTR_ERR(gw1->mclk), "no input clock\n");

	rate = clk_get_rate(gw1->mclk);
	if (rate != S5KGW1_MCLK)
		return dev_err_probe(dev, -EINVAL, "input clock is %lu Hz\n", rate);

	gw1->reset = devm_gpiod_get(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(gw1->reset))
		return dev_err_probe(dev, PTR_ERR(gw1->reset), "no reset gpio\n");

	for (i = 0; i < ARRAY_SIZE(gw1->supplies); i++)
		gw1->supplies[i].supply = s5kgw1_supply_names[i];
	ret = devm_regulator_bulk_get(dev, ARRAY_SIZE(gw1->supplies), gw1->supplies);
	if (ret)
		return dev_err_probe(dev, ret, "cannot get the supplies\n");

	v4l2_i2c_subdev_init(&gw1->sd, client, &s5kgw1_subdev_ops);
	gw1->sd.internal_ops = &s5kgw1_internal_ops;

	ret = s5kgw1_power_on(dev);
	if (ret)
		return dev_err_probe(dev, ret, "cannot power on\n");

	ret = s5kgw1_identify(gw1);
	if (ret)
		goto err_power;

	ret = s5kgw1_init_controls(gw1);
	if (ret)
		goto err_power;

	gw1->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	gw1->sd.entity.function = MEDIA_ENT_F_CAM_SENSOR;
	gw1->pad.flags = MEDIA_PAD_FL_SOURCE;
	ret = media_entity_pads_init(&gw1->sd.entity, 1, &gw1->pad);
	if (ret)
		goto err_ctrls;

	gw1->sd.state_lock = gw1->ctrls.lock;
	ret = v4l2_subdev_init_finalize(&gw1->sd);
	if (ret)
		goto err_entity;

	pm_runtime_set_active(dev);
	pm_runtime_enable(dev);

	ret = v4l2_async_register_subdev_sensor(&gw1->sd);
	if (ret)
		goto err_pm;

	pm_runtime_set_autosuspend_delay(dev, 1000);
	pm_runtime_use_autosuspend(dev);
	pm_runtime_idle(dev);

	return 0;

err_pm:
	pm_runtime_disable(dev);
	pm_runtime_set_suspended(dev);
	v4l2_subdev_cleanup(&gw1->sd);
err_entity:
	media_entity_cleanup(&gw1->sd.entity);
err_ctrls:
	v4l2_ctrl_handler_free(&gw1->ctrls);
err_power:
	s5kgw1_power_off(dev);
	return ret;
}

static void s5kgw1_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct s5kgw1 *gw1 = to_s5kgw1(sd);

	v4l2_async_unregister_subdev(sd);
	v4l2_subdev_cleanup(sd);
	media_entity_cleanup(&sd->entity);
	v4l2_ctrl_handler_free(&gw1->ctrls);

	pm_runtime_dont_use_autosuspend(gw1->dev);
	pm_runtime_disable(gw1->dev);
	if (!pm_runtime_status_suspended(gw1->dev))
		s5kgw1_power_off(gw1->dev);
	pm_runtime_set_suspended(gw1->dev);
}

static DEFINE_RUNTIME_DEV_PM_OPS(s5kgw1_pm_ops, s5kgw1_power_off, s5kgw1_power_on, NULL);

static const struct of_device_id s5kgw1_of_match[] = {
	{ .compatible = "samsung,s5kgw1" },
	{ }
};
MODULE_DEVICE_TABLE(of, s5kgw1_of_match);

static struct i2c_driver s5kgw1_driver = {
	.driver = {
		.name = "s5kgw1",
		.of_match_table = s5kgw1_of_match,
		.pm = pm_ptr(&s5kgw1_pm_ops),
	},
	.probe = s5kgw1_probe,
	.remove = s5kgw1_remove,
};
module_i2c_driver(s5kgw1_driver);

MODULE_DESCRIPTION("Samsung S5KGW1 image sensor driver");
MODULE_LICENSE("GPL");
