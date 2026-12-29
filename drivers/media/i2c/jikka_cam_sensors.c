// SPDX-License-Identifier: GPL-2.0
/*
 * JikkaOS Mainline 6.17 Multi-Sensor V4L2 Subdev Driver for Realme X2 Pro (RMX1931)
 * Supports:
 *   - Sony IMX471 (16MP Front, 4-lane D-PHY, cci1_i2c1 @ 0x10)
 *   - Samsung S5K3M5SX (13MP Rear 2x Tele, 4-lane D-PHY, cci1_i2c0 @ 0x2d)
 *   - Samsung S5KGW1 (64MP Rear Main, 3-trio C-PHY, cci0_i2c0 @ 0x10)
 */

#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/pm_runtime.h>
#include <linux/regulator/consumer.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-fwnode.h>
#include <media/v4l2-subdev.h>

#include "jikka_cam_regs.h"

struct jikka_mode {
	u32 width;
	u32 height;
	u32 llp;
	u32 fll;
	u64 pixel_rate;
	s64 link_freq;
	const struct jikka_reg *regs;
	u32 num_regs;
};

struct jikka_sensor_cfg {
	const char *name;
	u16 id_reg;
	u16 chip_id;
	u16 exp_reg;
	u16 gain_reg;
	u16 fll_reg;
	u8 exp_len;  /* 2 bytes */
	u8 gain_len; /* 2 bytes */
	u32 mbus_code;
	const struct jikka_reg *init_regs;
	u32 num_init_regs;
	const struct jikka_mode *modes;
	u32 num_modes;
};

static const struct jikka_mode imx471_modes[] = {
	{
		.width = 2304,
		.height = 1728,
		.llp = 2560,
		.fll = 4250,
		.pixel_rate = 320000000ULL,
		.link_freq = 400000000LL,
		.regs = imx471_mode0_regs,
		.num_regs = ARRAY_SIZE(imx471_mode0_regs),
	},
	{
		.width = 4608,
		.height = 3456,
		.llp = 5120,
		.fll = 3762,
		.pixel_rate = 599040000ULL,
		.link_freq = 748800000LL,
		.regs = imx471_mode1_regs,
		.num_regs = ARRAY_SIZE(imx471_mode1_regs),
	},
};

static const struct jikka_sensor_cfg imx471_cfg = {
	.name = "imx471",
	.id_reg = 0x0016,
	.chip_id = 0x0471,
	.exp_reg = 0x0202,
	.gain_reg = 0x0204,
	.fll_reg = 0x0340,
	.exp_len = 2,
	.gain_len = 2,
	.mbus_code = MEDIA_BUS_FMT_SRGGB10_1X10,
	.init_regs = imx471_init_regs,
	.num_init_regs = ARRAY_SIZE(imx471_init_regs),
	.modes = imx471_modes,
	.num_modes = ARRAY_SIZE(imx471_modes),
};

static const struct jikka_mode s5k3m5sx_modes[] = {
	{
		.width = 2104,
		.height = 1560,
		.llp = 9648,
		.fll = 1663,
		.pixel_rate = 481930000ULL,
		.link_freq = 602400000LL,
		.regs = s5k3m5sx_mode0_regs,
		.num_regs = ARRAY_SIZE(s5k3m5sx_mode0_regs),
	},
	{
		.width = 4208,
		.height = 3120,
		.llp = 4848,
		.fll = 3314,
		.pixel_rate = 578568000ULL,
		.link_freq = 723200000LL,
		.regs = s5k3m5sx_mode1_regs,
		.num_regs = ARRAY_SIZE(s5k3m5sx_mode1_regs),
	},
};

static const struct jikka_sensor_cfg s5k3m5sx_cfg = {
	.name = "s5k3m5sx",
	.id_reg = 0x0000,
	.chip_id = 0x30d5,
	.exp_reg = 0x0202,
	.gain_reg = 0x0204,
	.fll_reg = 0x0340,
	.exp_len = 2,
	.gain_len = 2,
	.mbus_code = MEDIA_BUS_FMT_SGRBG10_1X10,
	.init_regs = s5k3m5sx_init_regs,
	.num_init_regs = ARRAY_SIZE(s5k3m5sx_init_regs),
	.modes = s5k3m5sx_modes,
	.num_modes = ARRAY_SIZE(s5k3m5sx_modes),
};

static const struct jikka_mode s5kgw1_modes[] = {
	{
		.width = 4608,
		.height = 3456,
		.llp = 17824,
		.fll = 3584,
		.pixel_rate = 683316000ULL,
		.link_freq = 854000000LL,
		.regs = s5kgw1_mode0_regs,
		.num_regs = ARRAY_SIZE(s5kgw1_mode0_regs),
	},
	{
		.width = 2304,
		.height = 1296,
		.llp = 16448,
		.fll = 3890,
		.pixel_rate = 652536000ULL,
		.link_freq = 815000000LL,
		.regs = s5kgw1_mode1_regs,
		.num_regs = ARRAY_SIZE(s5kgw1_mode1_regs),
	},
};

static const struct jikka_sensor_cfg s5kgw1_cfg = {
	.name = "s5kgw1",
	.id_reg = 0x0000,
	.chip_id = 0x0971,
	.exp_reg = 0x0202,
	.gain_reg = 0x0204,
	.fll_reg = 0x0340,
	.exp_len = 2,
	.gain_len = 2,
	.mbus_code = MEDIA_BUS_FMT_SGRBG10_1X10,
	.init_regs = s5kgw1_init_regs,
	.num_init_regs = ARRAY_SIZE(s5kgw1_init_regs),
	.modes = s5kgw1_modes,
	.num_modes = ARRAY_SIZE(s5kgw1_modes),
};

static const char *const jikka_supply_names[] = {
	"vio", "vana", "vdig", "vaf", "vcustom1",
};

struct jikka_sensor {
	struct v4l2_subdev sd;
	struct media_pad pad;
	struct i2c_client *client;
	const struct jikka_sensor_cfg *cfg;
	const struct jikka_mode *cur_mode;

	struct clk *xclk;
	struct gpio_desc *reset_gpio;
	struct gpio_desc *enable_gpio;
	struct regulator *supplies[ARRAY_SIZE(jikka_supply_names)];

	struct v4l2_ctrl_handler ctrl_handler;
	struct v4l2_ctrl *link_freq;
	struct v4l2_ctrl *pixel_rate;
	struct v4l2_ctrl *exposure;
	struct v4l2_ctrl *gain;
	s64 link_freq_menu[2];

	struct mutex mutex;
	bool streaming;
};

static inline struct jikka_sensor *to_jikka(struct v4l2_subdev *sd)
{
	return container_of(sd, struct jikka_sensor, sd);
}

static int jikka_read_reg16(struct i2c_client *client, u16 reg, u16 *val)
{
	u8 addr_buf[2] = { reg >> 8, reg & 0xff };
	u8 data_buf[2] = { 0, 0 };
	struct i2c_msg msgs[2] = {
		{ .addr = client->addr, .flags = 0, .len = 2, .buf = addr_buf },
		{ .addr = client->addr, .flags = I2C_M_RD, .len = 2, .buf = data_buf },
	};
	int ret = i2c_transfer(client->adapter, msgs, 2);

	if (ret != 2)
		return ret < 0 ? ret : -EIO;
	*val = ((u16)data_buf[0] << 8) | data_buf[1];
	return 0;
}

static int jikka_write_reg(struct i2c_client *client, u16 reg, u16 val, u8 len)
{
	u8 buf[4];
	struct i2c_msg msg;
	int ret;

	buf[0] = reg >> 8;
	buf[1] = reg & 0xff;
	if (len == 2) {
		buf[2] = val >> 8;
		buf[3] = val & 0xff;
		msg.len = 4;
	} else {
		buf[2] = val & 0xff;
		msg.len = 3;
	}
	msg.addr = client->addr;
	msg.flags = 0;
	msg.buf = buf;

	ret = i2c_transfer(client->adapter, &msg, 1);
	return ret == 1 ? 0 : (ret < 0 ? ret : -EIO);
}

static int jikka_write_regs(struct i2c_client *client,
			    const struct jikka_reg *regs, u32 count)
{
	u32 i;
	int ret;

	for (i = 0; i < count; i++) {
		ret = jikka_write_reg(client, regs[i].addr, regs[i].val, regs[i].len);
		if (ret) {
			dev_err(&client->dev, "reg[%u] 0x%04x=0x%04x failed: %d\n",
				i, regs[i].addr, regs[i].val, ret);
			return ret;
		}
		if (regs[i].delay_ms)
			msleep(regs[i].delay_ms);
	}
	return 0;
}

static int jikka_power_on(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct jikka_sensor *s = to_jikka(sd);
	int i, ret;

	if (s->reset_gpio)
		gpiod_set_value_cansleep(s->reset_gpio, 1);

	for (i = 0; i < ARRAY_SIZE(jikka_supply_names); i++) {
		if (s->supplies[i]) {
			ret = regulator_enable(s->supplies[i]);
			if (ret) {
				dev_err(dev, "enable %s failed: %d\n", jikka_supply_names[i], ret);
				goto err_reg;
			}
		}
	}

	if (s->enable_gpio)
		gpiod_set_value_cansleep(s->enable_gpio, 1);

	usleep_range(2000, 3000);
	if (s->xclk) {
		ret = clk_prepare_enable(s->xclk);
		if (ret)
			goto err_clk;
	}

	usleep_range(5000, 6000);
	if (s->reset_gpio)
		gpiod_set_value_cansleep(s->reset_gpio, 0);
	usleep_range(10000, 12000);
	return 0;

err_clk:
	if (s->enable_gpio)
		gpiod_set_value_cansleep(s->enable_gpio, 0);
	i = ARRAY_SIZE(jikka_supply_names);
err_reg:
	while (--i >= 0)
		if (s->supplies[i])
			regulator_disable(s->supplies[i]);
	return ret;
}

static int jikka_power_off(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct jikka_sensor *s = to_jikka(sd);
	int i;

	if (s->reset_gpio)
		gpiod_set_value_cansleep(s->reset_gpio, 1);
	usleep_range(1000, 2000);
	if (s->xclk)
		clk_disable_unprepare(s->xclk);
	if (s->enable_gpio)
		gpiod_set_value_cansleep(s->enable_gpio, 0);
	for (i = ARRAY_SIZE(jikka_supply_names) - 1; i >= 0; i--)
		if (s->supplies[i])
			regulator_disable(s->supplies[i]);
	return 0;
}

static int jikka_set_ctrl(struct v4l2_ctrl *ctrl)
{
	struct jikka_sensor *s = container_of(ctrl->handler, struct jikka_sensor, ctrl_handler);
	int ret = 0;

	if (!pm_runtime_get_if_in_use(&s->client->dev))
		return 0;

	switch (ctrl->id) {
	case V4L2_CID_EXPOSURE: {
		u32 val = ctrl->val;
		if (!strcmp(s->cfg->name, "s5kgw1")) {
			jikka_write_reg(s->client, 0x6028, 0x4000, 2);
			if (val > s->cur_mode->fll - 16)
				val = s->cur_mode->fll - 16;
		}
		ret = jikka_write_reg(s->client, s->cfg->exp_reg, val, s->cfg->exp_len);
		break;
	}
	case V4L2_CID_ANALOGUE_GAIN:
		if (!strcmp(s->cfg->name, "s5kgw1"))
			jikka_write_reg(s->client, 0x6028, 0x4000, 2);
		ret = jikka_write_reg(s->client, s->cfg->gain_reg, ctrl->val, s->cfg->gain_len);
		break;
	default:
		break;
	}

	pm_runtime_put(&s->client->dev);
	return ret;
}

static const struct v4l2_ctrl_ops jikka_ctrl_ops = {
	.s_ctrl = jikka_set_ctrl,
};

static int jikka_enum_mbus_code(struct v4l2_subdev *sd,
				struct v4l2_subdev_state *sd_state,
				struct v4l2_subdev_mbus_code_enum *code)
{
	struct jikka_sensor *s = to_jikka(sd);

	if (code->index > 0)
		return -EINVAL;
	code->code = s->cfg->mbus_code;
	return 0;
}

static int jikka_enum_frame_size(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *sd_state,
				 struct v4l2_subdev_frame_size_enum *fse)
{
	struct jikka_sensor *s = to_jikka(sd);

	if (fse->index >= s->cfg->num_modes || fse->code != s->cfg->mbus_code)
		return -EINVAL;
	fse->min_width = s->cfg->modes[fse->index].width;
	fse->max_width = fse->min_width;
	fse->min_height = s->cfg->modes[fse->index].height;
	fse->max_height = fse->min_height;
	return 0;
}

static void jikka_fill_fmt(const struct jikka_sensor *s,
			   const struct jikka_mode *m,
			   struct v4l2_mbus_framefmt *fmt)
{
	fmt->width = m->width;
	fmt->height = m->height;
	fmt->code = s->cfg->mbus_code;
	fmt->field = V4L2_FIELD_NONE;
	fmt->colorspace = V4L2_COLORSPACE_RAW;
}

static int jikka_get_pad_format(struct v4l2_subdev *sd,
				struct v4l2_subdev_state *sd_state,
				struct v4l2_subdev_format *fmt)
{
	struct jikka_sensor *s = to_jikka(sd);

	mutex_lock(&s->mutex);
	if (fmt->which == V4L2_SUBDEV_FORMAT_TRY)
		fmt->format = *v4l2_subdev_state_get_format(sd_state, fmt->pad);
	else
		jikka_fill_fmt(s, s->cur_mode, &fmt->format);
	mutex_unlock(&s->mutex);
	return 0;
}

static int jikka_set_pad_format(struct v4l2_subdev *sd,
				struct v4l2_subdev_state *sd_state,
				struct v4l2_subdev_format *fmt)
{
	struct jikka_sensor *s = to_jikka(sd);
	const struct jikka_mode *m;
	u32 mode_idx = 0;

	mutex_lock(&s->mutex);
	m = v4l2_find_nearest_size(s->cfg->modes, s->cfg->num_modes,
				   width, height,
				   fmt->format.width, fmt->format.height);
	mode_idx = m - s->cfg->modes;
	jikka_fill_fmt(s, m, &fmt->format);

	if (fmt->which == V4L2_SUBDEV_FORMAT_TRY) {
		*v4l2_subdev_state_get_format(sd_state, fmt->pad) = fmt->format;
	} else {
		s->cur_mode = m;
		__v4l2_ctrl_s_ctrl(s->link_freq, mode_idx);
		__v4l2_ctrl_s_ctrl_int64(s->pixel_rate, m->pixel_rate);
	}
	mutex_unlock(&s->mutex);
	return 0;
}

static int jikka_set_stream(struct v4l2_subdev *sd, int enable)
{
	struct jikka_sensor *s = to_jikka(sd);
	int ret = 0;

	mutex_lock(&s->mutex);
	if (s->streaming == !!enable) {
		mutex_unlock(&s->mutex);
		return 0;
	}

	if (enable) {
		ret = pm_runtime_resume_and_get(&s->client->dev);
		if (ret < 0)
			goto err_unlock;

		ret = jikka_write_regs(s->client, s->cfg->init_regs, s->cfg->num_init_regs);
		if (ret)
			goto err_rpm;

		if (!strcmp(s->cfg->name, "s5kgw1")) {
			jikka_write_reg(s->client, 0x6028, 0x4000, 2);
			jikka_write_reg(s->client, 0x0344, 0x0020, 2);
			jikka_write_reg(s->client, 0x0346, 0x0000, 2);
			jikka_write_reg(s->client, 0x0348, 0x241f, 2);
			jikka_write_reg(s->client, 0x034a, 0x1b1f, 2);
			jikka_write_reg(s->client, 0x034c, 0x1200, 2);
			jikka_write_reg(s->client, 0x034e, 0x0d80, 2);
			jikka_write_reg(s->client, 0x0101, 0x0003, 1);
			jikka_write_reg(s->client, 0x0702, 0x0000, 2);
			jikka_write_reg(s->client, 0x0704, 0x0000, 2);
			jikka_write_reg(s->client, 0x021e, 0x0000, 2);
			jikka_write_reg(s->client, 0x020e, 0x0100, 2);
			jikka_write_reg(s->client, 0x0340, s->cur_mode->fll, 2);
		} else {
			ret = jikka_write_regs(s->client, s->cur_mode->regs, s->cur_mode->num_regs);
			if (ret)
				goto err_rpm;
		}

		ret = __v4l2_ctrl_handler_setup(&s->ctrl_handler);
		if (ret)
			goto err_rpm;

		ret = jikka_write_reg(s->client, 0x0100, 0x01, 1);
		if (ret)
			goto err_rpm;
		if (!strcmp(s->cfg->name, "s5kgw1")) {
			u16 r100 = 0, r202 = 0, r204 = 0, r20e = 0, r340 = 0, r600 = 0;
			jikka_read_reg16(s->client, 0x0100, &r100);
			jikka_read_reg16(s->client, 0x0202, &r202);
			jikka_read_reg16(s->client, 0x0204, &r204);
			jikka_read_reg16(s->client, 0x020e, &r20e);
			jikka_read_reg16(s->client, 0x0340, &r340);
			jikka_read_reg16(s->client, 0x0600, &r600);
			dev_info(&s->client->dev,
				 "s5kgw1 streamon: 0100=%04x 0202=%04x 0204=%04x 020e=%04x 0340=%04x 0600=%04x\n",
				 r100, r202, r204, r20e, r340, r600);
		}
		s->streaming = true;
	} else {
		jikka_write_reg(s->client, 0x0100, 0x00, 1);
		msleep(30);
		pm_runtime_put(&s->client->dev);
		s->streaming = false;
	}
	mutex_unlock(&s->mutex);
	return 0;

err_rpm:
	pm_runtime_put(&s->client->dev);
err_unlock:
	mutex_unlock(&s->mutex);
	return ret;
}

static const struct v4l2_subdev_video_ops jikka_video_ops = {
	.s_stream = jikka_set_stream,
};

static const struct v4l2_subdev_pad_ops jikka_pad_ops = {
	.enum_mbus_code = jikka_enum_mbus_code,
	.enum_frame_size = jikka_enum_frame_size,
	.get_fmt = jikka_get_pad_format,
	.set_fmt = jikka_set_pad_format,
};

static const struct v4l2_subdev_ops jikka_subdev_ops = {
	.video = &jikka_video_ops,
	.pad = &jikka_pad_ops,
};

static int jikka_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct jikka_sensor *s;
	u16 chip_id = 0;
	int i, ret;

	s = devm_kzalloc(dev, sizeof(*s), GFP_KERNEL);
	if (!s)
		return -ENOMEM;

	s->client = client;
	s->cfg = of_device_get_match_data(dev);
	if (!s->cfg)
		return -EINVAL;
	s->cur_mode = &s->cfg->modes[0];
	mutex_init(&s->mutex);

	s->xclk = devm_clk_get_optional(dev, NULL);
	if (IS_ERR(s->xclk))
		return PTR_ERR(s->xclk);
	if (s->xclk)
		clk_set_rate(s->xclk, 19200000);

	s->reset_gpio = devm_gpiod_get_optional(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(s->reset_gpio))
		return PTR_ERR(s->reset_gpio);

	s->enable_gpio = devm_gpiod_get_optional(dev, "enable", GPIOD_OUT_LOW);
	if (IS_ERR(s->enable_gpio))
		return PTR_ERR(s->enable_gpio);

	for (i = 0; i < ARRAY_SIZE(jikka_supply_names); i++) {
		struct regulator *reg = devm_regulator_get_optional(dev, jikka_supply_names[i]);

		if (IS_ERR(reg)) {
			if (PTR_ERR(reg) == -EPROBE_DEFER)
				return -EPROBE_DEFER;
			s->supplies[i] = NULL;
		} else {
			s->supplies[i] = reg;
		}
	}

	v4l2_i2c_subdev_init(&s->sd, client, &jikka_subdev_ops);
	snprintf(s->sd.name, sizeof(s->sd.name), "%s %d-%04x",
		 s->cfg->name, i2c_adapter_id(client->adapter), client->addr);

	ret = jikka_power_on(dev);
	if (ret)
		return ret;

	ret = jikka_read_reg16(client, s->cfg->id_reg, &chip_id);
	if (ret || chip_id != s->cfg->chip_id) {
		dev_err(dev, "%s chip ID mismatch: got 0x%04x, expected 0x%04x (ret=%d)\n",
			s->cfg->name, chip_id, s->cfg->chip_id, ret);
		jikka_power_off(dev);
		return ret ? ret : -ENODEV;
	}
	dev_info(dev, "%s identified OK (chip_id=0x%04x)\n", s->cfg->name, chip_id);

	for (i = 0; i < s->cfg->num_modes && i < 2; i++)
		s->link_freq_menu[i] = s->cfg->modes[i].link_freq;

	v4l2_ctrl_handler_init(&s->ctrl_handler, 4);
	s->ctrl_handler.lock = &s->mutex;
	s->link_freq = v4l2_ctrl_new_int_menu(&s->ctrl_handler, &jikka_ctrl_ops,
					      V4L2_CID_LINK_FREQ,
					      s->cfg->num_modes - 1, 0,
					      s->link_freq_menu);
	if (s->link_freq)
		s->link_freq->flags |= V4L2_CTRL_FLAG_READ_ONLY;
	s->pixel_rate = v4l2_ctrl_new_std(&s->ctrl_handler, &jikka_ctrl_ops,
					  V4L2_CID_PIXEL_RATE, 1, 2000000000LL, 1,
					  s->cur_mode->pixel_rate);
	s->exposure = v4l2_ctrl_new_std(&s->ctrl_handler, &jikka_ctrl_ops,
					V4L2_CID_EXPOSURE, 4, 4800, 1, 1200);
	s->gain = v4l2_ctrl_new_std(&s->ctrl_handler, &jikka_ctrl_ops,
				    V4L2_CID_ANALOGUE_GAIN, 0, 1024, 1, 128);
	if (s->ctrl_handler.error) {
		ret = s->ctrl_handler.error;
		goto err_ctrl;
	}
	s->sd.ctrl_handler = &s->ctrl_handler;
	s->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	s->sd.entity.function = MEDIA_ENT_F_CAM_SENSOR;
	s->pad.flags = MEDIA_PAD_FL_SOURCE;

	ret = media_entity_pads_init(&s->sd.entity, 1, &s->pad);
	if (ret)
		goto err_ctrl;

	pm_runtime_set_active(dev);
	pm_runtime_enable(dev);

	ret = v4l2_async_register_subdev_sensor(&s->sd);
	if (ret)
		goto err_pm;

	pm_runtime_idle(dev);
	return 0;

err_pm:
	pm_runtime_disable(dev);
	media_entity_cleanup(&s->sd.entity);
err_ctrl:
	v4l2_ctrl_handler_free(&s->ctrl_handler);
	jikka_power_off(dev);
	return ret;
}

static void jikka_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct jikka_sensor *s = to_jikka(sd);

	v4l2_async_unregister_subdev(sd);
	media_entity_cleanup(&sd->entity);
	v4l2_ctrl_handler_free(&s->ctrl_handler);
	pm_runtime_disable(&client->dev);
	if (!pm_runtime_status_suspended(&client->dev))
		jikka_power_off(&client->dev);
	pm_runtime_set_suspended(&client->dev);
	mutex_destroy(&s->mutex);
}

static const struct dev_pm_ops jikka_pm_ops = {
	SET_RUNTIME_PM_OPS(jikka_power_off, jikka_power_on, NULL)
};

static const struct of_device_id jikka_of_match[] = {
	{ .compatible = "sony,imx471", .data = &imx471_cfg },
	{ .compatible = "samsung,s5k3m5sx", .data = &s5k3m5sx_cfg },
	{ .compatible = "samsung,s5kgw1", .data = &s5kgw1_cfg },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, jikka_of_match);

static struct i2c_driver jikka_i2c_driver = {
	.driver = {
		.name = "jikka-cam-sensors",
		.of_match_table = jikka_of_match,
		.pm = &jikka_pm_ops,
	},
	.probe = jikka_probe,
	.remove = jikka_remove,
};
module_i2c_driver(jikka_i2c_driver);

MODULE_DESCRIPTION("JikkaOS Realme X2 Pro Multi-Sensor V4L2 Driver");
MODULE_LICENSE("GPL");
