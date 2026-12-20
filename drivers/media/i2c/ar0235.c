// SPDX-License-Identifier: GPL-2.0
/* onsemi AR0235CS MIPI CSI-2 driver for the CameVision Ego RV1126B. */

#include <linux/clk.h>
#include <linux/compat.h>
#include <linux/delay.h>
#include <linux/fs.h>
#include <linux/gpio/consumer.h>
#include <linux/mutex.h>
#include <linux/i2c.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/pinctrl/consumer.h>
#include <linux/rtmutex.h>
#include <linux/pm_runtime.h>
#include <linux/property.h>
#include <linux/regulator/consumer.h>
#include <linux/rk-camera-module.h>
#include <linux/version.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-fwnode.h>
#include <media/v4l2-subdev.h>

#define DRIVER_VERSION			KERNEL_VERSION(0, 1, 0)

#define AR0235_REG_CHIP			0x3000
#define AR0235_CHIP_ID			0x1850
#define AR0235_REG_Y_START		0x3002
#define AR0235_REG_X_START		0x3004
#define AR0235_REG_Y_END		0x3006
#define AR0235_REG_X_END		0x3008
#define AR0235_REG_FRAME_LENGTH		0x300a
#define AR0235_REG_EXPOSURE		0x3012
#define AR0235_REG_RESET		0x301a
#define AR0235_REG_ANALOG_GAIN		0x0204
#define AR0235_GAIN_MIN			2
#define AR0235_GAIN_MAX			31
#define AR0235_GAIN_DEF			2
#define AR0235_REG_SERIAL_FORMAT	0x31ae
/*
 * AR0235 keeps the SMIA PLL block. The 0x302a addresses are the AR0234
 * map and do not hold this sensor's live dividers.
 */
#define AR0235_REG_PRE_PLL_CLK_DIV	0x0304
#define AR0235_REG_PLL_MULTIPLIER	0x0306
#define AR0235_REG_OP_SYS_CLK_DIV	0x030a
#define AR0235_REG_CSI_DATA_FORMAT	0x0112
#define AR0235_REG_LINE_LENGTH		0x300c

/* MIPI timing bytes that belong with the divider set above. */
#define AR0235_REG_TIMING_0		0x31b0
#define AR0235_REG_TIMING_1		0x31b2
#define AR0235_REG_TIMING_2		0x31b4
#define AR0235_REG_TIMING_3		0x31b6
#define AR0235_REG_TIMING_4		0x31b8
#define AR0235_REG_TIMING_5		0x31ba
#define AR0235_REG_TIMING_6		0x31bc

#define AR0235_STREAM_BIT		BIT(2)

/* Active array plus the 8 border pixels named in the public sheet. */
#define AR0235_X_START			8
#define AR0235_Y_START			8
#define AR0235_WIDTH			1920
#define AR0235_HEIGHT			1200
#define AR0235_X_END			(AR0235_X_START + AR0235_WIDTH - 1)
#define AR0235_Y_END			(AR0235_Y_START + AR0235_HEIGHT - 1)
/* Full-resolution free-run timing at 24.75 MHz XVCLK. */
#define AR0235_LINE_LENGTH		2304
#define AR0235_FRAME_LENGTH		4870
#define AR0235_FRAME_LENGTH_15		9740
#define AR0235_FRAME_LENGTH_60		2435
#define AR0235_PIXEL_CLOCK		336600000
#define AR0235_MBUS_CODE			MEDIA_BUS_FMT_SGRBG10_1X10

/* Electrical table in AR0235CS/D is measured at 25 MHz. Range is 10–48. */
#define AR0235_XVCLK_HZ			25000000
#define AR0235_LANES			4
#define AR0235_DATA_FORMAT_10BIT	0x0a0a
#define AR0235_SERIAL_MIPI		(2 << 8)
#define AR0235_SERIAL_4LANE		(AR0235_SERIAL_MIPI | AR0235_LANES)

/* 850 Mbps/lane, 4 lanes, 10-bit samples. */
#define AR0235_PIXEL_RATE_MAX		(850000000ULL * AR0235_LANES / 10)

#define AR0235_NAME			"ar0235"

struct ar0235_mode {
	u32 width;
	u32 height;
	struct v4l2_fract max_fps;
	u32 vts_def;
	u32 exp_def;
};

struct ar0235 {
	struct i2c_client	*client;
	struct clk		*xvclk;
	struct gpio_desc	*reset_gpio;
	struct regulator	*dovdd;
	struct regulator	*dvdd;
	struct regulator	*avdd;
	struct v4l2_subdev	subdev;
	struct media_pad	pad;
	struct v4l2_ctrl_handler ctrl_handler;
	struct v4l2_ctrl	*exposure;
	struct v4l2_ctrl	*vblank;
	u32			vts;
	/*
	 * The running kernel is PREEMPT_RT. Its mutex is an rtmutex and
	 * the initializer is rt_mutex_base_init, not __mutex_init.
	 * The tail covers the lockdep map that initializer writes.
	 */
	struct rt_mutex_base	rtmutex;
	unsigned char		rtmutex_tail[192];
	bool			streaming;
	const struct ar0235_mode *cur_mode;
	u32			module_index;
	const char		*module_facing;
	const char		*module_name;
	const char		*len_name;
	u16			chip_id;
	s64			link_freq_menu[1];
	u64			pixel_rate;
};

extern void __mutex_rt_init(struct mutex *lock, const char *name,
			    struct lock_class_key *key);

static void ar0235_lock_init(struct ar0235 *sensor)
{
	static struct lock_class_key key;

	rt_mutex_base_init(&sensor->rtmutex);
	__mutex_rt_init((struct mutex *)&sensor->rtmutex, "ar0235", &key);
}

static void ar0235_lock(struct ar0235 *sensor)
{
	mutex_lock((struct mutex *)&sensor->rtmutex);
}

static void ar0235_unlock(struct ar0235 *sensor)
{
	mutex_unlock((struct mutex *)&sensor->rtmutex);
}

static const struct ar0235_mode ar0235_modes[] = {
	{
		.width = AR0235_WIDTH,
		.height = AR0235_HEIGHT,
		.max_fps = {
			.numerator = 1,
			.denominator = 30,
		},
		.vts_def = AR0235_FRAME_LENGTH,
		.exp_def = 500,
	},
};

static inline struct ar0235 *to_ar0235(struct v4l2_subdev *sd)
{
	return container_of(sd, struct ar0235, subdev);
}

static int ar0235_write16(struct ar0235 *sensor, u16 reg, u16 val)
{
	struct i2c_client *client = sensor->client;
	u8 buf[4] = { reg >> 8, reg & 0xff, val >> 8, val & 0xff };
	int ret;

	ret = i2c_master_send(client, buf, sizeof(buf));
	if (ret == sizeof(buf))
		return 0;
	dev_err(&client->dev, "write 0x%04x failed: %d\n", reg, ret);
	return ret < 0 ? ret : -EIO;
}

static int ar0235_read16(struct ar0235 *sensor, u16 reg, u16 *val)
{
	struct i2c_client *client = sensor->client;
	struct i2c_msg msg[2];
	u8 addr[2] = { reg >> 8, reg & 0xff };
	u8 data[2];
	int ret;

	msg[0].addr = client->addr;
	msg[0].flags = 0;
	msg[0].len = sizeof(addr);
	msg[0].buf = addr;
	msg[1].addr = client->addr;
	msg[1].flags = I2C_M_RD;
	msg[1].len = sizeof(data);
	msg[1].buf = data;

	ret = i2c_transfer(client->adapter, msg, 2);
	if (ret != 2) {
		dev_err(&client->dev, "read 0x%04x failed: %d\n", reg, ret);
		return ret < 0 ? ret : -EIO;
	}
	*val = ((u16)data[0] << 8) | data[1];
	return 0;
}

static int ar0235_select_pins(struct device *dev)
{
	struct pinctrl *pins;
	struct pinctrl_state *state;
	int ret;

	pins = devm_pinctrl_get(dev);
	if (IS_ERR(pins))
		return dev_err_probe(dev, PTR_ERR(pins), "pinctrl\n");
	state = pinctrl_lookup_state(pins, "rockchip,camera_default");
	if (IS_ERR(state))
		return dev_err_probe(dev, PTR_ERR(state), "camera_default\n");
	ret = pinctrl_select_state(pins, state);
	if (ret)
		dev_err(dev, "camera pin state %d\n", ret);
	return ret;
}

static int ar0235_power_on(struct ar0235 *sensor)
{
	struct device *dev = &sensor->client->dev;
	int ret;

	ret = ar0235_select_pins(dev);
	if (ret)
		return ret;

	if (!IS_ERR(sensor->reset_gpio))
		gpiod_set_value_cansleep(sensor->reset_gpio, 1);

	/* AR0235CS/D power-up: 2.8 V, then 1.8 V, then 1.25 V, then EXTCLK. */
	ret = regulator_enable(sensor->avdd);
	if (ret)
		return ret;
	usleep_range(100, 200);
	ret = regulator_enable(sensor->dovdd);
	if (ret)
		goto disable_avdd;
	usleep_range(100, 200);
	ret = regulator_enable(sensor->dvdd);
	if (ret)
		goto disable_dovdd;

	ret = clk_set_rate(sensor->xvclk, AR0235_XVCLK_HZ);
	if (ret) {
		dev_err(dev, "xvclk set rate failed: %d\n", ret);
		goto disable_dvdd;
	}
	ret = clk_prepare_enable(sensor->xvclk);
	if (ret) {
		dev_err(dev, "xvclk enable failed: %d\n", ret);
		goto disable_dvdd;
	}

	/*
	 * The sensor XVCLK gate bits in CRU 0x2000083c are not cleared by
	 * clk_prepare_enable. A 0 in the low half is clock-on. The high half
	 * is the write mask. 0x00f80000 turns those gates on.
	 */
	{
		void __iomem *cru = ioremap(0x20000000, 0x10000);

		if (cru) {
			writel(0x00f80000, cru + 0x83c);
			iounmap(cru);
		}
	}

	if (!IS_ERR(sensor->reset_gpio))
		gpiod_set_value_cansleep(sensor->reset_gpio, 0);
	usleep_range(20000, 25000);
	return 0;

disable_dvdd:
	regulator_disable(sensor->dvdd);
disable_dovdd:
	regulator_disable(sensor->dovdd);
disable_avdd:
	regulator_disable(sensor->avdd);
	return ret;
}

static void ar0235_power_off(struct ar0235 *sensor)
{
	if (!IS_ERR(sensor->reset_gpio))
		gpiod_set_value_cansleep(sensor->reset_gpio, 1);
	clk_disable_unprepare(sensor->xvclk);
	usleep_range(100, 200);
	regulator_disable(sensor->dvdd);
	regulator_disable(sensor->dovdd);
	regulator_disable(sensor->avdd);
}

static int ar0235_read_clock(struct ar0235 *sensor);

static int ar0235_identify(struct ar0235 *sensor)
{
	struct device *dev = &sensor->client->dev;
	u16 id;
	int ret;

	ret = ar0235_read16(sensor, AR0235_REG_CHIP, &id);
	if (ret)
		return ret;
	if (id != AR0235_CHIP_ID) {
		dev_err(dev, "chip version 0x%04x is not AR0235\n", id);
		return -ENODEV;
	}

	sensor->chip_id = id;
	dev_info(dev, "AR0235 chip version 0x%04x at 0x%02x\n",
		 id, sensor->client->addr);
	return ar0235_read_clock(sensor);
}

/*
 * Read the factory SMIA dividers for the receiver's DDR link frequency.
 */
static int ar0235_read_clock(struct ar0235 *sensor)
{
	struct device *dev = &sensor->client->dev;
	u16 pre = 0, mult = 0, op_sys = 0;
	u16 fmt = 0, ser = 0, reset = 0;
	unsigned long xvclk;
	u64 lane_bps;
	int ret = 0;

	ret |= ar0235_read16(sensor, AR0235_REG_PRE_PLL_CLK_DIV, &pre);
	ret |= ar0235_read16(sensor, AR0235_REG_PLL_MULTIPLIER, &mult);
	ret |= ar0235_read16(sensor, AR0235_REG_OP_SYS_CLK_DIV, &op_sys);
	ret |= ar0235_read16(sensor, AR0235_REG_CSI_DATA_FORMAT, &fmt);
	ret |= ar0235_read16(sensor, AR0235_REG_SERIAL_FORMAT, &ser);
	ret |= ar0235_read16(sensor, AR0235_REG_RESET, &reset);
	if (ret) {
		dev_err(dev, "factory clock read failed\n");
		return ret;
	}

	pre = (pre >> 8) & 0x3f;
	mult = (mult >> 8) & 0xff;
	op_sys = op_sys & 0x1f;
	if (!pre || !mult || !op_sys) {
		dev_err(dev, "factory pll pre=%u mult=%u op_sys=%u\n",
			pre, mult, op_sys);
		return -EINVAL;
	}

	xvclk = clk_get_rate(sensor->xvclk);
	if (!xvclk)
		xvclk = AR0235_XVCLK_HZ;

	/*
	 * PLL2 VCO is the lane bit rate. The CSI D-PHY wants half of that
	 * as the link frequency, and the pixel rate is lanes * bit rate / 10.
	 */
	lane_bps = div_u64((u64)xvclk * mult, (u32)pre * op_sys);
	sensor->link_freq_menu[0] = lane_bps / 2;
	sensor->pixel_rate = div_u64(lane_bps * AR0235_LANES, 10);

	dev_info(dev,
		 "factory pll pre=%u mult=%u op_sys=%u fmt=0x%04x ser=0x%04x reset=0x%04x xvclk=%lu link=%lld pixel=%llu\n",
		 pre, mult, op_sys, fmt, ser, reset, xvclk,
		 sensor->link_freq_menu[0], sensor->pixel_rate);
	return 0;
}

static int ar0235_log_clock(struct ar0235 *sensor, const char *tag)
{
	struct device *dev = &sensor->client->dev;
	u16 pre = 0, mult = 0, op_sys = 0;
	u16 timing = 0, line = 0, frame = 0, reset = 0;
	int ret = 0;

	ret |= ar0235_read16(sensor, AR0235_REG_PRE_PLL_CLK_DIV, &pre);
	ret |= ar0235_read16(sensor, AR0235_REG_PLL_MULTIPLIER, &mult);
	ret |= ar0235_read16(sensor, AR0235_REG_OP_SYS_CLK_DIV, &op_sys);
	ret |= ar0235_read16(sensor, AR0235_REG_TIMING_0, &timing);
	ret |= ar0235_read16(sensor, AR0235_REG_LINE_LENGTH, &line);
	ret |= ar0235_read16(sensor, AR0235_REG_FRAME_LENGTH, &frame);
	ret |= ar0235_read16(sensor, AR0235_REG_RESET, &reset);
	if (ret)
		return ret;

	dev_info(dev,
		 "clock %s pre=0x%04x mult=0x%04x op_sys=0x%04x timing=0x%04x line=%u frame=%u reset=0x%04x xvclk=%lu\n",
		 tag, pre, mult, op_sys, timing, line,
		 frame, reset, clk_get_rate(sensor->xvclk));
	return 0;
}

static int ar0235_write_window(struct ar0235 *sensor)
{
	int ret = 0;

	/*
	 * XSHUTDOWN release already reloads the factory defaults.
	 * R0x301A[2] is set later, by the streaming bit.
	 */
	ret |= ar0235_write16(sensor, AR0235_REG_Y_START, AR0235_Y_START);
	ret |= ar0235_write16(sensor, AR0235_REG_X_START, AR0235_X_START);
	ret |= ar0235_write16(sensor, AR0235_REG_Y_END, AR0235_Y_END);
	ret |= ar0235_write16(sensor, AR0235_REG_X_END, AR0235_X_END);
	ret |= ar0235_write16(sensor, AR0235_REG_LINE_LENGTH,
			      AR0235_LINE_LENGTH);
	ret |= ar0235_write16(sensor, AR0235_REG_FRAME_LENGTH,
			      sensor->vts ? sensor->vts : sensor->cur_mode->vts_def);
	ret |= ar0235_write16(sensor, AR0235_REG_CSI_DATA_FORMAT,
			      AR0235_DATA_FORMAT_10BIT);
	ret |= ar0235_write16(sensor, AR0235_REG_SERIAL_FORMAT,
			      AR0235_SERIAL_4LANE);
	return ret;
}

static int ar0235_set_stream_bit(struct ar0235 *sensor, bool on)
{
	u16 val;
	int ret;

	ret = ar0235_read16(sensor, AR0235_REG_RESET, &val);
	if (ret)
		return ret;
	if (on)
		val |= AR0235_STREAM_BIT;
	else
		val &= ~AR0235_STREAM_BIT;
	return ar0235_write16(sensor, AR0235_REG_RESET, val);
}

static int ar0235_start(struct ar0235 *sensor)
{
	int ret;

	ret = ar0235_log_clock(sensor, "standby");
	if (ret)
		return ret;
	ret = ar0235_write_window(sensor);
	if (ret)
		return ret;
	ret = ar0235_log_clock(sensor, "window");
	if (ret)
		return ret;

	ar0235_unlock(sensor);
	ret = v4l2_ctrl_handler_setup(&sensor->ctrl_handler);
	ar0235_lock(sensor);
	if (ret)
		return ret;

	return ar0235_set_stream_bit(sensor, true);
}

static int ar0235_s_stream(struct v4l2_subdev *sd, int on)
{
	struct ar0235 *sensor = to_ar0235(sd);
	struct i2c_client *client = sensor->client;
	int ret = 0;

	ar0235_lock(sensor);
	on = !!on;
	if (on == sensor->streaming)
		goto out;

	if (on) {
		ret = pm_runtime_get_sync(&client->dev);
		if (ret < 0) {
			pm_runtime_put_noidle(&client->dev);
			goto out;
		}
		ret = ar0235_start(sensor);
		if (ret) {
			pm_runtime_put(&client->dev);
			goto out;
		}
	} else {
		ar0235_set_stream_bit(sensor, false);
		pm_runtime_put(&client->dev);
	}
	sensor->streaming = on;
out:
	ar0235_unlock(sensor);
	return ret;
}

static int ar0235_g_frame_interval(struct v4l2_subdev *sd,
				   struct v4l2_subdev_frame_interval *fi)
{
	struct ar0235 *sensor = to_ar0235(sd);

	fi->interval.numerator = (sensor->vts ? sensor->vts : sensor->cur_mode->vts_def) *
				 AR0235_LINE_LENGTH;
	fi->interval.denominator = AR0235_PIXEL_CLOCK;
	return 0;
}

static int ar0235_enum_mbus_code(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *sd_state,
				 struct v4l2_subdev_mbus_code_enum *code)
{
	if (code->index > 0)
		return -EINVAL;
	code->code = AR0235_MBUS_CODE;
	return 0;
}

static int ar0235_enum_frame_sizes(struct v4l2_subdev *sd,
				   struct v4l2_subdev_state *sd_state,
				   struct v4l2_subdev_frame_size_enum *fse)
{
	if (fse->index > 0)
		return -EINVAL;
	if (fse->code != AR0235_MBUS_CODE)
		return -EINVAL;
	fse->min_width = AR0235_WIDTH;
	fse->max_width = AR0235_WIDTH;
	fse->min_height = AR0235_HEIGHT;
	fse->max_height = AR0235_HEIGHT;
	return 0;
}

static void ar0235_fill_fmt(struct v4l2_mbus_framefmt *fmt)
{
	fmt->width = AR0235_WIDTH;
	fmt->height = AR0235_HEIGHT;
	/* Unflipped phase confirmed by reading all four solid-pattern sites. */
	fmt->code = AR0235_MBUS_CODE;
	fmt->field = V4L2_FIELD_NONE;
	fmt->colorspace = V4L2_COLORSPACE_RAW;
	fmt->ycbcr_enc = V4L2_YCBCR_ENC_601;
	fmt->quantization = V4L2_QUANTIZATION_FULL_RANGE;
	fmt->xfer_func = V4L2_XFER_FUNC_NONE;
}

static int ar0235_get_fmt(struct v4l2_subdev *sd,
			  struct v4l2_subdev_state *sd_state,
			  struct v4l2_subdev_format *fmt)
{
	ar0235_fill_fmt(&fmt->format);
	return 0;
}

static int ar0235_set_fmt(struct v4l2_subdev *sd,
			  struct v4l2_subdev_state *sd_state,
			  struct v4l2_subdev_format *fmt)
{
	ar0235_fill_fmt(&fmt->format);
	return 0;
}

static int ar0235_set_ctrl(struct v4l2_ctrl *ctrl)
{
	struct ar0235 *sensor = container_of(ctrl->handler, struct ar0235,
					     ctrl_handler);
	int ret;
	bool powered;

	if (ctrl->id == V4L2_CID_VBLANK) {
		sensor->vts = AR0235_HEIGHT + ctrl->val;
		if (sensor->exposure)
			__v4l2_ctrl_modify_range(sensor->exposure, 1,
						 sensor->vts - 1, 1,
						 min_t(s32, sensor->exposure->val,
						       sensor->vts - 1));
	}

	powered = pm_runtime_get_if_in_use(&sensor->client->dev);
	if (!powered)
		return 0;

	switch (ctrl->id) {
	case V4L2_CID_EXPOSURE:
		ret = ar0235_write16(sensor, AR0235_REG_EXPOSURE, ctrl->val);
		break;
	case V4L2_CID_ANALOGUE_GAIN:
		ret = ar0235_write16(sensor, AR0235_REG_ANALOG_GAIN, ctrl->val);
		break;
	case V4L2_CID_VBLANK:
		ret = ar0235_write16(sensor, AR0235_REG_FRAME_LENGTH, sensor->vts);
		break;
	default:
		ret = -EINVAL;
		break;
	}

	pm_runtime_put(&sensor->client->dev);
	return ret;
}

static const struct v4l2_ctrl_ops ar0235_ctrl_ops = {
	.s_ctrl = ar0235_set_ctrl,
};

static int ar0235_init_controls(struct ar0235 *sensor)
{
	struct v4l2_ctrl_handler *handler = &sensor->ctrl_handler;
	const struct ar0235_mode *mode = sensor->cur_mode;
	int ret;

	ret = v4l2_ctrl_handler_init(handler, 5);
	if (ret)
		return ret;

	if (!sensor->link_freq_menu[0])
		sensor->link_freq_menu[0] = 270000000;
	if (!sensor->pixel_rate)
		sensor->pixel_rate = AR0235_PIXEL_RATE_MAX;

	v4l2_ctrl_new_int_menu(handler, NULL, V4L2_CID_LINK_FREQ,
			       0, 0, sensor->link_freq_menu);
	v4l2_ctrl_new_std(handler, NULL, V4L2_CID_PIXEL_RATE,
			  sensor->pixel_rate, sensor->pixel_rate, 1,
			  sensor->pixel_rate);

	sensor->exposure = v4l2_ctrl_new_std(handler, &ar0235_ctrl_ops,
					     V4L2_CID_EXPOSURE, 1,
					     mode->vts_def - 1, 1,
					     mode->exp_def);
	v4l2_ctrl_new_std(handler, &ar0235_ctrl_ops, V4L2_CID_ANALOGUE_GAIN,
			  AR0235_GAIN_MIN, AR0235_GAIN_MAX, 1, AR0235_GAIN_DEF);
	sensor->vblank = v4l2_ctrl_new_std(handler, &ar0235_ctrl_ops, V4L2_CID_VBLANK,
					   AR0235_FRAME_LENGTH_60 - AR0235_HEIGHT,
					   AR0235_FRAME_LENGTH_15 - AR0235_HEIGHT, 1,
					   mode->vts_def - AR0235_HEIGHT);

	if (handler->error) {
		ret = handler->error;
		v4l2_ctrl_handler_free(handler);
		return ret;
	}
	sensor->subdev.ctrl_handler = handler;
	return 0;
}

static void ar0235_get_module_inf(struct ar0235 *sensor,
				  struct rkmodule_inf *inf)
{
	memset(inf, 0, sizeof(*inf));
	strscpy(inf->base.sensor, AR0235_NAME, sizeof(inf->base.sensor));
	strscpy(inf->base.module, sensor->module_name,
		sizeof(inf->base.module));
	strscpy(inf->base.lens, sensor->len_name, sizeof(inf->base.lens));
}

static long ar0235_ioctl(struct v4l2_subdev *sd, unsigned int cmd, void *arg)
{
	struct ar0235 *sensor = to_ar0235(sd);
	u32 stream;
	int ret;

	switch (cmd) {
	case RKMODULE_GET_MODULE_INFO:
		ar0235_get_module_inf(sensor, arg);
		return 0;
	case RKMODULE_SET_QUICK_STREAM:
		stream = *(u32 *)arg;
		ret = ar0235_set_stream_bit(sensor, !!stream);
		return ret;
	default:
		return -ENOIOCTLCMD;
	}
}

#ifdef CONFIG_COMPAT
static long ar0235_compat_ioctl32(struct v4l2_subdev *sd, unsigned int cmd,
				  unsigned long arg)
{
	void __user *up = compat_ptr(arg);
	struct rkmodule_inf *inf;
	u32 stream;
	long ret;

	switch (cmd) {
	case RKMODULE_GET_MODULE_INFO:
		inf = kzalloc(sizeof(*inf), GFP_KERNEL);
		if (!inf)
			return -ENOMEM;
		ret = ar0235_ioctl(sd, cmd, inf);
		if (!ret && copy_to_user(up, inf, sizeof(*inf)))
			ret = -EFAULT;
		kfree(inf);
		return ret;
	case RKMODULE_SET_QUICK_STREAM:
		if (copy_from_user(&stream, up, sizeof(stream)))
			return -EFAULT;
		return ar0235_ioctl(sd, cmd, &stream);
	default:
		return -ENOIOCTLCMD;
	}
}
#endif

static int ar0235_runtime_resume(struct device *dev)
{
	struct i2c_client *client = to_i2c_client(dev);
	struct v4l2_subdev *sd = i2c_get_clientdata(client);

	return ar0235_power_on(to_ar0235(sd));
}

static int ar0235_runtime_suspend(struct device *dev)
{
	struct i2c_client *client = to_i2c_client(dev);
	struct v4l2_subdev *sd = i2c_get_clientdata(client);

	ar0235_power_off(to_ar0235(sd));
	return 0;
}

static const struct dev_pm_ops ar0235_pm_ops = {
	SET_RUNTIME_PM_OPS(ar0235_runtime_suspend, ar0235_runtime_resume, NULL)
};

#ifdef CONFIG_VIDEO_V4L2_SUBDEV_API
static int ar0235_open(struct v4l2_subdev *sd, struct v4l2_subdev_fh *fh)
{
	struct v4l2_mbus_framefmt *try_fmt =
		v4l2_subdev_get_try_format(sd, fh->state, 0);

	ar0235_fill_fmt(try_fmt);
	return 0;
}
#endif

static const struct v4l2_subdev_core_ops ar0235_core_ops = {
	.ioctl = ar0235_ioctl,
#ifdef CONFIG_COMPAT
	.compat_ioctl32 = ar0235_compat_ioctl32,
#endif
};

static const struct v4l2_subdev_video_ops ar0235_video_ops = {
	.s_stream = ar0235_s_stream,
	.g_frame_interval = ar0235_g_frame_interval,
};

static int ar0235_g_mbus_config(struct v4l2_subdev *sd, unsigned int pad,
				struct v4l2_mbus_config *cfg)
{
	cfg->type = V4L2_MBUS_CSI2_DPHY;
	cfg->bus.mipi_csi2.num_data_lanes = AR0235_LANES;
	return 0;
}

static const struct v4l2_subdev_pad_ops ar0235_pad_ops = {
	.enum_mbus_code = ar0235_enum_mbus_code,
	.enum_frame_size = ar0235_enum_frame_sizes,
	.get_fmt = ar0235_get_fmt,
	.set_fmt = ar0235_set_fmt,
	.get_mbus_config = ar0235_g_mbus_config,
};

static const struct v4l2_subdev_ops ar0235_subdev_ops = {
	.core = &ar0235_core_ops,
	.video = &ar0235_video_ops,
	.pad = &ar0235_pad_ops,
};

#ifdef CONFIG_VIDEO_V4L2_SUBDEV_API
static const struct v4l2_subdev_internal_ops ar0235_internal_ops = {
	.open = ar0235_open,
};
#endif

static int ar0235_check_lanes(struct device *dev)
{
	struct fwnode_handle *ep;
	struct v4l2_fwnode_endpoint bus = {
		.bus_type = V4L2_MBUS_CSI2_DPHY,
	};
	int ret;

	ep = fwnode_graph_get_next_endpoint(dev_fwnode(dev), NULL);
	if (!ep)
		return -EINVAL;
	ret = v4l2_fwnode_endpoint_alloc_parse(ep, &bus);
	fwnode_handle_put(ep);
	if (ret)
		return ret;
	if (bus.bus.mipi_csi2.num_data_lanes != AR0235_LANES) {
		dev_err(dev, "AR0235 board has %u lanes, endpoint has %u\n",
			AR0235_LANES, bus.bus.mipi_csi2.num_data_lanes);
		ret = -EINVAL;
	}
	v4l2_fwnode_endpoint_free(&bus);
	return ret;
}

static void ar0235_step(const char *msg)
{
	struct file *file;
	loff_t pos = 0;

	file = filp_open("/userdata/ar0235-step",
			 O_WRONLY | O_CREAT | O_APPEND | O_SYNC, 0644);
	if (IS_ERR(file))
		return;
	kernel_write(file, msg, strlen(msg), &pos);
	kernel_write(file, "\n", 1, &pos);
	filp_close(file, NULL);
}

/*
 * The receiver drops the sensor from its waiting list in a late init
 * call, before this module can probe. The descriptor is still on the
 * master list, with the fwnode match cleared. Put that match back.
 * Offsets are the running 6.1.141-rt52 image.
 */
struct ar0235_link {
	struct ar0235_link *next, *prev;
};

static void ar0235_requeue(struct ar0235 *sensor, struct device *dev)
{
	static struct mutex *const list_lock = (void *)0xffffffc008d93358;
	const char *which = sensor->module_index ? "csi2-dphy3" : "csi2-dphy0";
	struct device *phy;
	void *sd, *nf, *asd;
	struct ar0235_link *master, *waiting, *node, *prev;

	phy = bus_find_device_by_name(&platform_bus_type, NULL, which);
	if (!phy) {
		dev_err(dev, "no %s\n", which);
		return;
	}
	sd = *(void **)((char *)phy + 120);
	put_device(phy);
	if (!sd)
		return;
	nf = *(void **)((char *)sd + 296);
	if (!nf || !*(void **)((char *)sd + 152))
		return;
	master = (void *)((char *)nf + 32);
	if (!master->next || master->next == master)
		return;
	asd = (char *)master->next - 32;
	node = (void *)((char *)asd + 16);
	waiting = (void *)((char *)nf + 48);
	mutex_lock(list_lock);
	*(u32 *)asd = 1;
	if (!(node->next && node->next != node)) {
		prev = waiting->prev;
		node->next = waiting;
		node->prev = prev;
		prev->next = node;
		waiting->prev = node;
		dev_info(dev, "requeued %s\n", which);
	}
	mutex_unlock(list_lock);
}

static int ar0235_probe(struct i2c_client *client,
			const struct i2c_device_id *id)
{
	struct device *dev = &client->dev;
	struct ar0235 *sensor;
	struct v4l2_subdev *sd;
	char facing[2] = { 0 };
	int ret;

	(void)id;

	sensor = devm_kzalloc(dev, sizeof(*sensor), GFP_KERNEL);
	if (!sensor)
		return -ENOMEM;

	/*
	 * dev_fwnode() is the kernel's own lookup. Reading dev->of_node
	 * here would use this module's struct device layout.
	 */
	ret = fwnode_property_read_u32(dev_fwnode(dev),
				       RKMODULE_CAMERA_MODULE_INDEX,
				       &sensor->module_index);
	ret |= fwnode_property_read_string(dev_fwnode(dev),
					   RKMODULE_CAMERA_MODULE_FACING,
					   &sensor->module_facing);
	ret |= fwnode_property_read_string(dev_fwnode(dev),
					   RKMODULE_CAMERA_MODULE_NAME,
					   &sensor->module_name);
	ret |= fwnode_property_read_string(dev_fwnode(dev),
					   RKMODULE_CAMERA_LENS_NAME,
					   &sensor->len_name);
	if (ret) {
		dev_err(dev, "camera module properties missing\n");
		return -EINVAL;
	}

	ret = ar0235_check_lanes(dev);
	if (ret)
		return ret;

	sensor->client = client;
	sensor->cur_mode = &ar0235_modes[0];
	sensor->vts = sensor->cur_mode->vts_def;
	sensor->xvclk = devm_clk_get(dev, "xvclk");
	if (IS_ERR(sensor->xvclk))
		return dev_err_probe(dev, PTR_ERR(sensor->xvclk), "xvclk\n");

	sensor->reset_gpio = devm_gpiod_get(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(sensor->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(sensor->reset_gpio),
				     "reset-gpios\n");

	sensor->dovdd = devm_regulator_get(dev, "dovdd");
	if (IS_ERR(sensor->dovdd))
		return PTR_ERR(sensor->dovdd);
	sensor->dvdd = devm_regulator_get(dev, "dvdd");
	if (IS_ERR(sensor->dvdd))
		return PTR_ERR(sensor->dvdd);
	sensor->avdd = devm_regulator_get(dev, "avdd");
	if (IS_ERR(sensor->avdd))
		return PTR_ERR(sensor->avdd);

	ar0235_lock_init(sensor);
	sd = &sensor->subdev;
	v4l2_i2c_subdev_init(sd, client, &ar0235_subdev_ops);
	ret = ar0235_power_on(sensor);
	if (ret)
		goto err_mutex;
	ret = ar0235_identify(sensor);
	if (ret)
		goto err_off;
	ret = ar0235_init_controls(sensor);
	if (ret)
		goto err_off;

#ifdef CONFIG_VIDEO_V4L2_SUBDEV_API
	sd->internal_ops = &ar0235_internal_ops;
	sd->flags |= V4L2_SUBDEV_FL_HAS_DEVNODE | V4L2_SUBDEV_FL_HAS_EVENTS;
#endif
	sensor->pad.flags = MEDIA_PAD_FL_SOURCE;
	sd->entity.function = MEDIA_ENT_F_CAM_SENSOR;
	ret = media_entity_pads_init(&sd->entity, 1, &sensor->pad);
	if (ret)
		goto err_power;

	facing[0] = strcmp(sensor->module_facing, "back") == 0 ? 'b' : 'f';
	snprintf(sd->name, sizeof(sd->name), "m%02d_%s_%s %s",
		 sensor->module_index, facing, AR0235_NAME, dev_name(sd->dev));
	sd->entity.name = sd->name;

	ar0235_step("before-register");
	ar0235_requeue(sensor, dev);
	ret = v4l2_async_register_subdev_sensor(sd);
	ar0235_step(ret ? "register-failed" : "after-register");
	if (ret)
		goto err_entity;

	pm_runtime_set_active(dev);
	pm_runtime_enable(dev);
	pm_runtime_idle(dev);
	return 0;

err_entity:
	media_entity_cleanup(&sd->entity);
err_power:
	ar0235_power_off(sensor);
	v4l2_ctrl_handler_free(&sensor->ctrl_handler);
	return ret;
err_off:
	ar0235_power_off(sensor);
err_mutex:
	/* RT mutex has no destroy. */
	return ret;
}

static void ar0235_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct ar0235 *sensor = to_ar0235(sd);

	v4l2_async_unregister_subdev(sd);
	media_entity_cleanup(&sd->entity);
	v4l2_ctrl_handler_free(&sensor->ctrl_handler);
	/* RT mutex has no destroy. */
	pm_runtime_disable(&client->dev);
	if (!pm_runtime_status_suspended(&client->dev))
		ar0235_power_off(sensor);
	pm_runtime_set_suspended(&client->dev);
}

static const struct of_device_id ar0235_of_match[] = {
	{ .compatible = "onsemi,ar0235" },
	{ },
};
MODULE_DEVICE_TABLE(of, ar0235_of_match);

static const struct i2c_device_id ar0235_id[] = {
	{ "onsemi,ar0235", 0 },
	{ },
};
MODULE_DEVICE_TABLE(i2c, ar0235_id);

static struct i2c_driver ar0235_i2c_driver = {
	.driver = {
		.name = AR0235_NAME,
		.pm = &ar0235_pm_ops,
		.of_match_table = ar0235_of_match,
	},
	.probe = ar0235_probe,
	.remove = ar0235_remove,
	.id_table = ar0235_id,
};

module_i2c_driver(ar0235_i2c_driver);

MODULE_DESCRIPTION("onsemi AR0235 MIPI CSI-2 sensor driver");
MODULE_LICENSE("GPL");
