// SPDX-License-Identifier: GPL-2.0-only
/*
 * Mainline Linux 6.17 Oplus/Realme SuperVOOC (50W) STM8S MCU + DA9313 +
 * TI BQ28Z610 2S Dual-Cell Fuel Gauge Driver for Realme X2 Pro (RMX1931/samurai)
 *
 * - Owns /sys/class/power_supply/battery backed by the real BQ28Z610@55 2S gauge
 *   (true 0-100% SOC, cell voltage, current, battery NTC temp, cycle count)
 * - Exports RealmeParts/Framework sysfs: cool_down, mmi_charging_enable, voocchg_ing
 * - Implements STM8S 2-wire GPIO protocol (clock=tlmm92, data=tlmm93, reset=tlmm131,
 *   switch1=tlmm59) + DA9313@68 2:1 charge pump with PC-USB protection,
 *   thermal/SOC throttling (12C-43C, <=90%), and 25s watchdog.
 */

#include <linux/delay.h>
#include <linux/fs.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/interrupt.h>
#include <linux/jiffies.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/netdevice.h>
#include <linux/of.h>
#include <linux/power_supply.h>
#include <linux/workqueue.h>
#include <net/net_namespace.h>

#define VOOC_NOTIFY_FAST_PRESENT		0x52
#define VOOC_NOTIFY_LOW_TEMP_FULL		0x53
#define VOOC_NOTIFY_FAST_ABSENT			0x54
#define VOOC_NOTIFY_ALLOW_READING_IIC		0x58
#define VOOC_NOTIFY_BAD_CONNECTED		0x59
#define VOOC_NOTIFY_NORMAL_TEMP_FULL		0x5a
#define VOOC_NOTIFY_TEMP_OVER			0x5c
#define VOOC_NOTIFY_BTB_TEMP_OVER		0x5d
#define VOOC_NOTIFY_ADAPTER_MODEL_FACTORY	0x5e

#define DA9313_I2C_ADDR				0x68
#define DA9313_REG04				0x04
#define DA9313_PVC_MODE_AUTO			BIT(1)

#define BQ28Z610_I2C_ADDR			0x55
#define BQ28Z610_REG_TEMP			0x06
#define BQ28Z610_REG_VOLT			0x08
#define BQ28Z610_REG_RM				0x10
#define BQ28Z610_REG_FCC			0x12
#define BQ28Z610_REG_AI				0x14
#define BQ28Z610_REG_CC				0x2a
#define BQ28Z610_REG_SOC			0x2c

#define VOOC_LOW_TEMP_TENTH_C			120	/* 12.0 C */
#define VOOC_HIGH_TEMP_TENTH_C			430	/* 43.0 C */
#define VOOC_LOW_SOC				1
#define VOOC_HIGH_SOC				90

#define VOOC_WATCHDOG_MS			25000
#define VOOC_HANDSHAKE_TIMEOUT_MS		6000

struct oplus_svooc {
	struct i2c_client *client;
	struct device *dev;
	struct power_supply *batt_psy;

	struct gpio_desc *switch1_gpio;
	struct gpio_desc *reset_gpio;
	struct gpio_desc *clock_gpio;
	struct gpio_desc *data_gpio;
	int data_irq;

	struct mutex lock;
	struct delayed_work poll_work;
	struct delayed_work wdt_work;
	struct delayed_work handshake_work;

	/* Cached real BQ28Z610 2S gauge telemetry */
	int batt_soc;		/* 0..100 % */
	int batt_volt_uv;	/* per-cell uV (pack_mv / 2 * 1000) */
	int batt_curr_ua;	/* uA */
	int batt_temp_tc;	/* 0.1 C */
	int batt_rm_uah;	/* remaining uAh (2x single-cell equivalent) */
	int batt_fcc_uah;	/* full charge uAh (2x single-cell equivalent) */
	int batt_cc;		/* cycle count */

	/* RealmeParts compat knobs */
	int cool_down;
	int mmi_charging_enable;

	/* SuperVOOC state */
	bool vooc_enabled;
	bool usb_online_prev;
	bool probe_attempted;
	bool switch_active;
	bool fastchg_started;
	bool fastchg_ing;
	bool expect_adapter_model;
	bool first_handshake_done;
	u8 adapter_model;
	int last_ret_info;
	int last_cmd;
};

static int bq28z610_read_u16(struct oplus_svooc *v, u8 reg, u16 *out)
{
	struct i2c_adapter *adap = v->client->adapter;
	u8 buf[2] = { 0, 0 };
	struct i2c_msg msgs[2] = {
		{ .addr = BQ28Z610_I2C_ADDR, .flags = 0, .len = 1, .buf = &reg },
		{ .addr = BQ28Z610_I2C_ADDR, .flags = I2C_M_RD, .len = 2, .buf = buf },
	};

	if (i2c_transfer(adap, msgs, 2) != 2)
		return -EIO;
	*out = (u16)buf[0] | ((u16)buf[1] << 8);
	return 0;
}

static bool bq28z610_refresh_locked(struct oplus_svooc *v)
{
	u16 temp_k = 0, volt = 0, rm = 0, fcc = 0, ai = 0, cc = 0, soc = 0;
	int prev_soc = v->batt_soc;

	if (bq28z610_read_u16(v, BQ28Z610_REG_SOC, &soc) == 0 && soc <= 100)
		v->batt_soc = soc;
	if (bq28z610_read_u16(v, BQ28Z610_REG_VOLT, &volt) == 0 && volt > 5000)
		v->batt_volt_uv = ((int)volt / 2) * 1000;
	if (bq28z610_read_u16(v, BQ28Z610_REG_TEMP, &temp_k) == 0 && temp_k > 2000)
		v->batt_temp_tc = (int)temp_k - 2731;
	if (bq28z610_read_u16(v, BQ28Z610_REG_AI, &ai) == 0)
		v->batt_curr_ua = -(int)(s16)ai * 1000;
	if (bq28z610_read_u16(v, BQ28Z610_REG_RM, &rm) == 0)
		v->batt_rm_uah = (int)rm * 2000;
	if (bq28z610_read_u16(v, BQ28Z610_REG_FCC, &fcc) == 0 && fcc > 0)
		v->batt_fcc_uah = (int)fcc * 2000;
	if (bq28z610_read_u16(v, BQ28Z610_REG_CC, &cc) == 0)
		v->batt_cc = cc;

	return v->batt_soc != prev_soc;
}

static void vooc_set_clock_active(struct oplus_svooc *v)
{
	gpiod_direction_output(v->clock_gpio, 0);
}

static void vooc_set_clock_sleep(struct oplus_svooc *v)
{
	gpiod_direction_output(v->clock_gpio, 1);
}

static void vooc_set_data_input(struct oplus_svooc *v)
{
	gpiod_direction_input(v->data_gpio);
}

static void vooc_set_data_sleep(struct oplus_svooc *v)
{
	gpiod_direction_output(v->data_gpio, 0);
}

static void vooc_set_switch_mode(struct oplus_svooc *v, bool vooc_mode)
{
	gpiod_direction_output(v->switch1_gpio, vooc_mode ? 1 : 0);
	v->switch_active = vooc_mode;
}

static void vooc_reset_active(struct oplus_svooc *v)
{
	vooc_set_switch_mode(v, false);
	gpiod_direction_output(v->reset_gpio, 0);
	usleep_range(5000, 6000);
	gpiod_set_value_cansleep(v->reset_gpio, 1);
	usleep_range(10000, 11000);
	gpiod_set_value_cansleep(v->reset_gpio, 0);
	usleep_range(2500, 3000);
}

static void vooc_reset_sleep(struct oplus_svooc *v)
{
	vooc_set_switch_mode(v, false);
	gpiod_direction_output(v->reset_gpio, 0);
	usleep_range(10000, 11000);
	gpiod_set_value_cansleep(v->reset_gpio, 1);
	usleep_range(10000, 11000);
	gpiod_set_value_cansleep(v->reset_gpio, 0);
	usleep_range(1000, 1500);
}

static int vooc_read_bit(struct oplus_svooc *v)
{
	vooc_set_clock_active(v);
	usleep_range(1000, 1100);
	vooc_set_clock_sleep(v);
	usleep_range(19000, 19500);
	return gpiod_get_value_cansleep(v->data_gpio) ? 1 : 0;
}

static void vooc_reply_4bits(struct oplus_svooc *v, int ret_info)
{
	int bits[4];
	int i;

	bits[0] = (ret_info >> 2) & 1;
	bits[1] = (ret_info >> 1) & 1;
	bits[2] = ret_info & 1;
	bits[3] = 0; /* device_type = 0 (STM8S) */

	gpiod_direction_output(v->data_gpio, bits[0]);
	for (i = 0; i < 4; i++) {
		gpiod_set_value_cansleep(v->data_gpio, bits[i]);
		vooc_set_clock_active(v);
		usleep_range(1000, 1100);
		vooc_set_clock_sleep(v);
		usleep_range(19000, 19500);
	}
	vooc_set_data_input(v);
}

static void da9313_init_auto_mode(struct oplus_svooc *v)
{
	struct i2c_adapter *adap = v->client->adapter;
	u8 reg = DA9313_REG04;
	u8 val = 0;
	u8 wbuf[2];
	struct i2c_msg msgs[2] = {
		{ .addr = DA9313_I2C_ADDR, .flags = 0, .len = 1, .buf = &reg },
		{ .addr = DA9313_I2C_ADDR, .flags = I2C_M_RD, .len = 1, .buf = &val },
	};

	if (i2c_transfer(adap, msgs, 2) != 2)
		return;

	/* Never clear bit 0 (hardware requirement in oplus_da9313.c) */
	val |= (DA9313_PVC_MODE_AUTO | 0x01);
	wbuf[0] = DA9313_REG04;
	wbuf[1] = val;
	msgs[0].len = 2;
	msgs[0].buf = wbuf;
	if (i2c_transfer(adap, &msgs[0], 1) == 1)
		dev_info(v->dev, "da9313@68 REG04=0x%02x (PVC_MODE_AUTO)\n", val);
}

static bool vooc_is_usb_online(void)
{
	struct power_supply *psy;
	union power_supply_propval val;
	bool online = false;

	psy = power_supply_get_by_name("tcpm-source-psy-c440000.spmi:pmic@2:typec@1500");
	if (psy) {
		if (power_supply_get_property(psy, POWER_SUPPLY_PROP_ONLINE, &val) == 0)
			online = (val.intval != 0);
		power_supply_put(psy);
	}
	return online;
}

static bool vooc_is_pc_usb_active(void)
{
	struct net_device *ndev;
	struct file *f;
	char buf[32] = { 0 };
	loff_t pos = 0;
	bool configured = false;

	ndev = dev_get_by_name(&init_net, "usb0");
	if (ndev) {
		configured = netif_carrier_ok(ndev);
		dev_put(ndev);
		if (configured)
			return true;
	}

	f = filp_open("/sys/class/udc/a600000.dwc3/state", O_RDONLY, 0);
	if (!IS_ERR(f)) {
		if (kernel_read(f, buf, sizeof(buf) - 1, &pos) > 0 &&
		    !strncmp(buf, "configured", 10))
			configured = true;
		filp_close(f, NULL);
	}
	return configured;
}

static int vooc_compute_current_step(int temp, int soc)
{
	int step;

	if (temp < VOOC_LOW_TEMP_TENTH_C || temp >= VOOC_HIGH_TEMP_TENTH_C || soc > VOOC_HIGH_SOC)
		return 0x07; /* disable adapter output */

	if (temp < 375)
		step = 0x06; /* 5A / 50W */
	else if (temp < 390)
		step = 0x05; /* 4.5A */
	else if (temp < 405)
		step = 0x04; /* 4A */
	else if (temp < 420)
		step = 0x03; /* 3A */
	else
		step = 0x02; /* 2A */

	if (soc > 85 && step > 0x03)
		step = 0x03;
	else if (soc > 75 && step > 0x05)
		step = 0x05;

	return step;
}

static void vooc_stop_fastchg_locked(struct oplus_svooc *v, const char *reason)
{
	bool was_ing = v->fastchg_ing;

	if (v->fastchg_started || v->fastchg_ing || v->switch_active)
		dev_info(v->dev, "SuperVOOC stop (%s)\n", reason);

	v->fastchg_started = false;
	v->fastchg_ing = false;
	v->expect_adapter_model = false;
	v->adapter_model = 0;
	vooc_set_switch_mode(v, false);
	vooc_reset_sleep(v);
	vooc_set_clock_sleep(v);
	vooc_set_data_sleep(v);
	cancel_delayed_work(&v->wdt_work);
	cancel_delayed_work(&v->handshake_work);
	if (was_ing && v->batt_psy)
		power_supply_changed(v->batt_psy);
}

static void vooc_wdt_work_fn(struct work_struct *work)
{
	struct oplus_svooc *v = container_of(to_delayed_work(work),
					     struct oplus_svooc, wdt_work);

	mutex_lock(&v->lock);
	if (v->fastchg_started || v->fastchg_ing)
		vooc_stop_fastchg_locked(v, "watchdog timeout");
	mutex_unlock(&v->lock);
}

static void vooc_handshake_timeout_fn(struct work_struct *work)
{
	struct oplus_svooc *v = container_of(to_delayed_work(work),
					     struct oplus_svooc, handshake_work);

	mutex_lock(&v->lock);
	if (v->switch_active && !v->fastchg_started)
		vooc_stop_fastchg_locked(v, "non-VOOC charger timeout");
	mutex_unlock(&v->lock);
}

static irqreturn_t vooc_data_irq_thread(int irq, void *dev_id)
{
	struct oplus_svooc *v = dev_id;
	int i, data = 0, ret_info = 0x02;
	int temp, soc;
	bool need_stop = false;
	bool notify_psy = false;
	const char *stop_reason = NULL;

	usleep_range(2000, 2200);
	if (!gpiod_get_value_cansleep(v->data_gpio))
		return IRQ_HANDLED;

	mutex_lock(&v->lock);
	if (!v->switch_active && !v->fastchg_started) {
		mutex_unlock(&v->lock);
		return IRQ_HANDLED;
	}

	disable_irq_nosync(v->data_irq);

	for (i = 0; i < 7; i++) {
		int bit = vooc_read_bit(v);
		data |= bit << (6 - i);
		if (i == 2 && data != 0x50 && !v->expect_adapter_model) {
			dev_warn(v->dev, "VOOC data prefix err: 0x%02x\n", data);
			if (v->fastchg_started)
				vooc_stop_fastchg_locked(v, "data prefix error");
			enable_irq(v->data_irq);
			mutex_unlock(&v->lock);
			return IRQ_HANDLED;
		}
	}

	v->last_cmd = data;
	temp = v->batt_temp_tc;
	soc = v->batt_soc;

	if (v->expect_adapter_model) {
		v->adapter_model = data;
		v->expect_adapter_model = false;
		dev_info(v->dev, "SuperVOOC adapter model: 0x%02x\n", data);
		if (data == 0x0f || data == 0x1f || data == 0x3f || data == 0x7f) {
			need_stop = true;
			stop_reason = "invalid adapter model";
		}
		ret_info = 0x02;
	} else if (data == VOOC_NOTIFY_FAST_PRESENT) {
		cancel_delayed_work(&v->handshake_work);
		if (temp >= VOOC_LOW_TEMP_TENTH_C && temp < VOOC_HIGH_TEMP_TENTH_C &&
		    soc >= VOOC_LOW_SOC && soc <= VOOC_HIGH_SOC) {
			v->fastchg_started = true;
			mod_delayed_work(system_wq, &v->wdt_work,
					 msecs_to_jiffies(VOOC_WATCHDOG_MS));
			dev_info(v->dev, "SuperVOOC FAST_PRESENT (temp=%d soc=%d)\n",
				 temp, soc);
			ret_info = v->first_handshake_done ? 0x02 : 0x01;
			v->first_handshake_done = true;
		} else {
			dev_info(v->dev, "SuperVOOC blocked by safety (temp=%d soc=%d)\n",
				 temp, soc);
			need_stop = true;
			stop_reason = "temp/soc out of range";
			ret_info = 0x02;
		}
	} else if (data == VOOC_NOTIFY_ADAPTER_MODEL_FACTORY) {
		v->expect_adapter_model = true;
		ret_info = 0x02;
	} else if (data == VOOC_NOTIFY_ALLOW_READING_IIC) {
		/* STM8S releases I2C bus here: read fresh BQ28Z610 telemetry */
		bq28z610_refresh_locked(v);
		temp = v->batt_temp_tc;
		soc = v->batt_soc;
		if (!v->fastchg_ing)
			notify_psy = true;
		v->fastchg_ing = true;
		mod_delayed_work(system_wq, &v->wdt_work,
				 msecs_to_jiffies(VOOC_WATCHDOG_MS));
		ret_info = vooc_compute_current_step(temp, soc);
		v->last_ret_info = ret_info;
		dev_info(v->dev, "SuperVOOC ACTIVE: temp=%d soc=%d volt=%duV curr=%duA step=0x%x model=0x%02x\n",
			 temp, soc, v->batt_volt_uv, v->batt_curr_ua, ret_info, v->adapter_model);
	} else if (data == VOOC_NOTIFY_NORMAL_TEMP_FULL) {
		need_stop = true;
		stop_reason = "normal temp full";
	} else if (data == VOOC_NOTIFY_LOW_TEMP_FULL) {
		need_stop = true;
		stop_reason = "low temp full";
	} else if (data == VOOC_NOTIFY_BAD_CONNECTED) {
		need_stop = true;
		stop_reason = "bad connected";
	} else if (data == VOOC_NOTIFY_TEMP_OVER || data == VOOC_NOTIFY_BTB_TEMP_OVER) {
		need_stop = true;
		stop_reason = "temp over";
	} else if (data == VOOC_NOTIFY_FAST_ABSENT) {
		need_stop = true;
		stop_reason = "fast absent";
	} else {
		ret_info = 0x02;
	}

	vooc_reply_4bits(v, ret_info);

	if (need_stop)
		vooc_stop_fastchg_locked(v, stop_reason);

	enable_irq(v->data_irq);
	mutex_unlock(&v->lock);

	if (notify_psy && v->batt_psy)
		power_supply_changed(v->batt_psy);
	return IRQ_HANDLED;
}

static void vooc_start_probe_locked(struct oplus_svooc *v)
{
	int temp = v->batt_temp_tc;
	int soc = v->batt_soc;

	if (temp < VOOC_LOW_TEMP_TENTH_C || temp >= VOOC_HIGH_TEMP_TENTH_C ||
	    soc < VOOC_LOW_SOC || soc > VOOC_HIGH_SOC) {
		dev_dbg(v->dev, "Skip VOOC probe: temp=%d soc=%d\n", temp, soc);
		return;
	}

	dev_info(v->dev, "Wall charger detected (temp=%d soc=%d) -> probing STM8S SuperVOOC\n",
		 temp, soc);
	da9313_init_auto_mode(v);
	vooc_set_data_input(v);
	vooc_set_clock_sleep(v);
	vooc_reset_active(v);
	vooc_set_switch_mode(v, true);
	mod_delayed_work(system_wq, &v->handshake_work,
			 msecs_to_jiffies(VOOC_HANDSHAKE_TIMEOUT_MS));
}

static void vooc_poll_work_fn(struct work_struct *work)
{
	struct oplus_svooc *v = container_of(to_delayed_work(work),
					     struct oplus_svooc, poll_work);
	bool online = vooc_is_usb_online();
	bool pc_usb = vooc_is_pc_usb_active();
	bool changed = false;

	mutex_lock(&v->lock);
	/* Only read BQ28Z610 on I2C when STM8S is NOT holding the I2C bus */
	if (!v->fastchg_started)
		changed |= bq28z610_refresh_locked(v);

	if (online != v->usb_online_prev)
		changed = true;

	if (!online) {
		if (v->usb_online_prev || v->fastchg_started || v->switch_active)
			vooc_stop_fastchg_locked(v, "USB unplugged");
		v->probe_attempted = false;
	} else if (v->vooc_enabled && !v->fastchg_started && !v->switch_active &&
		   !v->probe_attempted) {
		if (pc_usb) {
			/* Connected to PC host (usb0 NCM active): never flip switch1 */
			v->probe_attempted = true;
		} else if (v->usb_online_prev) {
			/* Online for >= 3s with no PC USB host -> wall charger */
			v->probe_attempted = true;
			vooc_start_probe_locked(v);
		}
	}
	v->usb_online_prev = online;
	mutex_unlock(&v->lock);

	if (changed && v->batt_psy)
		power_supply_changed(v->batt_psy);

	schedule_delayed_work(&v->poll_work, msecs_to_jiffies(3000));
}

/* /sys/class/power_supply/battery properties backed by BQ28Z610 */
static enum power_supply_property batt_props[] = {
	POWER_SUPPLY_PROP_STATUS,
	POWER_SUPPLY_PROP_PRESENT,
	POWER_SUPPLY_PROP_TECHNOLOGY,
	POWER_SUPPLY_PROP_HEALTH,
	POWER_SUPPLY_PROP_CAPACITY,
	POWER_SUPPLY_PROP_VOLTAGE_NOW,
	POWER_SUPPLY_PROP_VOLTAGE_MAX_DESIGN,
	POWER_SUPPLY_PROP_VOLTAGE_MIN_DESIGN,
	POWER_SUPPLY_PROP_CURRENT_NOW,
	POWER_SUPPLY_PROP_TEMP,
	POWER_SUPPLY_PROP_CHARGE_NOW,
	POWER_SUPPLY_PROP_CHARGE_FULL,
	POWER_SUPPLY_PROP_CHARGE_FULL_DESIGN,
	POWER_SUPPLY_PROP_CYCLE_COUNT,
};

static int batt_get_prop(struct power_supply *psy,
			 enum power_supply_property psp,
			 union power_supply_propval *val)
{
	struct oplus_svooc *v = power_supply_get_drvdata(psy);
	bool online = vooc_is_usb_online();

	switch (psp) {
	case POWER_SUPPLY_PROP_STATUS:
		if (v->fastchg_ing || (online && v->batt_soc < 100))
			val->intval = POWER_SUPPLY_STATUS_CHARGING;
		else if (online && v->batt_soc >= 100)
			val->intval = POWER_SUPPLY_STATUS_FULL;
		else
			val->intval = POWER_SUPPLY_STATUS_DISCHARGING;
		return 0;
	case POWER_SUPPLY_PROP_PRESENT:
		val->intval = 1;
		return 0;
	case POWER_SUPPLY_PROP_TECHNOLOGY:
		val->intval = POWER_SUPPLY_TECHNOLOGY_LION;
		return 0;
	case POWER_SUPPLY_PROP_HEALTH:
		if (v->batt_temp_tc >= 450)
			val->intval = POWER_SUPPLY_HEALTH_OVERHEAT;
		else if (v->batt_temp_tc <= 0)
			val->intval = POWER_SUPPLY_HEALTH_COLD;
		else
			val->intval = POWER_SUPPLY_HEALTH_GOOD;
		return 0;
	case POWER_SUPPLY_PROP_CAPACITY:
		val->intval = v->batt_soc;
		return 0;
	case POWER_SUPPLY_PROP_VOLTAGE_NOW:
		val->intval = v->batt_volt_uv;
		return 0;
	case POWER_SUPPLY_PROP_VOLTAGE_MAX_DESIGN:
		val->intval = 4430000;
		return 0;
	case POWER_SUPPLY_PROP_VOLTAGE_MIN_DESIGN:
		val->intval = 3400000;
		return 0;
	case POWER_SUPPLY_PROP_CURRENT_NOW:
		val->intval = v->batt_curr_ua;
		return 0;
	case POWER_SUPPLY_PROP_TEMP:
		val->intval = v->batt_temp_tc;
		return 0;
	case POWER_SUPPLY_PROP_CHARGE_NOW:
		val->intval = v->batt_rm_uah;
		return 0;
	case POWER_SUPPLY_PROP_CHARGE_FULL:
		val->intval = v->batt_fcc_uah;
		return 0;
	case POWER_SUPPLY_PROP_CHARGE_FULL_DESIGN:
		val->intval = 4000000;
		return 0;
	case POWER_SUPPLY_PROP_CYCLE_COUNT:
		val->intval = v->batt_cc;
		return 0;
	default:
		return -EINVAL;
	}
}

static ssize_t cool_down_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct power_supply *psy = dev_get_drvdata(dev);
	struct oplus_svooc *v = power_supply_get_drvdata(psy);

	return sysfs_emit(buf, "%d\n", v->cool_down);
}

static ssize_t cool_down_store(struct device *dev, struct device_attribute *attr,
			       const char *buf, size_t count)
{
	struct power_supply *psy = dev_get_drvdata(dev);
	struct oplus_svooc *v = power_supply_get_drvdata(psy);
	int val;

	if (kstrtoint(buf, 0, &val))
		return -EINVAL;
	v->cool_down = val;
	return count;
}
static DEVICE_ATTR_RW(cool_down);

static ssize_t mmi_charging_enable_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct power_supply *psy = dev_get_drvdata(dev);
	struct oplus_svooc *v = power_supply_get_drvdata(psy);

	return sysfs_emit(buf, "%d\n", v->mmi_charging_enable);
}

static ssize_t mmi_charging_enable_store(struct device *dev, struct device_attribute *attr,
					 const char *buf, size_t count)
{
	struct power_supply *psy = dev_get_drvdata(dev);
	struct oplus_svooc *v = power_supply_get_drvdata(psy);
	int val;

	if (kstrtoint(buf, 0, &val))
		return -EINVAL;
	v->mmi_charging_enable = val ? 1 : 0;
	return count;
}
static DEVICE_ATTR_RW(mmi_charging_enable);

static ssize_t voocchg_ing_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct power_supply *psy = dev_get_drvdata(dev);
	struct oplus_svooc *v = power_supply_get_drvdata(psy);

	return sysfs_emit(buf, "%d\n", v->fastchg_ing ? 1 : 0);
}
static DEVICE_ATTR_RO(voocchg_ing);

static struct attribute *batt_extra_attrs[] = {
	&dev_attr_cool_down.attr,
	&dev_attr_mmi_charging_enable.attr,
	&dev_attr_voocchg_ing.attr,
	NULL,
};
ATTRIBUTE_GROUPS(batt_extra);

static const struct power_supply_desc batt_psy_desc = {
	.name = "battery",
	.type = POWER_SUPPLY_TYPE_BATTERY,
	.properties = batt_props,
	.num_properties = ARRAY_SIZE(batt_props),
	.get_property = batt_get_prop,
};

static ssize_t vooc_status_show(struct device *dev, struct device_attribute *attr,
				char *buf)
{
	struct oplus_svooc *v = dev_get_drvdata(dev);

	return sysfs_emit(buf,
			  "enabled=%d online=%d pc_usb=%d switch=%d started=%d active=%d model=0x%02x step=0x%x last_cmd=0x%02x soc=%d%% volt=%duV temp=%d.%dC\n",
			  v->vooc_enabled, vooc_is_usb_online(), vooc_is_pc_usb_active(),
			  v->switch_active, v->fastchg_started, v->fastchg_ing,
			  v->adapter_model, v->last_ret_info, v->last_cmd,
			  v->batt_soc, v->batt_volt_uv,
			  v->batt_temp_tc / 10, abs(v->batt_temp_tc % 10));
}
static DEVICE_ATTR_RO(vooc_status);

static ssize_t vooc_enable_show(struct device *dev, struct device_attribute *attr,
				char *buf)
{
	struct oplus_svooc *v = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%d\n", v->vooc_enabled ? 1 : 0);
}

static ssize_t vooc_enable_store(struct device *dev, struct device_attribute *attr,
				 const char *buf, size_t count)
{
	struct oplus_svooc *v = dev_get_drvdata(dev);
	int val;

	if (kstrtoint(buf, 0, &val))
		return -EINVAL;

	mutex_lock(&v->lock);
	v->vooc_enabled = (val != 0);
	if (!v->vooc_enabled)
		vooc_stop_fastchg_locked(v, "disabled via sysfs");
	else
		v->probe_attempted = false;
	mutex_unlock(&v->lock);
	return count;
}
static DEVICE_ATTR_RW(vooc_enable);

static struct attribute *vooc_attrs[] = {
	&dev_attr_vooc_status.attr,
	&dev_attr_vooc_enable.attr,
	NULL,
};
ATTRIBUTE_GROUPS(vooc);

static int oplus_svooc_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct power_supply_config psy_cfg = {};
	struct oplus_svooc *v;
	int ret;

	v = devm_kzalloc(dev, sizeof(*v), GFP_KERNEL);
	if (!v)
		return -ENOMEM;

	v->client = client;
	v->dev = dev;
	v->vooc_enabled = true;
	v->mmi_charging_enable = 1;
	v->batt_soc = 50;
	v->batt_volt_uv = 4000000;
	v->batt_temp_tc = 250;
	v->batt_fcc_uah = 4000000;
	mutex_init(&v->lock);
	i2c_set_clientdata(client, v);

	v->switch1_gpio = devm_gpiod_get(dev, "switch1", GPIOD_OUT_LOW);
	if (IS_ERR(v->switch1_gpio))
		return dev_err_probe(dev, PTR_ERR(v->switch1_gpio), "switch1-gpios\n");

	v->reset_gpio = devm_gpiod_get(dev, "reset", GPIOD_OUT_LOW);
	if (IS_ERR(v->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(v->reset_gpio), "reset-gpios\n");

	v->clock_gpio = devm_gpiod_get(dev, "clock", GPIOD_OUT_HIGH);
	if (IS_ERR(v->clock_gpio))
		return dev_err_probe(dev, PTR_ERR(v->clock_gpio), "clock-gpios\n");

	v->data_gpio = devm_gpiod_get(dev, "data", GPIOD_IN);
	if (IS_ERR(v->data_gpio))
		return dev_err_probe(dev, PTR_ERR(v->data_gpio), "data-gpios\n");

	v->data_irq = gpiod_to_irq(v->data_gpio);
	if (v->data_irq < 0)
		return dev_err_probe(dev, v->data_irq, "data_gpio to irq\n");

	INIT_DELAYED_WORK(&v->poll_work, vooc_poll_work_fn);
	INIT_DELAYED_WORK(&v->wdt_work, vooc_wdt_work_fn);
	INIT_DELAYED_WORK(&v->handshake_work, vooc_handshake_timeout_fn);

	da9313_init_auto_mode(v);
	bq28z610_refresh_locked(v);
	dev_info(dev, "bq28z610@55: soc=%d%% volt=%duV curr=%duA temp=%d.%dC rm=%duAh fcc=%duAh cc=%d\n",
		 v->batt_soc, v->batt_volt_uv, v->batt_curr_ua,
		 v->batt_temp_tc / 10, abs(v->batt_temp_tc % 10),
		 v->batt_rm_uah, v->batt_fcc_uah, v->batt_cc);

	psy_cfg.drv_data = v;
	psy_cfg.attr_grp = batt_extra_groups;
	v->batt_psy = devm_power_supply_register(dev, &batt_psy_desc, &psy_cfg);
	if (IS_ERR(v->batt_psy)) {
		dev_warn(dev, "battery psy register failed: %ld\n", PTR_ERR(v->batt_psy));
		v->batt_psy = NULL;
	}

	ret = devm_request_threaded_irq(dev, v->data_irq, NULL,
					vooc_data_irq_thread,
					IRQF_TRIGGER_RISING | IRQF_ONESHOT,
					"oplus-supervooc-data", v);
	if (ret)
		return dev_err_probe(dev, ret, "request_threaded_irq failed\n");

	schedule_delayed_work(&v->poll_work, msecs_to_jiffies(3000));
	dev_info(dev, "Oplus SuperVOOC 50W + BQ28Z610 driver ready (irq=%d)\n", v->data_irq);
	return 0;
}

static void oplus_svooc_remove(struct i2c_client *client)
{
	struct oplus_svooc *v = i2c_get_clientdata(client);

	cancel_delayed_work_sync(&v->poll_work);
	cancel_delayed_work_sync(&v->wdt_work);
	cancel_delayed_work_sync(&v->handshake_work);
	mutex_lock(&v->lock);
	vooc_stop_fastchg_locked(v, "driver removed");
	mutex_unlock(&v->lock);
}

static const struct of_device_id oplus_svooc_of_match[] = {
	{ .compatible = "oplus,stm8s-supervooc" },
	{ }
};
MODULE_DEVICE_TABLE(of, oplus_svooc_of_match);

static struct i2c_driver oplus_svooc_driver = {
	.driver = {
		.name = "oplus-supervooc",
		.of_match_table = oplus_svooc_of_match,
		.dev_groups = vooc_groups,
	},
	.probe = oplus_svooc_probe,
	.remove = oplus_svooc_remove,
};
module_i2c_driver(oplus_svooc_driver);

MODULE_AUTHOR("JikkaOS <jikka-os@github.com>");
MODULE_DESCRIPTION("Mainline Oplus/Realme SuperVOOC 50W + BQ28Z610 2S Fuel Gauge driver");
MODULE_LICENSE("GPL");
