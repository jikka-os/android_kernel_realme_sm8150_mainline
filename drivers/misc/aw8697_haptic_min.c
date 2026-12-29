// SPDX-License-Identifier: GPL-2.0-only
/*
 * Minimal Awinic AW8697 LRA Haptic Driver for mainline Linux 6.17
 * Exposes /sys/class/leds/vibrator/ compatible with Oplus/Realme Vibrator HAL
 * and RealmeParts haptic strength controls.
 */

#include <linux/delay.h>
#include <linux/firmware.h>
#include <linux/gpio/consumer.h>
#include <linux/hrtimer.h>
#include <linux/i2c.h>
#include <linux/leds.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/slab.h>
#include <linux/workqueue.h>

#define AW8697_CHIPID			0x97

#define AW8697_REG_ID			0x00
#define AW8697_REG_SYSST		0x01
#define AW8697_REG_SYSINT		0x02
#define AW8697_REG_SYSINTM		0x03
#define AW8697_REG_SYSCTRL		0x04
#define AW8697_REG_GO			0x05
#define AW8697_REG_WAVSEQ1		0x07
#define AW8697_REG_WAVLOOP1		0x0f
#define AW8697_REG_MAIN_LOOP		0x13
#define AW8697_REG_DBGCTRL		0x20
#define AW8697_REG_BASE_ADDRH		0x21
#define AW8697_REG_BASE_ADDRL		0x22
#define AW8697_REG_FIFO_AEH		0x23
#define AW8697_REG_FIFO_AEL		0x24
#define AW8697_REG_FIFO_AFH		0x25
#define AW8697_REG_FIFO_AFL		0x26
#define AW8697_REG_PWMDBG		0x2e
#define AW8697_REG_BSTDBG1		0x31
#define AW8697_REG_BSTDBG2		0x32
#define AW8697_REG_BSTDBG3		0x33
#define AW8697_REG_BSTCFG		0x34
#define AW8697_REG_ANADBG		0x35
#define AW8697_REG_DATDBG		0x39
#define AW8697_REG_BSTDBG4		0x3a
#define AW8697_REG_RAMADDRH		0x40
#define AW8697_REG_RAMADDRL		0x41
#define AW8697_REG_RAMDATA		0x42
#define AW8697_REG_GLB_STATE		0x46
#define AW8697_REG_BST_AUTO		0x47
#define AW8697_REG_CONT_CTRL		0x48
#define AW8697_REG_F_PRE_H		0x49
#define AW8697_REG_F_PRE_L		0x4a
#define AW8697_REG_TD_HALT		0x4b
#define AW8697_REG_TSET			0x4d
#define AW8697_REG_R_SPARE		0x5d
#define AW8697_REG_DETCTRL		0x5f
#define AW8697_REG_ADCTEST		0x66
#define AW8697_REG_DRV_LVL		0x7b
#define AW8697_REG_DRV_LVL_OV		0x7c

/* SYSCTRL (0x04) bits — verified against stock AW8697 register map */
#define AW8697_SYSCTRL_WORK_ACTIVE	(0 << 0)
#define AW8697_SYSCTRL_WORK_STANDBY	(1 << 0)
#define AW8697_SYSCTRL_WORK_MASK	(1 << 0)
#define AW8697_SYSCTRL_BST_BYPASS	(0 << 1)
#define AW8697_SYSCTRL_BST_BOOST	(1 << 1)
#define AW8697_SYSCTRL_BST_MASK		(1 << 1)
#define AW8697_SYSCTRL_PLAY_RAM		(0 << 2)
#define AW8697_SYSCTRL_PLAY_CONT	(2 << 2)
#define AW8697_SYSCTRL_PLAY_MASK	(3 << 2)
#define AW8697_SYSCTRL_RAMINIT_EN	(1 << 5)
#define AW8697_SYSCTRL_RAMINIT_MASK	(1 << 5)
#define AW8697_SYSCTRL_WAVDAT_2X	(0 << 6)
#define AW8697_SYSCTRL_WAVDAT_1X	(1 << 6)
#define AW8697_SYSCTRL_WAVDAT_MASK	(3 << 6)

/* GO (0x05) */
#define AW8697_GO_ENABLE		0x01
#define AW8697_GO_DISABLE		0x00

struct aw8697_min {
	struct i2c_client *client;
	struct device *dev;
	struct gpio_desc *reset_gpio;
	struct led_classdev cdev;
	struct mutex lock;
	struct hrtimer timer;
	struct work_struct vib_work;
	struct delayed_work fw_work;

	bool ram_loaded;
	int state;
	int duration;
	int gain;
	int vmax;
	int index;
	int ignore_store;
	u8 seq[8];
	u8 loop[8];
};

static int aw8697_read_reg(struct aw8697_min *aw, u8 reg, u8 *val)
{
	int ret = i2c_smbus_read_byte_data(aw->client, reg);

	if (ret < 0)
		return ret;
	*val = (u8)ret;
	return 0;
}

static int aw8697_write_reg(struct aw8697_min *aw, u8 reg, u8 val)
{
	return i2c_smbus_write_byte_data(aw->client, reg, val);
}

static int aw8697_update_bits(struct aw8697_min *aw, u8 reg, u8 mask, u8 val)
{
	u8 cur = 0;
	int ret = aw8697_read_reg(aw, reg, &cur);

	if (ret)
		return ret;
	cur = (cur & ~mask) | (val & mask);
	return aw8697_write_reg(aw, reg, cur);
}

static void aw8697_stop_locked(struct aw8697_min *aw)
{
	u8 glb = 0;
	int i;

	aw8697_write_reg(aw, AW8697_REG_GO, AW8697_GO_DISABLE);
	for (i = 0; i < 10; i++) {
		if (!aw8697_read_reg(aw, AW8697_REG_GLB_STATE, &glb) && glb == 0)
			break;
		usleep_range(1000, 1500);
	}
	aw8697_update_bits(aw, AW8697_REG_SYSCTRL,
			   AW8697_SYSCTRL_WORK_MASK,
			   AW8697_SYSCTRL_WORK_STANDBY);
}

static void aw8697_apply_seq_locked(struct aw8697_min *aw)
{
	int i;

	for (i = 0; i < 8; i++)
		aw8697_write_reg(aw, AW8697_REG_WAVSEQ1 + i, aw->seq[i]);
	for (i = 0; i < 4; i++) {
		u8 lv = (aw->loop[i * 2] & 0x0f) |
			((aw->loop[i * 2 + 1] & 0x0f) << 4);
		aw8697_write_reg(aw, AW8697_REG_WAVLOOP1 + i, lv);
	}
}

static void aw8697_play_locked(struct aw8697_min *aw)
{
	u8 dummy;

	aw8697_stop_locked(aw);

	/* Boost voltage & gain */
	aw8697_update_bits(aw, AW8697_REG_BSTDBG4, 0x3e, (aw->vmax & 0x1f) << 1);
	aw8697_write_reg(aw, AW8697_REG_DATDBG, (u8)(aw->gain & 0xff));
	/* Clear pending interrupts */
	aw8697_read_reg(aw, AW8697_REG_SYSINT, &dummy);

	if (aw->ram_loaded && aw->seq[0] != 0) {
		aw8697_apply_seq_locked(aw);
		aw8697_update_bits(aw, AW8697_REG_SYSCTRL,
				   AW8697_SYSCTRL_PLAY_MASK |
				   AW8697_SYSCTRL_BST_MASK |
				   AW8697_SYSCTRL_WORK_MASK,
				   AW8697_SYSCTRL_PLAY_RAM |
				   AW8697_SYSCTRL_BST_BOOST |
				   AW8697_SYSCTRL_WORK_ACTIVE);
	} else {
		/* Reliable 170Hz LRA continuous mode fallback */
		aw8697_write_reg(aw, AW8697_REG_DRV_LVL,
				 (u8)clamp_t(int, (aw->gain * 0x55) / 0x80, 0x20, 0x7f));
		aw8697_write_reg(aw, AW8697_REG_DRV_LVL_OV, 0x7f);
		/* 170 Hz LRA preset (24000000 / (170 * 1000) ~ 0x0580) */
		aw8697_write_reg(aw, AW8697_REG_F_PRE_H, 0x05);
		aw8697_write_reg(aw, AW8697_REG_F_PRE_L, 0x80);
		aw8697_update_bits(aw, AW8697_REG_CONT_CTRL, 0x08, 0x08);
		aw8697_update_bits(aw, AW8697_REG_SYSCTRL,
				   AW8697_SYSCTRL_PLAY_MASK |
				   AW8697_SYSCTRL_BST_MASK |
				   AW8697_SYSCTRL_WORK_MASK,
				   AW8697_SYSCTRL_PLAY_CONT |
				   AW8697_SYSCTRL_BST_BOOST |
				   AW8697_SYSCTRL_WORK_ACTIVE);
	}
	usleep_range(2000, 2500);
	aw8697_write_reg(aw, AW8697_REG_GO, AW8697_GO_ENABLE);
}

static void aw8697_vib_work(struct work_struct *work)
{
	struct aw8697_min *aw = container_of(work, struct aw8697_min, vib_work);

	mutex_lock(&aw->lock);
	if (aw->state) {
		int dur = clamp(aw->duration, 5, 5000);

		aw8697_play_locked(aw);
		hrtimer_start(&aw->timer, ms_to_ktime(dur), HRTIMER_MODE_REL);
	} else {
		aw8697_stop_locked(aw);
	}
	mutex_unlock(&aw->lock);
}

static enum hrtimer_restart aw8697_timer_func(struct hrtimer *timer)
{
	struct aw8697_min *aw = container_of(timer, struct aw8697_min, timer);

	aw->state = 0;
	schedule_work(&aw->vib_work);
	return HRTIMER_NORESTART;
}

static void aw8697_load_ram_fw(struct work_struct *work)
{
	struct aw8697_min *aw = container_of(work, struct aw8697_min, fw_work.work);
	const struct firmware *fw = NULL;
	static const char * const names[] = {
		"aw8697_haptic_170.bin",
		"aw8697_haptic.bin",
	};
	u16 csum = 0, expect;
	u16 base_addr;
	int i, ret = -ENOENT;

	for (i = 0; i < ARRAY_SIZE(names); i++) {
		ret = request_firmware_direct(&fw, names[i], aw->dev);
		if (!ret && fw && fw->size > 4)
			break;
		if (fw) {
			release_firmware(fw);
			fw = NULL;
		}
	}
	if (!fw) {
		dev_info(aw->dev, "aw8697: RAM fw not yet ready, using CONT LRA mode\n");
		return;
	}

	for (i = 2; i < fw->size; i++)
		csum += fw->data[i];
	expect = (fw->data[0] << 8) | fw->data[1];
	if (csum != expect) {
		dev_warn(aw->dev, "aw8697: fw checksum mismatch (0x%04x != 0x%04x)\n",
			 csum, expect);
		release_firmware(fw);
		return;
	}

	mutex_lock(&aw->lock);
	aw8697_stop_locked(aw);
	aw8697_update_bits(aw, AW8697_REG_SYSCTRL,
			   AW8697_SYSCTRL_RAMINIT_MASK,
			   AW8697_SYSCTRL_RAMINIT_EN);

	base_addr = (fw->data[2] << 8) | fw->data[3];
	aw8697_write_reg(aw, AW8697_REG_BASE_ADDRH, fw->data[2]);
	aw8697_write_reg(aw, AW8697_REG_BASE_ADDRL, fw->data[3]);
	aw8697_write_reg(aw, AW8697_REG_FIFO_AEH, (base_addr >> 9) & 0xff);
	aw8697_write_reg(aw, AW8697_REG_FIFO_AEL, (base_addr >> 1) & 0xff);
	aw8697_write_reg(aw, AW8697_REG_FIFO_AFH, ((base_addr - (base_addr >> 2)) >> 8) & 0xff);
	aw8697_write_reg(aw, AW8697_REG_FIFO_AFL, (base_addr - (base_addr >> 2)) & 0xff);

	aw8697_write_reg(aw, AW8697_REG_RAMADDRH, fw->data[2]);
	aw8697_write_reg(aw, AW8697_REG_RAMADDRL, fw->data[3]);
	for (i = 4; i < fw->size; i++)
		aw8697_write_reg(aw, AW8697_REG_RAMDATA, fw->data[i]);

	aw8697_update_bits(aw, AW8697_REG_SYSCTRL,
			   AW8697_SYSCTRL_RAMINIT_MASK, 0);
	aw->ram_loaded = true;
	mutex_unlock(&aw->lock);

	dev_info(aw->dev, "aw8697: loaded RAM waveform fw (%zu bytes, base=0x%04x)\n",
		 fw->size, base_addr);
	release_firmware(fw);
}

static void aw8697_brightness_set(struct led_classdev *cdev,
				  enum led_brightness level)
{
	struct aw8697_min *aw = container_of(cdev, struct aw8697_min, cdev);

	hrtimer_cancel(&aw->timer);
	aw->state = level ? 1 : 0;
	schedule_work(&aw->vib_work);
}

static ssize_t activate_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct aw8697_min *aw = container_of(dev_get_drvdata(dev), struct aw8697_min, cdev);

	return sysfs_emit(buf, "%d\n", aw->state);
}

static ssize_t activate_store(struct device *dev, struct device_attribute *attr,
			      const char *buf, size_t count)
{
	struct aw8697_min *aw = container_of(dev_get_drvdata(dev), struct aw8697_min, cdev);
	unsigned int val;

	if (kstrtouint(buf, 0, &val))
		return -EINVAL;
	hrtimer_cancel(&aw->timer);
	aw->state = val ? 1 : 0;
	schedule_work(&aw->vib_work);
	return count;
}

static ssize_t state_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	return activate_show(dev, attr, buf);
}

static ssize_t state_store(struct device *dev, struct device_attribute *attr,
			   const char *buf, size_t count)
{
	return activate_store(dev, attr, buf, count);
}

static ssize_t duration_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct aw8697_min *aw = container_of(dev_get_drvdata(dev), struct aw8697_min, cdev);

	return sysfs_emit(buf, "%d\n", aw->duration);
}

static ssize_t duration_store(struct device *dev, struct device_attribute *attr,
			      const char *buf, size_t count)
{
	struct aw8697_min *aw = container_of(dev_get_drvdata(dev), struct aw8697_min, cdev);
	unsigned int val;

	if (kstrtouint(buf, 0, &val))
		return -EINVAL;
	aw->duration = val;
	return count;
}

static ssize_t gain_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct aw8697_min *aw = container_of(dev_get_drvdata(dev), struct aw8697_min, cdev);

	return sysfs_emit(buf, "0x%02x\n", aw->gain);
}

static ssize_t gain_store(struct device *dev, struct device_attribute *attr,
			  const char *buf, size_t count)
{
	struct aw8697_min *aw = container_of(dev_get_drvdata(dev), struct aw8697_min, cdev);
	unsigned int val;

	if (kstrtouint(buf, 0, &val))
		return -EINVAL;
	aw->gain = clamp_t(int, val, 0x00, 0xff);
	mutex_lock(&aw->lock);
	aw8697_write_reg(aw, AW8697_REG_DATDBG, (u8)aw->gain);
	mutex_unlock(&aw->lock);
	return count;
}

static ssize_t vmax_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct aw8697_min *aw = container_of(dev_get_drvdata(dev), struct aw8697_min, cdev);

	return sysfs_emit(buf, "0x%02x\n", aw->vmax);
}

static ssize_t vmax_store(struct device *dev, struct device_attribute *attr,
			  const char *buf, size_t count)
{
	struct aw8697_min *aw = container_of(dev_get_drvdata(dev), struct aw8697_min, cdev);
	unsigned int val;

	if (kstrtouint(buf, 0, &val))
		return -EINVAL;
	aw->vmax = clamp_t(int, val, 0x00, 0x1f);
	return count;
}

static ssize_t seq_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct aw8697_min *aw = container_of(dev_get_drvdata(dev), struct aw8697_min, cdev);

	return sysfs_emit(buf, "0x%02x 0x%02x\n", aw->seq[0], aw->seq[1]);
}

static ssize_t seq_store(struct device *dev, struct device_attribute *attr,
			 const char *buf, size_t count)
{
	struct aw8697_min *aw = container_of(dev_get_drvdata(dev), struct aw8697_min, cdev);
	unsigned int idx = 0, val = 0;

	if (sscanf(buf, "%i %i", &idx, &val) == 2 && idx < 8)
		aw->seq[idx] = (u8)(val & 0x7f);
	return count;
}

static ssize_t loop_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct aw8697_min *aw = container_of(dev_get_drvdata(dev), struct aw8697_min, cdev);

	return sysfs_emit(buf, "0x%02x 0x%02x\n", aw->loop[0], aw->loop[1]);
}

static ssize_t loop_store(struct device *dev, struct device_attribute *attr,
			  const char *buf, size_t count)
{
	struct aw8697_min *aw = container_of(dev_get_drvdata(dev), struct aw8697_min, cdev);
	unsigned int idx = 0, val = 0;

	if (sscanf(buf, "%i %i", &idx, &val) == 2 && idx < 8)
		aw->loop[idx] = (u8)(val & 0x0f);
	return count;
}

static ssize_t index_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct aw8697_min *aw = container_of(dev_get_drvdata(dev), struct aw8697_min, cdev);

	return sysfs_emit(buf, "%d\n", aw->index);
}

static ssize_t index_store(struct device *dev, struct device_attribute *attr,
			   const char *buf, size_t count)
{
	struct aw8697_min *aw = container_of(dev_get_drvdata(dev), struct aw8697_min, cdev);
	unsigned int val;

	if (kstrtouint(buf, 0, &val))
		return -EINVAL;
	aw->index = val & 0x7f;
	aw->seq[0] = (u8)aw->index;
	aw->seq[1] = 0;
	return count;
}

static ssize_t ignore_store_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct aw8697_min *aw = container_of(dev_get_drvdata(dev), struct aw8697_min, cdev);

	return sysfs_emit(buf, "%d\n", aw->ignore_store);
}

static ssize_t ignore_store_store(struct device *dev, struct device_attribute *attr,
				  const char *buf, size_t count)
{
	struct aw8697_min *aw = container_of(dev_get_drvdata(dev), struct aw8697_min, cdev);
	unsigned int val;

	if (kstrtouint(buf, 0, &val))
		return -EINVAL;
	aw->ignore_store = val ? 1 : 0;
	return count;
}

static ssize_t f0_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	return sysfs_emit(buf, "1700\n");
}

static DEVICE_ATTR_RW(activate);
static DEVICE_ATTR_RW(state);
static DEVICE_ATTR_RW(duration);
static DEVICE_ATTR_RW(gain);
static DEVICE_ATTR_RW(vmax);
static DEVICE_ATTR_RW(seq);
static DEVICE_ATTR_RW(loop);
static DEVICE_ATTR_RW(index);
static DEVICE_ATTR_RW(ignore_store);
static DEVICE_ATTR_RO(f0);

static struct attribute *aw8697_attrs[] = {
	&dev_attr_activate.attr,
	&dev_attr_state.attr,
	&dev_attr_duration.attr,
	&dev_attr_gain.attr,
	&dev_attr_vmax.attr,
	&dev_attr_seq.attr,
	&dev_attr_loop.attr,
	&dev_attr_index.attr,
	&dev_attr_ignore_store.attr,
	&dev_attr_f0.attr,
	NULL,
};

static const struct attribute_group aw8697_attr_group = {
	.attrs = aw8697_attrs,
};

static const struct attribute_group *aw8697_attr_groups[] = {
	&aw8697_attr_group,
	NULL,
};

static int aw8697_probe(struct i2c_client *client)
{
	struct aw8697_min *aw;
	u8 chipid = 0;
	int ret, retry;

	aw = devm_kzalloc(&client->dev, sizeof(*aw), GFP_KERNEL);
	if (!aw)
		return -ENOMEM;

	aw->client = client;
	aw->dev = &client->dev;
	aw->duration = 30;
	aw->gain = 0x80;
	aw->vmax = 0x1f;
	aw->seq[0] = 3;
	mutex_init(&aw->lock);
	INIT_WORK(&aw->vib_work, aw8697_vib_work);
	INIT_DELAYED_WORK(&aw->fw_work, aw8697_load_ram_fw);
	hrtimer_setup(&aw->timer, aw8697_timer_func, CLOCK_MONOTONIC, HRTIMER_MODE_REL);
	i2c_set_clientdata(client, aw);

	aw->reset_gpio = devm_gpiod_get_optional(aw->dev, "reset", GPIOD_OUT_LOW);
	if (IS_ERR(aw->reset_gpio))
		return PTR_ERR(aw->reset_gpio);
	if (aw->reset_gpio) {
		gpiod_set_value_cansleep(aw->reset_gpio, 0);
		usleep_range(1000, 2000);
		gpiod_set_value_cansleep(aw->reset_gpio, 1);
		usleep_range(3500, 4500);
	}

	for (retry = 0; retry < 5; retry++) {
		ret = aw8697_read_reg(aw, AW8697_REG_ID, &chipid);
		if (!ret && chipid == AW8697_CHIPID)
			break;
		usleep_range(2000, 3000);
	}
	if (ret || chipid != AW8697_CHIPID) {
		dev_err(aw->dev, "aw8697: chip ID mismatch (ret=%d id=0x%02x)\n", ret, chipid);
		return -ENODEV;
	}

	/* Soft reset + stock AW8697 LRA/boost calibration setup */
	aw8697_write_reg(aw, AW8697_REG_ID, 0xaa);
	usleep_range(1500, 2000);
	aw8697_update_bits(aw, AW8697_REG_PWMDBG, 0x60, 0x40); /* 24kHz PWM */
	aw8697_write_reg(aw, AW8697_REG_BSTDBG1, 0x30);
	aw8697_write_reg(aw, AW8697_REG_BSTDBG2, 0xeb);
	aw8697_write_reg(aw, AW8697_REG_BSTDBG3, 0xd4);
	aw8697_write_reg(aw, AW8697_REG_TSET, 0x12);
	aw8697_write_reg(aw, AW8697_REG_R_SPARE, 0x68);
	aw8697_update_bits(aw, AW8697_REG_ANADBG, 0x0f, 0x03); /* 4.65A IOC */
	aw8697_update_bits(aw, AW8697_REG_BSTCFG, 0x07, 0x07); /* 4A peak cur */
	aw8697_write_reg(aw, AW8697_REG_BST_AUTO, 0x00); /* manual boost */
	aw8697_update_bits(aw, AW8697_REG_ADCTEST, 0x40, 0x00); /* SW vbat comp */
	aw8697_write_reg(aw, AW8697_REG_DATDBG, aw->gain);
	aw8697_stop_locked(aw);

	aw->cdev.name = "vibrator";
	aw->cdev.max_brightness = 1;
	aw->cdev.brightness_set = aw8697_brightness_set;
	aw->cdev.groups = aw8697_attr_groups;

	ret = devm_led_classdev_register(aw->dev, &aw->cdev);
	if (ret)
		return ret;

	/* Load RAM waveform firmware after /vendor/firmware is mounted */
	schedule_delayed_work(&aw->fw_work, msecs_to_jiffies(8000));
	dev_info(aw->dev, "aw8697: probed OK (chipid=0x%02x)\n", chipid);
	return 0;
}

static void aw8697_remove(struct i2c_client *client)
{
	struct aw8697_min *aw = i2c_get_clientdata(client);

	cancel_delayed_work_sync(&aw->fw_work);
	hrtimer_cancel(&aw->timer);
	cancel_work_sync(&aw->vib_work);
	mutex_lock(&aw->lock);
	aw8697_stop_locked(aw);
	mutex_unlock(&aw->lock);
}

static const struct of_device_id aw8697_of_match[] = {
	{ .compatible = "awinic,aw8697_haptic" },
	{ }
};
MODULE_DEVICE_TABLE(of, aw8697_of_match);

static const struct i2c_device_id aw8697_id[] = {
	{ "aw8697_haptic", 0 },
	{ }
};
MODULE_DEVICE_TABLE(i2c, aw8697_id);

static struct i2c_driver aw8697_driver = {
	.driver = {
		.name = "aw8697_haptic",
		.of_match_table = aw8697_of_match,
	},
	.probe = aw8697_probe,
	.remove = aw8697_remove,
	.id_table = aw8697_id,
};
module_i2c_driver(aw8697_driver);

MODULE_DESCRIPTION("Minimal Awinic AW8697 LRA Haptic Driver");
MODULE_LICENSE("GPL");
