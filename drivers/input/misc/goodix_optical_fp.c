// SPDX-License-Identifier: GPL-2.0-only
/*
 * Linux 6.17 Goodix Optical Under-Display Fingerprint (G_OPTICAL_G3) driver
 * for Realme X2 Pro (RMX1931 / samurai).
 *
 * Manages PM8008 LDO7 (3.3V) + power/reset/IRQ GPIOs, /dev/goodix_fp ioctls,
 * /proc/fp_id ("G_OPTICAL_G3"), /proc/lcd_type ("samsung"), NETLINK_TEST (25)
 * event transport to vendor.oplus.hardware.biometrics.fingerprint@2.1-service,
 * and HBM/UI_READY notifications from panel-samsung-sofef03f.
 */

#include <linux/compat.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/errno.h>
#include <linux/fs.h>
#include <linux/gpio/consumer.h>
#include <linux/input.h>
#include <linux/interrupt.h>
#include <linux/ioctl.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/netlink.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_wakeup.h>
#include <linux/proc_fs.h>
#include <linux/regulator/consumer.h>
#include <linux/slab.h>
#include <linux/uaccess.h>
#include <net/sock.h>

extern void sofef03f_register_fp_notifier(void (*cb)(int event));
extern void sofef03f_unregister_fp_notifier(void (*cb)(int event));

#define GF_NETLINK_PROTO	25
#define GF_NL_MAX_MSGSIZE	32
#define GF_WAKELOCK_MS		500
#define GF_CMD_WAKELOCK_MS	1000

#define GF_IOC_MAGIC			'g'
#define GF_IOC_INIT			_IOR(GF_IOC_MAGIC, 0, u8)
#define GF_IOC_EXIT			_IO(GF_IOC_MAGIC, 1)
#define GF_IOC_RESET			_IO(GF_IOC_MAGIC, 2)
#define GF_IOC_ENABLE_IRQ		_IO(GF_IOC_MAGIC, 3)
#define GF_IOC_DISABLE_IRQ		_IO(GF_IOC_MAGIC, 4)
#define GF_IOC_ENABLE_SPI_CLK		_IOW(GF_IOC_MAGIC, 5, u32)
#define GF_IOC_DISABLE_SPI_CLK		_IO(GF_IOC_MAGIC, 6)
#define GF_IOC_ENABLE_POWER		_IO(GF_IOC_MAGIC, 7)
#define GF_IOC_DISABLE_POWER		_IO(GF_IOC_MAGIC, 8)
#define GF_IOC_INPUT_KEY_EVENT		_IOW(GF_IOC_MAGIC, 9, struct gf_key)
#define GF_IOC_ENTER_SLEEP_MODE		_IO(GF_IOC_MAGIC, 10)
#define GF_IOC_GET_FW_INFO		_IOR(GF_IOC_MAGIC, 11, u8)
#define GF_IOC_REMOVE			_IO(GF_IOC_MAGIC, 12)
#define GF_IOC_CHIP_INFO		_IOW(GF_IOC_MAGIC, 13, struct gf_ioc_chip_info)
#define GF_IOC_NAV_EVENT		_IOW(GF_IOC_MAGIC, 14, u32)
#define GF_IOC_WAKELOCK_TIMEOUT_ENABLE	_IO(GF_IOC_MAGIC, 18)
#define GF_IOC_WAKELOCK_TIMEOUT_DISABLE	_IO(GF_IOC_MAGIC, 19)
#define GF_IOC_CLEAN_TOUCH_FLAG		_IO(GF_IOC_MAGIC, 20)

enum gf_netlink_cmd {
	GF_NET_EVENT_TEST = 0,
	GF_NET_EVENT_IRQ = 1,
	GF_NET_EVENT_FB_BLACK = 2,
	GF_NET_EVENT_FB_UNBLACK = 3,
	GF_NET_EVENT_TP_TOUCHDOWN = 4,
	GF_NET_EVENT_TP_TOUCHUP = 5,
	GF_NET_EVENT_UI_READY = 6,
};

enum gf_key_event {
	GF_KEY_NONE = 0,
	GF_KEY_HOME,
	GF_KEY_POWER,
	GF_KEY_MENU,
	GF_KEY_BACK,
	GF_KEY_CAMERA,
};

struct gf_key {
	u32 key;
	u32 value;
};

struct gf_ioc_chip_info {
	u8 vendor_id;
	u8 mode;
	u8 operation;
	u8 reserved[5];
};

struct goodix_fp_dev {
	struct device *dev;
	struct miscdevice miscdev;
	struct input_dev *input;
	struct gpio_desc *irq_gpio;
	struct gpio_desc *reset_gpio;
	struct gpio_desc *pwr_gpio;
	struct regulator *ldo7;
	struct wakeup_source *fp_ws;
	struct wakeup_source *cmd_ws;
	struct sock *nl_sk;
	struct proc_dir_entry *fp_id_proc;
	struct proc_dir_entry *lcd_type_proc;
	struct proc_dir_entry *fp_event_proc;
	struct mutex lock;
	int irq;
	u32 nl_pid;
	bool irq_enabled;
	bool power_on;
	unsigned int users;
	char fp_manu[64];
};

static struct goodix_fp_dev *g_gf_dev;

static void gf_send_nl_msg(struct goodix_fp_dev *gf, u8 cmd)
{
	struct sk_buff *skb;
	struct nlmsghdr *nlh;
	u32 pid;
	int ret;

	if (!gf || !gf->nl_sk)
		return;
	pid = READ_ONCE(gf->nl_pid);
	if (!pid)
		return;

	skb = nlmsg_new(GF_NL_MAX_MSGSIZE, GFP_ATOMIC);
	if (!skb)
		return;

	nlh = nlmsg_put(skb, 0, 0, 0, GF_NL_MAX_MSGSIZE, 0);
	if (!nlh) {
		kfree_skb(skb);
		return;
	}

	NETLINK_CB(skb).portid = 0;
	NETLINK_CB(skb).dst_group = 0;
	memset(nlmsg_data(nlh), 0, GF_NL_MAX_MSGSIZE);
	*(u8 *)nlmsg_data(nlh) = cmd;

	ret = netlink_unicast(gf->nl_sk, skb, pid, MSG_DONTWAIT);
	if (ret < 0)
		dev_dbg(gf->dev, "goodix_fp: nl unicast cmd=%u pid=%u ret=%d\n", cmd, pid, ret);
}

static void gf_nl_recv(struct sk_buff *skb)
{
	struct nlmsghdr *nlh;

	if (!g_gf_dev || skb->len < NLMSG_HDRLEN)
		return;

	nlh = nlmsg_hdr(skb);
	if (nlh && nlh->nlmsg_pid) {
		WRITE_ONCE(g_gf_dev->nl_pid, nlh->nlmsg_pid);
		dev_info(g_gf_dev->dev, "goodix_fp: netlink client registered pid=%u\n",
			 nlh->nlmsg_pid);
	}
}

static void gf_panel_event_cb(int event)
{
	struct goodix_fp_dev *gf = g_gf_dev;
	u32 pid;

	if (!gf)
		return;

	pid = READ_ONCE(gf->nl_pid);
	switch (event) {
	case 1: /* FOD pressed */
		if (gf->fp_ws)
			__pm_wakeup_event(gf->fp_ws, GF_WAKELOCK_MS);
		dev_info(gf->dev, "goodix_fp: nl -> TP_TOUCHDOWN (pid=%u)\n", pid);
		gf_send_nl_msg(gf, GF_NET_EVENT_TP_TOUCHDOWN);
		break;
	case 4: /* HBM FOD illumination settled -> UI_READY */
		if (gf->fp_ws)
			__pm_wakeup_event(gf->fp_ws, GF_WAKELOCK_MS);
		dev_info(gf->dev, "goodix_fp: nl -> UI_READY (pid=%u)\n", pid);
		gf_send_nl_msg(gf, GF_NET_EVENT_UI_READY);
		break;
	case 0: /* FOD released */
		if (gf->fp_ws)
			__pm_wakeup_event(gf->fp_ws, GF_WAKELOCK_MS);
		dev_info(gf->dev, "goodix_fp: nl -> TP_TOUCHUP (pid=%u)\n", pid);
		gf_send_nl_msg(gf, GF_NET_EVENT_TP_TOUCHUP);
		break;
	case 2: /* Screen OFF */
		if (gf->power_on) {
			dev_info(gf->dev, "goodix_fp: nl -> FB_BLACK (pid=%u)\n", pid);
			gf_send_nl_msg(gf, GF_NET_EVENT_FB_BLACK);
		}
		break;
	case 3: /* Screen ON */
		if (gf->power_on) {
			dev_info(gf->dev, "goodix_fp: nl -> FB_UNBLACK (pid=%u)\n", pid);
			gf_send_nl_msg(gf, GF_NET_EVENT_FB_UNBLACK);
		}
		break;
	default:
		break;
	}
}

static int gf_power_on(struct goodix_fp_dev *gf)
{
	int ret;

	if (gf->power_on)
		return 0;

	if (gf->ldo7) {
		ret = regulator_set_voltage(gf->ldo7, 3296000, 3312000);
		if (ret)
			dev_warn(gf->dev, "goodix_fp: ldo7 set_voltage failed: %d\n", ret);
		ret = regulator_enable(gf->ldo7);
		if (ret) {
			dev_err(gf->dev, "goodix_fp: ldo7 enable failed: %d\n", ret);
			return ret;
		}
	}

	if (gf->pwr_gpio)
		gpiod_set_value_cansleep(gf->pwr_gpio, 1);

	msleep(30);
	gf->power_on = true;
	dev_info(gf->dev, "goodix_fp: power ON (ldo7=3.3V + pwr_gpio=1)\n");
	return 0;
}

static void gf_power_off(struct goodix_fp_dev *gf)
{
	if (!gf->power_on)
		return;

	if (gf->reset_gpio)
		gpiod_set_value_cansleep(gf->reset_gpio, 0);
	if (gf->pwr_gpio)
		gpiod_set_value_cansleep(gf->pwr_gpio, 0);
	if (gf->ldo7 && regulator_is_enabled(gf->ldo7))
		regulator_disable(gf->ldo7);

	msleep(30);
	gf->power_on = false;
	dev_info(gf->dev, "goodix_fp: power OFF\n");
}

static void gf_hw_reset(struct goodix_fp_dev *gf, unsigned int delay_ms)
{
	if (!gf->reset_gpio)
		return;
	gpiod_set_value_cansleep(gf->reset_gpio, 0);
	usleep_range(5000, 6000);
	gpiod_set_value_cansleep(gf->reset_gpio, 1);
	msleep(delay_ms);
}

static void gf_enable_irq(struct goodix_fp_dev *gf)
{
	if (!gf->irq_enabled && gf->irq > 0) {
		enable_irq(gf->irq);
		gf->irq_enabled = true;
	}
}

static void gf_disable_irq(struct goodix_fp_dev *gf)
{
	if (gf->irq_enabled && gf->irq > 0) {
		gf->irq_enabled = false;
		disable_irq(gf->irq);
	}
}

static irqreturn_t gf_irq_thread(int irq, void *data)
{
	struct goodix_fp_dev *gf = data;

	if (gf->fp_ws)
		__pm_wakeup_event(gf->fp_ws, GF_WAKELOCK_MS);
	dev_info(gf->dev, "goodix_fp: IRQ %d -> nl GF_NET_EVENT_IRQ (pid=%u)\n",
		 irq, READ_ONCE(gf->nl_pid));
	gf_send_nl_msg(gf, GF_NET_EVENT_IRQ);
	return IRQ_HANDLED;
}

static void gf_report_key(struct goodix_fp_dev *gf, const struct gf_key *k)
{
	u32 code;

	if (!gf->input)
		return;

	switch (k->key) {
	case GF_KEY_HOME:
		code = KEY_HOME;
		input_report_key(gf->input, code, k->value);
		input_sync(gf->input);
		return;
	case GF_KEY_POWER:
		code = KEY_POWER;
		break;
	case GF_KEY_CAMERA:
		code = KEY_CAMERA;
		break;
	default:
		return;
	}

	if (k->value == 1) {
		input_report_key(gf->input, code, 1);
		input_sync(gf->input);
		input_report_key(gf->input, code, 0);
		input_sync(gf->input);
	}
}

static int gf_open(struct inode *inode, struct file *filp)
{
	struct goodix_fp_dev *gf = g_gf_dev;

	if (!gf)
		return -ENODEV;

	mutex_lock(&gf->lock);
	gf->users++;
	filp->private_data = gf;
	nonseekable_open(inode, filp);
	if (gf->users == 1)
		gf_enable_irq(gf);
	mutex_unlock(&gf->lock);

	dev_info(gf->dev, "goodix_fp: opened (users=%u irq=%d)\n", gf->users, gf->irq);
	return 0;
}

static int gf_release(struct inode *inode, struct file *filp)
{
	struct goodix_fp_dev *gf = filp->private_data;

	if (!gf)
		return 0;

	mutex_lock(&gf->lock);
	if (gf->users > 0)
		gf->users--;
	if (gf->users == 0) {
		gf_disable_irq(gf);
		gf_power_off(gf);
	}
	mutex_unlock(&gf->lock);
	return 0;
}

static long gf_ioctl(struct file *filp, unsigned int cmd, unsigned long arg)
{
	struct goodix_fp_dev *gf = filp->private_data;
	u8 nl_proto = GF_NETLINK_PROTO;
	struct gf_ioc_chip_info info;
	struct gf_key k;
	int ret = 0;

	if (!gf || _IOC_TYPE(cmd) != GF_IOC_MAGIC)
		return -ENODEV;

	mutex_lock(&gf->lock);

	if (!gf->power_on &&
	    cmd != GF_IOC_ENABLE_POWER &&
	    cmd != GF_IOC_DISABLE_POWER &&
	    cmd != GF_IOC_INIT &&
	    cmd != GF_IOC_EXIT) {
		mutex_unlock(&gf->lock);
		return -ENODEV;
	}

	switch (cmd) {
	case GF_IOC_INIT:
		if (copy_to_user((void __user *)arg, &nl_proto, sizeof(nl_proto)))
			ret = -EFAULT;
		break;
	case GF_IOC_EXIT:
	case GF_IOC_ENABLE_SPI_CLK:
	case GF_IOC_DISABLE_SPI_CLK:
	case GF_IOC_ENTER_SLEEP_MODE:
	case GF_IOC_GET_FW_INFO:
	case GF_IOC_NAV_EVENT:
	case GF_IOC_CLEAN_TOUCH_FLAG:
		break;
	case GF_IOC_RESET:
		gf_hw_reset(gf, 10);
		break;
	case GF_IOC_ENABLE_IRQ:
		gf_enable_irq(gf);
		break;
	case GF_IOC_DISABLE_IRQ:
		gf_disable_irq(gf);
		break;
	case GF_IOC_ENABLE_POWER:
		ret = gf_power_on(gf);
		break;
	case GF_IOC_DISABLE_POWER:
		gf_power_off(gf);
		break;
	case GF_IOC_REMOVE:
		gf_disable_irq(gf);
		gf_power_off(gf);
		break;
	case GF_IOC_INPUT_KEY_EVENT:
		if (copy_from_user(&k, (void __user *)arg, sizeof(k))) {
			ret = -EFAULT;
			break;
		}
		gf_report_key(gf, &k);
		break;
	case GF_IOC_CHIP_INFO:
		if (copy_from_user(&info, (void __user *)arg, sizeof(info))) {
			ret = -EFAULT;
			break;
		}
		dev_info(gf->dev, "goodix_fp: chip vendor=0x%x mode=0x%x op=0x%x\n",
			 info.vendor_id, info.mode, info.operation);
		break;
	case GF_IOC_WAKELOCK_TIMEOUT_ENABLE:
		if (gf->cmd_ws)
			__pm_wakeup_event(gf->cmd_ws, GF_CMD_WAKELOCK_MS);
		break;
	case GF_IOC_WAKELOCK_TIMEOUT_DISABLE:
		if (gf->cmd_ws)
			__pm_relax(gf->cmd_ws);
		break;
	default:
		dev_dbg(gf->dev, "goodix_fp: unsupported ioctl 0x%x\n", cmd);
		break;
	}

	mutex_unlock(&gf->lock);
	return ret;
}

#ifdef CONFIG_COMPAT
static long gf_compat_ioctl(struct file *filp, unsigned int cmd, unsigned long arg)
{
	return gf_ioctl(filp, cmd, (unsigned long)compat_ptr(arg));
}
#endif

static const struct file_operations gf_fops = {
	.owner = THIS_MODULE,
	.open = gf_open,
	.release = gf_release,
	.unlocked_ioctl = gf_ioctl,
#ifdef CONFIG_COMPAT
	.compat_ioctl = gf_compat_ioctl,
#endif
};

static ssize_t fp_id_read(struct file *file, char __user *buf, size_t count, loff_t *pos)
{
	const char *s = g_gf_dev ? g_gf_dev->fp_manu : "G_OPTICAL_G3";
	return simple_read_from_buffer(buf, count, pos, s, strlen(s));
}

static ssize_t fp_id_write(struct file *file, const char __user *buf, size_t count, loff_t *pos)
{
	size_t n;

	if (!g_gf_dev || !count)
		return 0;
	n = min_t(size_t, count, sizeof(g_gf_dev->fp_manu) - 1);
	if (copy_from_user(g_gf_dev->fp_manu, buf, n))
		return -EFAULT;
	g_gf_dev->fp_manu[n] = '\0';
	return count;
}

static const struct proc_ops fp_id_proc_ops = {
	.proc_read = fp_id_read,
	.proc_write = fp_id_write,
};

static ssize_t lcd_type_read(struct file *file, char __user *buf, size_t count, loff_t *pos)
{
	static const char lcd[] = "samsung";
	return simple_read_from_buffer(buf, count, pos, lcd, sizeof(lcd) - 1);
}

static const struct proc_ops lcd_type_proc_ops = {
	.proc_read = lcd_type_read,
};

static ssize_t fp_event_read(struct file *file, char __user *buf, size_t count, loff_t *pos)
{
	static const char ev[] = "0\n";
	return simple_read_from_buffer(buf, count, pos, ev, sizeof(ev) - 1);
}

static ssize_t fp_event_write(struct file *file, const char __user *buf, size_t count, loff_t *pos)
{
	return count;
}

static const struct proc_ops fp_event_proc_ops = {
	.proc_read = fp_event_read,
	.proc_write = fp_event_write,
};

static int goodix_fp_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct goodix_fp_dev *gf;
	struct netlink_kernel_cfg nl_cfg = {
		.input = gf_nl_recv,
	};
	int ret;

	gf = devm_kzalloc(dev, sizeof(*gf), GFP_KERNEL);
	if (!gf)
		return -ENOMEM;

	gf->dev = dev;
	mutex_init(&gf->lock);
	strscpy(gf->fp_manu, "G_OPTICAL_G3", sizeof(gf->fp_manu));

	gf->ldo7 = devm_regulator_get_optional(dev, "ldo7");
	if (IS_ERR(gf->ldo7))
		return dev_err_probe(dev, PTR_ERR(gf->ldo7), "failed to get ldo7 supply\n");

	gf->pwr_gpio = devm_gpiod_get_optional(dev, "pwr", GPIOD_OUT_LOW);
	if (IS_ERR(gf->pwr_gpio))
		return dev_err_probe(dev, PTR_ERR(gf->pwr_gpio), "failed to get pwr gpio\n");

	gf->reset_gpio = devm_gpiod_get(dev, "reset", GPIOD_OUT_LOW);
	if (IS_ERR(gf->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(gf->reset_gpio), "failed to get reset gpio\n");

	gf->irq_gpio = devm_gpiod_get(dev, "irq", GPIOD_IN);
	if (IS_ERR(gf->irq_gpio))
		return dev_err_probe(dev, PTR_ERR(gf->irq_gpio), "failed to get irq gpio\n");

	gf->irq = gpiod_to_irq(gf->irq_gpio);
	if (gf->irq < 0)
		return dev_err_probe(dev, gf->irq, "failed to map irq gpio\n");

	gf->input = devm_input_allocate_device(dev);
	if (!gf->input)
		return -ENOMEM;
	gf->input->name = "qwerty";
	input_set_capability(gf->input, EV_KEY, KEY_HOME);
	input_set_capability(gf->input, EV_KEY, KEY_POWER);
	input_set_capability(gf->input, EV_KEY, KEY_CAMERA);
	ret = input_register_device(gf->input);
	if (ret)
		return ret;

	gf->fp_ws = wakeup_source_register(dev, "fp_wakelock");
	gf->cmd_ws = wakeup_source_register(dev, "gf_cmd_wakelock");

	g_gf_dev = gf;
	platform_set_drvdata(pdev, gf);

	gf->nl_sk = netlink_kernel_create(&init_net, GF_NETLINK_PROTO, &nl_cfg);
	if (!gf->nl_sk)
		dev_warn(dev, "goodix_fp: netlink_kernel_create(%d) failed\n", GF_NETLINK_PROTO);

	ret = devm_request_threaded_irq(dev, gf->irq, NULL, gf_irq_thread,
					IRQF_TRIGGER_RISING | IRQF_ONESHOT,
					"goodix_fp", gf);
	if (ret) {
		dev_err(dev, "goodix_fp: request_threaded_irq(%d) failed: %d\n", gf->irq, ret);
		goto err_nl;
	}
	enable_irq_wake(gf->irq);
	disable_irq(gf->irq);
	gf->irq_enabled = false;

	gf->miscdev.minor = MISC_DYNAMIC_MINOR;
	gf->miscdev.name = "goodix_fp";
	gf->miscdev.fops = &gf_fops;
	gf->miscdev.mode = 0666;
	ret = misc_register(&gf->miscdev);
	if (ret) {
		dev_err(dev, "goodix_fp: misc_register failed: %d\n", ret);
		goto err_irq;
	}

	gf->fp_id_proc = proc_create("fp_id", 0666, NULL, &fp_id_proc_ops);
	gf->lcd_type_proc = proc_create("lcd_type", 0444, NULL, &lcd_type_proc_ops);
	gf->fp_event_proc = proc_create("fp_kernel_event", 0666, NULL, &fp_event_proc_ops);

	sofef03f_register_fp_notifier(gf_panel_event_cb);

	dev_info(dev, "goodix_fp: G_OPTICAL_G3 ready (/dev/goodix_fp, /proc/fp_id, irq=%d)\n",
		 gf->irq);
	return 0;

err_irq:
	disable_irq_wake(gf->irq);
err_nl:
	if (gf->nl_sk)
		netlink_kernel_release(gf->nl_sk);
	wakeup_source_unregister(gf->fp_ws);
	wakeup_source_unregister(gf->cmd_ws);
	g_gf_dev = NULL;
	return ret;
}

static void goodix_fp_remove(struct platform_device *pdev)
{
	struct goodix_fp_dev *gf = platform_get_drvdata(pdev);

	sofef03f_unregister_fp_notifier(gf_panel_event_cb);
	if (gf->fp_id_proc)
		proc_remove(gf->fp_id_proc);
	if (gf->lcd_type_proc)
		proc_remove(gf->lcd_type_proc);
	if (gf->fp_event_proc)
		proc_remove(gf->fp_event_proc);
	misc_deregister(&gf->miscdev);
	gf_disable_irq(gf);
	disable_irq_wake(gf->irq);
	gf_power_off(gf);
	if (gf->nl_sk)
		netlink_kernel_release(gf->nl_sk);
	wakeup_source_unregister(gf->fp_ws);
	wakeup_source_unregister(gf->cmd_ws);
	g_gf_dev = NULL;
}

static const struct of_device_id goodix_fp_of_match[] = {
	{ .compatible = "goodix,goodix_fp" },
	{ }
};
MODULE_DEVICE_TABLE(of, goodix_fp_of_match);

static struct platform_driver goodix_fp_driver = {
	.probe = goodix_fp_probe,
	.remove = goodix_fp_remove,
	.driver = {
		.name = "goodix_optical_fp",
		.of_match_table = goodix_fp_of_match,
	},
};
module_platform_driver(goodix_fp_driver);

MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("Goodix Optical G3 Under-Display Fingerprint Driver (Realme X2 Pro)");
