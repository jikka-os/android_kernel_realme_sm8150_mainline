// SPDX-License-Identifier: GPL-2.0
/*
 * Minimal /sys/bus/msm_subsys/devices/subsys{0..3}/{name,state} compat bus
 * for QTI userspace daemons (libmdmdetect, netmgrd, imsdatadaemon, qcrild)
 * on mainline Linux 6.17.
 */
#include <linux/devfreq.h>
#include <linux/device.h>
#include <linux/ktime.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_qos.h>
#include <linux/power_supply.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/sysfs.h>
#include <linux/units.h>

/* Live FPS counter exported to RealmeParts at:
 * /sys/devices/platform/soc/ae00000.qcom,mdss_mdp/drm/card0/sde-crtc-0/measured_fps
 */
static DEFINE_SPINLOCK(jikka_fps_lock);
static u64 jikka_fps_win_start_ns;
static u64 jikka_fps_last_frame_ns;
static u32 jikka_fps_frames;
static u32 jikka_fps_x10;

void jikka_fps_record_frame(void)
{
	unsigned long flags;
	u64 now = ktime_get_boottime_ns();

	spin_lock_irqsave(&jikka_fps_lock, flags);
	if (!jikka_fps_win_start_ns)
		jikka_fps_win_start_ns = now;
	jikka_fps_frames++;
	jikka_fps_last_frame_ns = now;
	if (now - jikka_fps_win_start_ns >= 500000000ULL) {
		u64 dt_ms = (now - jikka_fps_win_start_ns) / 1000000ULL;
		if (dt_ms > 0)
			jikka_fps_x10 = (u32)((u64)jikka_fps_frames * 10000ULL / dt_ms);
		jikka_fps_frames = 0;
		jikka_fps_win_start_ns = now;
	}
	spin_unlock_irqrestore(&jikka_fps_lock, flags);
}
EXPORT_SYMBOL_GPL(jikka_fps_record_frame);

static ssize_t measured_fps_show(struct kobject *kobj,
				 struct kobj_attribute *attr, char *buf)
{
	unsigned long flags;
	u64 now = ktime_get_boottime_ns();
	u32 fps10;

	spin_lock_irqsave(&jikka_fps_lock, flags);
	if (jikka_fps_last_frame_ns && (now - jikka_fps_last_frame_ns) > 1200000000ULL)
		fps10 = 0;
	else
		fps10 = jikka_fps_x10;
	spin_unlock_irqrestore(&jikka_fps_lock, flags);

	return sysfs_emit(buf, "fps: %u.%u\n", fps10 / 10, fps10 % 10);
}
static struct kobj_attribute measured_fps_attr = __ATTR_RO(measured_fps);

static struct kobject *fps_kobj_mdp, *fps_kobj_drm, *fps_kobj_card0, *fps_kobj_crtc0;

static void jikka_fps_sysfs_init(void)
{
	struct device *soc_dev;

	soc_dev = bus_find_device_by_name(&platform_bus_type, NULL, "soc");
	if (!soc_dev)
		soc_dev = bus_find_device_by_name(&platform_bus_type, NULL, "soc@0");
	if (!soc_dev) {
		pr_warn("msm_subsys_compat: soc platform device not found for measured_fps\n");
		return;
	}

	fps_kobj_mdp = kobject_create_and_add("ae00000.qcom,mdss_mdp", &soc_dev->kobj);
	put_device(soc_dev);
	if (!fps_kobj_mdp)
		return;
	fps_kobj_drm = kobject_create_and_add("drm", fps_kobj_mdp);
	if (!fps_kobj_drm)
		return;
	fps_kobj_card0 = kobject_create_and_add("card0", fps_kobj_drm);
	if (!fps_kobj_card0)
		return;
	fps_kobj_crtc0 = kobject_create_and_add("sde-crtc-0", fps_kobj_card0);
	if (!fps_kobj_crtc0)
		return;
	if (sysfs_create_file(fps_kobj_crtc0, &measured_fps_attr.attr) == 0)
		pr_info("msm_subsys_compat: registered RealmeParts measured_fps sysfs node\n");
}

static void jikka_fps_sysfs_exit(void)
{
	if (fps_kobj_crtc0) {
		sysfs_remove_file(fps_kobj_crtc0, &measured_fps_attr.attr);
		kobject_put(fps_kobj_crtc0);
	}
	kobject_put(fps_kobj_card0);
	kobject_put(fps_kobj_drm);
	kobject_put(fps_kobj_mdp);
}

/* Compat /sys/class/kgsl/kgsl-3d0/{max_gpuclk,throttling} bridged to 2c00000.gpu devfreq */
static struct class *kgsl_class;
static struct device *kgsl_dev;
static unsigned long kgsl_max_gpuclk_hz = 675000000UL;
static int kgsl_throttling = 1;

static struct devfreq *jikka_get_gpu_devfreq(void)
{
	struct device_node *np;
	struct devfreq *df;

	np = of_find_compatible_node(NULL, NULL, "qcom,adreno-640.2");
	if (!np)
		np = of_find_compatible_node(NULL, NULL, "qcom,adreno");
	if (!np)
		return NULL;
	df = devfreq_get_devfreq_by_node(np);
	of_node_put(np);
	return IS_ERR(df) ? NULL : df;
}

static ssize_t max_gpuclk_show(struct device *dev, struct device_attribute *attr,
			       char *buf)
{
	struct devfreq *df = jikka_get_gpu_devfreq();
	unsigned long val = kgsl_max_gpuclk_hz;

	if (df) {
		s32 khz = dev_pm_qos_read_value(df->dev.parent, DEV_PM_QOS_MAX_FREQUENCY);
		if (khz > 0 && khz < PM_QOS_MAX_FREQUENCY_DEFAULT_VALUE)
			val = (unsigned long)khz * HZ_PER_KHZ;
	}
	return sysfs_emit(buf, "%lu\n", val);
}

static ssize_t max_gpuclk_store(struct device *dev, struct device_attribute *attr,
				const char *buf, size_t count)
{
	struct devfreq *df;
	unsigned long val;

	if (kstrtoul(buf, 0, &val))
		return -EINVAL;
	if (val < 257000000UL)
		val = 257000000UL;
	if (val > 675000000UL)
		val = 675000000UL;
	kgsl_max_gpuclk_hz = val;

	df = jikka_get_gpu_devfreq();
	if (df && dev_pm_qos_request_active(&df->user_max_freq_req))
		dev_pm_qos_update_request(&df->user_max_freq_req,
					  DIV_ROUND_UP(val, HZ_PER_KHZ));
	return count;
}
static DEVICE_ATTR_RW(max_gpuclk);

static ssize_t throttling_show(struct device *dev, struct device_attribute *attr,
			       char *buf)
{
	return sysfs_emit(buf, "%d\n", kgsl_throttling);
}

static ssize_t throttling_store(struct device *dev, struct device_attribute *attr,
				const char *buf, size_t count)
{
	int val;

	if (kstrtoint(buf, 0, &val))
		return -EINVAL;
	kgsl_throttling = val ? 1 : 0;
	return count;
}
static DEVICE_ATTR_RW(throttling);

static struct attribute *kgsl_attrs[] = {
	&dev_attr_max_gpuclk.attr,
	&dev_attr_throttling.attr,
	NULL,
};
ATTRIBUTE_GROUPS(kgsl);

/* Compat /sys/class/power_supply/usb/otg_switch for RealmeParts OTG toggle */
static struct power_supply *usb_compat_psy;
static int usb_otg_switch;

static ssize_t otg_switch_show(struct device *dev, struct device_attribute *attr,
			       char *buf)
{
	return sysfs_emit(buf, "%d\n", usb_otg_switch);
}

static ssize_t otg_switch_store(struct device *dev, struct device_attribute *attr,
				const char *buf, size_t count)
{
	int val;

	if (kstrtoint(buf, 0, &val))
		return -EINVAL;
	usb_otg_switch = val ? 1 : 0;
	return count;
}
static DEVICE_ATTR_RW(otg_switch);

static struct attribute *usb_compat_attrs[] = {
	&dev_attr_otg_switch.attr,
	NULL,
};
ATTRIBUTE_GROUPS(usb_compat);

static enum power_supply_property usb_compat_props[] = {
	POWER_SUPPLY_PROP_ONLINE,
};

static int usb_compat_get_prop(struct power_supply *psy,
			       enum power_supply_property psp,
			       union power_supply_propval *val)
{
	if (psp == POWER_SUPPLY_PROP_ONLINE) {
		val->intval = 0;
		return 0;
	}
	return -EINVAL;
}

static const struct power_supply_desc usb_compat_desc = {
	.name = "usb",
	.type = POWER_SUPPLY_TYPE_USB,
	.properties = usb_compat_props,
	.num_properties = ARRAY_SIZE(usb_compat_props),
	.get_property = usb_compat_get_prop,
};

struct msm_subsys_dev {
	struct device dev;
	const char *subsys_name;
};

static const char *const subsys_names[] = {
	"modem",
	"adsp",
	"slpi",
	"cdsp",
};

static ssize_t name_show(struct device *dev, struct device_attribute *attr,
			 char *buf)
{
	struct msm_subsys_dev *sdev = container_of(dev, struct msm_subsys_dev, dev);

	return sysfs_emit(buf, "%s\n", sdev->subsys_name);
}
static DEVICE_ATTR_RO(name);

static ssize_t state_show(struct device *dev, struct device_attribute *attr,
			  char *buf)
{
	return sysfs_emit(buf, "ONLINE\n");
}
static DEVICE_ATTR_RO(state);

static struct attribute *msm_subsys_attrs[] = {
	&dev_attr_name.attr,
	&dev_attr_state.attr,
	NULL,
};
ATTRIBUTE_GROUPS(msm_subsys);

static const struct bus_type msm_subsys_bus_type = {
	.name = "msm_subsys",
	.dev_groups = msm_subsys_groups,
};

static void msm_subsys_dev_release(struct device *dev)
{
	struct msm_subsys_dev *sdev = container_of(dev, struct msm_subsys_dev, dev);

	kfree(sdev);
}

static struct msm_subsys_dev *sdevs[ARRAY_SIZE(subsys_names)];

static int __init msm_subsys_compat_init(void)
{
	int ret, i;

	ret = bus_register(&msm_subsys_bus_type);
	if (ret)
		return ret;

	for (i = 0; i < ARRAY_SIZE(subsys_names); i++) {
		struct msm_subsys_dev *sdev = kzalloc(sizeof(*sdev), GFP_KERNEL);
		if (!sdev)
			continue;
		sdev->subsys_name = subsys_names[i];
		sdev->dev.bus = &msm_subsys_bus_type;
		sdev->dev.release = msm_subsys_dev_release;
		dev_set_name(&sdev->dev, "subsys%d", i);
		ret = device_register(&sdev->dev);
		if (ret) {
			put_device(&sdev->dev);
			continue;
		}
		sdevs[i] = sdev;
	}

	jikka_fps_sysfs_init();

	kgsl_class = class_create("kgsl");
	if (!IS_ERR(kgsl_class)) {
		kgsl_dev = device_create_with_groups(kgsl_class, NULL, 0, NULL,
						     kgsl_groups, "kgsl-3d0");
		if (IS_ERR(kgsl_dev))
			kgsl_dev = NULL;
	} else {
		kgsl_class = NULL;
	}

	{
		struct power_supply_config psy_cfg = {
			.attr_grp = usb_compat_groups,
		};
		if (sdevs[0]) {
			usb_compat_psy = power_supply_register(&sdevs[0]->dev,
							       &usb_compat_desc,
							       &psy_cfg);
			if (IS_ERR(usb_compat_psy))
				usb_compat_psy = NULL;
		}
	}

	pr_info("msm_subsys_compat: registered /sys/bus/msm_subsys, measured_fps, kgsl-3d0, usb/otg_switch\n");
	return 0;
}

static void __exit msm_subsys_compat_exit(void)
{
	int i;

	if (usb_compat_psy)
		power_supply_unregister(usb_compat_psy);
	if (kgsl_dev)
		device_unregister(kgsl_dev);
	if (kgsl_class)
		class_destroy(kgsl_class);
	jikka_fps_sysfs_exit();

	for (i = 0; i < ARRAY_SIZE(subsys_names); i++) {
		if (sdevs[i])
			device_unregister(&sdevs[i]->dev);
	}
	bus_unregister(&msm_subsys_bus_type);
}

module_init(msm_subsys_compat_init);
module_exit(msm_subsys_compat_exit);
MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("Mainline /sys/bus/msm_subsys compat for QTI libmdmdetect");
