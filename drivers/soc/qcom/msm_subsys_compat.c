// SPDX-License-Identifier: GPL-2.0
/*
 * Minimal /sys/bus/msm_subsys/devices/subsys{0..3}/{name,state} compat bus
 * for QTI userspace daemons (libmdmdetect, netmgrd, imsdatadaemon, qcrild)
 * on mainline Linux 6.17.
 */
#include <linux/device.h>
#include <linux/module.h>
#include <linux/slab.h>
#include <linux/sysfs.h>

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

	pr_info("msm_subsys_compat: registered /sys/bus/msm_subsys/devices/subsys0..3\n");
	return 0;
}

static void __exit msm_subsys_compat_exit(void)
{
	int i;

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
