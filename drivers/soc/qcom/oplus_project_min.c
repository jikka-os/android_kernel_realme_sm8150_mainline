// SPDX-License-Identifier: GPL-2.0-only
/*
 * Minimal Oplus/OPPO SMEM project info + mainline compatibility hooks:
 *  - /proc/oppoVersion/* and /proc/oplusVersion/* (for stock rmt_storage)
 *  - /proc/touchpanel/* (for RealmeParts touch controls)
 *  - /sys/kernel/boot_slpi/{boot,ssr} (for sscrpcd & sensors.qti)
 *  - /dev/wlan character device (WIFI_DRIVER_STATE_CTRL_PARAM for Wi-Fi HAL)
 */

#include <linux/errno.h>
#include <linux/fs.h>
#include <linux/init.h>
#include <linux/kernel.h>
#include <linux/kobject.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/proc_fs.h>
#include <linux/seq_file.h>
#include <linux/soc/qcom/smem.h>
#include <linux/sysfs.h>
#include <linux/uaccess.h>
#include <linux/workqueue.h>

#define SMEM_PROJECT		135
#define MAX_OCP			6
#define FEATURE_COUNT		10
#define OCDT_VERSION_1_0	1

enum oplus_proc_field {
	FIELD_PROJECT_VERSION = 1,
	FIELD_PCB_VERSION,
	FIELD_RF_INFO,
	FIELD_MODEM_TYPE,
	FIELD_OPPO_BOOTMODE,
	FIELD_OPERATOR_NAME,
};

struct oplus_project_bcdt {
	u32 project_no;
	u32 dtsi_no;
	u32 audio_idx;
	u32 feature[FEATURE_COUNT];
};

struct oplus_project_scdt {
	u32 oppo_boot_mode;
	u32 rf;
	u32 pcb;
	u8 pmic_ocp[MAX_OCP];
	u8 operator_name;
	u8 reserved[15];
};

struct oplus_project_ecdt {
	u32 version;
	u32 is_confidential;
};

struct oplus_project_ocdt {
	u32 version;
	struct oplus_project_bcdt bcdt;
	struct oplus_project_scdt scdt;
	struct oplus_project_ecdt ecdt;
};

static struct oplus_project_ocdt *g_project;

static struct oplus_project_ocdt *oplus_get_project_info(void)
{
	size_t smem_size;
	void *smem_addr;

	if (g_project)
		return g_project;

	smem_addr = qcom_smem_get(QCOM_SMEM_HOST_ANY, SMEM_PROJECT, &smem_size);
	if (IS_ERR(smem_addr)) {
		pr_warn_once("oplus_project: failed to read SMEM %d: %ld\n",
			     SMEM_PROJECT, PTR_ERR(smem_addr));
		return NULL;
	}

	if (smem_size < sizeof(*g_project)) {
		pr_warn_once("oplus_project: SMEM %d size %zu < %zu\n",
			     SMEM_PROJECT, smem_size, sizeof(*g_project));
		return NULL;
	}

	g_project = smem_addr;
	pr_info("oplus_project: ver=%u prj=%u dtsi=%u rf=%u pcb=%u op=%u boot=%u\n",
		g_project->version, g_project->bcdt.project_no,
		g_project->bcdt.dtsi_no, g_project->scdt.rf,
		g_project->scdt.pcb, g_project->scdt.operator_name,
		g_project->scdt.oppo_boot_mode);
	return g_project;
}

static int oplus_project_show(struct seq_file *s, void *v)
{
	struct oplus_project_ocdt *p = oplus_get_project_info();
	unsigned long field = (unsigned long)s->private;

	if (!p) {
		seq_puts(s, "0");
		return 0;
	}

	switch (field) {
	case FIELD_PROJECT_VERSION:
		if (p->bcdt.project_no > 0x20000)
			seq_printf(s, "%X", p->bcdt.project_no);
		else
			seq_printf(s, "%u", p->bcdt.project_no);
		break;
	case FIELD_PCB_VERSION:
		seq_printf(s, "%u", p->scdt.pcb);
		break;
	case FIELD_OPPO_BOOTMODE:
		seq_printf(s, "%u", p->scdt.oppo_boot_mode);
		break;
	case FIELD_MODEM_TYPE:
	case FIELD_RF_INFO:
		seq_printf(s, "%u", p->scdt.rf);
		break;
	case FIELD_OPERATOR_NAME:
		if (p->version == OCDT_VERSION_1_0)
			seq_printf(s, "%d", -EINVAL);
		else
			seq_printf(s, "%u", p->scdt.operator_name);
		break;
	default:
		seq_puts(s, "0");
		break;
	}

	return 0;
}

static int oplus_project_open(struct inode *inode, struct file *file)
{
	return single_open(file, oplus_project_show, pde_data(inode));
}

static const struct proc_ops oplus_project_proc_ops = {
	.proc_open	= oplus_project_open,
	.proc_read	= seq_read,
	.proc_lseek	= seq_lseek,
	.proc_release	= single_release,
};

static void oplus_create_dir_entries(struct proc_dir_entry *dir)
{
	static const struct {
		const char *name;
		enum oplus_proc_field field;
	} entries[] = {
		{ "prjName", FIELD_PROJECT_VERSION },
		{ "prjVersion", FIELD_PROJECT_VERSION },
		{ "pcbVersion", FIELD_PCB_VERSION },
		{ "RFType", FIELD_RF_INFO },
		{ "modemType", FIELD_MODEM_TYPE },
		{ "operatorName", FIELD_OPERATOR_NAME },
		{ "oplusBootmode", FIELD_OPPO_BOOTMODE },
	};
	int i;

	if (!dir)
		return;

	for (i = 0; i < ARRAY_SIZE(entries); i++)
		proc_create_data(entries[i].name, 0444, dir,
				 &oplus_project_proc_ops,
				 (void *)(unsigned long)entries[i].field);
}

/* ---- /proc/touchpanel/* hooks for RealmeParts & S3706 offscreen gestures ---- */
static int tp_vals[8] = {
	0,    /* 0: game_switch_enable */
	0,    /* 1: oplus_tp_limit_enable */
	0,    /* 2: oplus_tp_direction */
	0,    /* 3: touch_filter */
	0,    /* 4: aod_dt2w_enable */
	1,    /* 5: double_tap_enable */
	0x02, /* 6: double_tap_enable_indep (bit 1 = DouTap enabled by default) */
	0,    /* 7: fp_enable (Goodix optical UDFPS touch enable) */
};

static void (*g_tp_screen_cb)(bool screen_off, void *data);
static void *g_tp_screen_data;
static bool g_tp_screen_off;

int jikka_tp_get_gesture_mask(void)
{
	int mask = tp_vals[6];

	if (tp_vals[5] || tp_vals[4])
		mask |= BIT(1);
	return mask;
}
EXPORT_SYMBOL_GPL(jikka_tp_get_gesture_mask);

void jikka_tp_register_screen_cb(void (*cb)(bool screen_off, void *data), void *data)
{
	g_tp_screen_cb = cb;
	g_tp_screen_data = data;
}
EXPORT_SYMBOL_GPL(jikka_tp_register_screen_cb);

void jikka_tp_notify_screen_off(bool screen_off)
{
	g_tp_screen_off = screen_off;
	if (g_tp_screen_cb)
		g_tp_screen_cb(screen_off, g_tp_screen_data);
}
EXPORT_SYMBOL_GPL(jikka_tp_notify_screen_off);

static int tp_proc_show(struct seq_file *s, void *v)
{
	unsigned long idx = (unsigned long)s->private;

	seq_printf(s, "%d\n", idx < ARRAY_SIZE(tp_vals) ? tp_vals[idx] : 0);
	return 0;
}

static int tp_proc_open(struct inode *inode, struct file *file)
{
	return single_open(file, tp_proc_show, pde_data(inode));
}

static ssize_t tp_proc_write(struct file *file, const char __user *ubuf,
			     size_t count, loff_t *ppos)
{
	unsigned long idx = (unsigned long)pde_data(file_inode(file));
	char kbuf[16];
	int val = 0;

	if (count >= sizeof(kbuf))
		return -EINVAL;
	if (copy_from_user(kbuf, ubuf, count))
		return -EFAULT;
	kbuf[count] = '\0';
	if (kstrtoint(strim(kbuf), 0, &val) == 0 && idx < ARRAY_SIZE(tp_vals)) {
		tp_vals[idx] = val;
		if (idx == 5) {
			if (val)
				tp_vals[6] |= BIT(1);
			else
				tp_vals[6] &= ~BIT(1);
		}
	}
	return count;
}

static const struct proc_ops tp_proc_ops = {
	.proc_open	= tp_proc_open,
	.proc_read	= seq_read,
	.proc_write	= tp_proc_write,
	.proc_lseek	= seq_lseek,
	.proc_release	= single_release,
};

/* ---- /sys/kernel/boot_slpi/{boot,ssr} for sscrpcd & sensors.qti ---- */
static int boot_slpi_state = 1;

static ssize_t boot_show(struct kobject *kobj, struct kobj_attribute *attr, char *buf)
{
	return sysfs_emit(buf, "%d\n", boot_slpi_state);
}

static ssize_t boot_store(struct kobject *kobj, struct kobj_attribute *attr,
			  const char *buf, size_t count)
{
	boot_slpi_state = 1;
	return count;
}

static ssize_t ssr_show(struct kobject *kobj, struct kobj_attribute *attr, char *buf)
{
	return sysfs_emit(buf, "0\n");
}

static ssize_t ssr_store(struct kobject *kobj, struct kobj_attribute *attr,
			 const char *buf, size_t count)
{
	return count;
}

static struct kobj_attribute boot_slpi_boot_attr = __ATTR_RW(boot);
static struct kobj_attribute boot_slpi_ssr_attr = __ATTR_RW(ssr);

static struct attribute *boot_slpi_attrs[] = {
	&boot_slpi_boot_attr.attr,
	&boot_slpi_ssr_attr.attr,
	NULL,
};

static const struct attribute_group boot_slpi_group = {
	.attrs = boot_slpi_attrs,
};

/* ---- /dev/wlan state control device for Android Wi-Fi HAL (ath10k_snoc) ---- */
static char wlan_state_buf[16] = "ON\n";

static ssize_t wlan_dev_read(struct file *f, char __user *ubuf,
			     size_t count, loff_t *ppos)
{
	return simple_read_from_buffer(ubuf, count, ppos,
				       wlan_state_buf, strlen(wlan_state_buf));
}

static ssize_t wlan_dev_write(struct file *f, const char __user *ubuf,
			      size_t count, loff_t *ppos)
{
	size_t n = min(count, sizeof(wlan_state_buf) - 1);

	if (copy_from_user(wlan_state_buf, ubuf, n))
		return -EFAULT;
	wlan_state_buf[n] = '\0';
	return count;
}

static const struct file_operations wlan_dev_fops = {
	.owner	= THIS_MODULE,
	.read	= wlan_dev_read,
	.write	= wlan_dev_write,
	.llseek	= noop_llseek,
};

static struct miscdevice wlan_miscdev = {
	.minor	= MISC_DYNAMIC_MINOR,
	.name	= "wlan",
	.fops	= &wlan_dev_fops,
	.mode	= 0666,
};

/* ---- SMEM_SENSOR (130) for Realme X2 Pro (19781) SLPI sensor_devinfo ---- */
struct oplus_sensor_feature {
	int reg[10];
	int parameter[25];
	int feature[10];
};

struct oplus_sensor_hw {
	u8 sensor_name;
	u8 bus_number;
	u8 direction;
	u8 irq_number;
	struct oplus_sensor_feature feature;
};

struct oplus_sensor_vector {
	int sensor_id;
	struct oplus_sensor_hw hw[2];
};

struct oplus_sensor_algorithm {
	int sensor_id;
	int parameter[15];
	int feature[5];
};

struct oplus_sensor_info {
	int magic_num;
	struct oplus_sensor_vector s_vector[9];
	struct oplus_sensor_algorithm a_vector[6];
};

static struct delayed_work oplus_sensor_smem_work;
static int oplus_sensor_smem_retries;

static void oplus_sensor_smem_work_fn(struct work_struct *work)
{
	static const int soft_mag[18] = {
		9978, 0, 0, 0, 476, 0, 171, 0, 10217, 0,
		169, 1, 307, 1, 627, 0, 11088, 0
	};
	struct oplus_sensor_info *chip;
	size_t smem_size = 0;
	int ret;

	ret = qcom_smem_alloc(QCOM_SMEM_HOST_ANY, 130, sizeof(*chip));
	if (ret == -EPROBE_DEFER && ++oplus_sensor_smem_retries < 40) {
		schedule_delayed_work(&oplus_sensor_smem_work, msecs_to_jiffies(500));
		return;
	}
	if (ret && ret != -EEXIST) {
		pr_warn("oplus_sensor: smem alloc 130 failed: %d\n", ret);
		return;
	}
	chip = qcom_smem_get(QCOM_SMEM_HOST_ANY, 130, &smem_size);
	if (IS_ERR(chip) || smem_size < sizeof(*chip)) {
		pr_warn("oplus_sensor: smem get 130 failed (size=%zu)\n", smem_size);
		return;
	}
	memset(chip, 0, sizeof(*chip));

	/* OPLUS_ACCEL (0): LSM6DS3 (0x04), direction=0 */
	chip->s_vector[0].sensor_id = 0;
	chip->s_vector[0].hw[0].sensor_name = 0x04;
	chip->s_vector[0].hw[0].bus_number = 0xff;
	chip->s_vector[0].hw[0].direction = 0;
	chip->s_vector[0].hw[0].irq_number = 0xff;

	/* OPLUS_MAG (2): MMC5603 (0x02), direction=2 */
	chip->s_vector[2].sensor_id = 2;
	chip->s_vector[2].hw[0].sensor_name = 0x02;
	chip->s_vector[2].hw[0].bus_number = 0xff;
	chip->s_vector[2].hw[0].direction = 2;
	chip->s_vector[2].hw[0].irq_number = 0xff;
	memcpy(chip->s_vector[2].hw[0].feature.parameter, soft_mag, sizeof(soft_mag));

	/* Virtual algos: pickup_detect(0), lux_aod(1), fp_display(3), free_fall(4) */
	chip->a_vector[0].sensor_id = 0;
	chip->a_vector[0].feature[0] = 1;
	chip->a_vector[0].parameter[0] = 0;
	chip->a_vector[1].sensor_id = 1;
	chip->a_vector[1].parameter[0] = 12;
	chip->a_vector[1].parameter[1] = 50;
	chip->a_vector[1].parameter[2] = 1;
	chip->a_vector[3].sensor_id = 3;
	chip->a_vector[3].parameter[0] = 0;
	chip->a_vector[4].sensor_id = 4;

	pr_info("oplus_sensor: populated SMEM_SENSOR(130) for 19781 (LSM6DS3+MMC5603) after %d retries\n",
		oplus_sensor_smem_retries);
}

static int __init oplus_sensor_smem_init(void)
{
	INIT_DELAYED_WORK(&oplus_sensor_smem_work, oplus_sensor_smem_work_fn);
	schedule_delayed_work(&oplus_sensor_smem_work, msecs_to_jiffies(500));
	return 0;
}
late_initcall(oplus_sensor_smem_init);

static int devinfo_lcd_show(struct seq_file *s, void *v)
{
	seq_puts(s, "Device version:\t\tSOFEF03F_M\nDevice manufacture:\t\tsamsung1024\n");
	return 0;
}

static int devinfo_lcd_open(struct inode *inode, struct file *file)
{
	return single_open(file, devinfo_lcd_show, NULL);
}

static const struct proc_ops devinfo_lcd_proc_ops = {
	.proc_open	= devinfo_lcd_open,
	.proc_read	= seq_read,
	.proc_lseek	= seq_lseek,
	.proc_release	= single_release,
};

static int __init oplus_project_min_init(void)
{
	static const char * const tp_names[] = {
		"game_switch_enable",
		"oplus_tp_limit_enable",
		"oplus_tp_direction",
		"touch_filter",
		"aod_dt2w_enable",
		"double_tap_enable",
		"double_tap_enable_indep",
		"fp_enable",
	};
	struct proc_dir_entry *tp_dir, *devinfo_dir;
	struct kobject *slpi_kobj;
	int i;

	oplus_create_dir_entries(proc_mkdir("oppoVersion", NULL));
	oplus_create_dir_entries(proc_mkdir("oplusVersion", NULL));

	devinfo_dir = proc_mkdir("devinfo", NULL);
	if (devinfo_dir)
		proc_create("lcd", 0444, devinfo_dir, &devinfo_lcd_proc_ops);

	tp_dir = proc_mkdir("touchpanel", NULL);
	if (tp_dir) {
		for (i = 0; i < ARRAY_SIZE(tp_names); i++)
			proc_create_data(tp_names[i], 0666, tp_dir,
					 &tp_proc_ops,
					 (void *)(unsigned long)i);
	}

	slpi_kobj = kobject_create_and_add("boot_slpi", kernel_kobj);
	if (slpi_kobj) {
		if (sysfs_create_group(slpi_kobj, &boot_slpi_group))
			pr_warn("oplus_project: failed to create boot_slpi sysfs\n");
	}

	if (misc_register(&wlan_miscdev))
		pr_warn("oplus_project: failed to register /dev/wlan\n");

	return 0;
}
late_initcall(oplus_project_min_init);
