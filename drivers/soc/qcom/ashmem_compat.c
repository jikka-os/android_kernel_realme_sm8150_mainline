// SPDX-License-Identifier: GPL-2.0-only
/*
 * Minimal /dev/ashmem compatibility driver for Linux 6.17 + Android 17.
 * Backed by shmem_file_setup() so Chrome/WebView isolated sandboxed processes
 * (whose seccomp blocks readlink(/proc/self/fd/N) for memfd detection) work
 * cleanly without spinning on stat("/dev/ashmem").
 */

#include <linux/fs.h>
#include <linux/init.h>
#include <linux/ioctl.h>
#include <linux/miscdevice.h>
#include <linux/mm.h>
#include <linux/mman.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/shmem_fs.h>
#include <linux/slab.h>
#include <linux/uaccess.h>

#define ASHMEM_PROT_MASK	(PROT_READ | PROT_WRITE | PROT_EXEC)

#define ASHMEM_NAME_LEN		256
#define ASHMEM_NAME_PREFIX	"dev/ashmem/"

#define ASHMEM_NOT_PURGED	0
#define ASHMEM_IS_PINNED	1

#define __ASHMEMIOC		0x77
#define ASHMEM_SET_NAME		_IOW(__ASHMEMIOC, 1, char[ASHMEM_NAME_LEN])
#define ASHMEM_GET_NAME		_IOR(__ASHMEMIOC, 2, char[ASHMEM_NAME_LEN])
#define ASHMEM_SET_SIZE		_IOW(__ASHMEMIOC, 3, size_t)
#define COMPAT_ASHMEM_SET_SIZE	_IOW(__ASHMEMIOC, 3, u32)
#define ASHMEM_GET_SIZE		_IO(__ASHMEMIOC, 4)
#define ASHMEM_SET_PROT_MASK	_IOW(__ASHMEMIOC, 5, unsigned long)
#define COMPAT_ASHMEM_SET_PROT_MASK _IOW(__ASHMEMIOC, 5, u32)
#define ASHMEM_GET_PROT_MASK	_IO(__ASHMEMIOC, 6)
#define ASHMEM_PIN		_IOW(__ASHMEMIOC, 7, struct ashmem_pin)
#define ASHMEM_UNPIN		_IOW(__ASHMEMIOC, 8, struct ashmem_pin)
#define ASHMEM_GET_PIN_STATUS	_IO(__ASHMEMIOC, 9)
#define ASHMEM_PURGE_ALL_CACHES	_IO(__ASHMEMIOC, 10)

struct ashmem_pin {
	u32 offset;
	u32 len;
};

struct ashmem_area {
	char name[ASHMEM_NAME_LEN];
	struct file *file;
	size_t size;
	unsigned long prot_mask;
	struct mutex lock;
};

static int ashmem_open(struct inode *inode, struct file *file)
{
	struct ashmem_area *asma;

	asma = kzalloc(sizeof(*asma), GFP_KERNEL);
	if (!asma)
		return -ENOMEM;

	strscpy(asma->name, ASHMEM_NAME_PREFIX, sizeof(asma->name));
	asma->prot_mask = ASHMEM_PROT_MASK;
	mutex_init(&asma->lock);
	file->private_data = asma;
	return 0;
}

static int ashmem_release(struct inode *inode, struct file *file)
{
	struct ashmem_area *asma = file->private_data;

	if (asma) {
		if (asma->file)
			fput(asma->file);
		kfree(asma);
	}
	return 0;
}

static ssize_t ashmem_read_iter(struct kiocb *iocb, struct iov_iter *iter)
{
	struct ashmem_area *asma = iocb->ki_filp->private_data;
	ssize_t ret;

	mutex_lock(&asma->lock);
	if (!asma->file) {
		mutex_unlock(&asma->lock);
		return 0;
	}
	get_file(asma->file);
	mutex_unlock(&asma->lock);

	ret = vfs_iter_read(asma->file, iter, &iocb->ki_pos, 0);
	fput(asma->file);
	return ret;
}

static loff_t ashmem_llseek(struct file *file, loff_t offset, int origin)
{
	struct ashmem_area *asma = file->private_data;
	loff_t ret;

	mutex_lock(&asma->lock);
	if (!asma->file) {
		mutex_unlock(&asma->lock);
		return -EINVAL;
	}
	ret = vfs_llseek(asma->file, offset, origin);
	if (ret >= 0)
		file->f_pos = ret;
	mutex_unlock(&asma->lock);
	return ret;
}

static int ashmem_mmap(struct file *file, struct vm_area_struct *vma)
{
	struct ashmem_area *asma = file->private_data;
	int ret = 0;

	mutex_lock(&asma->lock);
	if (!asma->size) {
		ret = -EINVAL;
		goto out;
	}
	if (!asma->file) {
		struct file *vmfile;

		vmfile = shmem_file_setup(asma->name, asma->size, VM_NORESERVE);
		if (IS_ERR(vmfile)) {
			ret = PTR_ERR(vmfile);
			goto out;
		}
		vmfile->f_mode |= FMODE_LSEEK;
		asma->file = vmfile;
	}
	get_file(asma->file);
	vma_set_file(vma, asma->file);
	fput(asma->file);

	if (asma->file->f_op && asma->file->f_op->mmap)
		ret = asma->file->f_op->mmap(asma->file, vma);
out:
	mutex_unlock(&asma->lock);
	return ret;
}

static long ashmem_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
	struct ashmem_area *asma = file->private_data;
	long ret = -ENOTTY;

	switch (cmd) {
	case ASHMEM_SET_NAME: {
		char local_name[ASHMEM_NAME_LEN];

		if (strncpy_from_user(local_name, (void __user *)arg,
				      sizeof(local_name)) < 0)
			return -EFAULT;
		local_name[sizeof(local_name) - 1] = '\0';
		mutex_lock(&asma->lock);
		if (asma->file) {
			ret = -EINVAL;
		} else {
			snprintf(asma->name, sizeof(asma->name), "%s%s",
				 ASHMEM_NAME_PREFIX, local_name);
			ret = 0;
		}
		mutex_unlock(&asma->lock);
		break;
	}
	case ASHMEM_GET_NAME: {
		size_t plen = strlen(ASHMEM_NAME_PREFIX);
		char local_name[ASHMEM_NAME_LEN];

		mutex_lock(&asma->lock);
		strscpy(local_name,
			asma->name[plen] ? asma->name + plen : "none",
			sizeof(local_name));
		mutex_unlock(&asma->lock);
		ret = copy_to_user((void __user *)arg, local_name,
				   strlen(local_name) + 1) ? -EFAULT : 0;
		break;
	}
	case ASHMEM_SET_SIZE:
	case COMPAT_ASHMEM_SET_SIZE:
		mutex_lock(&asma->lock);
		if (asma->file) {
			ret = -EINVAL;
		} else {
			asma->size = (size_t)arg;
			ret = 0;
		}
		mutex_unlock(&asma->lock);
		break;
	case ASHMEM_GET_SIZE:
		ret = asma->size;
		break;
	case ASHMEM_SET_PROT_MASK:
	case COMPAT_ASHMEM_SET_PROT_MASK:
		mutex_lock(&asma->lock);
		asma->prot_mask = arg & ASHMEM_PROT_MASK;
		ret = 0;
		mutex_unlock(&asma->lock);
		break;
	case ASHMEM_GET_PROT_MASK:
		ret = asma->prot_mask;
		break;
	case ASHMEM_PIN:
	case ASHMEM_UNPIN:
		ret = ASHMEM_NOT_PURGED;
		break;
	case ASHMEM_GET_PIN_STATUS:
		ret = ASHMEM_IS_PINNED;
		break;
	case ASHMEM_PURGE_ALL_CACHES:
		ret = 0;
		break;
	}

	return ret;
}

static const struct file_operations ashmem_fops = {
	.owner = THIS_MODULE,
	.open = ashmem_open,
	.release = ashmem_release,
	.read_iter = ashmem_read_iter,
	.llseek = ashmem_llseek,
	.mmap = ashmem_mmap,
	.unlocked_ioctl = ashmem_ioctl,
	.compat_ioctl = ashmem_ioctl,
};

static struct miscdevice ashmem_misc = {
	.minor = MISC_DYNAMIC_MINOR,
	.name = "ashmem",
	.fops = &ashmem_fops,
	.mode = 0666,
};

static int __init ashmem_compat_init(void)
{
	return misc_register(&ashmem_misc);
}
device_initcall(ashmem_compat_init);

MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("Minimal /dev/ashmem shmem compatibility driver");
