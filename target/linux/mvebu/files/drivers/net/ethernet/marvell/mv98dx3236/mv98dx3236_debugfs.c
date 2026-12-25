// SPDX-License-Identifier: GPL-2.0-only
/*
 * Marvell Prestera 98DX3236 - register access for debugging
 *
 * /sys/kernel/debug/mv98dx3236/reg: write "ADDR" or "ADDR VALUE" (hex),
 * then read "ADDR VALUE" back from the same open file, e.g.
 * exec 3<>reg; echo ADDR >&3; head -n1 <&3. A read returns one line and
 * then end of file until the next write. Accesses outside the
 * MG unit go through the shared address completion register, so userspace
 * must not map the window itself while the driver runs: both sides would
 * redirect each other's accesses to a wrong unit.
 *
 * Copyright (C) 2026 Jan Froch
 */

#include <linux/debugfs.h>
#include <linux/fs.h>
#include <linux/slab.h>
#include <linux/uaccess.h>

#include "mv98dx3236.h"

struct mv98dx_dbg {
	struct mv98dx_priv *priv;
	u32 addr;
	char line[24];		/* "ADDR VALUE\n" of the current read */
	int len;
};

static int mv98dx_dbg_open(struct inode *inode, struct file *file)
{
	struct mv98dx_dbg *d = kzalloc(sizeof(*d), GFP_KERNEL);

	if (!d)
		return -ENOMEM;
	d->priv = inode->i_private;
	file->private_data = d;
	return 0;
}

static int mv98dx_dbg_release(struct inode *inode, struct file *file)
{
	kfree(file->private_data);
	return 0;
}

static ssize_t mv98dx_dbg_write(struct file *file, const char __user *ubuf,
				size_t count, loff_t *ppos)
{
	struct mv98dx_dbg *d = file->private_data;
	char buf[40];
	u32 addr, val;
	int n;

	if (count >= sizeof(buf))
		return -EINVAL;
	if (copy_from_user(buf, ubuf, count))
		return -EFAULT;
	buf[count] = 0;

	n = sscanf(buf, "%x %x", &addr, &val);
	if (n < 1 || addr & 3)
		return -EINVAL;
	d->addr = addr;
	if (n == 2)
		mv98dx_write(d->priv, addr, val);
	/* the next read returns the new register */
	*ppos = 0;
	return count;
}

static ssize_t mv98dx_dbg_read(struct file *file, char __user *ubuf,
			       size_t count, loff_t *ppos)
{
	struct mv98dx_dbg *d = file->private_data;

	/* one register read per line, also for byte-wise readers */
	if (!*ppos)
		d->len = scnprintf(d->line, sizeof(d->line), "%08x %08x\n",
				   d->addr, mv98dx_read(d->priv, d->addr));
	return simple_read_from_buffer(ubuf, count, ppos, d->line, d->len);
}

static const struct file_operations mv98dx_dbg_fops = {
	.owner = THIS_MODULE,
	.open = mv98dx_dbg_open,
	.release = mv98dx_dbg_release,
	.read = mv98dx_dbg_read,
	.write = mv98dx_dbg_write,
	.llseek = noop_llseek,
};

/* write "PORT [APPLY]" (24-27): RX training of the SFP+ lane, see dmesg */
static ssize_t mv98dx_dbg_train_write(struct file *file,
				      const char __user *ubuf, size_t count,
				      loff_t *ppos)
{
	struct mv98dx_priv *priv = file->private_data;
	unsigned int port, apply = 0;
	char buf[16];
	int ret;

	if (count >= sizeof(buf))
		return -EINVAL;
	if (copy_from_user(buf, ubuf, count))
		return -EFAULT;
	buf[count] = 0;
	if (sscanf(buf, "%u %u", &port, &apply) < 1 || port < 24 ||
	    port >= 24 + MV98DX_SFP_PORTS)
		return -EINVAL;
	ret = mv98dx_sfp_rx_train(priv, port, apply);
	return ret ? ret : count;
}

static const struct file_operations mv98dx_dbg_train_fops = {
	.owner = THIS_MODULE,
	.open = simple_open,
	.write = mv98dx_dbg_train_write,
	.llseek = noop_llseek,
};

void mv98dx_debugfs_init(struct mv98dx_priv *priv)
{
	priv->debugfs = debugfs_create_dir("mv98dx3236", NULL);
	debugfs_create_file("reg", 0600, priv->debugfs, priv, &mv98dx_dbg_fops);
	debugfs_create_file("rx_train", 0200, priv->debugfs, priv,
			    &mv98dx_dbg_train_fops);
}

void mv98dx_debugfs_exit(struct mv98dx_priv *priv)
{
	debugfs_remove_recursive(priv->debugfs);
	priv->debugfs = NULL;
}
