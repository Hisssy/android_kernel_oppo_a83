/* SPDX-License-Identifier: GPL-2.0 */
#include <linux/fs.h>
#include <linux/init.h>
#include <linux/of.h>
#include <linux/proc_fs.h>
#include <linux/seq_file.h>

static struct {
	const char *property;
	const char *filename;
	u32 value;
} a83_project_fields[] = {
	{ "nProject", "prjVersion" },
	{ "nPCBVersion", "pcbVersion" },
	{ "nOperator", "operatorName" },
	{ "nModem", "modemType" },
};

static int a83_project_show(struct seq_file *seq, void *unused)
{
	const u32 *value = seq->private;

	seq_printf(seq, "%u", *value);
	return 0;
}

static int a83_project_open(struct inode *inode, struct file *file)
{
	return single_open(file, a83_project_show, PDE_DATA(inode));
}

static const struct file_operations a83_project_fops = {
	.open = a83_project_open,
	.read = seq_read,
	.llseek = seq_lseek,
	.release = single_release,
};

static int __init a83_project_info_init(void)
{
	struct device_node *node;
	struct proc_dir_entry *directory;
	unsigned int i;
	int ret = 0;

	node = of_find_node_by_path("/oppo_project");
	if (!node)
		return 0;

	for (i = 0; i < ARRAY_SIZE(a83_project_fields); i++) {
		ret = of_property_read_u32(node, a83_project_fields[i].property,
					   &a83_project_fields[i].value);
		if (ret)
			break;
	}
	of_node_put(node);
	if (ret)
		return ret;
	/* A zero project is the unpatched DTB, unlike a valid zero PCB/modem. */
	if (!a83_project_fields[0].value) {
		pr_warn("a83: LK did not populate /oppo_project\n");
		return 0;
	}

	directory = proc_mkdir("oppoVersion", NULL);
	if (!directory)
		return -ENOMEM;
	for (i = 0; i < ARRAY_SIZE(a83_project_fields); i++) {
		if (!proc_create_data(a83_project_fields[i].filename, 0444,
				      directory, &a83_project_fops,
				      &a83_project_fields[i].value)) {
			proc_remove(directory);
			return -ENOMEM;
		}
	}
	return 0;
}
device_initcall(a83_project_info_init);
