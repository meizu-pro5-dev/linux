// SPDX-License-Identifier: GPL-2.0
#include <linux/fs.h>
#include <linux/init.h>
#include <linux/proc_fs.h>
#include <linux/seq_file.h>
#include "internal.h"

static struct proc_dir_entry *cmdline_pde;

static int cmdline_proc_show(struct seq_file *m, void *v)
{
	seq_puts(m, saved_command_line);
	seq_putc(m, '\n');
	return 0;
}

void __init proc_cmdline_update_size(void)
{
	if (cmdline_pde)
		proc_set_size(cmdline_pde, saved_command_line_len + 1);
}

static int __init proc_cmdline_init(void)
{
	cmdline_pde = proc_create_single("cmdline", 0, NULL, cmdline_proc_show);
	pde_make_permanent(cmdline_pde);
	cmdline_pde->size = saved_command_line_len + 1;
	return 0;
}
fs_initcall(proc_cmdline_init);
