// SPDX-License-Identifier: GPL-2.0
// 只观察大核策略域。cpufreq 串行化同一策略的变频对，完成后再发布。
#include <linux/cpufreq.h>
#include <linux/debugfs.h>
#include <linux/module.h>
#include <linux/seq_file.h>
#include <linux/timekeeping.h>

struct transition {
	u64 begin, end;
	u32 old, next, enter_cpu, leave_cpu;
};
static struct transition events[16384];
static unsigned int count;
static struct dentry *entry;

static int record(struct notifier_block *nb, unsigned long type, void *data)
{
	struct cpufreq_freqs *f = data;
	struct transition *t;

	if (f->policy->cpu != 6 || count == ARRAY_SIZE(events))
		return NOTIFY_DONE;
	t = events + count;
	if (type == CPUFREQ_PRECHANGE) {
		t->begin = ktime_get_ns();
		t->enter_cpu = raw_smp_processor_id();
		t->old = f->old;
		t->next = f->new;
	} else if (type == CPUFREQ_POSTCHANGE && t->begin) {
		t->end = ktime_get_ns();
		t->leave_cpu = raw_smp_processor_id();
		smp_store_release(&count, count + 1);
	}
	return NOTIFY_OK;
}

static struct notifier_block observer = { .notifier_call = record };

static int transitions_show(struct seq_file *m, void *unused)
{
	unsigned int i, n = smp_load_acquire(&count);

	seq_puts(m, "begin_ns,end_ns,from_khz,to_khz,enter_cpu,leave_cpu\n");
	for (i = 0; i < n; ++i) {
		struct transition *t = events + i;
		seq_printf(m, "%llu,%llu,%u,%u,%u,%u\n", t->begin, t->end,
			   t->old, t->next, t->enter_cpu, t->leave_cpu);
	}
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(transitions);

static int __init start(void)
{
	int ret = cpufreq_register_notifier(&observer, CPUFREQ_TRANSITION_NOTIFIER);

	if (ret)
		return ret;
	entry = debugfs_create_file("duck_transitions", 0400, NULL, NULL, &transitions_fops);
	if (IS_ERR(entry)) {
		cpufreq_unregister_notifier(&observer, CPUFREQ_TRANSITION_NOTIFIER);
		return PTR_ERR(entry);
	}
	return 0;
}
static void __exit stop(void)
{
	debugfs_remove(entry);
	cpufreq_unregister_notifier(&observer, CPUFREQ_TRANSITION_NOTIFIER);
}
module_init(start);
module_exit(stop);
MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("DuckBuddy A76 transition timestamp observer");
