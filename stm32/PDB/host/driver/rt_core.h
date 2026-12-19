/* SPDX-License-Identifier: GPL-2.0 */
/* Bench-only A733 SCP handover. uart-ng must be detached first. */
#include <linux/firmware.h>
#include <linux/of_irq.h>
#include <linux/suspend.h>

struct rt_port {
	struct miscdevice dev;
	void __iomem *sram, *ccu, *cfg, *reset, *local, *remote;
	wait_queue_head_t wait;
	atomic_t opened;
	u32 vector, parent, messages, seen, remote_ier;
};

static irqreturn_t mailbox_irq(int irq, void *arg)
{
	struct rt_port *rt = arg;
	u32 n = readl(rt->local + 0x64) & 15;

	if (!n)
		return IRQ_NONE;
	while (n--)
		readl(rt->local + 0x74);
	writel(BIT(2), rt->local + 0x24);
	WRITE_ONCE(rt->messages, rt->messages + 1);
	wake_up_interruptible(&rt->wait);
	return IRQ_HANDLED;
}

static void restore_scp(struct rt_port *rt)
{
	writel(0, rt->local + 0x20);
	writel(rt->remote_ier, rt->remote + 0x20);
	writel(0, rt->reset + 8);
	writel(rt->vector, rt->cfg + 0x204);
	memset_io(rt->sram, 0, SZ_32K);
	wmb();
	writel(1, rt->reset + 8);
	msleep(150);
	writel(rt->parent, rt->ccu + 0x10);
	pm_relax(rt->dev.parent);
}

static int rt_open(struct inode *i, struct file *f)
{
	struct rt_port *rt = container_of(f->private_data, struct rt_port, dev);
	const struct firmware *fw;
	u32 ready, j;
	int err;

	if (!capable(CAP_SYS_RAWIO))
		return -EPERM;
	if (atomic_cmpxchg(&rt->opened, 0, 1))
		return -EBUSY;
	f->private_data = rt;
	rt->vector = readl(rt->cfg + 0x204);
	rt->parent = readl(rt->ccu + 0x10);
	rt->remote_ier = readl(rt->remote + 0x20);
	err = -EBUSY;
	if (rt->vector != 0x40004000 || rt->parent != 0x300000b ||
	    readl(rt->reset + 8) != 1 || readl(rt->ccu + 0x21c) != 0x10003 ||
	    readl(rt->local + 0x20) || (rt->remote_ier & ~1u) ||
	    readl(rt->local + 0x64) || readl(rt->remote + 0x60))
		goto fail;
	for (j = 0; j < SZ_32K; j += 4)
		if (readl(rt->sram + j))
			goto fail;
	err = request_firmware_direct(&fw, "duckbuddy-e902.bin", rt->dev.parent);
	if (err)
		goto fail;
	if (fw->size > 0x6000 || !fw->size) {
		release_firmware(fw);
		err = -EINVAL;
		goto fail;
	}
	pm_stay_awake(rt->dev.parent);
	writel(0, rt->reset + 8);
	for (j = 0; j < fw->size; j += 4) {
		u32 word = 0;
		memcpy(&word, fw->data + j, min_t(size_t, 4, fw->size - j));
		writel_relaxed(word, rt->sram + j);
	}
	release_firmware(fw);
	wmb();
	writel(0x40020000, rt->cfg + 0x204);
	rt->seen = rt->messages;
	writel(BIT(2), rt->local + 0x20);
	writel(1, rt->reset + 8);
	err = readl_poll_timeout(rt->sram + 0x6000, ready, ready == 0xe902, 20, 20000);
	if (!err)
		return 0;
	restore_scp(rt);
fail:
	atomic_set(&rt->opened, 0);
	return err;
}

static int rt_close(struct inode *i, struct file *f)
{
	struct rt_port *rt = f->private_data;
	restore_scp(rt);
	atomic_set(&rt->opened, 0);
	return 0;
}

static int rt_map(struct file *f, struct vm_area_struct *v)
{
	if (v->vm_pgoff || v->vm_end - v->vm_start != SZ_8K)
		return -EINVAL;
	v->vm_page_prot = pgprot_noncached(v->vm_page_prot);
	return remap_pfn_range(v, v->vm_start, 0x66000 >> PAGE_SHIFT, SZ_8K, v->vm_page_prot);
}

static ssize_t doorbell(struct file *f, const char __user *src, size_t n, loff_t *off)
{
	struct rt_port *rt = f->private_data;
	if (n != 4 || readl(rt->remote + 0x60) >= 8)
		return -EBUSY;
	writel(1, rt->remote + 0x70);
	return n;
}
static __poll_t rt_poll(struct file *f, poll_table *wait)
{
	struct rt_port *rt = f->private_data;
	poll_wait(f, &rt->wait, wait);
	return READ_ONCE(rt->seen) != READ_ONCE(rt->messages) ? EPOLLIN | EPOLLRDNORM : 0;
}
static ssize_t rt_read(struct file *f, char __user *dst, size_t n, loff_t *off)
{
	struct rt_port *rt = f->private_data;
	u32 count = READ_ONCE(rt->messages);
	if (n < sizeof(count))
		return -EINVAL;
	if (copy_to_user(dst, &count, sizeof(count)))
		return -EFAULT;
	WRITE_ONCE(rt->seen, count);
	return sizeof(count);
}
static const struct file_operations rt_ops = {
	.owner = THIS_MODULE, .open = rt_open, .release = rt_close, .mmap = rt_map,
	.write = doorbell, .poll = rt_poll, .read = rt_read,
};

static int rt_probe(struct platform_device *pdev)
{
	struct device *d = &pdev->dev;
	struct device_node *np;
	struct rt_port *rt;
	int irq, err;

	np = of_find_compatible_node(NULL, NULL, "allwinner,sun60iw2-msgbox");
	if (!np)
		return -ENODEV;
	irq = of_irq_get(np, 0);
	of_node_put(np);
	if (irq <= 0)
		return -ENXIO;
	rt = devm_kzalloc(d, sizeof(*rt), GFP_KERNEL);
	if (!rt)
		return -ENOMEM;
	rt->sram = devm_ioremap(d, 0x60000, SZ_32K);
	rt->ccu = devm_ioremap(d, 0x7010000, SZ_4K);
	rt->cfg = devm_ioremap(d, 0x7032000, SZ_4K);
	rt->reset = devm_ioremap(d, 0x7050000, SZ_4K);
	rt->local = devm_ioremap(d, 0x3004000, SZ_4K);
	rt->remote = devm_ioremap(d, 0x7094000, SZ_4K);
	if (!rt->sram || !rt->ccu || !rt->cfg || !rt->reset || !rt->local || !rt->remote)
		return -ENOMEM;
	init_waitqueue_head(&rt->wait);
	err = devm_request_irq(d, irq, mailbox_irq, 0, "pdb-e902", rt);
	if (err)
		return err;
	rt->dev.minor = MISC_DYNAMIC_MINOR;
	rt->dev.name = "pdb-e902";
	rt->dev.fops = &rt_ops;
	rt->dev.parent = d;
	rt->dev.mode = 0600;
	platform_set_drvdata(pdev, rt);
	return misc_register(&rt->dev);
}
