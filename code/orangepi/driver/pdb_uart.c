// SPDX-License-Identifier: GPL-2.0
// A733 UART7 only. One write is one DMA descriptor, independent of tty xmit.
#include <linux/clk.h>
#include <linux/cpufreq.h>
#include "uart_stats.h"
#include <linux/dmaengine.h>
#include <linux/dma-mapping.h>
#include <linux/interrupt.h>
#include <linux/hrtimer.h>
#include <linux/iopoll.h>
#include <linux/kfifo.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/poll.h>
#include <linux/reset.h>
#include <linux/serial_reg.h>

#include <linux/delay.h>
#include "rt_core.h"
#define UART7 0x07080000
#define USR 0x7c
#define HALT 0xa4
#define MAX_FRAME 288
#define RX_COUNT 0x84

// 与 6.6.98 BSP 的 bsp/include/sunxi-dma.h 一致。
struct sunxi_dma_desc {
	bool is_bmode, is_timeout, byte_per_pkg;
	unsigned int timeout_steps, timeout_fun;
	void (*callback)(void *);
	void *callback_param;
};

static unsigned int rx_dma;
module_param(rx_dma, uint, 0444);
MODULE_PARM_DESC(rx_dma, "0: IRQ, 1: plain cyclic (negative control), 2: one shot, 3: cyclic BMODE");
static unsigned int trigger = 1;
module_param(trigger, uint, 0444);
static unsigned int probe_us;
module_param(probe_us, uint, 0444);

static bool offload;
module_param(offload, bool, 0444);
static bool measure;
module_param(measure, bool, 0644);

struct port {
	struct hrtimer trace, sampler;
	struct dma_chan *in;
	dma_addr_t in_addr;
	u8 *ring;
	u32 cursor, expected;
	bool cyclic;
#ifdef DUCK_DMA_CLEARS_EXT
	struct sunxi_dma_desc rx_ext;
#endif
	u64 sample_at;
	struct pdb_window window;
	struct notifier_block dvfs;
	spinlock_t freq_lock;
	u64 issued;
	struct miscdevice dev;
	void __iomem *base;
	struct dma_chan *tx;
	void *buf;
	dma_addr_t addr;
	DECLARE_KFIFO(rx, u8, 4096);
	wait_queue_head_t wait;
	atomic_t opened;
	atomic_t active;
	u64 sent;
	u32 overruns, errors, interrupts;
	int irq;
};

static int transition(struct notifier_block *nb, unsigned long event, void *data)
{
	struct port *p = container_of(nb, struct port, dvfs);
	struct cpufreq_freqs *f = data;
	struct pdb_transition *c = &p->window.change[f->policy->cpu >= 6];
	unsigned long flags;

	spin_lock_irqsave(&p->freq_lock, flags);
	if (event == CPUFREQ_PRECHANGE) {
		// 用户态超时可能远晚于异常，保留溢出时已有的调频窗口。
		if (READ_ONCE(p->window.sample.hw))
			goto out;
		c->start = ktime_get_ns();
		c->stop = 0;
		c->old_khz = f->old;
		c->new_khz = f->new;
		c->cpu = raw_smp_processor_id();
		c->domain = f->policy->cpu;
	} else if (event == CPUFREQ_POSTCHANGE && !c->stop) {
		c->stop = ktime_get_ns();
	}
out:
	spin_unlock_irqrestore(&p->freq_lock, flags);
	return NOTIFY_OK;
}

static void unwatch(void *data)
{
	struct port *p = data;
	cpufreq_unregister_notifier(&p->dvfs, CPUFREQ_TRANSITION_NOTIFIER);
}

static void count_line(struct port *p, u32 lsr)
{
	struct pdb_sample *s = &p->window.sample;

	if (lsr & UART_LSR_OE) {
		if (!s->hw)
			s->fault = ktime_get_ns();
		WRITE_ONCE(s->hw, s->hw + 1);
	}
	s->framing += !!(lsr & UART_LSR_FE);
	s->parity += !!(lsr & UART_LSR_PE);
	s->breaks += !!(lsr & UART_LSR_BI);
	p->overruns += !!(lsr & UART_LSR_OE);
	p->errors += !!(lsr & (UART_LSR_FE | UART_LSR_PE));
}

static void record_rx(struct pdb_sample *s, u64 now, u32 n)
{
	if (!s->first)
		s->first = now;
	else
		s->gap = max(s->gap, now - s->last);
	s->last = now;
	s->cpu = raw_smp_processor_id();
	s->high = max(s->high, n);
}

// PDB v1 固定长度的空载荷请求。失败时即关闭，下一次打开才重新对齐。
#define IMU_WIRE 134
#define INFO_WIRE 33
#define RING (IMU_WIRE * 16)
static enum hrtimer_restart sample_port(struct hrtimer *timer)
{
	struct port *p = container_of(timer, struct port, sampler);
	struct pdb_sample *s = &p->window.sample;
	u64 now = ktime_get_ns();

	s->tick_gap = max(s->tick_gap, now - p->sample_at);
	p->sample_at = now;
	s->polls++;
	if (now - s->issued >= 2500000)
		return HRTIMER_NORESTART;
	hrtimer_forward_now(timer, ns_to_ktime(probe_us * 1000));
	return HRTIMER_RESTART;
}

// Test only. The DMA tasklet must be allowed to run before the first BUSY sample.
static enum hrtimer_restart trace_begin(struct hrtimer *timer)
{
	struct port *p = container_of(timer, struct port, trace);
	u64 now = ktime_get_ns();
	if (readl(p->base + USR) & 1) {
		WRITE_ONCE(p->sent, now);
		return HRTIMER_NORESTART;
	}
	if (now - p->issued > 100000)
		return HRTIMER_NORESTART;
	hrtimer_forward_now(timer, ns_to_ktime(4000));
	return HRTIMER_RESTART;
}

static irqreturn_t receive(int irq, void *arg)
{
	struct port *p = arg;
	void __iomem *b = p->base;
	u32 n, status, cause = readl(b + 4 * UART_IIR) & 15;

	if (cause == 1)
		return IRQ_NONE;
	if (cause == 7)
		readl(b + USR);
	status = readl(b + 4 * UART_LSR);
	p->interrupts++;
	count_line(p, status);
	p->window.sample.irq++;
	n = readl(b + RX_COUNT);
	record_rx(&p->window.sample, ktime_get_ns(), n);
	// Keep the last byte below the watermark so hardware generates a timeout
	// even when the burst length is an exact multiple of the trigger level.
	if (trigger && cause == UART_IIR_RDI && n > 1)
		n--;
	while (n--) {
		u8 x = readl(b);
		if (!kfifo_put(&p->rx, x)) {
			p->overruns++;
			p->window.sample.sw++;
		}
		p->window.sample.bytes++;
	}
	if (!trigger || cause != UART_IIR_RDI)
		wake_up_interruptible(&p->wait);
	return IRQ_HANDLED;
}

static void tx_done(void *arg)
{
	struct port *p = arg;
	p->window.sample.tx_done = ktime_get_ns();
	atomic_set(&p->active, 0);
}

static void complete_rx(void *arg)
{
	struct port *p = arg;
	struct pdb_sample *s = &p->window.sample;

	count_line(p, readl(p->base + 4 * UART_LSR));
	record_rx(s, ktime_get_ns(), p->expected);
	dma_rmb();
	s->bytes = kfifo_in(&p->rx, p->ring + p->cursor, p->expected);
	if (p->cyclic)
		p->cursor = (p->cursor + IMU_WIRE) % RING;
	s->sw = p->expected - s->bytes;
	p->overruns += s->sw;
	wake_up_interruptible(&p->wait);
}

static int arm_rx(struct port *p, size_t len)
{
	struct dma_async_tx_descriptor *desc;
	const u8 *b = p->buf;
	dma_cookie_t cookie;

	if (len != 12 || b[0] || b[1] != 0xd5 || b[2] != 0x51 || b[6] != 200 || (b[7] != 17 && b[7] != 33))
		return -EINVAL;
	if (p->cyclic)
		return b[7] == 17 ? 0 : -EINVAL;
	p->expected = b[7] == 17 ? IMU_WIRE : INFO_WIRE;
	p->cyclic = rx_dma != 2 && p->expected == IMU_WIRE;
	if (p->cyclic)
		desc = dmaengine_prep_dma_cyclic(p->in, p->in_addr, RING, IMU_WIRE,
						 DMA_DEV_TO_MEM, DMA_PREP_INTERRUPT);
	else
		desc = dmaengine_prep_slave_single(p->in, p->in_addr, p->expected,
						   DMA_DEV_TO_MEM, DMA_PREP_INTERRUPT | DMA_CTRL_ACK);
	if (!desc)
		return -EIO;
	desc->callback = complete_rx;
	desc->callback_param = p;
	cookie = dmaengine_submit(desc);
	if (dma_submit_error(cookie))
		return cookie;
	dma_async_issue_pending(p->in);
	return 0;
}

static ssize_t send(struct file *f, const char __user *src, size_t len, loff_t *off)
{
	struct port *p = f->private_data;
	struct dma_async_tx_descriptor *desc;
	int ret;

	if (!len || len > MAX_FRAME)
		return -EMSGSIZE;
	if (atomic_xchg(&p->active, 1))
		return -EBUSY;
	ret = -EFAULT;
	if (copy_from_user(p->buf, src, len))
		goto fail;
	if (probe_us)
		hrtimer_cancel(&p->sampler);
	p->window.sample = (struct pdb_sample){ .issued = ktime_get_ns() };
	p->sample_at = p->window.sample.issued;
	if (rx_dma) {
		ret = arm_rx(p, len);
		if (ret)
			goto fail;
	}
	ret = -EIO;
	desc = dmaengine_prep_slave_single(p->tx, p->addr, len, DMA_MEM_TO_DEV,
					   DMA_PREP_INTERRUPT | DMA_CTRL_ACK);
	if (!desc)
		goto fail;
	desc->callback = tx_done;
	desc->callback_param = p;
	if (dma_submit_error(dmaengine_submit(desc)))
		goto fail;
	dma_async_issue_pending(p->tx);
	if (probe_us)
		hrtimer_start(&p->sampler, ns_to_ktime(probe_us * 1000), HRTIMER_MODE_REL_PINNED);
	if (measure) {
		WRITE_ONCE(p->sent, 0);
		p->issued = ktime_get_ns();
		hrtimer_start(&p->trace, ns_to_ktime(5000), HRTIMER_MODE_REL_PINNED);
	}
	return len;
fail:
	atomic_set(&p->active, 0);
	return ret;
}

static ssize_t pull(struct file *f, char __user *dst, size_t len, loff_t *off)
{
	struct port *p = f->private_data;
	unsigned int copied;
	int ret;

	if (kfifo_is_empty(&p->rx))
		return -EAGAIN;
	ret = kfifo_to_user(&p->rx, dst, len, &copied);
	return ret ? ret : copied;
}

static __poll_t available(struct file *f, poll_table *wait)
{
	struct port *p = f->private_data;
	poll_wait(f, &p->wait, wait);
	return kfifo_is_empty(&p->rx) ? 0 : EPOLLIN | EPOLLRDNORM;
}

static int acquire(struct inode *i, struct file *f)
{
	struct port *p = container_of(f->private_data, struct port, dev);

	if (atomic_cmpxchg(&p->opened, 0, 1))
		return -EBUSY;
	f->private_data = p;
	kfifo_reset(&p->rx);
	writel(0x37 | (trigger << 6), p->base + 4 * UART_FCR);
	p->cursor = 0;
	p->cyclic = false;
	if (!rx_dma)
		writel(UART_IER_RDI | UART_IER_RLSI, p->base + 4 * UART_IER);
	return 0;
}

static void stop_rx(void *arg)
{
	struct port *p = arg;

	dmaengine_terminate_sync(p->in);
	if (p->ring)
		dma_free_coherent(p->in->device->dev, RING, p->ring, p->in_addr);
	if (rx_dma == 3)
		p->in->private = NULL;
	dma_release_channel(p->in);
}

static int prepare_rx(struct port *p, struct device *d)
{
	struct dma_slave_config config = {
		.direction = DMA_DEV_TO_MEM, .src_addr = UART7,
		.dst_addr_width = DMA_SLAVE_BUSWIDTH_1_BYTE, .dst_maxburst = 1,
		.src_addr_width = DMA_SLAVE_BUSWIDTH_1_BYTE, .src_maxburst = 1,
	};
	int err;

	p->in = dma_request_chan(d, "fake_rx");
	if (IS_ERR(p->in))
		return PTR_ERR(p->in);
	err = devm_add_action_or_reset(d, stop_rx, p);
	if (err)
		return err;
	if (rx_dma == 3) {
#ifdef DUCK_DMA_CLEARS_EXT
		// 仅配合 trace_dma.patch 使用。通道释放后 BSP 不再引用本端口。
		struct sunxi_dma_desc *ext = &p->rx_ext;
#else
		// BSP 在释放通道后仍保存 extend_desc 指针，随提供者分配，绝不挂模块回调。
		struct sunxi_dma_desc *ext = devm_kzalloc(p->in->device->dev, sizeof(*ext), GFP_KERNEL);

		if (!ext)
			return -ENOMEM;
#endif
		ext->is_bmode = true;
		p->in->private = ext;
	}
	err = dmaengine_slave_config(p->in, &config);
	if (err)
		return err;
	p->ring = dma_alloc_coherent(p->in->device->dev, RING, &p->in_addr, GFP_KERNEL);
	if (!p->ring)
		return -ENOMEM;
	return 0;
}

static int release(struct inode *i, struct file *f)
{
	struct port *p = f->private_data;
	writel(0, p->base + 4 * UART_IER);
	synchronize_irq(p->irq);
	hrtimer_cancel(&p->trace);
	hrtimer_cancel(&p->sampler);
	if (rx_dma)
		dmaengine_terminate_sync(p->in);
	dmaengine_terminate_sync(p->tx);
	atomic_set(&p->active, 0);
	atomic_set(&p->opened, 0);
	return 0;
}

static long stats(struct file *f, unsigned int cmd, unsigned long arg)
{
	struct port *p = f->private_data;
	u64 data[] = { p->sent, p->interrupts, p->overruns, p->errors };
	if (cmd == PDB_WINDOW) {
		struct pdb_window snap;
		unsigned long flags;

		spin_lock_irqsave(&p->freq_lock, flags);
		snap = p->window;
		spin_unlock_irqrestore(&p->freq_lock, flags);
		return copy_to_user((void __user *)arg, &snap, sizeof(snap)) ? -EFAULT : 0;
	}
	if (cmd != _IOR('P', 7, u64[4]))
		return -ENOTTY;
	return copy_to_user((void __user *)arg, data, sizeof(data)) ? -EFAULT : 0;
}
static const struct file_operations ops = {
	.owner = THIS_MODULE, .open = acquire, .release = release,
	.write = send, .read = pull, .poll = available, .unlocked_ioctl = stats,
};

static void stop_dma(void *arg)
{
	struct port *p = arg;
	dmaengine_terminate_sync(p->tx);
	if (p->buf)
		dma_free_coherent(p->tx->device->dev, MAX_FRAME, p->buf, p->addr);
	dma_release_channel(p->tx);
}

static int probe(struct platform_device *pdev)
{
	struct device *d = &pdev->dev;
	struct resource *res = platform_get_resource(pdev, IORESOURCE_MEM, 0);
	struct dma_slave_config config = {
		.direction = DMA_MEM_TO_DEV, .dst_addr = UART7,
		.dst_addr_width = DMA_SLAVE_BUSWIDTH_1_BYTE, .dst_maxburst = 1,
		.src_addr_width = DMA_SLAVE_BUSWIDTH_1_BYTE, .src_maxburst = 1,
	};
	struct clk *clk;
	struct reset_control *rst;
	struct port *p;
	u32 val;
	int err;
	if (rx_dma > 3 || trigger > 3 || (probe_us && (probe_us < 10 || probe_us > 1000)))
		return -EINVAL;
	if (!res || res->start != UART7)
		return -ENODEV;
	p = devm_kzalloc(d, sizeof(*p), GFP_KERNEL);
	if (!p)
		return -ENOMEM;
	p->base = devm_ioremap_resource(d, res);
	if (IS_ERR(p->base))
		return PTR_ERR(p->base);
	clk = devm_clk_get_enabled(d, NULL);
	if (IS_ERR(clk))
		return PTR_ERR(clk);
	if (clk_get_rate(clk) != 16666667)
		return -EINVAL;
	rst = devm_reset_control_get_exclusive(d, NULL);
	if (IS_ERR(rst))
		return PTR_ERR(rst);
	err = reset_control_deassert(rst);
	if (err)
		return err;
	writel(0, p->base + 4 * UART_IER);
	writel(3, p->base + HALT);
	writel(0x83, p->base + 4 * UART_LCR);
	writel(1, p->base);
	writel(0, p->base + 4);
	writel(7, p->base + HALT);
	err = readl_poll_timeout(p->base + HALT, val, !(val & 4), 1, 50000);
	if (err)
		return err;
	writel(3, p->base + 4 * UART_LCR);
	writel(2, p->base + HALT);
	writel(3, p->base + 4 * UART_MCR);
	writel(0x77, p->base + 4 * UART_FCR);
	platform_set_drvdata(pdev, p);
	if (offload)
		return rt_probe(pdev);
	p->tx = dma_request_chan(d, "tx");
	if (IS_ERR(p->tx))
		return PTR_ERR(p->tx);
	err = devm_add_action_or_reset(d, stop_dma, p);
	if (err)
		return err;
	err = dmaengine_slave_config(p->tx, &config);
	if (err)
		return err;
	p->buf = dma_alloc_coherent(p->tx->device->dev, MAX_FRAME, &p->addr, GFP_KERNEL);
	if (!p->buf)
		return -ENOMEM;
	hrtimer_init(&p->trace, CLOCK_MONOTONIC, HRTIMER_MODE_REL);
	p->trace.function = trace_begin;
	hrtimer_init(&p->sampler, CLOCK_MONOTONIC, HRTIMER_MODE_REL_PINNED);
	p->sampler.function = sample_port;
	if (rx_dma) {
		err = prepare_rx(p, d);
		if (err)
			return err;
	}
	spin_lock_init(&p->freq_lock);
	p->dvfs.notifier_call = transition;
	err = cpufreq_register_notifier(&p->dvfs, CPUFREQ_TRANSITION_NOTIFIER);
	if (err)
		return err;
	err = devm_add_action_or_reset(d, unwatch, p);
	if (err)
		return err;
	INIT_KFIFO(p->rx);
	init_waitqueue_head(&p->wait);
	p->irq = platform_get_irq(pdev, 0);
	if (p->irq < 0)
		return p->irq;
	err = devm_request_irq(d, p->irq, receive, 0, "pdb-uart7", p);
	if (err)
		return err;
	p->dev.minor = MISC_DYNAMIC_MINOR;
	p->dev.name = "pdb-uart7";
	p->dev.fops = &ops;
	p->dev.parent = d;
	p->dev.mode = 0660;
	return misc_register(&p->dev);
}
static void remove_port(struct platform_device *pdev)
{
	struct port *p = platform_get_drvdata(pdev);
	if (offload)
		misc_deregister(&((struct rt_port *)p)->dev);
	else
		misc_deregister(&p->dev);
}
static struct platform_driver pdb_driver = {
	.probe = probe, .remove_new = remove_port,
	.driver = { .name = "pdb-uart7", .suppress_bind_attrs = true },
};
module_platform_driver(pdb_driver);
MODULE_LICENSE("GPL");
