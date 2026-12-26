// SPDX-License-Identifier: GPL-2.0
// A733 UART7 only. One write is one DMA descriptor, independent of tty xmit.
#include <linux/clk.h>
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
#include "allow.h"
#define UART7 0x07080000
#define USR 0x7c
#define HALT 0xa4
#define MAX_FRAME 288
#define RX_COUNT 0x84

static bool rx_dma = true;
module_param(rx_dma, bool, 0444);
MODULE_PARM_DESC(rx_dma, "variable-length A733 BMODE receive ring");
static bool measure;
module_param(measure, bool, 0644);

struct port {
	struct hrtimer trace;
	u64 issued, completed;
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
	u32 overruns, errors, interrupts, dropped, dma_errors;
	int irq;
	struct dma_chan *in;
	struct hrtimer rx_timer;
	dma_cookie_t cookie;
	dma_addr_t ring_addr;
	u8 *ring;
	u64 rx_bytes;
	unsigned int tail;
	bool rx_fault;
};

#include "rx_dma.h"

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
	if (status & UART_LSR_OE)
		p->overruns++;
	if (status & (UART_LSR_FE | UART_LSR_PE))
		p->errors++;
	n = readl(b + RX_COUNT);
	// Keep the last byte below the watermark so hardware generates a timeout
	// even when the burst length is an exact multiple of the trigger level.
	if (cause == UART_IIR_RDI && n > 1)
		n--;
	while (n--) {
		u8 x = readl(b);
		if (!kfifo_put(&p->rx, x))
			p->dropped++;
		p->rx_bytes++;
	}
	if (cause != UART_IIR_RDI)
		wake_up_interruptible(&p->wait);
	return IRQ_HANDLED;
}

static void tx_done(void *arg)
{
	struct port *p = arg;
	WRITE_ONCE(p->completed, ktime_get_ns());
	atomic_set(&p->active, 0);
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
	ret = -EIO;
	if (READ_ONCE(p->rx_fault) || !kfifo_is_empty(&p->rx))
		goto fail;
	ret = -EFAULT;
	if (copy_from_user(p->buf, src, len))
		goto fail;
	ret = -EIO;
	ret = -EPERM;
	if (!tx_allowed(p->buf, len))
		goto fail;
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

	if (READ_ONCE(p->rx_fault))
		return -EIO;
	if (kfifo_is_empty(&p->rx))
		return -EAGAIN;
	ret = kfifo_to_user(&p->rx, dst, len, &copied);
	return ret ? ret : copied;
}

static __poll_t available(struct file *f, poll_table *wait)
{
	struct port *p = f->private_data;
	poll_wait(f, &p->wait, wait);
	if (READ_ONCE(p->rx_fault))
		return EPOLLERR;
	return kfifo_is_empty(&p->rx) ? 0 : EPOLLIN | EPOLLRDNORM;
}

static int acquire(struct inode *i, struct file *f)
{
	struct port *p = container_of(f->private_data, struct port, dev);

	if (atomic_cmpxchg(&p->opened, 0, 1))
		return -EBUSY;
	f->private_data = p;
	kfifo_reset(&p->rx);
	if (rx_dma) {
		int ret;

		writel(0x37, p->base + 4 * UART_FCR); // one-byte RX threshold
		ret = start_rx_dma(p);
		if (ret)
			atomic_set(&p->opened, 0);
		else
			hrtimer_start(&p->rx_timer, ns_to_ktime(100000), HRTIMER_MODE_REL);
		return ret;
	}
	writel(0x77, p->base + 4 * UART_FCR); // RX 1/4, TX 1/2, reset FIFO
	writel(UART_IER_RDI | UART_IER_RLSI, p->base + 4 * UART_IER);
	return 0;
}

static int release(struct inode *i, struct file *f)
{
	struct port *p = f->private_data;
	writel(0, p->base + 4 * UART_IER);
	if (rx_dma) {
		hrtimer_cancel(&p->rx_timer);
		dmaengine_terminate_sync(p->in);
	} else {
		synchronize_irq(p->irq);
	}
	hrtimer_cancel(&p->trace);
	dmaengine_terminate_sync(p->tx);
	atomic_set(&p->active, 0);
	atomic_set(&p->opened, 0);
	return 0;
}

/* No other bus master after migration. Bound comes from a completed TX DMA
 * plus the full maximum read response window. Never used for IAP. */
static int rearm_read(struct port *p)
{
	unsigned int lsr;
	int ret;

	if (atomic_read(&p->active) ||
	    ktime_get_ns() - READ_ONCE(p->completed) < 70000000)
		return -EAGAIN;
	if (readl(p->base + USR) & 1 || readl(p->base + RX_COUNT))
		return -EBUSY;
	if (rx_dma)
		hrtimer_cancel(&p->rx_timer);
	else {
		writel(0, p->base + 4 * UART_IER);
		synchronize_irq(p->irq);
	}
	lsr = readl(p->base + 4 * UART_LSR);
	if (!(lsr & UART_LSR_TEMT) ||
	    (lsr & (UART_LSR_DR | UART_LSR_PE | UART_LSR_FE | UART_LSR_BI)))
		return -EIO;
	if (!kfifo_is_empty(&p->rx))
		return -EBUSY;
	if (rx_dma) {
		dmaengine_terminate_sync(p->in);
		writel(0x37, p->base + 4 * UART_FCR);
		ret = start_rx_dma(p);
		if (ret)
			return ret;
		hrtimer_start(&p->rx_timer, ns_to_ktime(100000), HRTIMER_MODE_REL);
	} else {
		writel(0x77, p->base + 4 * UART_FCR);
		writel(UART_IER_RDI | UART_IER_RLSI, p->base + 4 * UART_IER);
	}
	return 0;
}

static long stats(struct file *f, unsigned int cmd, unsigned long arg)
{
	struct port *p = f->private_data;
	u64 data[] = { p->sent, p->interrupts, p->overruns, p->errors,
		       p->dropped, p->dma_errors, p->rx_bytes, rx_dma };
	if (cmd == _IO('P', 9))
		return rearm_read(p);
	if (cmd == _IOR('P', 8, u64[8]))
		return copy_to_user((void __user *)arg, data, sizeof(data)) ? -EFAULT : 0;
	if (cmd != _IOR('P', 7, u64[4]))
		return -ENOTTY;
	return copy_to_user((void __user *)arg, data, 4 * sizeof(u64)) ? -EFAULT : 0;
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
	if (clk_get_rate(clk) != 24000000)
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
	writel(3, p->base);
	writel(0, p->base + 4);
	writel(7, p->base + HALT);
	err = readl_poll_timeout(p->base + HALT, val, !(val & 4), 1, 50000);
	if (err)
		return err;
	val = readl(p->base) | (readl(p->base + 4) << 8);
	if (val != 3)
		return -EIO;
	dev_info(d, "clock=%lu divisor=%u baud=%lu rx_dma=%u\n",
		 clk_get_rate(clk), val, clk_get_rate(clk) / (16 * val), rx_dma);
	writel(3, p->base + 4 * UART_LCR);
	writel(2, p->base + HALT);
	writel(3, p->base + 4 * UART_MCR);
	writel(0x77, p->base + 4 * UART_FCR);
	platform_set_drvdata(pdev, p);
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
	INIT_KFIFO(p->rx);
	init_waitqueue_head(&p->wait);
	p->irq = platform_get_irq(pdev, 0);
	if (p->irq < 0)
		return p->irq;
	if (rx_dma)
		err = setup_rx_dma(p, d);
	else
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
	misc_deregister(&p->dev);
}
static struct platform_driver pdb_driver = {
	.probe = probe, .remove_new = remove_port,
	.driver = { .name = "pdb-uart7", .suppress_bind_attrs = true },
};
module_platform_driver(pdb_driver);
MODULE_LICENSE("GPL");
