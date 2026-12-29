/* SPDX-License-Identifier: GPL-2.0 */
/* Optional A733 BSP cyclic BMODE RX, derived from the A733 lab branch.
 * DMA position describes bytes only. Framing, CRC and handover remain in Uart. */
/* 1 Mbps, even continuous noise for the 60 ms host timeout is < 6 KiB.
 * A legal authorization fits the existing 4 KiB host input window. */
#define PDB_RING 16384U
struct rx_window {
	unsigned first, second;
};

static inline struct rx_window rx_window_at(unsigned tail, unsigned residue)
{
	unsigned head = (PDB_RING - residue) % PDB_RING;
	unsigned count = (head + PDB_RING - tail) % PDB_RING;
	unsigned first = count < PDB_RING - tail ? count : PDB_RING - tail;
	struct rx_window window = {first, count - first};

	return window;
}

/* Vendor bsp/include/sunxi-dma.h, 6.6.98-sun60iw2 only. */
struct sunxi_dma_desc {
	bool is_bmode, is_timeout, byte_per_pkg;
	unsigned int timeout_steps, timeout_fun;
	void (*callback)(void *);
	void *callback_param;
};

static enum hrtimer_restart rx_tick(struct hrtimer *timer)
{
	struct port *p = container_of(timer, struct port, rx_timer);
	struct dma_tx_state state = {};
	struct rx_window window;
	unsigned int n, copied, status;

	if (dmaengine_tx_status(p->in, p->cookie, &state) != DMA_IN_PROGRESS ||
	    state.residue > PDB_RING) {
		p->dma_errors++;
		goto lost;
	}
	status = readl(p->base + 4 * UART_LSR);
	if (status & UART_LSR_OE) {
		p->overruns++;
		goto lost;
	}
	if (status & (UART_LSR_FE | UART_LSR_PE | UART_LSR_BI)) {
		p->errors++;
		goto lost;
	}
	window = rx_window_at(p->tail, state.residue);
	n = window.first + window.second;
	if (n) {
		if (n > kfifo_avail(&p->rx))
			goto overflow;
		dma_rmb();
		copied = kfifo_in(&p->rx, p->ring + p->tail, window.first);
		copied += kfifo_in(&p->rx, p->ring, window.second);
		if (copied != n)
			goto overflow;
		p->rx_bytes += n;
		p->tail = (p->tail + n) % PDB_RING;
		wake_up_interruptible(&p->wait);
	}
	hrtimer_forward_now(timer, ns_to_ktime(100000));
	return HRTIMER_RESTART;
overflow:
	p->dropped += n;
lost:
	WRITE_ONCE(p->rx_fault, true);
	wake_up_interruptible(&p->wait);
	return HRTIMER_NORESTART;
}

static void free_rx_dma(void *arg)
{
	struct port *p = arg;

	hrtimer_cancel(&p->rx_timer);
	dmaengine_terminate_sync(p->in);
	if (p->ring)
		dma_free_coherent(p->in->device->dev, PDB_RING, p->ring, p->ring_addr);
	p->in->private = NULL;
	dma_release_channel(p->in);
}

static int setup_rx_dma(struct port *p, struct device *dev)
{
	struct dma_slave_config cfg = {
		.direction = DMA_DEV_TO_MEM, .src_addr = UART7,
		.dst_addr_width = DMA_SLAVE_BUSWIDTH_1_BYTE, .dst_maxburst = 1,
		.src_addr_width = DMA_SLAVE_BUSWIDTH_1_BYTE, .src_maxburst = 1,
	};
	struct sunxi_dma_desc *ext;
	int ret;

	p->in = dma_request_chan(dev, "fake_rx");
	if (IS_ERR(p->in))
		return PTR_ERR(p->in);
	hrtimer_init(&p->rx_timer, CLOCK_MONOTONIC, HRTIMER_MODE_REL);
	p->rx_timer.function = rx_tick;
	ret = devm_add_action_or_reset(dev, free_rx_dma, p);
	if (ret)
		return ret;
	/* Stock BSP retains extend_desc after channel close. Tie lifetime to
	 * the provider and never put a module callback in this allocation. */
	ext = devm_kzalloc(p->in->device->dev, sizeof(*ext), GFP_KERNEL);
	if (!ext)
		return -ENOMEM;
	ext->is_bmode = true;
	p->in->private = ext;
	ret = dmaengine_slave_config(p->in, &cfg);
	if (ret)
		return ret;
	p->ring = dma_alloc_coherent(p->in->device->dev, PDB_RING, &p->ring_addr, GFP_KERNEL);
	return p->ring ? 0 : -ENOMEM;
}

static int start_rx_dma(struct port *p)
{
	struct dma_async_tx_descriptor *desc;

	p->tail = 0;
	p->rx_fault = false;
	/* One cyclic descriptor. The BSP reports the current byte count
	 * relative to this descriptor, including a partial final packet. */
	desc = dmaengine_prep_dma_cyclic(p->in, p->ring_addr, PDB_RING, PDB_RING,
					 DMA_DEV_TO_MEM, DMA_CTRL_ACK);
	if (!desc)
		return -EIO;
	p->cookie = dmaengine_submit(desc);
	if (dma_submit_error(p->cookie))
		return -EIO;
	dma_async_issue_pending(p->in);
	return 0;
}
