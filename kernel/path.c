// SPDX-License-Identifier: GPL-2.0

#include <linux/errno.h>
#include <linux/dma-mapping.h>
#include <linux/io.h>
#include <linux/jiffies.h>
#include <linux/module.h>
#include <linux/seq_file.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <linux/thunderbolt.h>
#include <linux/wait_bit.h>

#include "../proto/native_data.h"
#include "../proto/tx_liveness.h"
#include "tbv.h"
#include "verbs_dmabuf.h"

#define TBV_NATIVE_RING_SIZE 1024
#define TBV_DATA_FRAME_SIZE SZ_4K
#define TBV_CONTROL_FRAME_SIZE 256
#define TBV_CONTROL_QUEUE_MULTIPLIER 4
#define TBV_DATA_CREDIT_CONTROL_RESERVE 256
#define TBV_DATA_TX_MAX_INFLIGHT 32
#define TBV_TX_SCHEDULE_BATCH 64u
#define TBV_TX_COMPLETE_BATCH 64u
#define TBV_TX_DONE_BATCH_GROUPS 16u
#define TBV_TX_POLL_DELAY_MS 1
#define TBV_RX_SUPP_POLL_DELAY_MS 1
#define TBV_RX_SUPP_POLL_WINDOW_MS 16
/*
 * Raw-stream zcopy serializes each DMA path, so several QPs sharing a rail can
 * briefly queue a full TX-depth worth of packetized WRs behind one active
 * stream. Keep enough metadata headroom for qps=8/TX-depth=16/1 MiB WRITE and
 * qps=4/TX-depth=128/64 KiB without reporting a false SQ-full error.
 */
#define TBV_DATA_QUEUE_MULTIPLIER 64

typedef int (*tbv_ring_throttling_fn)(struct tb_ring *ring,
				      unsigned int interval_nsec);

extern int tb_ring_throttling(struct tb_ring *ring,
			      unsigned int interval_nsec);

static uint nhi_interrupt_throttle_ns;
#ifdef TBV_DEV_PARAMS
module_param(nhi_interrupt_throttle_ns, uint, 0644);
MODULE_PARM_DESC(nhi_interrupt_throttle_ns,
		 "NHI interrupt throttling interval for TBV data rings in ns; 0 disables ring throttling");
#endif

static tbv_ring_throttling_fn tbv_ring_throttling;

void tbv_path_init_optional_symbols(void)
{
	tbv_ring_throttling = symbol_get(tb_ring_throttling);
	if (tbv_ring_throttling)
		pr_info("using optional tb_ring_throttling() helper\n");
	else
		pr_info("optional tb_ring_throttling() helper unavailable; using stock NHI interrupt throttling\n");
}

void tbv_path_exit_optional_symbols(void)
{
	if (!tbv_ring_throttling)
		return;

	symbol_put(tb_ring_throttling);
	tbv_ring_throttling = NULL;
}

static uint native_tx_max_inflight = 512;
#ifdef TBV_DEV_PARAMS
module_param(native_tx_max_inflight, uint, 0644);
MODULE_PARM_DESC(native_tx_max_inflight,
		 "Maximum native data TX descriptors posted per path before waiting for completions; 0 disables native throttling");
#endif

struct tbv_tx_packet {
	struct list_head node;
	struct tbv_path *path;
	u8 *buf;
	u32 len;
	struct ring_frame frame;
	dma_addr_t dma;
	tbv_path_tx_done_fn done;
	void *done_ctx;
	void *owner_ctx;
	u8 sof;
	u8 eof;
	u32 start_credit_group_frames;
	unsigned long queued_jiffies;
	bool control;
	bool pooled;
	bool queued;
	bool inflight;
	bool zcopy;
	bool unmap_dma;
	bool raw_stream_start;
	bool raw_stream_end;
	bool raw_stream_counted;
	u8 control_buf[TBV_CONTROL_FRAME_SIZE];
};

static u32 tbv_frame_len(const struct ring_frame *frame)
{
	return frame->size ? frame->size : (u32)TBV_DATA_FRAME_SIZE;
}

static struct tbv_state *tbv_path_state(struct tbv_path *path)
{
	return path->rail && path->rail->peer ? path->rail->peer->state : NULL;
}

static u32 tbv_path_control_packet_count(const struct tbv_path *path)
{
	u32 count = path->cfg.tx_ring_size * TBV_CONTROL_QUEUE_MULTIPLIER;

	return clamp_t(u32, count, 64, 4096);
}

static u32 tbv_path_tx_inflight_limit(const struct tbv_path *path)
{
	u32 limit = TBV_DATA_TX_MAX_INFLIGHT;

	if (path->rail && path->rail->peer)
		limit = READ_ONCE(native_tx_max_inflight);
	if (!limit)
		return 0;

	return clamp_t(u32, limit, 1, path->cfg.tx_ring_size);
}

static u32 tbv_path_tx_control_frame_reserve(const struct tbv_path *path)
{
	u32 reserve;

	if (path->tx_frame_count <= 1)
		return 0;

	reserve = path->tx_frame_count / 4;
	return clamp_t(u32, reserve, 1, TBV_DATA_CREDIT_CONTROL_RESERVE);
}

static int tbv_path_configure_rings_throttling(struct tb_ring *tx_ring,
					       struct tb_ring *rx_ring)
{
	u32 interval = READ_ONCE(nhi_interrupt_throttle_ns);
	int ret;

	if (!tbv_ring_throttling) {
		if (interval)
			pr_warn_once("nhi_interrupt_throttle_ns requires a kernel exporting tb_ring_throttling(); ignoring interval %u ns\n",
				     interval);
		return 0;
	}

	ret = tbv_ring_throttling(tx_ring, interval);
	if (ret) {
		pr_warn("TX ring throttling interval %u ns failed ret=%d\n",
			interval, ret);
		return ret;
	}

	ret = tbv_ring_throttling(rx_ring, interval);
	if (ret) {
		pr_warn("RX ring throttling interval %u ns failed ret=%d\n",
			interval, ret);
		return ret;
	}

	return 0;
}

static int tbv_path_configure_ring_throttling(struct tbv_path *path)
{
	return tbv_path_configure_rings_throttling(path->tx_ring,
						   path->rx_ring);
}

static struct tb_ring *tbv_hw_ring_alloc_tx(struct tb_nhi *nhi, int hop,
					    int size, unsigned int flags)
{
	return tb_ring_alloc_tx(nhi, hop, size, flags);
}

static struct tb_ring *
tbv_hw_ring_alloc_rx(struct tb_nhi *nhi, int hop, int size, unsigned int flags,
		     int e2e_tx_hop, u16 sof_mask, u16 eof_mask,
		     void (*start_poll)(void *), void *poll_data)
{
	return tb_ring_alloc_rx(nhi, hop, size, flags, e2e_tx_hop, sof_mask,
				eof_mask, start_poll, poll_data);
}

static void tbv_hw_ring_free(struct tb_ring *ring)
{
	tb_ring_free(ring);
}

/* drivers/thunderbolt/nhi_regs.h and nhi.h */
#define TBV_NHI_REG_RING_NOTIFY_BASE	0x37800
#define TBV_NHI_REG_RING_INT_CLEAR	0x37808
#define TBV_NHI_REG_RING_INTERRUPT_BASE	0x38200
#define TBV_NHI_REG_INT_VEC_ALLOC_BASE	0x38c40
#define TBV_NHI_QUIRK_AUTO_CLEAR_INT	BIT(0)

/* What tbv_ring_rearm_int() found wrong. */
#define TBV_RING_REARM_STATUS	BIT(0)
#define TBV_RING_REARM_ENABLE	BIT(1)
#define TBV_RING_REARM_VECTOR	BIT(2)

/*
 * Clears @ring's interrupt status bit, as the NHI's MSI-X handler does
 * (ring_clear_msix()) on NHIs without auto-clear, AMD's among them. The
 * core masks a ring's interrupt when it stops the ring but leaves the
 * status bit: a frame that lands as an RX ring stops leaves it set. On an
 * AMD NHI the next ring on that hop then never raises an interrupt (no new
 * edge), fills, and stays dead until the NHI resets; module reloads do not
 * clear it. Seen on the MS-S1 MAX after unbinding a link that still took
 * frames from its peer. So clear the bit after every stop, before every
 * start, and once more when the ring runs: tb_ring_start() enables the
 * ring before its interrupt, and a bit set with the interrupt masked gives
 * no edge when it is enabled. TX rings are no different: after rail
 * resets under traffic the MS-S1 MAX's AMD NHI raised no TX interrupt at
 * all (MSI-X vector +0 while the ring completed 3.8M frames), and the
 * TX poll, which takes the completions every millisecond, hid it except
 * for the rate (31 -> 12 Gb/s). tbv_ring_rearm_int() repairs a ring that
 * still ends up that way.
 */
void tbv_ring_clear_int(struct tb_ring *ring)
{
	struct tb_nhi *nhi = ring ? ring->nhi : NULL;
	unsigned long flags;
	u32 index;
	u32 reg;

	if (!nhi || !nhi->iobase || (nhi->quirks & TBV_NHI_QUIRK_AUTO_CLEAR_INT))
		return;
	index = ring->is_tx ? ring->hop : ring->hop + nhi->hop_count;
	reg = TBV_NHI_REG_RING_INT_CLEAR +
	      (ring->is_tx ? 0 : 4 * (nhi->hop_count / 32));
	spin_lock_irqsave(&nhi->lock, flags);
	iowrite32(BIT(index & 31), nhi->iobase + reg);
	spin_unlock_irqrestore(&nhi->lock, flags);
}

/*
 * Re-arms @ring's interrupt as tb_ring_start() arms it, for a running ring
 * whose completions come only from polling: points the ring's vector
 * allocation at ring->vector, sets its enable bit (unless @enable is
 * false: a start_poll ring that masks itself while polled) and, on an NHI
 * without auto-clear, clears its status bit. Returns what was wrong, a
 * mask of TBV_RING_REARM_*: the status bit was set (only readable on an
 * NHI without auto-clear, where reading does not clear it), the enable
 * bit was clear, or the vector differed.
 */
static unsigned int tbv_ring_rearm_int(struct tb_ring *ring, bool enable)
{
	struct tb_nhi *nhi = ring ? ring->nhi : NULL;
	unsigned int found = 0;
	unsigned long flags;
	u32 idx, bit, reg, val;

	if (!nhi || !nhi->iobase)
		return 0;
	idx = ring->is_tx ? ring->hop : ring->hop + nhi->hop_count;
	bit = BIT(idx & 31);
	spin_lock_irqsave(&nhi->lock, flags);
	spin_lock(&ring->lock);
	if (!ring->running)
		goto out;
	if (!(nhi->quirks & TBV_NHI_QUIRK_AUTO_CLEAR_INT) &&
	    (ioread32(nhi->iobase + TBV_NHI_REG_RING_NOTIFY_BASE +
		      idx / 32 * 4) & bit))
		found |= TBV_RING_REARM_STATUS;
	if (ring->irq > 0) {
		u32 shift = idx % 8 * 4;

		reg = TBV_NHI_REG_INT_VEC_ALLOC_BASE + idx / 8 * 4;
		val = ioread32(nhi->iobase + reg);
		if (((val >> shift) & 0xf) != (u32)ring->vector) {
			found |= TBV_RING_REARM_VECTOR;
			val &= ~(0xfu << shift);
			val |= (u32)ring->vector << shift;
			iowrite32(val, nhi->iobase + reg);
		}
	}
	reg = TBV_NHI_REG_RING_INTERRUPT_BASE + idx / 32 * 4;
	val = ioread32(nhi->iobase + reg);
	if (enable && !(val & bit)) {
		found |= TBV_RING_REARM_ENABLE;
		iowrite32(val | bit, nhi->iobase + reg);
	}
	/* Last, so a completion from here on sets the bit with an edge. */
	if (!(nhi->quirks & TBV_NHI_QUIRK_AUTO_CLEAR_INT)) {
		reg = TBV_NHI_REG_RING_INT_CLEAR +
		      (ring->is_tx ? 0 : 4 * (nhi->hop_count / 32));
		iowrite32(bit, nhi->iobase + reg);
	}
out:
	spin_unlock(&ring->lock);
	spin_unlock_irqrestore(&nhi->lock, flags);
	return found;
}

static void tbv_ring_count_rearm(atomic64_t *why, unsigned int found)
{
	if (found & TBV_RING_REARM_STATUS)
		atomic64_inc(&why[0]);
	if (found & TBV_RING_REARM_ENABLE)
		atomic64_inc(&why[1]);
	if (found & TBV_RING_REARM_VECTOR)
		atomic64_inc(&why[2]);
}

static void tbv_hw_ring_start(struct tb_ring *ring)
{
	tbv_ring_clear_int(ring);
	tb_ring_start(ring);
	/* Nothing is posted yet: a set bit here is stale. */
	tbv_ring_clear_int(ring);
}

static void tbv_hw_ring_stop(struct tb_ring *ring)
{
	tb_ring_stop(ring);
	tbv_ring_clear_int(ring);
}

static int tbv_hw_ring_tx(struct tb_ring *ring, struct ring_frame *frame)
{
	return tb_ring_tx(ring, frame);
}

static int tbv_hw_ring_rx(struct tb_ring *ring, struct ring_frame *frame)
{
	return tb_ring_rx(ring, frame);
}

static struct ring_frame *tbv_hw_ring_poll(struct tb_ring *ring)
{
	return tb_ring_poll(ring);
}

static struct device *tbv_hw_ring_dma_device(struct tb_ring *ring)
{
	return tb_ring_dma_device(ring);
}

const struct tbv_ring_ops tbv_hw_ring_ops = {
	.alloc_tx = tbv_hw_ring_alloc_tx,
	.alloc_rx = tbv_hw_ring_alloc_rx,
	.free = tbv_hw_ring_free,
	.start = tbv_hw_ring_start,
	.stop = tbv_hw_ring_stop,
	.tx = tbv_hw_ring_tx,
	.rx = tbv_hw_ring_rx,
	.poll = tbv_hw_ring_poll,
	.dma_device = tbv_hw_ring_dma_device,
};

static void tbv_path_tx_packet_release(struct tbv_tx_packet *packet, int status)
{
	struct tbv_path *path = packet->path;
	unsigned long flags;

	if (packet->zcopy && packet->unmap_dma) {
		struct device *dma_dev = path->ring_ops->dma_device(path->tx_ring);

		if (tbv_dma_device_ready(dma_dev))
			dma_unmap_page(dma_dev, packet->dma, packet->len,
				       DMA_TO_DEVICE);
		else
			pr_warn_ratelimited("TX ring DMA device is not ready for zcopy unmapping\n");
	}

	if (packet->done)
		packet->done(packet->done_ctx, status);

	packet->done = NULL;
	packet->done_ctx = NULL;
	packet->owner_ctx = NULL;
	packet->len = 0;
	packet->start_credit_group_frames = 0;
	packet->queued_jiffies = 0;
	packet->queued = false;
	packet->inflight = false;

	if (packet->zcopy) {
		kfree(packet);
		return;
	}

	if (!packet->control) {
		kfree(packet->buf);
		kfree(packet);
		return;
	}
	if (!packet->pooled) {
		kfree(packet);
		return;
	}

	packet->buf = packet->control_buf;
	spin_lock_irqsave(&path->tx_lock, flags);
	list_add_tail(&packet->node, &path->tx_control_free);
	spin_unlock_irqrestore(&path->tx_lock, flags);
}

static void tbv_path_schedule_tx(struct tbv_path *path);
static void tbv_path_tx_reap_other(struct tb_ring *ring,
				   struct ring_frame *frame);
static void tbv_path_tx_poll_work(struct work_struct *work);
static void tbv_path_rx_supp_poll_work(struct work_struct *work);
static void tbv_path_rx_watch_work(struct work_struct *work);

static bool tbv_path_progress_poll_enabled(const struct tbv_path *path)
{
	return path->rail && path->rail->peer;
}

static void tbv_path_queue_delayed_work(struct tbv_path *path,
					struct delayed_work *work,
					unsigned long delay)
{
	struct tbv_state *state = tbv_path_state(path);

	if (state && state->workqueue)
		queue_delayed_work(state->workqueue, work, delay);
	else
		schedule_delayed_work(work, delay);
}

static void tbv_path_queue_tx_poll(struct tbv_path *path, unsigned long delay)
{
	if (!path->tx_poll_enabled || !path->tx_ring)
		return;

	tbv_path_queue_delayed_work(path, &path->tx_poll_work, delay);
}

/*
 * With start_poll set, the stock NHI masks interrupts and leaves live RX
 * callbacks to this consumer. The IRQ and the timed liveness recheck queue
 * the same work item so frame callbacks run in ring order.
 */
static bool native_rx_progress;
static uint native_rx_recheck_ms = 1;
static atomic64_t native_rx_progress_irqs, native_rx_progress_runs;
static atomic64_t native_rx_progress_frames, native_rx_progress_empty;
static atomic64_t native_rx_progress_budget;
module_param(native_rx_progress, bool, 0444);
MODULE_PARM_DESC(native_rx_progress,
		 "Use a serialized polling consumer for native host RX (default off)");
module_param(native_rx_recheck_ms, uint, 0444);
MODULE_PARM_DESC(native_rx_recheck_ms,
		 "Native RX recheck in ms (1..1000); 0 uses IRQ-only progress");

void tbv_native_rx_progress_debugfs_show(struct seq_file *s)
{
	seq_printf(s, "native_rx_progress: %u\n", native_rx_progress);
	seq_printf(s, "native_rx_recheck_ms: %u\n", native_rx_recheck_ms);
	seq_printf(s, "native_rx_progress_irqs: %lld\n", atomic64_read(&native_rx_progress_irqs));
	seq_printf(s, "native_rx_progress_runs: %lld\n", atomic64_read(&native_rx_progress_runs));
	seq_printf(s, "native_rx_progress_frames: %lld\n", atomic64_read(&native_rx_progress_frames));
	seq_printf(s, "native_rx_progress_empty: %lld\n", atomic64_read(&native_rx_progress_empty));
	seq_printf(s, "native_rx_progress_budget: %lld\n", atomic64_read(&native_rx_progress_budget));
}

#define TBV_RX_PROGRESS_BUDGET 256

static void tbv_path_rx_progress_queue(struct tbv_path *path,
				      unsigned long delay, bool urgent)
{
	unsigned long flags;

	spin_lock_irqsave(&path->rx_progress_lock, flags);
	if (path->rx_progress_enabled) {
		if (urgent)
			mod_delayed_work(system_unbound_wq, &path->rx_progress_work, delay);
		else
			queue_delayed_work(system_unbound_wq, &path->rx_progress_work, delay);
	}
	spin_unlock_irqrestore(&path->rx_progress_lock, flags);
}

static void tbv_path_rx_start_poll(void *data)
{
	atomic64_inc(&native_rx_progress_irqs);
	tbv_path_rx_progress_queue(data, 0, true);
}

static void tbv_path_rx_progress_work(struct work_struct *work)
{
	struct tbv_path *path = container_of(to_delayed_work(work),
					   struct tbv_path, rx_progress_work);
	unsigned int completed = 0;

	if (!READ_ONCE(path->rx_progress_enabled))
		return;
	atomic64_inc(&native_rx_progress_runs);

	while (completed < TBV_RX_PROGRESS_BUDGET &&
	       READ_ONCE(path->rx_progress_enabled)) {
		struct ring_frame *frame = path->ring_ops->poll(path->rx_ring);

		if (!frame)
			break;
		if (frame->callback)
			frame->callback(path->rx_ring, frame, false);
		completed++;
	}
	atomic64_add(completed, &native_rx_progress_frames);
	atomic64_add(completed, &path->rx_poll_reaped);
	if (!completed)
		atomic64_inc(&native_rx_progress_empty);
	if (!READ_ONCE(path->rx_progress_enabled))
		return;
	if (completed == TBV_RX_PROGRESS_BUDGET) {
		atomic64_inc(&native_rx_progress_budget);
		tbv_path_rx_progress_queue(path, 0, true);
		return;
	}
	/*
	 * A stopped ring keeps its interrupt off: tb_ring_poll_complete() does
	 * not check whether the ring still runs.
	 */
	if (path->rail && READ_ONCE(path->rail->rings_stopped))
		return;
	tb_ring_poll_complete(path->rx_ring);
	if (native_rx_recheck_ms)
		tbv_path_rx_progress_queue(path,
				msecs_to_jiffies(native_rx_recheck_ms), false);
}

static void tbv_path_rx_progress_disable(struct tbv_path *path)
{
	unsigned long flags;

	spin_lock_irqsave(&path->rx_progress_lock, flags);
	WRITE_ONCE(path->rx_progress_enabled, false);
	spin_unlock_irqrestore(&path->rx_progress_lock, flags);
	cancel_delayed_work_sync(&path->rx_progress_work);
}

static void tbv_path_rx_progress_enable(struct tbv_path *path)
{
	unsigned long flags;

	spin_lock_irqsave(&path->rx_progress_lock, flags);
	WRITE_ONCE(path->rx_progress_enabled, true);
	mod_delayed_work(system_unbound_wq, &path->rx_progress_work, 0);
	spin_unlock_irqrestore(&path->rx_progress_lock, flags);
}

static void tbv_path_queue_rx_supp_poll(struct tbv_path *path,
					unsigned long delay)
{
	if (!path->rx_supp_poll_enabled || !path->rx_ring)
		return;

	WRITE_ONCE(path->rx_supp_poll_until,
		   jiffies + msecs_to_jiffies(TBV_RX_SUPP_POLL_WINDOW_MS));
	tbv_path_queue_delayed_work(path, &path->rx_supp_poll_work, delay);
}

static void tbv_path_atomic64_max_ms(atomic64_t *counter, u64 value)
{
	s64 old;

	if (value > S64_MAX)
		value = S64_MAX;

	for (;;) {
		old = atomic64_read(counter);
		if (old >= (s64)value)
			return;
		if (atomic64_cmpxchg(counter, old, (s64)value) == old)
			return;
	}
}

/*
 * Leaves TUNNEL_ENABLED under tx_lock, which tbv_path_arm_credit_probe_locked()
 * holds, so a TX pump past its own state check cannot arm the credit probe
 * after tbv_path_destroy() cancels it.
 */
static void tbv_path_set_state(struct tbv_path *path,
			       enum tbv_path_state state)
{
	unsigned long flags;

	spin_lock_irqsave(&path->tx_lock, flags);
	path->state = state;
	spin_unlock_irqrestore(&path->tx_lock, flags);
}

/* How long a stalled CREDIT_SYNC path waits for credits before it asks. */
#define TBV_CREDIT_PROBE_MS 2
#define TBV_PATH_RX_DEAD_MS 3000
/*
 * Data waiting and nothing back from the remote for this long, counted in
 * whole RX watch periods (TBV_RX_WATCH_MS) from the first check that saw
 * the last progress: the reset comes 2.75-3 s after it. At the old 1 s
 * period a 2000 here gave 2-3 s; the 3 s top is what a remote's pause may
 * reach without a reset.
 */
#define TBV_PATH_TX_STALE_MS 2750
/* While quarantined: how often to ask the remote for its credit total. */
#define TBV_PATH_RX_DEAD_PROBE_MS 1000

#ifdef TBV_DEV_PARAMS
/*
 * Development builds only (debugfs credit_drop): the number of incoming
 * credit returns (legacy deltas and CREDIT_SYNC frames, not requests) to
 * discard, as if the link had lost them.
 */
u32 tbv_path_credit_drop;

static bool tbv_path_take_credit_drop(void)
{
	u32 old = READ_ONCE(tbv_path_credit_drop);

	while (old) {
		u32 prev = cmpxchg(&tbv_path_credit_drop, old, old - 1);

		if (prev == old)
			return true;
		old = prev;
	}
	return false;
}
#else
static inline bool tbv_path_take_credit_drop(void)
{
	return false;
}
#endif

/* The remote answered on this path: it is alive again. */
static void tbv_path_rx_alive(struct tbv_path *path)
{
	if (likely(!READ_ONCE(path->rx_dead)))
		return;
	WRITE_ONCE(path->rx_dead, false);
	pr_info_ratelimited("rail %u: credits come back again; data uses the link again\n",
		path->rail ? path->rail->rail_id : 0);
}

/* rx_data_seq_lost covers the credit window and wraps with the sequence. */
static_assert(TBV_NATIVE_RING_SIZE <= TBV_RX_SEQ_LOST_BITS);
static_assert((TBV_NATIVE_DATA_PATH_SEQ_MASK + 1) % TBV_RX_SEQ_LOST_BITS == 0);

static u32 tbv_path_data_credit_window(u32 rx_ring_size)
{
	u32 credits;

	if (!rx_ring_size)
		return 0;

	if (rx_ring_size <= TBV_DATA_CREDIT_CONTROL_RESERVE)
		credits = rx_ring_size / 2;
	else
		credits = rx_ring_size - TBV_DATA_CREDIT_CONTROL_RESERVE;

	if (credits > TBV_NATIVE_DATA_CREDIT_BATCH)
		credits -= credits % TBV_NATIVE_DATA_CREDIT_BATCH;
	if (!credits)
		credits = 1;

	return credits;
}

void tbv_path_set_remote_rx_capacity(struct tbv_path *path, u32 rx_ring_size,
				     bool credit_sync)
{
	unsigned long flags;
	u32 credits;

	if (!path)
		return;

	credits = tbv_path_data_credit_window(rx_ring_size);
	spin_lock_irqsave(&path->tx_lock, flags);
	path->tx_remote_data_credit_max = credits;
	path->tx_remote_data_credits = credits;
	path->rx_data_credit_pending = 0;
	/* Both ends start counting from zero when they (re)negotiate. */
	path->credit_sync = credit_sync;
	path->rx_credit_total = 0;
	path->tx_credit_seen = 0;
	spin_unlock_irqrestore(&path->tx_lock, flags);
	/* The remote's new incarnation: take its frames again. */
	WRITE_ONCE(path->rx_reset_drop, false);

	tbv_path_schedule_tx(path);
}

void tbv_path_add_remote_rx_credits(struct tbv_path *path, u32 credits)
{
	struct tbv_state *state;
	unsigned long flags;
	u32 accepted = 0;
	u32 old;
	u32 new;

	if (!path || !credits)
		return;

	state = tbv_path_state(path);
	spin_lock_irqsave(&path->tx_lock, flags);
	if (path->tx_remote_data_credit_max) {
		old = path->tx_remote_data_credits;
		if (old >= path->tx_remote_data_credit_max)
			new = path->tx_remote_data_credit_max;
		else if (credits > path->tx_remote_data_credit_max - old)
			new = path->tx_remote_data_credit_max;
		else
			new = old + credits;
		path->tx_remote_data_credits = new;
		accepted = new - old;
	}
	spin_unlock_irqrestore(&path->tx_lock, flags);

	if (!accepted)
		return;

	tbv_path_rx_alive(path);
	if (state)
		atomic64_add(accepted, &state->data_tx_credit_received);
	atomic64_add(accepted, &path->data_tx_credit_received);
	tbv_path_schedule_tx(path);
}

/*
 * A CREDIT_SYNC frame names the total of credits the remote receiver has
 * returned. The difference to the last total heard is the credit this
 * sender gets back, including that of credit frames lost on the way. Totals
 * reach the wire in order (they are set as the frame enters the TX ring), so
 * a difference larger than the window only follows a renegotiation at one
 * end: adopt the total and return nothing.
 */
static void tbv_path_credit_sync_received(struct tbv_path *path, u32 total)
{
	unsigned long flags;
	u32 diff;
	bool adopted = false;

	tbv_path_rx_alive(path);
	spin_lock_irqsave(&path->tx_lock, flags);
	diff = total - path->tx_credit_seen;
	if (!path->tx_remote_data_credit_max || !diff) {
		spin_unlock_irqrestore(&path->tx_lock, flags);
		return;
	}
	path->tx_credit_seen = total;
	if (diff > path->tx_remote_data_credit_max) {
		adopted = true;
		diff = 0;
	}
	spin_unlock_irqrestore(&path->tx_lock, flags);

	if (adopted) {
		atomic64_inc(&path->credit_sync_adopted);
		pr_warn_ratelimited("native path credit total %u out of window, adopted\n",
				    total);
		return;
	}
	atomic64_inc(&path->credit_sync_received);
	tbv_path_add_remote_rx_credits(path, diff);
}

static int tbv_path_send_credit_frame(struct tbv_path *path, u8 flags,
				      u32 credits)
{
	struct tbv_native_data_header hdr = {};
	u8 frame[TBV_NATIVE_DATA_HDR_SIZE];
	int len;

	hdr.opcode = TBV_NATIVE_DATA_OP_PATH_CREDIT;
	hdr.flags = flags;
	hdr.imm_data = credits;

	len = tbv_native_data_build_header(frame, sizeof(frame), &hdr);
	if (len < 0)
		return len;

	return tbv_path_send(path, frame, len, TBV_PATH_SEND_CONTROL, NULL, NULL);
}

static int tbv_path_send_rx_credit(struct tbv_path *path, u32 credits,
				   bool sync)
{
	struct tbv_native_data_header hdr = {};
	u8 frame[TBV_NATIVE_DATA_HDR_SIZE];
	int len;

	/* The TX pump fills in the total as the frame enters the ring. */
	if (sync)
		return tbv_path_send_credit_frame(path,
						  TBV_NATIVE_DATA_F_CREDIT_SYNC,
						  0);

	hdr.opcode = TBV_NATIVE_DATA_OP_PATH_CREDIT;
	hdr.imm_data = credits;

	len = tbv_native_data_build_header(frame, sizeof(frame), &hdr);
	if (len < 0)
		return len;

	return tbv_path_send(path, frame, len, TBV_PATH_SEND_CONTROL, NULL, NULL);
}

void tbv_path_return_rx_data_credit(struct tbv_path *path, u32 credits)
{
	struct tbv_state *state;
	unsigned long flags;
	u32 threshold;
	u32 pending;
	u32 send = 0;
	bool sync;
	int ret;

	if (!path || !credits)
		return;

	state = tbv_path_state(path);
	threshold = tbv_native_data_credit_return_threshold(
		tbv_path_data_credit_window(path->cfg.rx_ring_size));
	spin_lock_irqsave(&path->tx_lock, flags);
	pending = path->rx_data_credit_pending;
	if (credits > U32_MAX - pending)
		pending = U32_MAX;
	else
		pending += credits;
	if (pending >= threshold) {
		send = pending;
		pending = 0;
		if (path->credit_sync)
			path->rx_credit_total += send;
	}
	path->rx_data_credit_pending = pending;
	sync = path->credit_sync;
	spin_unlock_irqrestore(&path->tx_lock, flags);

	if (!send)
		return;

	ret = tbv_path_send_rx_credit(path, send, sync);
	if (ret && sync) {
		/* Already in the total: the next CREDIT_SYNC returns it. */
		if (state)
			atomic64_inc(&state->data_rx_credit_send_error);
		atomic64_inc(&path->data_rx_credit_send_error);
		return;
	}
	if (ret) {
		spin_lock_irqsave(&path->tx_lock, flags);
		pending = path->rx_data_credit_pending;
		if (send > U32_MAX - pending)
			path->rx_data_credit_pending = U32_MAX;
		else
			path->rx_data_credit_pending = pending + send;
		spin_unlock_irqrestore(&path->tx_lock, flags);
		if (state)
			atomic64_inc(&state->data_rx_credit_send_error);
		atomic64_inc(&path->data_rx_credit_send_error);
		return;
	}

	if (state)
		atomic64_add(send, &state->data_rx_credit_sent);
	atomic64_add(send, &path->data_rx_credit_sent);
}

static bool tbv_native_data_consumes_rx_credit(u8 opcode)
{
	switch (opcode) {
	case TBV_NATIVE_DATA_OP_SEND:
	case TBV_NATIVE_DATA_OP_SEND_IMM:
	case TBV_NATIVE_DATA_OP_RDMA_WRITE:
	case TBV_NATIVE_DATA_OP_RDMA_WRITE_IMM:
	case TBV_NATIVE_DATA_OP_RDMA_READ_REQ:
	case TBV_NATIVE_DATA_OP_RDMA_READ_RESP:
	case TBV_NATIVE_DATA_OP_MAD:
		return true;
	default:
		return false;
	}
}

static bool
tbv_native_data_valid_path_credit(const struct tbv_native_data_header *hdr)
{
	return hdr->opcode == TBV_NATIVE_DATA_OP_PATH_CREDIT &&
	       hdr->imm_data &&
	       !hdr->flags &&
	       !hdr->dest_qp &&
	       !hdr->src_qp &&
	       !hdr->psn &&
	       !hdr->length &&
	       !hdr->remote_addr &&
	       !hdr->rkey;
}

static bool
tbv_native_data_valid_credit_sync(const struct tbv_native_data_header *hdr)
{
	return hdr->opcode == TBV_NATIVE_DATA_OP_PATH_CREDIT &&
	       hdr->flags == TBV_NATIVE_DATA_F_CREDIT_SYNC &&
	       !hdr->dest_qp && !hdr->src_qp && !hdr->psn && !hdr->length &&
	       !hdr->remote_addr && !hdr->rkey;
}

static bool
tbv_native_data_valid_credit_request(const struct tbv_native_data_header *hdr)
{
	return hdr->opcode == TBV_NATIVE_DATA_OP_PATH_CREDIT &&
	       hdr->flags == TBV_NATIVE_DATA_F_CREDIT_REQUEST &&
	       !hdr->imm_data && !hdr->dest_qp && !hdr->src_qp &&
	       hdr->psn <= TBV_NATIVE_DATA_PATH_SEQ_MASK && !hdr->length &&
	       !hdr->remote_addr && !hdr->rkey;
}

/*
 * Records path sequence numbers @from to @from + @n - 1 as counted lost
 * (rx_data_seq_lost), so that they count as reordered if they come late.
 */
static void tbv_path_rx_seq_mark_lost(struct tbv_path *path, u16 from, u32 n)
{
	for (; n; n--, from = (from + 1) & TBV_NATIVE_DATA_PATH_SEQ_MASK)
		__set_bit(from % TBV_RX_SEQ_LOST_BITS, path->rx_data_seq_lost);
}

/* The remote's path sequence is unknown again: forget what was lost. */
static void tbv_path_rx_seq_forget(struct tbv_path *path)
{
	path->rx_data_seq_valid = false;
	bitmap_zero(path->rx_data_seq_lost, TBV_RX_SEQ_LOST_BITS);
}

/*
 * A stalled sender asked for the credit total. @next_seq is the sequence
 * number its next data frame will carry; every frame before it entered the
 * TX ring ahead of the request, so whatever of them has not arrived by now
 * was lost at the tail of a burst, where no later frame shows the gap.
 * Return their credits and everything pending, and send the total.
 * Runs in RX completion, like tbv_path_rx_note_seq().
 */
static void tbv_path_answer_credit_request(struct tbv_path *path, u32 next_seq)
{
	struct tbv_state *state = tbv_path_state(path);
	unsigned long flags;
	u32 lost = 0;
	u32 send;

	/*
	 * Before this end applied the peer's HELLO its totals are not yet
	 * counted from zero (or the peer has no CREDIT_SYNC here): answering
	 * would add to a total the peer does not share.
	 */
	if (!READ_ONCE(path->credit_sync)) {
		atomic64_inc(&path->credit_requests_ignored);
		return;
	}

	if (path->rx_data_seq_valid) {
		lost = (next_seq - path->rx_data_seq_next) &
		       TBV_NATIVE_DATA_PATH_SEQ_MASK;
		if (lost > tbv_path_data_credit_window(path->cfg.rx_ring_size))
			lost = 0;
		if (lost) {
			tbv_path_rx_seq_mark_lost(path, path->rx_data_seq_next,
						  lost);
			path->rx_data_seq_next = next_seq &
						 TBV_NATIVE_DATA_PATH_SEQ_MASK;
			if (state)
				atomic64_add(lost, &state->data_rx_lost);
			atomic64_add(lost, &path->data_rx_lost);
			atomic64_add(lost, &path->credit_tail_lost);
			pr_warn_ratelimited("native RX lost %u frame(s) before path seq %u (credit request)\n",
					    lost, next_seq);
		}
	}

	spin_lock_irqsave(&path->tx_lock, flags);
	if (!path->credit_sync) {
		spin_unlock_irqrestore(&path->tx_lock, flags);
		atomic64_inc(&path->credit_requests_ignored);
		return;
	}
	send = path->rx_data_credit_pending + lost;
	path->rx_data_credit_pending = 0;
	path->rx_credit_total += send;
	spin_unlock_irqrestore(&path->tx_lock, flags);

	atomic64_inc(&path->credit_requests_answered);
	if (tbv_path_send_credit_frame(path, TBV_NATIVE_DATA_F_CREDIT_SYNC, 0)) {
		if (state)
			atomic64_inc(&state->data_rx_credit_send_error);
		atomic64_inc(&path->data_rx_credit_send_error);
		return;
	}
	if (send) {
		if (state)
			atomic64_add(send, &state->data_rx_credit_sent);
		atomic64_add(send, &path->data_rx_credit_sent);
	}
}

/*
 * For a quarantined path: clear its RX ring's interrupt status, in case it
 * stuck (see tbv_ring_clear_int()). tbv_path_rx_watch_work() drains a ring
 * that filled without an interrupt.
 */
static void tbv_path_rx_kick(struct tbv_path *path)
{
	struct tb_ring *ring = READ_ONCE(path->rx_ring);

	if (ring && path->ring_ops == &tbv_hw_ring_ops)
		tbv_ring_clear_int(ring);
}

/*
 * Runs while a CREDIT_SYNC path has data queued and too few credits. If no
 * credit came back for a whole period, the returns were lost: ask the
 * receiver for its total. Ordinary stalls see credits arrive and send
 * nothing.
 */
static void tbv_path_credit_probe_work(struct work_struct *work)
{
	struct tbv_path *path = container_of(to_delayed_work(work),
					     struct tbv_path,
					     credit_probe_work);
	s64 received = atomic64_read(&path->data_tx_credit_received);
	unsigned long flags;
	bool stalled;
	bool ask = false;

	bool dead = READ_ONCE(path->rx_dead);
	bool died = false;

	spin_lock_irqsave(&path->tx_lock, flags);
	stalled = path->state == TBV_PATH_TUNNEL_ENABLED &&
		  path->credit_sync &&
		  path->tx_remote_data_credits <
		  path->tx_remote_data_credit_max &&
		  (path->tx_data_queued || path->tx_zcopy_queued);
	if (received != path->credit_probe_mark)
		path->credit_stall_since = jiffies;
	if (!stalled && !(dead && path->state == TBV_PATH_TUNNEL_ENABLED))
		path->credit_probe_armed = false;
	else if (received == path->credit_probe_mark)
		ask = true;
	if (stalled && !dead &&
	    time_after(jiffies, path->credit_stall_since +
				msecs_to_jiffies(TBV_PATH_RX_DEAD_MS)))
		died = true;
	path->credit_probe_mark = received;
	spin_unlock_irqrestore(&path->tx_lock, flags);

	if (died) {
		WRITE_ONCE(path->rx_dead, true);
		dead = true;
		pr_warn_ratelimited("rail %u: no credit back for %u ms while data waits; the link takes frames but returns nothing, so data leaves it for the host's other links until credits come back\n",
			path->rail ? path->rail->rail_id : 0,
			TBV_PATH_RX_DEAD_MS);
	}
	if (!stalled && !(dead && READ_ONCE(path->credit_probe_armed)))
		return;
	if (dead && ask)
		tbv_path_rx_kick(path);
	if (ask &&
	    !tbv_path_send_credit_frame(path, TBV_NATIVE_DATA_F_CREDIT_REQUEST,
					0))
		atomic64_inc(&path->credit_requests_sent);
	tbv_path_queue_delayed_work(path, &path->credit_probe_work,
				    msecs_to_jiffies(dead ?
						     TBV_PATH_RX_DEAD_PROBE_MS :
						     TBV_CREDIT_PROBE_MS));
}

static void tbv_path_arm_credit_probe_locked(struct tbv_path *path)
{
	lockdep_assert_held(&path->tx_lock);

	/*
	 * tbv_path_destroy() moves the state off TUNNEL_ENABLED under tx_lock
	 * before its last cancel, so nothing arms the probe after that.
	 */
	if (path->state != TBV_PATH_TUNNEL_ENABLED || !path->credit_sync ||
	    path->credit_probe_armed)
		return;
	path->credit_probe_armed = true;
	path->credit_stall_since = jiffies;
	path->credit_probe_mark = atomic64_read(&path->data_tx_credit_received);
	tbv_path_queue_delayed_work(path, &path->credit_probe_work,
				    msecs_to_jiffies(TBV_CREDIT_PROBE_MS));
}

/*
 * Called by the TX pump, which owns tx_data_seq, as a control frame enters
 * the TX ring: a CREDIT_SYNC gets the current credit total, a
 * CREDIT_REQUEST the sequence number of the next data frame, so both are
 * in wire order with the data frames around them.
 */
static void tbv_path_stamp_credit_frame(struct tbv_path *path, u8 *buf,
					u32 len)
{
	u8 flags;

	if (len < TBV_NATIVE_DATA_HDR_SIZE ||
	    buf[TBV_NATIVE_DATA_OPCODE_OFFSET] != TBV_NATIVE_DATA_OP_PATH_CREDIT)
		return;
	flags = buf[TBV_NATIVE_DATA_FLAGS_OFFSET];
	if (flags == TBV_NATIVE_DATA_F_CREDIT_SYNC)
		tbv_wire_put_le32(buf + TBV_NATIVE_DATA_IMM_DATA_OFFSET,
				  READ_ONCE(path->rx_credit_total));
	else if (flags == TBV_NATIVE_DATA_F_CREDIT_REQUEST)
		tbv_wire_put_le32(buf + TBV_NATIVE_DATA_PSN_OFFSET,
				  path->tx_data_seq &
				  TBV_NATIVE_DATA_PATH_SEQ_MASK);
}

static void tbv_path_count_raw_stream_locked(struct tbv_path *path,
					     struct tbv_tx_packet *packet)
{
	lockdep_assert_held(&path->tx_lock);

	if (packet->raw_stream_start) {
		path->tx_raw_stream_active = true;
		path->tx_raw_stream_owner = packet->owner_ctx;
		path->tx_raw_stream_inflight = 0;
		path->tx_raw_stream_end_seen = false;
	}
	if (path->tx_raw_stream_active &&
	    packet->owner_ctx == path->tx_raw_stream_owner) {
		path->tx_raw_stream_inflight++;
		packet->raw_stream_counted = true;
	}
}

static void tbv_path_finish_raw_stream_if_needed(struct tbv_path *path,
						 struct tbv_tx_packet *packet)
{
	unsigned long flags;

	if (!packet || !packet->raw_stream_counted)
		return;

	spin_lock_irqsave(&path->tx_lock, flags);
	if (path->tx_raw_stream_owner == packet->owner_ctx) {
		if (packet->raw_stream_end)
			path->tx_raw_stream_end_seen = true;
		if (path->tx_raw_stream_inflight)
			path->tx_raw_stream_inflight--;
		if (path->tx_raw_stream_end_seen &&
		    !path->tx_raw_stream_inflight) {
			path->tx_raw_stream_active = false;
			path->tx_raw_stream_owner = NULL;
			path->tx_raw_stream_end_seen = false;
		}
	}
	packet->raw_stream_counted = false;
	if (!path->tx_raw_stream_active) {
		path->tx_raw_stream_active = false;
		path->tx_raw_stream_owner = NULL;
		path->tx_raw_stream_end_seen = false;
		path->tx_raw_stream_inflight = 0;
	}
	spin_unlock_irqrestore(&path->tx_lock, flags);
}

void tbv_path_default_config(struct tbv_path_config *cfg)
{
	memset(cfg, 0, sizeof(*cfg));
	cfg->tx_hop = -1;
	cfg->rx_hop = -1;
	cfg->transmit_path = -1;
	cfg->receive_path = -1;
	cfg->tx_ring_size = TBV_NATIVE_RING_SIZE;
	cfg->rx_ring_size = TBV_NATIVE_RING_SIZE;
	cfg->tx_flags = RING_FLAG_FRAME;
	cfg->rx_flags = RING_FLAG_FRAME;
	cfg->sof_mask = BIT(1);
	cfg->eof_mask = BIT(2) | BIT(3);
	cfg->e2e = false;
}

void tbv_path_init(struct tbv_path *path,
		   const struct tbv_path_config *cfg, struct tbv_rail *rail)
{
	memset(path, 0, sizeof(*path));
	path->state = TBV_PATH_NEW;
	path->cfg = *cfg;
	path->rail = rail;
	path->ring_ops = &tbv_hw_ring_ops;
	spin_lock_init(&path->build_lock);
	INIT_LIST_HEAD(&path->build_jobs);
	INIT_DELAYED_WORK(&path->build_work, tbv_ibdev_path_build_work);
	spin_lock_init(&path->tx_lock);
	INIT_LIST_HEAD(&path->tx_free);
	INIT_LIST_HEAD(&path->tx_control_free);
	INIT_LIST_HEAD(&path->tx_control_queue);
	INIT_LIST_HEAD(&path->tx_data_queue);
	INIT_LIST_HEAD(&path->tx_zcopy_queue);
	INIT_LIST_HEAD(&path->tx_zcopy_inflight);
	INIT_DELAYED_WORK(&path->tx_poll_work, tbv_path_tx_poll_work);
	spin_lock_init(&path->rx_progress_lock);
	INIT_DELAYED_WORK(&path->rx_progress_work, tbv_path_rx_progress_work);
	INIT_DELAYED_WORK(&path->rx_watch_work, tbv_path_rx_watch_work);
	INIT_DELAYED_WORK(&path->rx_supp_poll_work,
			  tbv_path_rx_supp_poll_work);
	INIT_DELAYED_WORK(&path->credit_probe_work,
			  tbv_path_credit_probe_work);
	atomic_set(&path->tx_inflight, 0);
	atomic_set(&path->tx_control_inflight, 0);
	atomic_set(&path->tx_cancel_users, 0);
	path->local_transmit_path = -1;
	path->local_tx_hop = -1;
	path->local_rx_hop = -1;
	path->remote_transmit_path = -1;
}

struct tbv_tx_done_entry {
	tbv_path_tx_done_batch_fn batch_fn;
	tbv_path_tx_done_fn single_fn;
	void *ctx;
	u32 count;
};

struct tbv_tx_complete_batch {
	struct list_head frames;
	u32 count;
	bool canceled;
};

static void tbv_tx_complete_batch_init(struct tbv_tx_complete_batch *batch,
				       bool canceled)
{
	INIT_LIST_HEAD(&batch->frames);
	batch->count = 0;
	batch->canceled = canceled;
}

static bool tbv_tx_done_batch_add(struct tbv_tx_done_entry *entries,
				  u32 *entry_count,
				  tbv_path_tx_done_batch_fn batch_fn,
				  tbv_path_tx_done_fn single_fn,
				  void *ctx)
{
	u32 i;

	if (batch_fn && ctx) {
		for (i = 0; i < *entry_count; i++) {
			if (entries[i].batch_fn == batch_fn &&
			    entries[i].ctx == ctx) {
				entries[i].count++;
				return true;
			}
		}
		if (*entry_count >= TBV_TX_DONE_BATCH_GROUPS)
			return false;
		entries[*entry_count] = (struct tbv_tx_done_entry){
			.batch_fn = batch_fn,
			.ctx = ctx,
			.count = 1,
		};
		(*entry_count)++;
		return true;
	}
	if (!single_fn)
		return true;
	if (*entry_count >= TBV_TX_DONE_BATCH_GROUPS)
		return false;
	entries[*entry_count] = (struct tbv_tx_done_entry){
		.single_fn = single_fn,
		.ctx = ctx,
		.count = 1,
	};
	(*entry_count)++;
	return true;
}

static bool tbv_path_maybe_wake_build_locked(struct tbv_path *path)
{
	u32 reserve;
	u32 avail;
	u32 threshold;

	lockdep_assert_held(&path->tx_lock);
	if (!path->tx_build_waiting)
		return false;
	if (path->state != TBV_PATH_TUNNEL_ENABLED) {
		path->tx_build_waiting = false;
		return true;
	}
	reserve = tbv_path_tx_control_frame_reserve(path);
	avail = path->tx_free_count > reserve ?
		path->tx_free_count - reserve : 0;
	threshold = max_t(u32, path->tx_frame_count / 4, 1);
	if (avail >= threshold ||
	    (!path->tx_data_queued && !path->tx_claimed &&
	     !atomic_read(&path->tx_inflight))) {
		path->tx_build_waiting = false;
		return true;
	}
	return false;
}

bool tbv_path_arm_build_wake(struct tbv_path *path, u32 needed)
{
	unsigned long flags;
	u32 reserve;
	u32 avail;
	bool wait = false;

	/*
	 * A rail being removed may never complete another frame: do not park
	 * a job waiting for it. The build work then finds the job needless
	 * and drops it, with its rail reference.
	 */
	if (path->rail && READ_ONCE(path->rail->removing))
		return false;

	spin_lock_irqsave(&path->tx_lock, flags);
	if (path->state == TBV_PATH_TUNNEL_ENABLED) {
		reserve = tbv_path_tx_control_frame_reserve(path);
		avail = path->tx_free_count > reserve ?
			path->tx_free_count - reserve : 0;
		if (avail < needed) {
			path->tx_build_waiting = true;
			wait = true;
		}
	}
	spin_unlock_irqrestore(&path->tx_lock, flags);
	return wait;
}

/*
 * Runs the build work if jobs are queued, so a job parked for staging frames
 * looks again at whether it is still needed (its QP closed or in error, its
 * rail going away) and drops its references if not.
 */
void tbv_path_kick_build(struct tbv_path *path)
{
	unsigned long flags;
	bool queued;

	spin_lock_irqsave(&path->build_lock, flags);
	queued = !list_empty(&path->build_jobs);
	spin_unlock_irqrestore(&path->build_lock, flags);
	if (queued)
		tbv_path_queue_delayed_work(path, &path->build_work, 0);
}

/*
 * The status of a TX frame its ring stop or queue flush canceled: lost to a
 * path reset or to its rail going away, which the sender retries over the
 * rails that are ready (a QP striping over several links to one host loses
 * one of them, not the QP), or canceled for good. The sender decides
 * (tbv_send_tx_status()): a closing or failed QP's frames fail.
 */
static int tbv_path_tx_cancel_status(const struct tbv_path *path)
{
	return READ_ONCE(path->tx_reset_cancel) ||
	       (path->rail && READ_ONCE(path->rail->removing)) ?
	       -ENETRESET : -ECANCELED;
}

static void tbv_path_tx_complete_flush(struct tbv_path *path,
				       struct tbv_tx_complete_batch *batch)
{
	struct tbv_state *state = tbv_path_state(path);
	int status = batch->canceled ? tbv_path_tx_cancel_status(path) : 0;
	u32 total_completed = 0;
	u32 total_data_ok = 0;
	bool wake_build = false;
	unsigned long flags;

	if (!batch->count)
		return;

	while (!list_empty(&batch->frames)) {
		struct tbv_tx_done_entry entries[TBV_TX_DONE_BATCH_GROUPS];
		u32 entry_count = 0;
		u32 chunk_frames = 0;
		LIST_HEAD(packets);

		spin_lock_irqsave(&path->tx_lock, flags);
		while (!list_empty(&batch->frames)) {
			struct tbv_data_frame *f =
				list_first_entry(&batch->frames,
						 struct tbv_data_frame,
						 frame.list);
			struct tbv_tx_packet *packet = f->packet;
			tbv_path_tx_done_batch_fn done_batch = f->done_batch;
			tbv_path_tx_done_fn done = f->done;
			void *done_ctx = f->done_ctx;

			if (!packet &&
			    !tbv_tx_done_batch_add(entries, &entry_count,
						   done_batch, done, done_ctx))
				break;

			list_del_init(&f->frame.list);
			if (packet && packet->control)
				atomic_dec(&path->tx_control_inflight);
			f->packet = NULL;
			f->done = NULL;
			f->done_batch = NULL;
			f->done_ctx = NULL;
			f->owner_ctx = NULL;
			f->len = 0;
			f->start_credit_group_frames = 0;
			f->queued = false;
			f->inflight = false;
			f->frame.callback = NULL;
			f->frame.size = 0;
			f->frame.flags = 0;
			f->frame.sof = 0;
			f->frame.eof = 0;
			list_add_tail(&f->node, &path->tx_free);
			path->tx_free_count++;
			chunk_frames++;
			if (packet)
				list_add_tail(&packet->node, &packets);
			else if (!batch->canceled)
				total_data_ok++;
		}
		if (chunk_frames) {
			atomic_sub(chunk_frames, &path->tx_inflight);
			wake_build |= tbv_path_maybe_wake_build_locked(path);
		}
		spin_unlock_irqrestore(&path->tx_lock, flags);

		total_completed += chunk_frames;
		while (!list_empty(&packets)) {
			struct tbv_tx_packet *packet =
				list_first_entry(&packets,
						 struct tbv_tx_packet, node);

			list_del_init(&packet->node);
			if (!batch->canceled) {
				if (packet->control) {
					u64 age_ms = packet->queued_jiffies ?
						jiffies_to_msecs(
							jiffies -
							packet->queued_jiffies) :
						0;

					atomic64_inc(&path->control_tx_completed);
					tbv_path_atomic64_max_ms(
						&path->control_tx_queue_max_ms,
						age_ms);
				} else {
					atomic64_inc(&path->data_tx_completed);
				}
			}
			tbv_path_finish_raw_stream_if_needed(path, packet);
			tbv_path_tx_packet_release(packet, status);
		}
		{
			u32 i;

			for (i = 0; i < entry_count; i++) {
				if (entries[i].batch_fn)
					entries[i].batch_fn(entries[i].ctx,
							    entries[i].count,
							    status);
				else if (entries[i].single_fn)
					entries[i].single_fn(entries[i].ctx,
							     status);
			}
		}
	}

	if (state && total_completed) {
		if (batch->canceled)
			atomic64_add(total_completed, &state->data_tx_canceled);
		else
			atomic64_add(total_completed, &state->data_tx_completed);
	}
	if (total_data_ok)
		atomic64_add(total_data_ok, &path->data_tx_completed);
	batch->count = 0;

	if (wake_build)
		tbv_path_queue_delayed_work(path, &path->build_work, 0);
	tbv_path_schedule_tx(path);
}

static void tbv_path_tx_complete_one(struct tb_ring *ring,
				     struct ring_frame *frame,
				     struct tbv_tx_complete_batch *batch)
{
	struct tbv_data_frame *f = container_of(frame, struct tbv_data_frame,
						frame);
	struct tbv_path *path = f->path;

	dma_sync_single_for_cpu(path->ring_ops->dma_device(ring), f->dma,
				TBV_DATA_FRAME_SIZE, DMA_TO_DEVICE);
	list_add_tail(&f->frame.list, &batch->frames);
	batch->count++;
	if (batch->count >= TBV_TX_COMPLETE_BATCH)
		tbv_path_tx_complete_flush(path, batch);
}

static void tbv_path_tx_complete(struct tb_ring *ring, struct ring_frame *frame,
				 bool canceled)
{
	struct tbv_data_frame *f = container_of(frame, struct tbv_data_frame,
						frame);
	struct tbv_path *path = f->path;
	struct tbv_tx_complete_batch batch;

	tbv_tx_complete_batch_init(&batch, canceled);
	tbv_path_tx_complete_one(ring, frame, &batch);
	if (!canceled) {
		u32 drained = 1;
		struct ring_frame *next;

		while (drained < TBV_TX_COMPLETE_BATCH &&
		       (next = path->ring_ops->poll(ring))) {
			drained++;
			if (next->callback == tbv_path_tx_complete) {
				tbv_path_tx_complete_one(ring, next, &batch);
			} else if (next->callback) {
				tbv_path_tx_complete_flush(path, &batch);
				tbv_path_tx_reap_other(ring, next);
			}
		}
		atomic64_add(drained, &path->tx_irq_reaped);
	}
	tbv_path_tx_complete_flush(path, &batch);
}

static void tbv_path_tx_poll_work(struct work_struct *work)
{
	struct tbv_path *path = container_of(to_delayed_work(work),
					     struct tbv_path, tx_poll_work);
	struct tb_ring *ring = READ_ONCE(path->tx_ring);
	struct tbv_tx_complete_batch batch;
	struct ring_frame *frame;
	u64 completed = 0;

	if (!ring)
		return;

	atomic64_inc(&path->tx_poll_calls);
	tbv_tx_complete_batch_init(&batch, false);
	while ((frame = path->ring_ops->poll(ring))) {
		if (frame->callback == tbv_path_tx_complete) {
			tbv_path_tx_complete_one(ring, frame, &batch);
		} else if (frame->callback) {
			tbv_path_tx_complete_flush(path, &batch);
			tbv_path_tx_reap_other(ring, frame);
		}
		completed++;
	}
	tbv_path_tx_complete_flush(path, &batch);
	if (completed)
		atomic64_add(completed, &path->tx_poll_completed);

	if (atomic_read(&path->tx_inflight) > 0 || completed)
		tbv_path_queue_tx_poll(path,
				       msecs_to_jiffies(TBV_TX_POLL_DELAY_MS));
}

static void tbv_path_rx_supp_poll_work(struct work_struct *work)
{
	struct tbv_path *path = container_of(to_delayed_work(work),
					     struct tbv_path,
					     rx_supp_poll_work);
	struct tb_ring *ring = READ_ONCE(path->rx_ring);
	struct ring_frame *frame;
	u64 completed = 0;

	if (!ring)
		return;

	atomic64_inc(&path->rx_supp_poll_calls);
	while ((frame = path->ring_ops->poll(ring))) {
		if (frame->callback)
			frame->callback(ring, frame, false);
		completed++;
	}
	if (completed) {
		atomic64_add(completed, &path->rx_supp_poll_completed);
		atomic64_add(completed, &path->rx_poll_reaped);
	}

	if (completed || time_before(jiffies,
				     READ_ONCE(path->rx_supp_poll_until)))
		tbv_path_queue_delayed_work(
			path, &path->rx_supp_poll_work,
			msecs_to_jiffies(TBV_RX_SUPP_POLL_DELAY_MS));
}

/*
 * The RX watch period (tbv_path_rx_watch_work()), which also runs the TX
 * interrupt watch and TX liveness. It acts only when no RX frame was taken
 * for a whole period with one waiting, which a working interrupt never
 * allows for anywhere near this long, and then only queues the ring's own
 * work, harmless if that was merely late. So a short period costs no false
 * alarms, and a ring with a dead interrupt is drained within 250-500 ms,
 * before the senders' ACK timeouts pile up.
 */
#define TBV_RX_WATCH_MS 250

/* struct ring_desc (drivers/thunderbolt/nhi_regs.h): flags are bits 20-31 of DW2. */
static bool tbv_ring_desc_completed(const struct tb_ring *ring, int index)
{
	const __le32 *desc = (const __le32 *)((const u8 *)ring->descriptors +
					      (size_t)index * 16);

	return (le32_to_cpu(READ_ONCE(desc[2])) >> 20) & RING_DESC_COMPLETED;
}

/*
 * TX interrupt watchdog, run by the RX watch work. The TX poll takes the
 * completions a dead TX interrupt leaves, so the ring never fills and
 * nothing fails, but the path runs at the poll's pace. If for
 * TBV_TX_IRQ_WATCH_PERIODS periods in a row (TBV_TX_IRQ_WATCH_MS) the poll
 * took at least TBV_TX_IRQ_WATCH_MIN_FRAMES frames each (64 a second) and
 * the interrupt took none, re-arm the interrupt (tbv_ring_rearm_int()),
 * count what was wrong and warn.
 * The warning is ratelimited, not once: a ring that loses its interrupt
 * again warns again, and tx_irq_rearmed counts every re-arm. A
 * working interrupt takes nearly every frame, as its work drains the ring
 * before the next poll comes.
 */
#define TBV_TX_IRQ_WATCH_MS 2000
#define TBV_TX_IRQ_WATCH_PERIODS (TBV_TX_IRQ_WATCH_MS / TBV_RX_WATCH_MS)
#define TBV_TX_IRQ_WATCH_MIN_FRAMES (64 * TBV_RX_WATCH_MS / 1000)

static void tbv_path_tx_irq_watch(struct tbv_path *path)
{
	struct tb_ring *ring = READ_ONCE(path->tx_ring);
	u64 irq = atomic64_read(&path->tx_irq_reaped);
	u64 poll = atomic64_read(&path->tx_poll_completed);
	unsigned int found;
	bool stalled;

	stalled = ring && path->ring_ops == &tbv_hw_ring_ops &&
		  irq == path->tx_irq_watch_irq &&
		  poll - path->tx_irq_watch_poll >= TBV_TX_IRQ_WATCH_MIN_FRAMES;
	path->tx_irq_watch_irq = irq;
	path->tx_irq_watch_poll = poll;
	if (!stalled) {
		path->tx_irq_watch_periods = 0;
		return;
	}
	if (++path->tx_irq_watch_periods < TBV_TX_IRQ_WATCH_PERIODS)
		return;
	path->tx_irq_watch_periods = 0;
	found = tbv_ring_rearm_int(ring, true);
	tbv_ring_count_rearm(path->tx_irq_rearm_why, found);
	atomic64_inc(&path->tx_irq_rearmed);
	pr_warn_ratelimited("rail %u: TX completions came only from polling for %u ms; re-armed the TX ring interrupt (status bit %s, enable bit %s, vector %s)\n",
			    path->rail ? path->rail->rail_id : 0,
			    TBV_TX_IRQ_WATCH_MS,
			    found & TBV_RING_REARM_STATUS ? "was set" : "clear",
			    found & TBV_RING_REARM_ENABLE ? "was off" : "on",
			    found & TBV_RING_REARM_VECTOR ? "was wrong" : "right");
}

/*
 * TX liveness. A path whose remote end is gone while this end still looks
 * ready (the remote reloaded and its HELLO never reached this host, or
 * this host's answers never reached it) takes frames and returns nothing:
 * with E2E flow control they stay in the TX ring, otherwise they leave
 * and no credit comes back, and once the credits are spent the rest wait
 * in the queue. The sends those frames belong to never see them retire,
 * so their ACK timers do not start. Progress is only what the remote end
 * causes (tbv_tx_liveness_mark()): data credits it returns, or with E2E
 * data TX completions. Control frames do not count: without E2E they
 * complete locally, and credit requests and credit returns keep going
 * while the remote takes no data. A path with no data waiting is idle,
 * not dead. After TBV_PATH_TX_STALE_MS with data waiting and no
 * progress, data selection leaves the path (rx_dead, cleared by the next
 * credit, as for the credit stall quarantine) and the rail is reset,
 * which completes the waiting frames with -ENETRESET so their sends go
 * again over the host's other links. Not for paths without a peer
 * (loopback) or not yet enabled.
 */
static void tbv_path_tx_watch(struct tbv_path *path)
{
	unsigned long flags;
	bool credit_window;
	bool waiting;
	u64 mark;

	if (path->state != TBV_PATH_TUNNEL_ENABLED || !path->rail ||
	    !path->rail->peer || path->ring_ops != &tbv_hw_ring_ops) {
		path->tx_watch_ticks = 0;
		return;
	}
	spin_lock_irqsave(&path->tx_lock, flags);
	waiting = atomic_read(&path->tx_inflight) >
			  atomic_read(&path->tx_control_inflight) ||
		  path->tx_data_queued || path->tx_zcopy_queued;
	credit_window = path->tx_remote_data_credit_max != 0;
	spin_unlock_irqrestore(&path->tx_lock, flags);
	mark = tbv_tx_liveness_mark(path->cfg.e2e, credit_window,
				    atomic64_read(&path->data_tx_completed),
				    atomic64_read(&path->data_tx_credit_received));
	if (!tbv_tx_liveness_tick(&path->tx_watch_mark, &path->tx_watch_ticks,
				  waiting, mark, TBV_RX_WATCH_MS,
				  TBV_PATH_TX_STALE_MS))
		return;

	WRITE_ONCE(path->rx_dead, true);
	if (tbv_path_state(path))
		atomic64_inc(&tbv_path_state(path)->data_path_tx_stale);
	pr_warn_ratelimited("rail %u: data has waited %u ms and the remote end took none of it; data leaves the link and it is reset\n",
			    path->rail->rail_id, TBV_PATH_TX_STALE_MS);
	tbv_native_control_rail_stale(path->rail);
}

/*
 * Whether the RX watch should act, from what it saw a period ago (@seen: a
 * completed frame waited at the ring's tail; @last_tail, @last_completed:
 * that tail and data_rx_completed) and what it sees now (@done, @tail,
 * @completed). Only if the same completed frame still waits and no frame
 * was taken in between. The tail runs modulo the ring size, so at a high
 * frame rate it is back at the same index by chance about once per ring
 * size of checks, and with the receiver the bottleneck a completed frame
 * nearly always waits: that alone, without data_rx_completed frozen, is an
 * alias (*alias set), not a stall.
 */
static bool tbv_path_rx_watch_stalled(bool seen, int last_tail,
				      u64 last_completed, bool done, int tail,
				      u64 completed, bool *alias)
{
	*alias = false;
	if (!done || !seen || tail != last_tail)
		return false;
	if (completed != last_completed) {
		*alias = true;
		return false;
	}
	return true;
}

/*
 * Every period: if the RX ring holds a completed frame at the same tail as
 * a period ago and no frame was taken in between (data_rx_completed did
 * not move), the ring's interrupt did not run (its status bit stuck on an
 * NHI without auto-clear, see tbv_ring_clear_int()). The ring then fills
 * and stops taking frames, and no new interrupt can come. Re-arm the
 * interrupt (tbv_ring_rearm_int(): clear the status, and set the enable
 * bit and vector if they were lost) and queue the ring's own work, as the
 * interrupt would have, so that work stays the only consumer of the ring:
 * frames taken here beside a batch it is still handing out would reach
 * tbv_path_rx_note_seq() out of order. The next frame raises an interrupt
 * again. With native_rx_progress the worker takes the frames instead, for
 * the same reason. If the ring's work is still pending, the interrupt did
 * run and only the work is late: counted in rx_watch_work_late, with no
 * re-arm and no warning.
 */
static void tbv_path_rx_watch_work(struct work_struct *work)
{
	struct tbv_path *path = container_of(to_delayed_work(work),
					     struct tbv_path, rx_watch_work);
	struct tb_ring *ring = READ_ONCE(path->rx_ring);
	unsigned long flags;
	bool queued = false;
	bool stalled;
	bool running;
	bool done = false;
	bool alias;
	int tail = -1;
	u64 completed;

	if (!ring || (path->state != TBV_PATH_RING_STARTED &&
		      path->state != TBV_PATH_TUNNEL_ENABLED))
		return;
	completed = atomic64_read(&path->data_rx_completed);
	spin_lock_irqsave(&ring->lock, flags);
	if (ring->running && ring->head != ring->tail) {
		tail = ring->tail;
		done = tbv_ring_desc_completed(ring, tail);
	}
	spin_unlock_irqrestore(&ring->lock, flags);

	stalled = tbv_path_rx_watch_stalled(path->rx_watch_seen,
					    path->rx_watch_tail,
					    path->rx_watch_completed, done,
					    tail, completed, &alias);
	if (stalled && !path->rx_progress_use && work_pending(&ring->work)) {
		/*
		 * The interrupt ran and queued the ring's work, which has not
		 * run yet (its CPU busy for a whole period): nothing to re-arm
		 * and nothing to warn about.
		 */
		atomic64_inc(&path->rx_watch_work_late);
		done = false;
	} else if (stalled) {
		/* A start_poll ring masks its own interrupt while polled. */
		tbv_ring_count_rearm(path->rx_irq_rearm_why,
				     tbv_ring_rearm_int(ring,
							!path->rx_progress_use));
		atomic64_inc(&path->rx_irq_rearmed);
		/* native_rx_progress: its worker stays the ring's only consumer. */
		if (path->rx_progress_use) {
			tbv_path_rx_progress_queue(path, 0, true);
			pr_warn_ratelimited("rail %u: RX ring interrupt did not run for %u ms with frames waiting; re-armed it and woke the RX progress worker\n",
					    path->rail ? path->rail->rail_id : 0,
					    TBV_RX_WATCH_MS);
		} else {
			/*
			 * Under the ring's lock, as the interrupt queues it:
			 * tb_ring_stop() clears running under it and then
			 * flushes the work, and the path's teardown cancels
			 * this watch before it frees the ring.
			 */
			spin_lock_irqsave(&ring->lock, flags);
			running = ring->running;
			if (running)
				queued = schedule_work(&ring->work);
			spin_unlock_irqrestore(&ring->lock, flags);
			/* Already queued: the work, not the interrupt, is late. */
			if (running)
				pr_warn_ratelimited("rail %u: RX ring interrupt did not run for %u ms with frames waiting; re-armed it and %s the ring's work\n",
						    path->rail ? path->rail->rail_id : 0,
						    TBV_RX_WATCH_MS,
						    queued ? "queued" : "found already queued");
		}
		done = false;
	} else if (alias) {
		atomic64_inc(&path->rx_watch_alias);
	}
	path->rx_watch_seen = done;
	path->rx_watch_tail = tail;
	path->rx_watch_completed = completed;
	tbv_path_tx_irq_watch(path);
	tbv_path_tx_watch(path);
	tbv_path_queue_delayed_work(path, &path->rx_watch_work,
				    msecs_to_jiffies(TBV_RX_WATCH_MS));
}

static int tbv_path_post_rx_frame(struct tbv_data_frame *f);

static void tbv_path_rx_start_raw(struct tbv_path *path,
				  const struct tbv_native_data_header *hdr)
{
	path->rx_raw_opcode = hdr->opcode;
	path->rx_raw_flags = hdr->flags;
	path->rx_raw_dest_qp = hdr->dest_qp;
	path->rx_raw_src_qp = hdr->src_qp;
	path->rx_raw_psn = hdr->psn;
	path->rx_raw_imm_data = hdr->imm_data;
	path->rx_raw_rkey = hdr->rkey;
	path->rx_raw_base = hdr->remote_addr;
	path->rx_raw_done = 0;
	path->rx_raw_remaining = hdr->length;
	path->rx_raw_pending = hdr->length != 0;
}

static void tbv_path_rx_raw_payload(struct tbv_path *path,
				    struct tbv_state *state,
				    const void *payload, u32 len)
{
	struct tbv_native_data_header stream = {};
	struct tbv_native_data_header hdr = {};
	int ret;

	if (!path->rx_raw_pending || !len || len > path->rx_raw_remaining) {
		if (state)
			atomic64_inc(&state->data_rx_bad_frame);
		path->rx_raw_pending = false;
		path->rx_raw_remaining = 0;
		return;
	}

	stream.opcode = path->rx_raw_opcode;
	stream.flags = path->rx_raw_flags;
	stream.dest_qp = path->rx_raw_dest_qp;
	stream.src_qp = path->rx_raw_src_qp;
	stream.psn = path->rx_raw_psn;
	stream.length = path->rx_raw_done + path->rx_raw_remaining;
	stream.imm_data = path->rx_raw_imm_data;
	stream.remote_addr = path->rx_raw_base;
	stream.rkey = path->rx_raw_rkey;

	ret = tbv_native_data_raw_payload_header(&stream, path->rx_raw_done,
						 path->rx_raw_remaining, len,
						 &hdr);
	if (ret) {
		if (state)
			atomic64_inc(&state->data_rx_bad_frame);
		path->rx_raw_pending = false;
		path->rx_raw_remaining = 0;
		return;
	}

	if (len == path->rx_raw_remaining)
		path->rx_raw_pending = false;
	path->rx_raw_done += len;
	path->rx_raw_remaining -= len;
	if (state)
		tbv_ibdev_rx_native_frame(state, path, &hdr, payload);
}

static void tbv_path_zcopy_tx_done(struct tb_ring *ring,
				   struct ring_frame *frame, bool canceled)
{
	struct tbv_tx_packet *packet = container_of(frame,
						   struct tbv_tx_packet,
						   frame);
	struct tbv_path *path = packet->path;
	struct tbv_state *state = tbv_path_state(path);
	unsigned long flags;

	spin_lock_irqsave(&path->tx_lock, flags);
	if (packet->inflight) {
		list_del_init(&packet->node);
		packet->inflight = false;
	}
	spin_unlock_irqrestore(&path->tx_lock, flags);

	if (state) {
		if (canceled)
			atomic64_inc(&state->data_tx_canceled);
		else
			atomic64_inc(&state->data_tx_completed);
	}
	if (!canceled)
		atomic64_inc(&path->data_tx_completed);

	tbv_path_finish_raw_stream_if_needed(path, packet);
	tbv_path_tx_packet_release(packet,
				   canceled ? tbv_path_tx_cancel_status(path) : 0);
	atomic_dec(&path->tx_inflight);
	tbv_path_schedule_tx(path);
}

/* A zero-copy frame the ring's interrupt work completed. */
static void tbv_path_zcopy_tx_complete(struct tb_ring *ring,
				       struct ring_frame *frame,
				       bool canceled)
{
	struct tbv_tx_packet *packet = container_of(frame,
						   struct tbv_tx_packet,
						   frame);

	if (!canceled)
		atomic64_inc(&packet->path->tx_irq_reaped);
	tbv_path_zcopy_tx_done(ring, frame, canceled);
}

/*
 * A completed TX frame other than a staging frame, taken by polling: the
 * caller counts it.
 */
static void tbv_path_tx_reap_other(struct tb_ring *ring,
				   struct ring_frame *frame)
{
	if (frame->callback == tbv_path_zcopy_tx_complete)
		tbv_path_zcopy_tx_done(ring, frame, false);
	else
		frame->callback(ring, frame, false);
}

/* The type a frame's per-path counters count it as. */
static unsigned int tbv_path_frame_type(const void *buf, u32 len)
{
	const u8 *p = buf;
	u8 op;

	BUILD_BUG_ON(TBV_NATIVE_DATA_OP_MAX >= TBV_PATH_FRAME_CREDIT_SYNC);
	if (len < TBV_NATIVE_DATA_HDR_SIZE)
		return TBV_PATH_FRAME_OTHER;
	op = p[8];
	if (op == TBV_NATIVE_DATA_OP_PATH_CREDIT) {
		if (p[9] & TBV_NATIVE_DATA_F_CREDIT_REQUEST)
			return TBV_PATH_FRAME_CREDIT_REQUEST;
		if (p[9] & TBV_NATIVE_DATA_F_CREDIT_SYNC)
			return TBV_PATH_FRAME_CREDIT_SYNC;
	}
	if (!op || op > TBV_NATIVE_DATA_OP_MAX)
		return TBV_PATH_FRAME_OTHER;
	return op;
}

/*
 * Checks a native data frame's path sequence number and returns the data
 * credits it returns: its own and those of the frames that went missing on
 * the path before it, which never occupied an RX buffer. Retransmission
 * recovers their messages.
 *
 * A frame behind the expected number, by no more than the credit window,
 * that was counted missing when a newer one came (rx_data_seq_lost) arrived
 * after it (frames taken from the ring out of order), and its credit went
 * back then. It counts in data_rx_reordered, returns no credit and leaves
 * the expected number alone. data_rx_lost keeps it: that counter only goes
 * up (the RDMA counter rx_lost_frames and rate tools read it), and the
 * frames lost for good are data_rx_lost - data_rx_reordered. Moving that back
 * would make the next newer frame look like a gap of every frame in
 * between, and return their credits a second time. Anything else is a
 * restart (data_rx_seq_restart) and the sequence goes on from the frame: a
 * frame farther away either way than the credit window cannot be in
 * flight, and one behind that was never counted lost is from a remote
 * that started numbering again (a reload without a path reset here) or a
 * duplicate, whose credit was never returned.
 */
static u32 tbv_path_rx_note_seq(struct tbv_path *path, const void *buf)
{
	struct tbv_state *state = tbv_path_state(path);
	u16 v = tbv_wire_get_le16((const tbv_wire_u8 *)buf +
				  TBV_NATIVE_DATA_PATH_SEQ_OFFSET);
	u16 seq = v & TBV_NATIVE_DATA_PATH_SEQ_MASK;
	u32 window = tbv_path_data_credit_window(path->cfg.rx_ring_size);
	u32 lost = 0;
	u32 behind;

	if (path->rx_data_seq_valid) {
		lost = (seq - path->rx_data_seq_next) &
		       TBV_NATIVE_DATA_PATH_SEQ_MASK;
		behind = (path->rx_data_seq_next - seq) &
			 TBV_NATIVE_DATA_PATH_SEQ_MASK;
		if (lost && behind <= window &&
		    test_bit(seq % TBV_RX_SEQ_LOST_BITS, path->rx_data_seq_lost)) {
			__clear_bit(seq % TBV_RX_SEQ_LOST_BITS,
				    path->rx_data_seq_lost);
			if (state)
				atomic64_inc(&state->data_rx_reordered);
			atomic64_inc(&path->data_rx_reordered);
			return 0;
		}
	}
	if (!path->rx_data_seq_valid || lost > window) {
		if (path->rx_data_seq_valid) {
			if (state)
				atomic64_inc(&state->data_rx_seq_restart);
			atomic64_inc(&path->data_rx_seq_restart);
		}
		/* A new incarnation: nothing of it was counted lost yet. */
		bitmap_zero(path->rx_data_seq_lost, TBV_RX_SEQ_LOST_BITS);
		path->rx_data_seq_next = (seq + 1) &
					 TBV_NATIVE_DATA_PATH_SEQ_MASK;
		path->rx_data_seq_valid = true;
		return 1;
	}
	tbv_path_rx_seq_mark_lost(path, path->rx_data_seq_next, lost);
	__clear_bit(seq % TBV_RX_SEQ_LOST_BITS, path->rx_data_seq_lost);
	path->rx_data_seq_next = (seq + 1) & TBV_NATIVE_DATA_PATH_SEQ_MASK;
	if (!lost)
		return 1;

	if (state)
		atomic64_add(lost, &state->data_rx_lost);
	atomic64_add(lost, &path->data_rx_lost);
	pr_warn_ratelimited("native RX lost %u frame(s) before path seq %u\n",
			    lost, seq);
	return 1 + lost;
}

/*
 * The data credits a frame of a credit-taking opcode returns: its own and
 * those of the frames lost before it. A sender that numbers its frames
 * numbers every frame that took a credit, so one without a number was
 * sent credit-free, as a control frame (a READ status response): it takes
 * no sequence number and returns no credit. Returning one would give the
 * sender a credit with no RX buffer behind it, and its zero sequence
 * number would move the expected one, so the next frames would look lost
 * or restart the sequence. Frames on a path without a peer (ring loop)
 * are never numbered and each returns its credit, without the sequence
 * check: their numbers are all zero, so each would look reordered.
 */
static u32 tbv_path_rx_take_credits(struct tbv_path *path, const void *buf)
{
	u16 v = tbv_wire_get_le16((const tbv_wire_u8 *)buf +
				  TBV_NATIVE_DATA_PATH_SEQ_OFFSET);

	if (!(v & TBV_NATIVE_DATA_PATH_SEQ_PRESENT)) {
		if (!path->rail || !path->rail->peer)
			return 1;
		atomic64_inc(&path->data_rx_unstamped);
		return 0;
	}
	return tbv_path_rx_note_seq(path, buf);
}

static void tbv_path_rx_complete(struct tb_ring *ring, struct ring_frame *frame,
				 bool canceled)
{
	struct tbv_data_frame *f = container_of(frame, struct tbv_data_frame,
						frame);
	struct tbv_path *path = f->path;
	struct tbv_state *state = tbv_path_state(path);
	u32 len = tbv_frame_len(frame);
	u32 return_rx_credits = 0;
	u32 add_remote_credits = 0;
	u32 credit_total = 0;
	u32 request_seq = 0;
	bool have_credit_total = false;
	bool have_credit_request = false;
	bool was_raw_payload;

	if (canceled) {
		if (state)
			atomic64_inc(&state->data_rx_canceled);
		atomic64_inc(&path->data_rx_canceled);
		return;
	}
	if (state)
		atomic64_inc(&state->data_rx_completed);
	atomic64_inc(&path->data_rx_completed);
	atomic64_add(len, &path->rx_bytes);

	dma_sync_single_for_cpu(path->ring_ops->dma_device(ring), f->dma,
				TBV_DATA_FRAME_SIZE, DMA_FROM_DEVICE);
	/*
	 * After a path reset, until the remote's ring capacity is known
	 * again: a frame of the remote's previous incarnation, which sent it
	 * before it stopped its ring. Its sequence number and credits belong
	 * to the old path; tracked, they would mark frames lost and return
	 * credits the remote never spent. The sequence starts again with the
	 * first frame after the window.
	 */
	if (unlikely(READ_ONCE(path->rx_reset_drop))) {
		tbv_path_rx_seq_forget(path);
		path->rx_raw_pending = false;
		atomic64_inc(&path->data_rx_reset_dropped);
		goto repost;
	}
	/* Never parse, place or ACK bytes from a descriptor the NHI marked
	 * corrupt. Do not derive credits from an untrusted header: the next
	 * valid path sequence returns the skipped framed-data credits.
	 */
	if (frame->flags & (RING_DESC_CRC_ERROR | RING_DESC_BUFFER_OVERRUN)) {
		if (state) {
			atomic64_inc(&state->data_rx_bad_frame);
			if (frame->flags & RING_DESC_CRC_ERROR)
				atomic64_inc(&state->data_rx_crc_error);
			if (frame->flags & RING_DESC_BUFFER_OVERRUN)
				atomic64_inc(&state->data_rx_overrun);
		}
		/* Headerless chunks have no reliable offset after a damaged
		 * descriptor. Fail closed until this path is recreated rather
		 * than shifting subsequent chunks and completing corrupt data.
		 */
		if (path->rx_raw_pending && !path->rx_raw_poisoned) {
			path->rx_raw_poisoned = true;
			if (state)
				atomic64_inc(&state->data_rx_raw_poisoned);
		}
		if (frame->flags & RING_DESC_CRC_ERROR)
			atomic64_inc(&path->data_rx_crc_error);

		pr_warn_ratelimited("native RX descriptor rejected frame_len=%u hw_flags=0x%x crc=%u overrun=%u sof=%u eof=%u path_id=%u raw_poisoned=%u\n",
				    len, frame->flags,
				    !!(frame->flags & RING_DESC_CRC_ERROR),
				    !!(frame->flags & RING_DESC_BUFFER_OVERRUN),
				    frame->sof, frame->eof,
				    path->rail ? path->rail->key.path_id : 0,
				    path->rx_raw_poisoned);
		goto repost;
	}
	if (path->rx_raw_poisoned) {
		if (state)
			atomic64_inc(&state->data_rx_raw_poison_drop);
		goto repost;
	}
	was_raw_payload = path->rx_raw_pending;
	atomic64_inc(&path->rx_type[was_raw_payload ? TBV_PATH_FRAME_RAW :
				    tbv_path_frame_type(f->buf, len)]);
	if (len <= TBV_DATA_FRAME_SIZE && state) {
		struct tbv_native_data_header hdr;
		int ret;

		if (was_raw_payload) {
			return_rx_credits = 1;
			tbv_path_rx_raw_payload(path, state, f->buf, len);
		} else {
				ret = tbv_native_data_parse_header(f->buf, len, &hdr);
				if (!ret && hdr.routed &&
				    hdr.route_dst != tbv_route_local_node(state)) {
					/* Not for this host: relay it. */
					bool consumes =
						tbv_native_data_consumes_rx_credit(
							hdr.opcode);

					if (consumes)
						return_rx_credits =
							tbv_path_rx_take_credits(
								path, f->buf);
					/*
					 * The credit goes back at repost, as
					 * for any frame: a relay holds none.
					 */
					if (hdr.length >
					    len - TBV_NATIVE_DATA_HDR_SIZE)
						atomic64_inc(&state->data_rx_bad_frame);
					else
						tbv_relay_forward(state, path,
								  f->buf, len,
								  &hdr,
								  consumes);
				} else if (!ret && hdr.opcode == TBV_NATIVE_DATA_OP_ROUTE) {
					tbv_route_rx_adv(state, path, &hdr,
							 f->buf, len);
				} else if (!ret && hdr.opcode == TBV_NATIVE_DATA_OP_PATH_CREDIT) {
					if ((tbv_native_data_valid_path_credit(&hdr) ||
					     tbv_native_data_valid_credit_sync(&hdr)) &&
					    tbv_path_take_credit_drop()) {
						atomic64_inc(&path->credit_test_dropped);
					} else if (tbv_native_data_valid_path_credit(&hdr)) {
						add_remote_credits = hdr.imm_data;
					} else if (tbv_native_data_valid_credit_sync(&hdr)) {
						credit_total = hdr.imm_data;
						have_credit_total = true;
					} else if (tbv_native_data_valid_credit_request(&hdr)) {
						request_seq = hdr.psn;
						have_credit_request = true;
					} else {
						atomic64_inc(&state->data_rx_bad_header);
						atomic64_inc(&state->data_rx_bad_header_path_credit);
						pr_warn_ratelimited("native RX bad header reason=path_credit frame_len=%u flags=0x%x len=%u imm=%u psn=%u peer=%u rail=%u path_id=%u route=0x%llx\n",
								    len, hdr.flags,
								    hdr.length, hdr.imm_data,
								    hdr.psn,
								    path->rail && path->rail->peer ?
								    path->rail->peer->peer_id :
								    U32_MAX,
								    path->rail ?
								    path->rail->rail_id :
								    U32_MAX,
								    path->rail ?
								    path->rail->key.path_id :
								    0,
								    path->rail ?
								    (unsigned long long)path->rail->key.route :
								    0);
					}
				} else if (!ret &&
					   (hdr.flags & TBV_NATIVE_DATA_F_RAW_STREAM)) {
				if (len != TBV_NATIVE_DATA_HDR_SIZE ||
				    !hdr.length ||
				    (hdr.flags & ~(TBV_NATIVE_DATA_F_LAST |
						   TBV_NATIVE_DATA_F_SOLICITED |
						   TBV_NATIVE_DATA_F_RAW_STREAM))) {
					atomic64_inc(&state->data_rx_bad_frame);
				} else {
					return_rx_credits =
						tbv_path_rx_take_credits(path,
									 f->buf);
					tbv_path_rx_start_raw(path, &hdr);
				}
			} else {
				if (!ret &&
				    tbv_native_data_consumes_rx_credit(hdr.opcode))
					return_rx_credits =
						tbv_path_rx_take_credits(path,
									 f->buf);
				/* Not from a third host over an exclusive link. */
				if (ret || !hdr.routed ||
				    tbv_route_local_rx_allowed(state, path,
							       hdr.route_src))
					tbv_ibdev_rx_frame(state, path, f->buf,
							   len);
			}
		}
	} else if (state) {
		atomic64_inc(&state->data_rx_bad_frame);
	}

repost:
	if (path->state == TBV_PATH_RING_STARTED ||
	    path->state == TBV_PATH_TUNNEL_ENABLED) {
		int ret = tbv_path_post_rx_frame(f);

		if (ret) {
			pr_warn_ratelimited("RX repost failed ret=%d\n", ret);
			if (state)
				atomic64_inc(&state->data_rx_repost_failed);
			atomic64_inc(&path->data_rx_repost_failed);
		} else {
			if (return_rx_credits)
				tbv_path_return_rx_data_credit(path,
							       return_rx_credits);
			if (add_remote_credits)
				tbv_path_add_remote_rx_credits(path,
							       add_remote_credits);
			if (have_credit_total)
				tbv_path_credit_sync_received(path,
							      credit_total);
			if (have_credit_request)
				tbv_path_answer_credit_request(path,
							       request_seq);
		}
	}
}

static int tbv_path_alloc_frames(struct tbv_path *path, bool tx)
{
	struct tbv_data_frame **frames_out = tx ? &path->tx_frames :
						 &path->rx_frames;
	u32 *count_out = tx ? &path->tx_frame_count : &path->rx_frame_count;
	u32 count = tx ? path->cfg.tx_ring_size : path->cfg.rx_ring_size;
	struct tb_ring *ring = tx ? path->tx_ring : path->rx_ring;
	struct device *dma_dev = path->ring_ops->dma_device(ring);
	struct tbv_data_frame *frames;
	int i;
	int ret = -ENOMEM;

	if (!tbv_dma_device_ready(dma_dev)) {
		pr_warn_ratelimited("%s ring DMA device is not ready for mapping\n",
				    tx ? "TX" : "RX");
		return -EPROBE_DEFER;
	}

	frames = kcalloc(count, sizeof(*frames), GFP_KERNEL);
	if (!frames)
		return -ENOMEM;

	for (i = 0; i < count; i++) {
		struct tbv_data_frame *f = &frames[i];

		f->path = path;
		f->tx = tx;
		INIT_LIST_HEAD(&f->frame.list);
		INIT_LIST_HEAD(&f->node);
		f->buf = kmalloc(TBV_DATA_FRAME_SIZE, GFP_KERNEL);
		if (!f->buf)
			goto err;
		f->dma = dma_map_single(dma_dev, f->buf, TBV_DATA_FRAME_SIZE,
					tx ? DMA_TO_DEVICE : DMA_FROM_DEVICE);
		if (dma_mapping_error(dma_dev, f->dma)) {
			kfree(f->buf);
			f->buf = NULL;
			ret = -EIO;
			goto err;
		}
		f->frame.buffer_phy = f->dma;
		f->frame.size = 0;
		if (tx)
			list_add_tail(&f->node, &path->tx_free);
	}

	*frames_out = frames;
	*count_out = count;
	if (tx)
		path->tx_free_count = count;
	return 0;

err:
	if (tx) {
		INIT_LIST_HEAD(&path->tx_free);
		path->tx_free_count = 0;
	}
	while (--i >= 0) {
		struct tbv_data_frame *f = &frames[i];

		if (f->buf) {
			dma_unmap_single(dma_dev, f->dma, TBV_DATA_FRAME_SIZE,
					 tx ? DMA_TO_DEVICE : DMA_FROM_DEVICE);
			kfree(f->buf);
		}
	}
	kfree(frames);
	return ret;
}

static void tbv_path_free_frames_dev(struct tbv_path *path, bool tx,
				     struct device *dma_dev)
{
	struct tbv_data_frame *frames = tx ? path->tx_frames : path->rx_frames;
	u32 count = tx ? path->tx_frame_count : path->rx_frame_count;
	u32 i;

	if (!frames)
		return;

	if (dma_dev && !tbv_dma_device_ready(dma_dev)) {
		pr_warn_ratelimited("%s ring DMA device is not ready for unmapping\n",
				    tx ? "TX" : "RX");
		dma_dev = NULL;
	}
	for (i = 0; i < count; i++) {
		struct tbv_data_frame *f = &frames[i];

		if (!f->buf)
			continue;
		if (dma_dev)
			dma_unmap_single(dma_dev, f->dma, TBV_DATA_FRAME_SIZE,
					 tx ? DMA_TO_DEVICE : DMA_FROM_DEVICE);
		kfree(f->buf);
	}

	if (tx) {
		path->tx_frames = NULL;
		path->tx_frame_count = 0;
		path->tx_free_count = 0;
		path->tx_claimed = 0;
		INIT_LIST_HEAD(&path->tx_free);
	} else {
		path->rx_frames = NULL;
		path->rx_frame_count = 0;
	}
	kfree(frames);
}

static void tbv_path_free_frames(struct tbv_path *path, bool tx)
{
	struct tb_ring *ring = tx ? path->tx_ring : path->rx_ring;

	if (!ring)
		return;

	tbv_path_free_frames_dev(path, tx, path->ring_ops->dma_device(ring));
}

static int tbv_path_alloc_control_packets(struct tbv_path *path)
{
	struct tbv_tx_packet *packets;
	u32 count = tbv_path_control_packet_count(path);
	u32 i;

	packets = kcalloc(count, sizeof(*packets), GFP_KERNEL);
	if (!packets)
		return -ENOMEM;

	for (i = 0; i < count; i++) {
		struct tbv_tx_packet *packet = &packets[i];

		INIT_LIST_HEAD(&packet->node);
		packet->path = path;
		packet->buf = packet->control_buf;
		packet->control = true;
		packet->pooled = true;
		list_add_tail(&packet->node, &path->tx_control_free);
	}

	path->tx_control_packets = packets;
	path->tx_control_packet_count = count;
	path->tx_data_queue_limit = path->cfg.tx_ring_size *
				    TBV_DATA_QUEUE_MULTIPLIER;
	return 0;
}

static void tbv_path_free_control_packets(struct tbv_path *path)
{
	kfree(path->tx_control_packets);
	path->tx_control_packets = NULL;
	path->tx_control_packet_count = 0;
	path->tx_control_queued = 0;
	path->tx_data_queued = 0;
	path->tx_zcopy_queued = 0;
	path->tx_claimed = 0;
	path->tx_data_queue_limit = 0;
	INIT_LIST_HEAD(&path->tx_control_free);
}

static int tbv_path_post_rx_frame(struct tbv_data_frame *f)
{
	struct tbv_path *path = f->path;

	f->frame.callback = tbv_path_rx_complete;
	f->frame.size = 0;
	f->frame.flags = 0;
	f->frame.sof = 0;
	f->frame.eof = 0;
	dma_sync_single_for_device(path->ring_ops->dma_device(path->rx_ring),
				   f->dma, TBV_DATA_FRAME_SIZE, DMA_FROM_DEVICE);
	return path->ring_ops->rx(path->rx_ring, &f->frame);
}

const char *tbv_path_state_name(enum tbv_path_state state)
{
	switch (state) {
	case TBV_PATH_NEW:
		return "new";
	case TBV_PATH_RING_ALLOCATED:
		return "ring_allocated";
	case TBV_PATH_RING_STARTED:
		return "ring_started";
	case TBV_PATH_TUNNEL_ENABLED:
		return "tunnel_enabled";
	case TBV_PATH_STOPPED:
		return "stopped";
	default:
		return "unknown";
	}
}

int tbv_path_prepare_deferred_rings(struct tbv_path *path,
				    struct tb_xdomain *xd,
				    int requested_transmit_path)
{
	int transmit_path;

	if (path->state != TBV_PATH_NEW && path->state != TBV_PATH_STOPPED)
		return -EBUSY;
	if (!xd)
		return -EINVAL;
	if (requested_transmit_path < 0)
		requested_transmit_path = path->cfg.transmit_path;
	if (path->local_transmit_path >= 0)
		return 0;

	transmit_path = tb_xdomain_alloc_out_hopid(xd, requested_transmit_path);
	if (transmit_path < 0)
		return transmit_path;

	path->local_transmit_path = transmit_path;
	return 0;
}

void tbv_path_apply_e2e_config(struct tbv_path *path, bool enable)
{
	path->cfg.e2e = enable;
	if (enable) {
		path->cfg.tx_flags |= RING_FLAG_E2E;
		path->cfg.rx_flags |= RING_FLAG_E2E;
	} else {
		path->cfg.tx_flags &= ~RING_FLAG_E2E;
		path->cfg.rx_flags &= ~RING_FLAG_E2E;
	}
}

int tbv_path_alloc_rings(struct tbv_path *path, struct tb_xdomain *xd,
			 int requested_transmit_path)
{
	bool out_hop_allocated = false;
	int e2e_tx_hop = 0;
	int transmit_path;
	int tx_hop;
	int rx_hop;
	int ret;

	if (path->state != TBV_PATH_NEW && path->state != TBV_PATH_STOPPED)
		return -EBUSY;

	tx_hop = path->cfg.tx_hop;
	rx_hop = path->cfg.rx_hop;
	if (requested_transmit_path < 0)
		requested_transmit_path = path->cfg.transmit_path;

	if (path->cfg.receive_path >= 0) {
		ret = tb_xdomain_alloc_in_hopid(xd, path->cfg.receive_path);
		if (ret != path->cfg.receive_path) {
			if (ret >= 0)
				tb_xdomain_release_in_hopid(xd, ret);
			return ret < 0 ? ret : -EBUSY;
		}
		path->remote_transmit_path = ret;
	}

	path->tx_ring = path->ring_ops->alloc_tx(xd ? xd->tb->nhi : NULL, tx_hop,
						 path->cfg.tx_ring_size,
						 path->cfg.tx_flags);
	if (!path->tx_ring) {
		ret = -ENOMEM;
		goto err_in_hop;
	}
	path->tx_ring_vector = path->tx_ring->vector;
	path->tx_ring_irq = path->tx_ring->irq;

	if (xd && path->local_transmit_path < 0) {
		transmit_path = tb_xdomain_alloc_out_hopid(xd,
							   requested_transmit_path);
		if (transmit_path < 0) {
			ret = transmit_path;
			goto err_tx_ring;
		}
		path->local_transmit_path = transmit_path;
		out_hop_allocated = true;
	}
	path->local_tx_hop = path->tx_ring->hop;

	if (path->cfg.e2e)
		e2e_tx_hop = path->tx_ring->hop;

	path->tx_poll_enabled = tbv_path_progress_poll_enabled(path);
	/* RX completion stays single-sourced; only TX is polled for progress. */
	path->rx_supp_poll_enabled = false;
	path->rx_progress_use = native_rx_progress && xd &&
		path->ring_ops == &tbv_hw_ring_ops && !tbv_dmabuf_verbs_enabled();
	if (path->rx_progress_use && native_rx_recheck_ms > 1000) {
		ret = -EINVAL;
		goto err_out_hop;
	}
	path->rx_ring = path->ring_ops->alloc_rx(xd ? xd->tb->nhi : NULL, rx_hop,
						 path->cfg.rx_ring_size,
						 path->cfg.rx_flags, e2e_tx_hop,
						 path->cfg.sof_mask,
						 path->cfg.eof_mask,
						 path->rx_progress_use ? tbv_path_rx_start_poll : NULL,
						 path->rx_progress_use ? path : NULL);
	if (!path->rx_ring) {
		ret = -ENOMEM;
		goto err_out_hop;
	}
	path->local_rx_hop = path->rx_ring->hop;
	path->rx_ring_vector = path->rx_ring->vector;
	path->rx_ring_irq = path->rx_ring->irq;

	ret = tbv_path_configure_ring_throttling(path);
	if (ret)
		goto err_rx_ring;
	if (tbv_dmabuf_verbs_enabled()) {
		/* DMA-BUF verbs mode: RX is armed in imported GPU pages before
		 * the peer transmits. No staging frames or verbs data/credit
		 * packets may occupy these rings. */
		path->tx_poll_enabled = false;
		path->state = TBV_PATH_RING_ALLOCATED;
		return 0;
	}
	ret = tbv_path_alloc_frames(path, true);
	if (ret)
		goto err_rx_ring;
	ret = tbv_path_alloc_frames(path, false);
	if (ret)
		goto err_tx_frames;
	ret = tbv_path_alloc_control_packets(path);
	if (ret)
		goto err_rx_frames;

	path->state = TBV_PATH_RING_ALLOCATED;
	return 0;

err_rx_frames:
	tbv_path_free_frames(path, false);
err_tx_frames:
	tbv_path_free_frames(path, true);
err_rx_ring:
	path->ring_ops->free(path->rx_ring);
	path->rx_ring = NULL;
	path->local_rx_hop = -1;
err_out_hop:
	if (xd && out_hop_allocated && path->local_transmit_path >= 0) {
		tb_xdomain_release_out_hopid(xd, path->local_transmit_path);
		path->local_transmit_path = -1;
	}
err_tx_ring:
	path->ring_ops->free(path->tx_ring);
	path->tx_ring = NULL;
	path->local_tx_hop = -1;
err_in_hop:
	if (xd && path->remote_transmit_path >= 0) {
		tb_xdomain_release_in_hopid(xd, path->remote_transmit_path);
		path->remote_transmit_path = -1;
	}
	return ret;
}

int tbv_path_start_rings(struct tbv_path *path)
{
	u32 i;
	int ret;

	if (path->state != TBV_PATH_RING_ALLOCATED)
		return -EINVAL;

	if (path->rx_progress_use)
		WRITE_ONCE(path->rx_progress_enabled, true);
	path->ring_ops->start(path->tx_ring);
	path->ring_ops->start(path->rx_ring);
	path->state = TBV_PATH_RING_STARTED;
	for (i = 0; i < path->rx_frame_count; i++) {
		ret = tbv_path_post_rx_frame(&path->rx_frames[i]);
		if (ret) {
			tbv_path_rx_progress_disable(path);
			pr_warn("post RX frame %u/%u failed ret=%d\n", i,
				path->rx_frame_count, ret);
			return ret;
		}
	}
	/*
	 * Nothing arrives before the tunnel is enabled, after this, so the
	 * ring is empty: clear its status once more so the first frame gets
	 * an edge. A ring that still fills without an interrupt later is
	 * drained by tbv_path_rx_kick() once the path is quarantined.
	 */
	if (path->ring_ops == &tbv_hw_ring_ops) {
		tbv_ring_clear_int(path->rx_ring);
		path->rx_watch_seen = false;
		tbv_path_queue_delayed_work(path, &path->rx_watch_work,
					    msecs_to_jiffies(TBV_RX_WATCH_MS));
	}
	if (path->rx_progress_use && native_rx_recheck_ms)
		tbv_path_rx_progress_queue(path,
				msecs_to_jiffies(native_rx_recheck_ms), false);
	return 0;
}

/*
 * Reallocates @path's hardware TX and RX rings to switch E2E flow control
 * on or off after HELLO negotiation and before enabling the USB4 tunnel.
 * Preserves local_transmit_path (already announced in HELLO) and existing
 * staged frame buffers/DMA mappings (same NHI DMA device). Caller holds
 * peer->control_lock and must not hold state->lock.
 */
int tbv_path_reconfigure_e2e(struct tbv_path *path, struct tb_xdomain *xd,
			     bool enable)
{
	struct tbv_state *state = tbv_path_state(path);
	struct tb_ring *old_tx;
	struct tb_ring *old_rx;
	struct tb_ring *new_tx = NULL;
	struct tb_ring *new_rx = NULL;
	struct device *dma_dev;
	unsigned int new_tx_flags;
	unsigned int new_rx_flags;
	bool rx_progress;
	int old_tx_hop;
	int old_rx_hop;
	int e2e_tx_hop;
	u32 posted = 0;
	u32 i;
	int ret;

	if (path->cfg.e2e == enable)
		return 0;
	if (!xd || !xd->tb || !xd->tb->nhi ||
	    path->ring_ops != &tbv_hw_ring_ops ||
	    !path->tx_ring || !path->rx_ring)
		return -EOPNOTSUPP;
	if (path->rail && READ_ONCE(path->rail->rings_stopped))
		return -ESHUTDOWN;
	if (path->state != TBV_PATH_RING_STARTED)
		return -EINVAL;

	if (path->tunnel_kept) {
		if (READ_ONCE(path->tunnel_pinned))
			return -EBUSY;
		ret = tbv_path_disable_tunnel(path, xd);
		if (ret)
			return ret;
	}

	cancel_delayed_work_sync(&path->tx_poll_work);
	cancel_delayed_work_sync(&path->rx_supp_poll_work);
	cancel_delayed_work_sync(&path->rx_watch_work);
	cancel_delayed_work_sync(&path->credit_probe_work);
	rx_progress = READ_ONCE(path->rx_progress_enabled);
	tbv_path_rx_progress_disable(path);

	dma_dev = path->ring_ops->dma_device(path->tx_ring);
	old_tx_hop = path->local_tx_hop;
	old_rx_hop = path->local_rx_hop;

	path->ring_ops->stop(path->rx_ring);
	path->ring_ops->stop(path->tx_ring);

	if (state)
		mutex_lock(&state->lock);
	old_tx = path->tx_ring;
	old_rx = path->rx_ring;
	path->tx_ring = NULL;
	path->rx_ring = NULL;
	path->local_tx_hop = -1;
	path->local_rx_hop = -1;
	if (state)
		mutex_unlock(&state->lock);

	path->ring_ops->free(old_rx);
	path->ring_ops->free(old_tx);

	new_tx_flags = path->cfg.tx_flags;
	new_rx_flags = path->cfg.rx_flags;
	if (enable) {
		new_tx_flags |= RING_FLAG_E2E;
		new_rx_flags |= RING_FLAG_E2E;
	} else {
		new_tx_flags &= ~RING_FLAG_E2E;
		new_rx_flags &= ~RING_FLAG_E2E;
	}

	new_tx = path->ring_ops->alloc_tx(xd->tb->nhi, old_tx_hop,
					  path->cfg.tx_ring_size, new_tx_flags);
	if (!new_tx)
		new_tx = path->ring_ops->alloc_tx(xd->tb->nhi, -1,
						  path->cfg.tx_ring_size,
						  new_tx_flags);
	if (!new_tx) {
		ret = -ENOMEM;
		goto err_stopped;
	}

	e2e_tx_hop = enable ? new_tx->hop : 0;
	new_rx = path->ring_ops->alloc_rx(xd->tb->nhi, old_rx_hop,
					  path->cfg.rx_ring_size, new_rx_flags,
					  e2e_tx_hop, path->cfg.sof_mask,
					  path->cfg.eof_mask,
					  path->rx_progress_use ?
						tbv_path_rx_start_poll : NULL,
					  path->rx_progress_use ? path : NULL);
	if (!new_rx)
		new_rx = path->ring_ops->alloc_rx(xd->tb->nhi, -1,
						  path->cfg.rx_ring_size,
						  new_rx_flags, e2e_tx_hop,
						  path->cfg.sof_mask,
						  path->cfg.eof_mask,
						  path->rx_progress_use ?
							tbv_path_rx_start_poll :
							NULL,
						  path->rx_progress_use ?
							path : NULL);
	if (!new_rx) {
		ret = -ENOMEM;
		goto err_free_new_tx;
	}

	ret = tbv_path_configure_rings_throttling(new_tx, new_rx);
	if (ret)
		goto err_free_new_rx;

	if (state)
		mutex_lock(&state->lock);
	path->tx_ring = new_tx;
	path->rx_ring = new_rx;
	path->local_tx_hop = new_tx->hop;
	path->local_rx_hop = new_rx->hop;
	path->tx_ring_vector = new_tx->vector;
	path->tx_ring_irq = new_tx->irq;
	path->rx_ring_vector = new_rx->vector;
	path->rx_ring_irq = new_rx->irq;
	path->cfg.e2e = enable;
	path->cfg.tx_flags = new_tx_flags;
	path->cfg.rx_flags = new_rx_flags;
	if (state)
		mutex_unlock(&state->lock);

	if (rx_progress)
		WRITE_ONCE(path->rx_progress_enabled, true);
	path->ring_ops->start(path->tx_ring);
	path->ring_ops->start(path->rx_ring);
	for (i = 0; i < path->rx_frame_count; i++) {
		ret = tbv_path_post_rx_frame(&path->rx_frames[i]);
		if (ret)
			pr_warn_ratelimited("rail %u: post RX frame %u/%u after E2E reconfigure failed: %d\n",
					    path->rail ? path->rail->rail_id : 0,
					    i, path->rx_frame_count, ret);
		else
			posted++;
	}
	tbv_ring_clear_int(path->rx_ring);
	path->rx_watch_seen = false;
	tbv_path_queue_delayed_work(path, &path->rx_watch_work,
				    msecs_to_jiffies(TBV_RX_WATCH_MS));
	if (rx_progress && native_rx_recheck_ms)
		tbv_path_rx_progress_queue(path,
				msecs_to_jiffies(native_rx_recheck_ms), false);

	pr_info("peer %u rail %u: native auto-E2E %s (tx_hop=%d rx_hop=%d)\n",
		path->rail && path->rail->peer ? path->rail->peer->peer_id : 0,
		path->rail ? path->rail->rail_id : 0,
		enable ? "enabled" : "disabled",
		path->local_tx_hop, path->local_rx_hop);
	return posted == path->rx_frame_count ? 0 : -EIO;

err_free_new_rx:
	path->ring_ops->free(new_rx);
err_free_new_tx:
	path->ring_ops->free(new_tx);
err_stopped:
	tbv_path_free_frames_dev(path, false, dma_dev);
	tbv_path_free_frames_dev(path, true, dma_dev);
	tbv_path_set_state(path, TBV_PATH_STOPPED);
	return ret;
}

int tbv_path_enable_tunnel(struct tbv_path *path, struct tb_xdomain *xd,
			   int remote_transmit_path)
{
	bool in_hop_allocated = false;
	int ret;

	if (path->state != TBV_PATH_RING_STARTED)
		return -EINVAL;

	if (path->tunnel_kept) {
		/* A reset left the tunnel: reuse it, or move it. */
		if (path->remote_transmit_path == remote_transmit_path) {
			path->tunnel_kept = false;
			WRITE_ONCE(path->tunnel_pinned, false);
			tbv_path_set_state(path, TBV_PATH_TUNNEL_ENABLED);
			tbv_path_schedule_tx(path);
			return 0;
		}
		/*
		 * After a stale reset the hop may still hold packets that
		 * never left; disabling paths under them has wedged the hop
		 * until a cold cycle. Leave the rail down instead.
		 */
		if (READ_ONCE(path->tunnel_pinned)) {
			pr_warn_ratelimited("rail %u: remote hop changed from %d to %d after a stale reset; not moving the tunnel, which may still hold stuck packets\n",
					    path->rail ? path->rail->rail_id : 0,
					    path->remote_transmit_path,
					    remote_transmit_path);
			return -EBUSY;
		}
		ret = tbv_path_disable_tunnel(path, xd);
		if (ret)
			return ret;
	}

	if (path->remote_transmit_path >= 0) {
		if (path->remote_transmit_path != remote_transmit_path)
			return -EBUSY;
	} else {
		ret = tb_xdomain_alloc_in_hopid(xd, remote_transmit_path);
		if (ret != remote_transmit_path) {
			if (ret >= 0)
				tb_xdomain_release_in_hopid(xd, ret);
			return ret < 0 ? ret : -EBUSY;
		}
		path->remote_transmit_path = ret;
		in_hop_allocated = true;
	}

	ret = tb_xdomain_enable_paths(xd, path->local_transmit_path,
				      path->local_tx_hop,
				      remote_transmit_path,
				      path->local_rx_hop);
	if (ret) {
		tb_xdomain_release_in_hopid(xd, path->remote_transmit_path);
		path->remote_transmit_path = -1;
		return ret;
	}

	if (!in_hop_allocated)
		path->remote_transmit_path = remote_transmit_path;
	path->state = TBV_PATH_TUNNEL_ENABLED;
	tbv_path_schedule_tx(path);
	return 0;
}

int tbv_path_disable_tunnel(struct tbv_path *path, struct tb_xdomain *xd)
{
	int ret;

	if (path->state != TBV_PATH_TUNNEL_ENABLED && !path->tunnel_kept)
		return 0;

	ret = tb_xdomain_disable_paths(xd, path->local_transmit_path,
				       path->local_tx_hop,
				       path->remote_transmit_path,
				       path->local_rx_hop);
	if (ret)
		return ret;

	tb_xdomain_release_in_hopid(xd, path->remote_transmit_path);
	path->remote_transmit_path = -1;
	path->tunnel_kept = false;
	WRITE_ONCE(path->tunnel_pinned, false);
	tbv_path_set_state(path, TBV_PATH_RING_STARTED);
	return 0;
}

static struct tbv_tx_packet *
tbv_path_alloc_data_packet_owned(struct tbv_path *path, u8 *buf, u32 len,
				 tbv_path_tx_done_fn done, void *done_ctx)
{
	struct tbv_tx_packet *packet;

	packet = kzalloc(sizeof(*packet), GFP_KERNEL);
	if (!packet)
		return NULL;

	INIT_LIST_HEAD(&packet->node);
	packet->path = path;
	packet->buf = buf;
	packet->len = len;
	packet->done = done;
	packet->done_ctx = done_ctx;
	packet->owner_ctx = done_ctx;
	packet->sof = TBV_DATA_PDF_FRAME_START;
	packet->eof = TBV_DATA_PDF_FRAME_END;
	return packet;
}

static struct tbv_tx_packet *
tbv_path_alloc_zcopy_packet(struct tbv_path *path, dma_addr_t dma, u32 len,
			    bool unmap_dma, tbv_path_tx_done_fn done,
			    void *done_ctx)
{
	struct tbv_tx_packet *packet;

	packet = kzalloc(sizeof(*packet), GFP_KERNEL);
	if (!packet)
		return NULL;

	INIT_LIST_HEAD(&packet->node);
	INIT_LIST_HEAD(&packet->frame.list);
	packet->path = path;
	packet->len = len;
	packet->dma = dma;
	packet->done = done;
	packet->done_ctx = done_ctx;
	packet->owner_ctx = done_ctx;
	packet->sof = TBV_DATA_PDF_FRAME_START;
	packet->eof = TBV_DATA_PDF_FRAME_END;
	packet->zcopy = true;
	packet->unmap_dma = unmap_dma;
	packet->raw_stream_counted = false;
	return packet;
}

static int tbv_path_enqueue_control(struct tbv_path *path, const void *data,
				    u32 len, tbv_path_tx_done_fn done,
				    void *done_ctx)
{
	struct tbv_tx_packet *packet;
	unsigned long flags;
	bool pooled = true;

	if (len > TBV_CONTROL_FRAME_SIZE)
		return -EMSGSIZE;

	spin_lock_irqsave(&path->tx_lock, flags);
	if (path->state != TBV_PATH_TUNNEL_ENABLED) {
		spin_unlock_irqrestore(&path->tx_lock, flags);
		return -ENOTCONN;
	}
	if (list_empty(&path->tx_control_free)) {
		spin_unlock_irqrestore(&path->tx_lock, flags);
		packet = kzalloc(sizeof(*packet), GFP_ATOMIC);
		if (!packet)
			return -ENOMEM;
		INIT_LIST_HEAD(&packet->node);
		packet->path = path;
		packet->buf = packet->control_buf;
		packet->control = true;
		pooled = false;
		spin_lock_irqsave(&path->tx_lock, flags);
		if (path->state != TBV_PATH_TUNNEL_ENABLED) {
			spin_unlock_irqrestore(&path->tx_lock, flags);
			kfree(packet);
			return -ENOTCONN;
		}
	} else {
		packet = list_first_entry(&path->tx_control_free,
					  struct tbv_tx_packet, node);
		list_del_init(&packet->node);
	}

	packet->len = len;
	packet->done = done;
	packet->done_ctx = done_ctx;
	packet->owner_ctx = done_ctx;
	packet->sof = TBV_DATA_PDF_FRAME_START;
	packet->eof = TBV_DATA_PDF_FRAME_END;
	packet->pooled = pooled;
	packet->queued_jiffies = jiffies;
	packet->queued = true;
	memcpy(packet->buf, data, len);
	list_add_tail(&packet->node, &path->tx_control_queue);
	path->tx_control_queued++;
	atomic64_inc(&path->control_tx_enqueued);
	spin_unlock_irqrestore(&path->tx_lock, flags);

	tbv_path_schedule_tx(path);
	return 0;
}

static void tbv_path_return_tx_frames_locked(struct tbv_path *path,
					     struct list_head *list,
					     bool from_claimed)
{
	struct tbv_data_frame *f;
	struct tbv_data_frame *tmp;
	u32 count = 0;

	list_for_each_entry_safe(f, tmp, list, node) {
		list_del_init(&f->node);
		f->packet = NULL;
		f->done = NULL;
		f->done_batch = NULL;
		f->done_ctx = NULL;
		f->owner_ctx = NULL;
		f->len = 0;
		f->start_credit_group_frames = 0;
		f->queued = false;
		f->inflight = false;
		list_add_tail(&f->node, &path->tx_free);
		count++;
	}
	path->tx_free_count += count;
	if (from_claimed) {
		if (path->tx_claimed >= count)
			path->tx_claimed -= count;
		else
			path->tx_claimed = 0;
	}
}

int tbv_path_claim_tx_frames(struct tbv_path *path, u32 frames,
			     struct list_head *list)
{
	unsigned long flags;
	u32 reserve;
	u32 avail;
	u32 i;

	if (!frames)
		return 0;

	spin_lock_irqsave(&path->tx_lock, flags);
	if (path->state != TBV_PATH_TUNNEL_ENABLED) {
		spin_unlock_irqrestore(&path->tx_lock, flags);
		return -ENOTCONN;
	}

	reserve = tbv_path_tx_control_frame_reserve(path);
	avail = path->tx_free_count > reserve ?
		path->tx_free_count - reserve : 0;
	if (frames > avail) {
		spin_unlock_irqrestore(&path->tx_lock, flags);
		return -ENOMEM;
	}

	for (i = 0; i < frames; i++) {
		struct tbv_data_frame *f =
			list_first_entry(&path->tx_free,
					 struct tbv_data_frame, node);

		list_del_init(&f->node);
		f->packet = NULL;
		f->done = NULL;
		f->done_batch = NULL;
		f->done_ctx = NULL;
		f->owner_ctx = NULL;
		f->len = 0;
		f->start_credit_group_frames = 0;
		f->sof = TBV_DATA_PDF_FRAME_START;
		f->eof = TBV_DATA_PDF_FRAME_END;
		f->queued = false;
		f->inflight = false;
		list_add_tail(&f->node, list);
	}
	path->tx_free_count -= frames;
	path->tx_claimed += frames;
	spin_unlock_irqrestore(&path->tx_lock, flags);
	return 0;
}

void tbv_path_release_tx_frames(struct tbv_path *path,
				struct list_head *list)
{
	unsigned long flags;
	bool wake_build;

	if (!path || !list || list_empty(list))
		return;

	spin_lock_irqsave(&path->tx_lock, flags);
	tbv_path_return_tx_frames_locked(path, list, true);
	wake_build = tbv_path_maybe_wake_build_locked(path);
	spin_unlock_irqrestore(&path->tx_lock, flags);
	if (wake_build)
		tbv_path_queue_delayed_work(path, &path->build_work, 0);
}

int tbv_path_enqueue_tx_frames(struct tbv_path *path,
			       struct list_head *list, u32 count,
			       unsigned int send_flags)
{
	struct tbv_data_frame *f;
	unsigned long flags;
	bool first = true;

	if (!count)
		return 0;
	if (send_flags & ~TBV_PATH_SEND_DEFER) {
		tbv_path_release_tx_frames(path, list);
		return -EINVAL;
	}

	spin_lock_irqsave(&path->tx_lock, flags);
	if (path->state != TBV_PATH_TUNNEL_ENABLED) {
		tbv_path_return_tx_frames_locked(path, list, true);
		spin_unlock_irqrestore(&path->tx_lock, flags);
		return -ENOTCONN;
	}

	if (path->tx_claimed >= count)
		path->tx_claimed -= count;
	else
		path->tx_claimed = 0;
	list_for_each_entry(f, list, node) {
		f->start_credit_group_frames = first ? count : 0;
		f->queued = true;
		first = false;
	}
	list_splice_tail_init(list, &path->tx_data_queue);
	path->tx_data_queued += count;
	atomic64_add(count, &path->data_tx_enqueued);
	spin_unlock_irqrestore(&path->tx_lock, flags);

	if (!(send_flags & TBV_PATH_SEND_DEFER))
		tbv_path_schedule_tx(path);
	return 0;
}

static int tbv_path_enqueue_zcopy_list(struct tbv_path *path,
				       struct list_head *packets, u32 count,
				       bool defer_schedule)
{
	struct tbv_tx_packet *packet;
	unsigned long flags;
	bool first = true;

	if (!count)
		return 0;

	spin_lock_irqsave(&path->tx_lock, flags);
	if (path->state != TBV_PATH_TUNNEL_ENABLED) {
		spin_unlock_irqrestore(&path->tx_lock, flags);
		return -ENOTCONN;
	}

	if (count > path->tx_data_queue_limit ||
	    path->tx_zcopy_queued > path->tx_data_queue_limit - count) {
		spin_unlock_irqrestore(&path->tx_lock, flags);
		return -ENOMEM;
	}

	list_for_each_entry(packet, packets, node) {
		packet->start_credit_group_frames = first ? count : 0;
		packet->queued = true;
		path->tx_zcopy_queued++;
		atomic64_inc(&path->data_tx_enqueued);
		first = false;
	}
	list_splice_tail_init(packets, &path->tx_zcopy_queue);
	spin_unlock_irqrestore(&path->tx_lock, flags);

	if (!defer_schedule)
		tbv_path_schedule_tx(path);
	return 0;
}

static void tbv_path_arm_polls(struct tbv_path *path)
{
	tbv_path_queue_tx_poll(path, 0);
	tbv_path_queue_rx_supp_poll(
		path, msecs_to_jiffies(TBV_RX_SUPP_POLL_DELAY_MS));
}

static void tbv_path_schedule_tx(struct tbv_path *path)
{
	struct tbv_state *state = tbv_path_state(path);
	bool posted_any = false;
	unsigned long flags;

	spin_lock_irqsave(&path->tx_lock, flags);
	if (path->tx_scheduling) {
		spin_unlock_irqrestore(&path->tx_lock, flags);
		return;
	}
	path->tx_scheduling = true;
	spin_unlock_irqrestore(&path->tx_lock, flags);

	for (;;) {
		struct tbv_tx_packet *packet = NULL;
		struct tbv_data_frame *f = NULL;
		u32 saved_group[TBV_TX_SCHEDULE_BATCH];
		LIST_HEAD(batch);
		u32 batch_count = 0;
		bool needs_staging = false;
		bool old_raw_stream_active = false;
		bool old_raw_stream_end_seen = false;
		void *old_raw_stream_owner = NULL;
		u32 old_raw_stream_inflight = 0;
		bool charged_data_credit = false;
		bool seq_assigned;
		bool tx_control;
		unsigned int tx_type;
		u32 tx_len;
		bool from_control_queue;
		u32 old_start_credit_group_frames = 0;
		int ret;

		spin_lock_irqsave(&path->tx_lock, flags);
		if (path->state != TBV_PATH_TUNNEL_ENABLED ||
		    (list_empty(&path->tx_control_queue) &&
		     list_empty(&path->tx_data_queue) &&
		     list_empty(&path->tx_zcopy_queue))) {
			path->tx_scheduling = false;
			spin_unlock_irqrestore(&path->tx_lock, flags);
			goto out_arm;
		}

		if (!path->tx_raw_stream_active &&
		    list_empty(&path->tx_control_queue) &&
		    !list_empty(&path->tx_data_queue)) {
			u32 tx_inflight_limit =
				tbv_path_tx_inflight_limit(path);
			u32 inflight = atomic_read(&path->tx_inflight);
			bool use_credits = path->tx_remote_data_credit_max != 0;

			while (batch_count < TBV_TX_SCHEDULE_BATCH &&
			       !list_empty(&path->tx_data_queue)) {
				if (tx_inflight_limit &&
				    inflight + batch_count >= tx_inflight_limit)
					break;
				f = list_first_entry(&path->tx_data_queue,
						     struct tbv_data_frame,
						     node);
				if (use_credits) {
					u32 req =
						tbv_native_data_start_credit_required(
							f->start_credit_group_frames,
							path->tx_remote_data_credit_max);

					if (path->tx_remote_data_credits <
					    max_t(u32, 1, req)) {
						if (!batch_count) {
							if (state)
								atomic64_inc(&state->data_tx_credit_stalls);
							atomic64_inc(&path->data_tx_credit_stalls);
							tbv_path_arm_credit_probe_locked(path);
						}
						break;
					}
					path->tx_remote_data_credits--;
					charged_data_credit = true;
				}
				saved_group[batch_count] =
					f->start_credit_group_frames;
				f->start_credit_group_frames = 0;
				path->tx_data_queued--;
				list_del_init(&f->node);
				f->queued = false;
				f->inflight = true;
				list_add_tail(&f->node, &batch);
				batch_count++;
			}
			if (!batch_count) {
				path->tx_scheduling = false;
				spin_unlock_irqrestore(&path->tx_lock, flags);
				goto out_arm;
			}
			atomic_add(batch_count, &path->tx_inflight);
			spin_unlock_irqrestore(&path->tx_lock, flags);

			{
				struct device *dma_dev =
					path->ring_ops->dma_device(
						path->tx_ring);
				u32 posted_frames = 0;
				u64 posted_bytes = 0;

				while (!list_empty(&batch)) {
					f = list_first_entry(
						&batch, struct tbv_data_frame,
						node);
					list_del_init(&f->node);
					/* Credit-free frames go unnumbered (as below). */
					seq_assigned = charged_data_credit &&
						       f->len >=
						       TBV_NATIVE_DATA_HDR_SIZE &&
						       path->rail &&
						       path->rail->peer;
					if (seq_assigned)
						tbv_wire_put_le16(
							f->buf +
							TBV_NATIVE_DATA_PATH_SEQ_OFFSET,
							TBV_NATIVE_DATA_PATH_SEQ_PRESENT |
							(path->tx_data_seq++ &
							 TBV_NATIVE_DATA_PATH_SEQ_MASK));
					f->frame.callback = tbv_path_tx_complete;
					f->frame.size =
						f->len == TBV_DATA_FRAME_SIZE ?
						0 : f->len;
					f->frame.flags = 0;
					f->frame.sof = f->sof;
					f->frame.eof = f->eof;
					dma_sync_single_for_device(
						dma_dev, f->dma,
						TBV_DATA_FRAME_SIZE,
						DMA_TO_DEVICE);

					tx_len = f->len;
					ret = path->ring_ops->tx(path->tx_ring,
								 &f->frame);
					if (!ret) {
						posted_frames++;
						posted_bytes += tx_len;
						posted_any = true;
						continue;
					}

					if (posted_frames) {
						if (state)
							atomic64_add(
								posted_frames,
								&state->data_tx_posted);
						atomic64_add(
							posted_frames,
							&path->data_tx_posted);
						atomic64_add(posted_bytes,
							     &path->tx_bytes);
					}
					if (state)
						atomic64_inc(
							&state->data_tx_errors);
					if (seq_assigned)
						path->tx_data_seq--;
					f->frame.callback = NULL;
					list_add(&f->node, &batch);

					{
						u32 remaining =
							batch_count -
							posted_frames;
						LIST_HEAD(failed);
						struct tbv_data_frame *cur;
						struct tbv_data_frame *tmp;

						spin_lock_irqsave(
							&path->tx_lock, flags);
						if (charged_data_credit) {
							path->tx_remote_data_credits =
								min_t(u32,
								      path->tx_remote_data_credits +
								      remaining,
								      path->tx_remote_data_credit_max);
						}
						if (ret == -ENOMEM &&
						    path->state ==
						    TBV_PATH_TUNNEL_ENABLED) {
							u32 j = batch_count;

							list_for_each_entry_safe_reverse(
								cur, tmp,
								&batch, node) {
								j--;
								list_del_init(
									&cur->node);
								cur->inflight =
									false;
								if (cur->done ||
								    cur->owner_ctx) {
									list_add(
										&cur->node,
										&path->tx_data_queue);
									path->tx_data_queued++;
									cur->queued =
										true;
									cur->start_credit_group_frames =
										saved_group[j];
								} else {
									list_add_tail(
										&cur->node,
										&failed);
								}
							}
							if (!list_empty(&failed))
								tbv_path_return_tx_frames_locked(
									path,
									&failed,
									false);
							path->tx_scheduling =
								false;
							spin_unlock_irqrestore(
								&path->tx_lock,
								flags);
							atomic_sub(
								remaining,
								&path->tx_inflight);
							goto out_arm;
						}
						list_for_each_entry(
							cur, &batch, node)
							cur->inflight = false;
						list_splice_init(&batch,
								 &failed);
						path->tx_scheduling = false;
						spin_unlock_irqrestore(
							&path->tx_lock, flags);
						atomic_sub(remaining,
							   &path->tx_inflight);
						list_for_each_entry(
							cur, &failed, node) {
							tbv_path_tx_done_fn done =
								cur->done;
							void *done_ctx =
								cur->done_ctx;

							cur->done = NULL;
							cur->done_batch = NULL;
							cur->done_ctx = NULL;
							if (done)
								done(done_ctx,
								     ret);
						}
						spin_lock_irqsave(
							&path->tx_lock, flags);
						tbv_path_return_tx_frames_locked(
							path, &failed, false);
						spin_unlock_irqrestore(
							&path->tx_lock, flags);
						goto out_arm;
					}
				}
				if (posted_frames) {
					if (state)
						atomic64_add(
							posted_frames,
							&state->data_tx_posted);
					atomic64_add(posted_frames,
						     &path->data_tx_posted);
					atomic64_add(posted_bytes,
						     &path->tx_bytes);
				}
			}
			continue;
		}

		if (path->tx_raw_stream_active) {
			if (list_empty(&path->tx_zcopy_queue)) {
				path->tx_scheduling = false;
				spin_unlock_irqrestore(&path->tx_lock, flags);
				goto out_arm;
			}
			packet = list_first_entry(&path->tx_zcopy_queue,
						  struct tbv_tx_packet, node);
			if (!packet->zcopy || packet->raw_stream_start ||
			    packet->owner_ctx != path->tx_raw_stream_owner) {
				path->tx_scheduling = false;
				spin_unlock_irqrestore(&path->tx_lock, flags);
				goto out_arm;
			}
			from_control_queue = false;
			needs_staging = false;
		} else if (!list_empty(&path->tx_control_queue)) {
			packet = list_first_entry(&path->tx_control_queue,
						  struct tbv_tx_packet, node);
			from_control_queue = true;
			needs_staging = true;
		} else {
			packet = list_first_entry(&path->tx_zcopy_queue,
						  struct tbv_tx_packet, node);
			from_control_queue = false;
			needs_staging = !packet->zcopy;
		}

		if (!from_control_queue) {
			u32 tx_inflight_limit =
				tbv_path_tx_inflight_limit(path);

			if (tx_inflight_limit &&
			    atomic_read(&path->tx_inflight) >=
				    tx_inflight_limit) {
				path->tx_scheduling = false;
				spin_unlock_irqrestore(&path->tx_lock, flags);
				goto out_arm;
			}
		}

		if (needs_staging && list_empty(&path->tx_free)) {
			path->tx_scheduling = false;
			spin_unlock_irqrestore(&path->tx_lock, flags);
			goto out_arm;
		}
		if (needs_staging && !from_control_queue) {
			u32 reserve = tbv_path_tx_control_frame_reserve(path);

			if (path->tx_free_count <= reserve) {
				path->tx_scheduling = false;
				spin_unlock_irqrestore(&path->tx_lock, flags);
				goto out_arm;
			}
		}

		old_start_credit_group_frames =
			packet->start_credit_group_frames;
		if (!packet->control && path->tx_remote_data_credit_max) {
			u32 start_credit_required =
				tbv_native_data_start_credit_required(
					old_start_credit_group_frames,
					path->tx_remote_data_credit_max);

			if (path->tx_remote_data_credits <
			    max_t(u32, 1, start_credit_required)) {
				if (state)
					atomic64_inc(&state->data_tx_credit_stalls);
				atomic64_inc(&path->data_tx_credit_stalls);
				tbv_path_arm_credit_probe_locked(path);
				path->tx_scheduling = false;
				spin_unlock_irqrestore(&path->tx_lock, flags);
				goto out_arm;
			}
			path->tx_remote_data_credits--;
			charged_data_credit = true;
		}

		packet->start_credit_group_frames = 0;
		if (from_control_queue)
			path->tx_control_queued--;
		else
			path->tx_zcopy_queued--;
		list_del_init(&packet->node);
		packet->queued = false;
		old_raw_stream_active = path->tx_raw_stream_active;
		old_raw_stream_owner = path->tx_raw_stream_owner;
		old_raw_stream_end_seen = path->tx_raw_stream_end_seen;
		old_raw_stream_inflight = path->tx_raw_stream_inflight;
		tbv_path_count_raw_stream_locked(path, packet);

		if (needs_staging) {
			f = list_first_entry(&path->tx_free,
					     struct tbv_data_frame, node);
			list_del_init(&f->node);
			path->tx_free_count--;
		}
		atomic_inc(&path->tx_inflight);
		if (packet->control)
			atomic_inc(&path->tx_control_inflight);
		spin_unlock_irqrestore(&path->tx_lock, flags);

		if (packet->zcopy) {
			packet->frame.buffer_phy = packet->dma;
			packet->frame.callback = tbv_path_zcopy_tx_complete;
			packet->frame.size = packet->len == TBV_DATA_FRAME_SIZE ?
					     0 : packet->len;
			packet->frame.flags = 0;
			packet->frame.sof = packet->sof;
			packet->frame.eof = packet->eof;

			spin_lock_irqsave(&path->tx_lock, flags);
			list_add_tail(&packet->node, &path->tx_zcopy_inflight);
			packet->inflight = true;
			spin_unlock_irqrestore(&path->tx_lock, flags);

			/* The completion may free the packet before we count it. */
			tx_len = packet->len;
			ret = path->ring_ops->tx(path->tx_ring, &packet->frame);
			if (!ret) {
				if (state)
					atomic64_inc(&state->data_tx_posted);
				atomic64_inc(&path->data_tx_posted);
				atomic64_add(tx_len, &path->tx_bytes);
				posted_any = true;
				continue;
			}

			if (state)
				atomic64_inc(&state->data_tx_errors);
			spin_lock_irqsave(&path->tx_lock, flags);
			if (packet->inflight) {
				list_del_init(&packet->node);
				packet->inflight = false;
			}
			path->tx_raw_stream_active = old_raw_stream_active;
			path->tx_raw_stream_owner = old_raw_stream_owner;
			path->tx_raw_stream_end_seen = old_raw_stream_end_seen;
			path->tx_raw_stream_inflight = old_raw_stream_inflight;
			packet->raw_stream_counted = false;
			if (charged_data_credit) {
				if (path->tx_remote_data_credits <
				    path->tx_remote_data_credit_max)
					path->tx_remote_data_credits++;
			}
			if (ret == -ENOMEM &&
			    path->state == TBV_PATH_TUNNEL_ENABLED &&
			    (packet->done || packet->owner_ctx)) {
				list_add(&packet->node, &path->tx_zcopy_queue);
				path->tx_zcopy_queued++;
				packet->queued = true;
				packet->start_credit_group_frames =
					old_start_credit_group_frames;
				path->tx_scheduling = false;
				spin_unlock_irqrestore(&path->tx_lock, flags);
				atomic_dec(&path->tx_inflight);
				goto out_arm;
			}
			spin_unlock_irqrestore(&path->tx_lock, flags);
			atomic_dec(&path->tx_inflight);
			tbv_path_finish_raw_stream_if_needed(path, packet);
			tbv_path_tx_packet_release(packet, ret);
			spin_lock_irqsave(&path->tx_lock, flags);
			path->tx_scheduling = false;
			spin_unlock_irqrestore(&path->tx_lock, flags);
			goto out_arm;
		}

		memcpy(f->buf, packet->buf, packet->len);
		if (packet->control)
			tbv_path_stamp_credit_frame(path, f->buf, packet->len);
		/*
		 * Only a frame that took a data credit is numbered; one sent
		 * credit-free (a READ status response) goes out unnumbered and
		 * the receiver returns no credit for it
		 * (tbv_path_rx_take_credits()). A receiver from before that
		 * rule returns one, and takes the zero as a sequence number,
		 * so both ends must run this build: mixed versions are not
		 * tested.
		 */
		seq_assigned = charged_data_credit &&
			       packet->len >= TBV_NATIVE_DATA_HDR_SIZE &&
			       path->rail && path->rail->peer;
		if (seq_assigned)
			tbv_wire_put_le16(f->buf +
					  TBV_NATIVE_DATA_PATH_SEQ_OFFSET,
					  TBV_NATIVE_DATA_PATH_SEQ_PRESENT |
					  (path->tx_data_seq++ &
					   TBV_NATIVE_DATA_PATH_SEQ_MASK));
		f->packet = packet;
		f->done = packet->done;
		f->done_ctx = packet->done_ctx;
		f->frame.callback = tbv_path_tx_complete;
		f->frame.size = packet->len == TBV_DATA_FRAME_SIZE ? 0 :
							       packet->len;
		f->frame.flags = 0;
		f->frame.sof = packet->sof;
		f->frame.eof = packet->eof;
		dma_sync_single_for_device(path->ring_ops->dma_device(path->tx_ring),
					   f->dma, TBV_DATA_FRAME_SIZE,
					   DMA_TO_DEVICE);

		tx_len = packet->len;
		tx_control = packet->control;
		/* Before the frame goes: its completion may reuse it. */
		tx_type = tx_control ? tbv_path_frame_type(f->buf, tx_len) : 0;
		ret = path->ring_ops->tx(path->tx_ring, &f->frame);
		if (!ret) {
			if (state)
				atomic64_inc(&state->data_tx_posted);
			if (tx_control) {
				atomic64_inc(&path->control_tx_posted);
				atomic64_inc(&path->control_tx_type[tx_type]);
			} else
				atomic64_inc(&path->data_tx_posted);
			atomic64_add(tx_len, &path->tx_bytes);
			posted_any = true;
			continue;
		}

		if (state)
			atomic64_inc(&state->data_tx_errors);
		/* The frame was not sent, so its number is free again. */
		if (seq_assigned)
			path->tx_data_seq--;
		f->packet = NULL;
		f->done = NULL;
		f->done_ctx = NULL;
		f->frame.callback = NULL;
		spin_lock_irqsave(&path->tx_lock, flags);
		list_add_tail(&f->node, &path->tx_free);
		path->tx_free_count++;
		path->tx_raw_stream_active = old_raw_stream_active;
		path->tx_raw_stream_owner = old_raw_stream_owner;
		path->tx_raw_stream_end_seen = old_raw_stream_end_seen;
		path->tx_raw_stream_inflight = old_raw_stream_inflight;
		packet->raw_stream_counted = false;
		if (charged_data_credit) {
			if (path->tx_remote_data_credits <
			    path->tx_remote_data_credit_max)
				path->tx_remote_data_credits++;
		}
		if (ret == -ENOMEM &&
		    path->state == TBV_PATH_TUNNEL_ENABLED &&
		    (packet->control || packet->done || packet->owner_ctx)) {
			if (packet->control) {
				list_add(&packet->node, &path->tx_control_queue);
				path->tx_control_queued++;
			} else {
				list_add(&packet->node, &path->tx_zcopy_queue);
				path->tx_zcopy_queued++;
				packet->start_credit_group_frames =
					old_start_credit_group_frames;
			}
			packet->queued = true;
			path->tx_scheduling = false;
			if (packet->control)
				atomic_dec(&path->tx_control_inflight);
			spin_unlock_irqrestore(&path->tx_lock, flags);
			atomic_dec(&path->tx_inflight);
			goto out_arm;
		}
		if (packet->control)
			atomic_dec(&path->tx_control_inflight);
		spin_unlock_irqrestore(&path->tx_lock, flags);
		atomic_dec(&path->tx_inflight);
		tbv_path_tx_packet_release(packet, ret);
		spin_lock_irqsave(&path->tx_lock, flags);
		path->tx_scheduling = false;
		spin_unlock_irqrestore(&path->tx_lock, flags);
		goto out_arm;
	}

out_arm:
	if (posted_any)
		tbv_path_arm_polls(path);
}

/*
 * Relay (relay.c): one copy of a routed frame into a staging frame of
 * @path, queued as a data frame so it waits for @path's data credit.
 * path->relay_queued counts such frames until @done or @done_batch (ctx
 * @path) runs; at most @max of them, and never more than half of the
 * path's staging frames, so the path's own QPs always find the other half.
 * Returns -ENOMEM when the relay queue is full.
 */
int tbv_path_relay_send(struct tbv_path *path, const void *data, u32 len,
			u32 max, tbv_path_tx_done_fn done,
			tbv_path_tx_done_batch_fn done_batch,
			bool *congested_marked)
{
	struct tbv_data_frame *f;
	unsigned long flags;
	bool marked = false;
	LIST_HEAD(frames);

	if (congested_marked)
		*congested_marked = false;
	if (!len || len > TBV_DATA_FRAME_SIZE)
		return -EINVAL;

	spin_lock_irqsave(&path->tx_lock, flags);
	if (path->state != TBV_PATH_TUNNEL_ENABLED) {
		spin_unlock_irqrestore(&path->tx_lock, flags);
		return -ENOTCONN;
	}
	max = min_t(u32, max, path->tx_frame_count / 2);
	if ((u32)atomic_read(&path->relay_queued) >= max ||
	    path->tx_free_count <= tbv_path_tx_control_frame_reserve(path)) {
		spin_unlock_irqrestore(&path->tx_lock, flags);
		return -ENOMEM;
	}
	f = list_first_entry(&path->tx_free, struct tbv_data_frame, node);
	list_del_init(&f->node);
	path->tx_free_count--;
	path->tx_claimed++;
	atomic_inc(&path->relay_queued);
	spin_unlock_irqrestore(&path->tx_lock, flags);

	f->packet = NULL;
	f->start_credit_group_frames = 0;
	f->sof = TBV_DATA_PDF_FRAME_START;
	f->eof = TBV_DATA_PDF_FRAME_END;
	f->queued = false;
	f->inflight = false;
	memcpy(f->buf, data, len);
	if (len >= TBV_NATIVE_DATA_HDR_SIZE &&
	    (u32)atomic_read(&path->relay_queued) > max / 2) {
		((u8 *)f->buf)[TBV_NATIVE_DATA_FLAGS_OFFSET] |=
			TBV_NATIVE_DATA_F_CONGESTED;
		marked = true;
	}
	f->len = len;
	f->done = done;
	f->done_batch = done_batch;
	f->done_ctx = path;
	f->owner_ctx = NULL;
	list_add_tail(&f->node, &frames);
	/* A failed enqueue returns the frame without calling @done. */
	if (tbv_path_enqueue_tx_frames(path, &frames, 1, 0)) {
		atomic_dec(&path->relay_queued);
		return -ENOTCONN;
	}
	if (congested_marked)
		*congested_marked = marked;
	return 0;
}

/*
 * Takes the frames still queued (not yet in the ring) whose done callback
 * is @done off @path and completes them with -ECANCELED. Does not sleep.
 * Returns how many.
 */
u32 tbv_path_cancel_queued_done_fn(struct tbv_path *path,
				   tbv_path_tx_done_fn done)
{
	struct tbv_data_frame *f;
	struct tbv_data_frame *tmp;
	unsigned long flags;
	LIST_HEAD(cancel);
	u32 n = 0;

	spin_lock_irqsave(&path->tx_lock, flags);
	list_for_each_entry_safe(f, tmp, &path->tx_data_queue, node) {
		if (f->done != done)
			continue;
		list_del_init(&f->node);
		f->queued = false;
		if (path->tx_data_queued)
			path->tx_data_queued--;
		list_add_tail(&f->node, &cancel);
		n++;
	}
	spin_unlock_irqrestore(&path->tx_lock, flags);
	if (!n)
		return 0;

	list_for_each_entry(f, &cancel, node) {
		void *ctx = f->done_ctx;

		f->done = NULL;
		f->done_batch = NULL;
		f->done_ctx = NULL;
		f->owner_ctx = NULL;
		done(ctx, -ECANCELED);
	}
	spin_lock_irqsave(&path->tx_lock, flags);
	tbv_path_return_tx_frames_locked(path, &cancel, false);
	spin_unlock_irqrestore(&path->tx_lock, flags);
	atomic64_sub(n, &path->data_tx_enqueued);
	return n;
}

void tbv_path_kick_tx(struct tbv_path *path)
{
	if (path)
		tbv_path_schedule_tx(path);
}

int tbv_path_send(struct tbv_path *path, const void *data, u32 len,
		  unsigned int send_flags,
		  tbv_path_tx_done_fn done, void *done_ctx)
{
	struct tbv_data_frame *f;
	LIST_HEAD(frames);
	int ret;

	if (!len || len > TBV_DATA_FRAME_SIZE)
		return -EINVAL;
	if (send_flags & ~(TBV_PATH_SEND_CONTROL | TBV_PATH_SEND_DEFER))
		return -EINVAL;
	if (send_flags & TBV_PATH_SEND_CONTROL) {
		if (send_flags & TBV_PATH_SEND_DEFER)
			return -EINVAL;
		return tbv_path_enqueue_control(path, data, len, done, done_ctx);
	}

	ret = tbv_path_claim_tx_frames(path, 1, &frames);
	if (ret)
		return ret;
	f = list_first_entry(&frames, struct tbv_data_frame, node);
	memcpy(f->buf, data, len);
	f->len = len;
	f->done = done;
	f->done_ctx = done_ctx;
	f->owner_ctx = done_ctx;
	return tbv_path_enqueue_tx_frames(path, &frames, 1, send_flags);
}

int tbv_path_send_owned(struct tbv_path *path, void *data, u32 len,
			unsigned int send_flags,
			tbv_path_tx_done_fn done, void *done_ctx)
{
	return tbv_path_send_marked_owned(path, data, len,
					  TBV_DATA_PDF_FRAME_START,
					  TBV_DATA_PDF_FRAME_END,
					  send_flags, done, done_ctx);
}

int tbv_path_send_marked_owned(struct tbv_path *path, void *data, u32 len,
			       u8 sof, u8 eof, unsigned int send_flags,
			       tbv_path_tx_done_fn done, void *done_ctx)
{
	struct tbv_data_frame *f;
	LIST_HEAD(frames);
	int ret;

	if (!data)
		return -EINVAL;
	if (!len || len > TBV_DATA_FRAME_SIZE ||
	    (send_flags & ~(TBV_PATH_SEND_CONTROL | TBV_PATH_SEND_DEFER)) ||
	    (send_flags & TBV_PATH_SEND_CONTROL)) {
		kfree(data);
		return -EINVAL;
	}

	ret = tbv_path_claim_tx_frames(path, 1, &frames);
	if (ret) {
		kfree(data);
		return ret;
	}
	f = list_first_entry(&frames, struct tbv_data_frame, node);
	memcpy(f->buf, data, len);
	kfree(data);
	f->len = len;
	f->sof = sof;
	f->eof = eof;
	f->done = done;
	f->done_ctx = done_ctx;
	f->owner_ctx = done_ctx;
	return tbv_path_enqueue_tx_frames(path, &frames, 1, send_flags);
}

static void tbv_path_release_packet_list(struct list_head *packets, int status)
{
	while (!list_empty(packets)) {
		struct tbv_tx_packet *packet =
			list_first_entry(packets, struct tbv_tx_packet, node);

		list_del_init(&packet->node);
		tbv_path_tx_packet_release(packet, status);
	}
}

struct tbv_path_cancel_done {
	tbv_path_tx_done_fn done;
	void *ctx;
};

static void tbv_path_cancel_record_done(struct tbv_path_cancel_done *done,
					u32 *done_count, u32 done_max,
					struct tbv_tx_packet *packet)
{
	if (!packet || !packet->done)
		return;
	if (*done_count >= done_max)
		return;

	done[*done_count].done = packet->done;
	done[*done_count].ctx = packet->done_ctx;
	(*done_count)++;
	packet->done = NULL;
	packet->done_ctx = NULL;
	packet->owner_ctx = NULL;
}

static void tbv_path_cancel_record_frame_done(struct tbv_path_cancel_done *done,
					      u32 *done_count, u32 done_max,
					      struct tbv_data_frame *f)
{
	if (!f || !f->done)
		return;
	if (*done_count >= done_max)
		return;

	done[*done_count].done = f->done;
	done[*done_count].ctx = f->done_ctx;
	(*done_count)++;
	f->done = NULL;
	f->done_batch = NULL;
	f->done_ctx = NULL;
	f->owner_ctx = NULL;
}

int tbv_path_send_page_stream(struct tbv_path *path,
			      const struct tbv_native_data_header *hdr,
			      u32 total_length, unsigned int send_flags,
			      tbv_path_tx_done_fn meta_done,
			      void *meta_done_ctx,
			      tbv_path_next_page_fn next, void *next_ctx)
{
	struct device *dma_dev;
	LIST_HEAD(packets);
	u32 prepared = 0;
	u32 packet_count = 0;
	struct tbv_tx_packet *packet;
	u32 max_raw_payload;
	struct tbv_native_data_header stream_hdr;
	u8 *hdr_buf;
	int ret;

	if (!path || !hdr || !next || !total_length) {
		ret = -EINVAL;
		goto err_meta_done;
	}
	if (send_flags & ~(TBV_PATH_SEND_DEFER)) {
		ret = -EINVAL;
		goto err_meta_done;
	}
	if (total_length > TBV_NATIVE_DATA_MAX_MSG_SIZE) {
		ret = -EMSGSIZE;
		goto err_meta_done;
	}
	if (!path->tx_ring) {
		ret = -ENOTCONN;
		goto err_meta_done;
	}
	if (hdr->opcode == TBV_NATIVE_DATA_OP_RDMA_WRITE ||
	    hdr->opcode == TBV_NATIVE_DATA_OP_RDMA_WRITE_IMM)
		max_raw_payload = TBV_DATA_FRAME_SIZE;
	else
		max_raw_payload = TBV_NATIVE_DATA_MAX_PAYLOAD;

	dma_dev = path->ring_ops->dma_device(path->tx_ring);
	if (!tbv_dma_device_ready(dma_dev)) {
		ret = -EPROBE_DEFER;
		goto err_meta_done;
	}

	hdr_buf = kzalloc(TBV_NATIVE_DATA_HDR_SIZE, GFP_KERNEL);
	if (!hdr_buf) {
		ret = -ENOMEM;
		goto err_release;
	}

	stream_hdr = *hdr;
	stream_hdr.length = total_length;
	stream_hdr.flags |= TBV_NATIVE_DATA_F_LAST |
			    TBV_NATIVE_DATA_F_RAW_STREAM;
	ret = tbv_native_data_build_header(hdr_buf, TBV_NATIVE_DATA_HDR_SIZE,
					   &stream_hdr);
	if (ret < 0) {
		kfree(hdr_buf);
		goto err_release;
	}

	packet = tbv_path_alloc_data_packet_owned(path, hdr_buf,
						  TBV_NATIVE_DATA_HDR_SIZE,
						  meta_done, meta_done_ctx);
	if (!packet) {
		kfree(hdr_buf);
		ret = -ENOMEM;
		goto err_release;
	}
	packet->raw_stream_start = true;
	list_add_tail(&packet->node, &packets);
	packet_count++;

	while (prepared < total_length) {
		tbv_path_tx_done_fn done = NULL;
		struct page *page = NULL;
		void *done_ctx = NULL;
		bool last;
		dma_addr_t dma;
		u32 page_off = 0;
		u32 len = 0;

		ret = next(next_ctx, &page, &page_off, &len, &done, &done_ctx);
		if (ret)
			goto err_release;
		if (!page || !len || len > max_raw_payload ||
		    len > total_length - prepared ||
		    page_off > PAGE_SIZE || len > PAGE_SIZE - page_off) {
			if (done)
				done(done_ctx, -EINVAL);
			ret = -EINVAL;
			goto err_release;
		}

		last = prepared + len == total_length;

		dma = dma_map_page(dma_dev, page, page_off, len,
				   DMA_TO_DEVICE);
		if (dma_mapping_error(dma_dev, dma)) {
			if (done)
				done(done_ctx, -EIO);
			ret = -EIO;
			goto err_release;
		}

		packet = tbv_path_alloc_zcopy_packet(path, dma, len, true,
						     done, done_ctx);
		if (!packet) {
			dma_unmap_page(dma_dev, dma, len, DMA_TO_DEVICE);
			if (done)
				done(done_ctx, -ENOMEM);
			ret = -ENOMEM;
			goto err_release;
		}
		packet->owner_ctx = meta_done_ctx ? meta_done_ctx : done_ctx;
		packet->raw_stream_end = last;
		list_add_tail(&packet->node, &packets);
		packet_count++;
		prepared += len;
	}

	ret = tbv_path_enqueue_zcopy_list(path, &packets, packet_count,
					  send_flags & TBV_PATH_SEND_DEFER);
	if (ret)
		goto err_release;
	return 0;

err_release:
	if (!packet_count && meta_done)
		meta_done(meta_done_ctx, ret);
	tbv_path_release_packet_list(&packets, ret);
	return ret;

err_meta_done:
	if (meta_done)
		meta_done(meta_done_ctx, ret);
	return ret;
}

static bool tbv_path_packet_matches(const struct tbv_tx_packet *packet,
				    tbv_path_tx_done_fn done, void *done_ctx,
				    void *owner_ctx)
{
	if (owner_ctx && packet->owner_ctx == owner_ctx)
		return true;
	return done && done_ctx && packet->done == done &&
	       packet->done_ctx == done_ctx;
}

static bool tbv_path_frame_matches(const struct tbv_data_frame *f,
				   tbv_path_tx_done_fn done, void *done_ctx,
				   void *owner_ctx)
{
	if (owner_ctx && f->owner_ctx == owner_ctx)
		return true;
	return done && done_ctx && f->done == done && f->done_ctx == done_ctx;
}

/*
 * Whether a cancellation has anything to look at: the path runs (not torn
 * down) and holds TX frames, queued or in flight. Caller holds tx_lock.
 */
static bool tbv_path_tx_busy_locked(struct tbv_path *path)
{
	lockdep_assert_held(&path->tx_lock);

	if (path->tx_cancel_closed ||
	    (path->state != TBV_PATH_RING_STARTED &&
	     path->state != TBV_PATH_TUNNEL_ENABLED))
		return false;
	return path->tx_data_queued || path->tx_zcopy_queued ||
	       path->tx_raw_stream_active ||
	       !list_empty(&path->tx_zcopy_inflight) ||
	       atomic_read(&path->tx_inflight);
}

bool tbv_path_tx_busy(struct tbv_path *path)
{
	unsigned long flags;
	bool busy;

	spin_lock_irqsave(&path->tx_lock, flags);
	busy = tbv_path_tx_busy_locked(path);
	spin_unlock_irqrestore(&path->tx_lock, flags);
	return busy;
}

static void tbv_path_cancel_users_put(struct tbv_path *path)
{
	if (atomic_dec_and_test(&path->tx_cancel_users))
		wake_up_var(&path->tx_cancel_users);
}

/*
 * Cancels the matching frames of a running path. One that is idle or
 * being torn down is left alone before anything is allocated; past the
 * check, tx_cancel_users keeps tbv_path_destroy() from freeing the frames
 * this still uses.
 */
static void tbv_path_cancel_data_match(struct tbv_path *path,
				       tbv_path_tx_done_fn done, void *done_ctx,
				       void *owner_ctx)
{
	struct tbv_tx_packet *packet;
	struct tbv_tx_packet *tmp;
	struct tbv_data_frame *f;
	struct tbv_data_frame *ftmp;
	struct tbv_path_cancel_done *done_list;
	LIST_HEAD(cancel_packets);
	LIST_HEAD(cancel_frames);
	unsigned long flags;
	u32 i;
	u32 done_count = 0;
	u32 done_max;
	bool raw_stream_canceled = false;

	if ((!done || !done_ctx) && !owner_ctx)
		return;
	if (!tbv_path_tx_busy(path))
		return;

	done_max = max_t(u32, path->tx_frame_count, 1);
	done_list = kvcalloc(done_max, sizeof(*done_list), GFP_KERNEL);
	if (!done_list)
		return;

	spin_lock_irqsave(&path->tx_lock, flags);
	if (!tbv_path_tx_busy_locked(path)) {
		spin_unlock_irqrestore(&path->tx_lock, flags);
		kvfree(done_list);
		return;
	}
	atomic_inc(&path->tx_cancel_users);
	if (owner_ctx && path->tx_raw_stream_active &&
	    path->tx_raw_stream_owner == owner_ctx) {
		path->tx_raw_stream_active = false;
		path->tx_raw_stream_owner = NULL;
		path->tx_raw_stream_end_seen = false;
		path->tx_raw_stream_inflight = 0;
		raw_stream_canceled = true;
	}
	list_for_each_entry_safe(f, ftmp, &path->tx_data_queue, node) {
		if (!tbv_path_frame_matches(f, done, done_ctx, owner_ctx))
			continue;
		list_del_init(&f->node);
		f->queued = false;
		if (path->tx_data_queued)
			path->tx_data_queued--;
		f->owner_ctx = NULL;
		list_add_tail(&f->node, &cancel_frames);
	}
	list_for_each_entry_safe(packet, tmp, &path->tx_zcopy_queue, node) {
		if (!tbv_path_packet_matches(packet, done, done_ctx,
					     owner_ctx))
			continue;
		list_del_init(&packet->node);
		packet->queued = false;
		if (path->tx_zcopy_queued)
			path->tx_zcopy_queued--;
		packet->owner_ctx = NULL;
		list_add_tail(&packet->node, &cancel_packets);
	}

	for (i = 0; i < path->tx_frame_count; i++) {
		f = &path->tx_frames[i];
		packet = f->packet;
		if (packet) {
			if (packet->control ||
			    !tbv_path_packet_matches(packet, done, done_ctx,
						     owner_ctx))
				continue;
			tbv_path_cancel_record_done(done_list, &done_count,
						    done_max, packet);
			f->done = NULL;
			f->done_ctx = NULL;
		} else if (f->inflight &&
			   tbv_path_frame_matches(f, done, done_ctx,
						  owner_ctx)) {
			tbv_path_cancel_record_frame_done(done_list,
							  &done_count, done_max,
							  f);
		}
	}

	list_for_each_entry_safe(packet, tmp, &path->tx_zcopy_inflight, node) {
		if (!tbv_path_packet_matches(packet, done, done_ctx,
					     owner_ctx))
			continue;
		list_del_init(&packet->node);
		packet->inflight = false;
		tbv_path_cancel_record_done(done_list, &done_count, done_max,
					    packet);
	}
	spin_unlock_irqrestore(&path->tx_lock, flags);

	list_for_each_entry(f, &cancel_frames, node) {
		tbv_path_tx_done_fn f_done = f->done;
		void *f_done_ctx = f->done_ctx;

		f->done = NULL;
		f->done_batch = NULL;
		f->done_ctx = NULL;
		if (f_done)
			f_done(f_done_ctx, -ECANCELED);
	}
	if (!list_empty(&cancel_frames)) {
		bool wake_build;

		spin_lock_irqsave(&path->tx_lock, flags);
		tbv_path_return_tx_frames_locked(path, &cancel_frames, false);
		wake_build = tbv_path_maybe_wake_build_locked(path);
		spin_unlock_irqrestore(&path->tx_lock, flags);
		if (wake_build)
			tbv_path_queue_delayed_work(path, &path->build_work, 0);
	}

	while (!list_empty(&cancel_packets)) {
		packet = list_first_entry(&cancel_packets,
					  struct tbv_tx_packet, node);
		list_del_init(&packet->node);
		tbv_path_tx_packet_release(packet, -ECANCELED);
	}

	for (i = 0; i < done_count; i++)
		done_list[i].done(done_list[i].ctx, -ECANCELED);

	kvfree(done_list);

	if (raw_stream_canceled)
		tbv_path_schedule_tx(path);
	tbv_path_cancel_users_put(path);
}

void tbv_path_cancel_data_done_ctx(struct tbv_path *path,
				   tbv_path_tx_done_fn done, void *done_ctx)
{
	tbv_path_cancel_data_match(path, done, done_ctx, NULL);
}

void tbv_path_cancel_data_owner_ctx(struct tbv_path *path, void *owner_ctx)
{
	tbv_path_cancel_data_match(path, NULL, NULL, owner_ctx);
}

/*
 * @live: the path is still in use (an abort of a rail being removed), so
 * frames claimed by builders and the pump's own state stay as they are; only
 * the queued frames and packets are taken off and completed with @status.
 */
static void tbv_path_flush_tx_queue(struct tbv_path *path, int status,
				    bool live)
{
	struct tbv_data_frame *f;
	LIST_HEAD(control);
	LIST_HEAD(data_frames);
	LIST_HEAD(zcopy);
	unsigned long flags;

	spin_lock_irqsave(&path->tx_lock, flags);
	list_splice_init(&path->tx_control_queue, &control);
	list_splice_init(&path->tx_data_queue, &data_frames);
	list_splice_init(&path->tx_zcopy_queue, &zcopy);
	path->tx_control_queued = 0;
	path->tx_data_queued = 0;
	path->tx_zcopy_queued = 0;
	if (!live) {
		path->tx_claimed = 0;
		path->tx_scheduling = false;
		path->tx_build_waiting = false;
		path->tx_raw_stream_active = false;
		path->tx_raw_stream_owner = NULL;
		path->tx_raw_stream_end_seen = false;
		path->tx_raw_stream_inflight = 0;
	}
	spin_unlock_irqrestore(&path->tx_lock, flags);

	while (!list_empty(&control)) {
		struct tbv_tx_packet *packet =
			list_first_entry(&control, struct tbv_tx_packet, node);

		list_del_init(&packet->node);
		tbv_path_tx_packet_release(packet, status);
	}

	list_for_each_entry(f, &data_frames, node) {
		tbv_path_tx_done_fn done = f->done;
		void *done_ctx = f->done_ctx;

		f->done = NULL;
		f->done_batch = NULL;
		f->done_ctx = NULL;
		if (done)
			done(done_ctx, status);
	}
	if (!list_empty(&data_frames)) {
		spin_lock_irqsave(&path->tx_lock, flags);
		tbv_path_return_tx_frames_locked(path, &data_frames, false);
		spin_unlock_irqrestore(&path->tx_lock, flags);
	}

	while (!list_empty(&zcopy)) {
		struct tbv_tx_packet *packet =
			list_first_entry(&zcopy, struct tbv_tx_packet, node);

		list_del_init(&packet->node);
		tbv_path_tx_packet_release(packet, status);
	}
}

static void tbv_path_cancel_works(struct tbv_path *path)
{
	cancel_delayed_work_sync(&path->build_work);
	cancel_delayed_work_sync(&path->tx_poll_work);
	cancel_delayed_work_sync(&path->rx_supp_poll_work);
	cancel_delayed_work_sync(&path->rx_watch_work);
	cancel_delayed_work_sync(&path->credit_probe_work);
}

/*
 * Stops the rail's data rings (tbv_dmabuf_quiesce_rail()) with the
 * native_rx_progress worker off first, so that no frame callback of the
 * worker runs beside the cancellations of the ring stop, and the worker's
 * next empty poll does not turn the stopped ring's interrupt back on. If the
 * rings cannot be stopped they keep running, and the worker, if it ran, is
 * turned back on: their interrupt may be masked, and then only the worker
 * takes their RX frames.
 */
int tbv_path_quiesce(struct tbv_path *path)
{
	bool rx_progress = READ_ONCE(path->rx_progress_enabled);
	int ret;

	if (!path->rail)
		return 0;
	tbv_path_rx_progress_disable(path);
	ret = tbv_dmabuf_quiesce_rail(path->rail);
	if (ret && rx_progress)
		tbv_path_rx_progress_enable(path);
	return ret;
}

/*
 * Last resort for a rail being removed whose references do not drain, as
 * when its link is gone and frames on the rings never complete: stop both
 * rings, which completes every frame on them as lost (see
 * tbv_path_tx_cancel_status), and the frames still queued for TX too.
 * Their completions drop the send and QP references they hold.
 * tbv_path_destroy() later sees rings_stopped and does not stop the rings
 * again. Only for hardware rings.
 */
void tbv_path_abort(struct tbv_path *path)
{
	struct tbv_rail *rail = path->rail;
	int ret;

	if (!rail || path->ring_ops != &tbv_hw_ring_ops)
		return;
	ret = tbv_path_quiesce(path);
	if (ret)
		pr_warn("rail %u: could not stop the rings of a link being removed: %d\n",
			rail->rail_id, ret);
	tbv_path_flush_tx_queue(path, tbv_path_tx_cancel_status(path), true);
	tbv_path_kick_build(path);
}

/*
 * Takes a live path back to RING_STARTED for a new negotiation: the remote
 * end went away or restarted. Frames that sit in the TX ring behind a
 * remote hop that is gone never complete, and the credit state belongs to
 * the old remote, so both rings are stopped (completing every frame on them
 * with -ENETRESET, which drops the send and QP references they hold and
 * leaves the sends to be retransmitted) and started again empty, the RX
 * ring refilled, and the credit and sequence state zeroed. Until the
 * remote's ring capacity is known again, RX drops what arrives
 * (rx_reset_drop). The tunnel stays in place (tunnel_kept), as deactivating a
 * hop that still holds packets sent before the remote went away fails and
 * can leave it unusable; the next tbv_path_enable_tunnel() reuses it, or
 * moves it if the remote's hop changed. The caller holds the peer's
 * control_lock, which serializes tunnel changes. Hardware rings only.
 */
int tbv_path_reset(struct tbv_path *path)
{
	unsigned long flags;
	bool rx_progress;
	bool tunnel;
	u32 posted = 0;
	u32 i;
	int ret;

	if (path->ring_ops != &tbv_hw_ring_ops || !path->tx_ring ||
	    !path->rx_ring)
		return -EOPNOTSUPP;
	if (path->rail && READ_ONCE(path->rail->rings_stopped))
		return -ESHUTDOWN;

	spin_lock_irqsave(&path->tx_lock, flags);
	if (path->state != TBV_PATH_TUNNEL_ENABLED &&
	    path->state != TBV_PATH_RING_STARTED) {
		spin_unlock_irqrestore(&path->tx_lock, flags);
		return -EINVAL;
	}
	tunnel = path->state == TBV_PATH_TUNNEL_ENABLED;
	/* No new TX, frame claims, enqueues or credit probes from here on. */
	path->state = TBV_PATH_RING_STARTED;
	spin_unlock_irqrestore(&path->tx_lock, flags);

	/* A TX pump past its state check finishes the batch it took. */
	for (i = 0; i < 1000 && READ_ONCE(path->tx_scheduling); i++)
		usleep_range(50, 100);
	cancel_delayed_work_sync(&path->tx_poll_work);
	cancel_delayed_work_sync(&path->rx_supp_poll_work);
	cancel_delayed_work_sync(&path->rx_watch_work);
	cancel_delayed_work_sync(&path->credit_probe_work);
	/*
	 * native_rx_progress: its worker must stay the RX ring's only
	 * consumer, so it stops before the rings, as in tbv_path_quiesce(),
	 * and starts again with them. (tbv_path_quiesce() itself marks the
	 * rings stopped for good, which a reset must not.)
	 */
	rx_progress = READ_ONCE(path->rx_progress_enabled);
	tbv_path_rx_progress_disable(path);

	if (tunnel)
		path->tunnel_kept = true;

	/*
	 * The frames on the rings and in the queues are lost, not canceled:
	 * their sends go again over the host's other ready links, by the ACK
	 * timer and retransmit, within the QP's retry count.
	 */
	WRITE_ONCE(path->tx_reset_cancel, true);
	WRITE_ONCE(path->rx_reset_drop, true);
	path->ring_ops->stop(path->rx_ring);
	path->ring_ops->stop(path->tx_ring);
	tbv_path_flush_tx_queue(path, -ENETRESET, true);
	WRITE_ONCE(path->tx_reset_cancel, false);

	spin_lock_irqsave(&path->tx_lock, flags);
	path->tx_raw_stream_active = false;
	path->tx_raw_stream_owner = NULL;
	path->tx_raw_stream_end_seen = false;
	path->tx_raw_stream_inflight = 0;
	path->tx_remote_data_credits = 0;
	path->tx_remote_data_credit_max = 0;
	path->rx_data_credit_pending = 0;
	path->rx_credit_total = 0;
	path->tx_credit_seen = 0;
	path->credit_sync = false;
	path->credit_probe_armed = false;
	path->tx_data_seq = 0;
	spin_unlock_irqrestore(&path->tx_lock, flags);
	/* The rings are stopped: nothing runs RX completion now. */
	path->rx_data_seq_next = 0;
	tbv_path_rx_seq_forget(path);
	path->rx_raw_pending = false;
	path->rx_raw_poisoned = false;
	WRITE_ONCE(path->rx_dead, false);
	if (atomic_read(&path->tx_inflight))
		pr_warn("rail %u: %d TX frames still counted in flight after the rings stopped\n",
			path->rail ? path->rail->rail_id : 0,
			atomic_read(&path->tx_inflight));

	if (rx_progress)
		WRITE_ONCE(path->rx_progress_enabled, true);
	path->ring_ops->start(path->tx_ring);
	path->ring_ops->start(path->rx_ring);
	for (i = 0; i < path->rx_frame_count; i++) {
		ret = tbv_path_post_rx_frame(&path->rx_frames[i]);
		if (ret)
			pr_warn_ratelimited("rail %u: post RX frame %u/%u after reset failed: %d\n",
					    path->rail ? path->rail->rail_id : 0,
					    i, path->rx_frame_count, ret);
		else
			posted++;
	}
	tbv_ring_clear_int(path->rx_ring);
	path->rx_watch_seen = false;
	tbv_path_queue_delayed_work(path, &path->rx_watch_work,
				    msecs_to_jiffies(TBV_RX_WATCH_MS));
	if (rx_progress && native_rx_recheck_ms)
		tbv_path_rx_progress_queue(path,
				msecs_to_jiffies(native_rx_recheck_ms), false);
	tbv_path_kick_build(path);
	return posted == path->rx_frame_count ? 0 : -EIO;
}

void tbv_path_destroy(struct tbv_path *path, struct tb_xdomain *xd)
{
	bool tunnel_enabled = path->state == TBV_PATH_TUNNEL_ENABLED ||
			      path->tunnel_kept;
	bool rings_started = path->state == TBV_PATH_TUNNEL_ENABLED ||
			     path->state == TBV_PATH_RING_STARTED;
	unsigned long flags;

	/*
	 * A QP's cancellation may walk a rail that is not ready
	 * (tbv_collect_qp_cancel_paths_locked()), and shutdown destroys the
	 * path while the rail is still listed: close the path to them and
	 * wait for the ones under way, which use the frames freed below.
	 */
	spin_lock_irqsave(&path->tx_lock, flags);
	path->tx_cancel_closed = true;
	spin_unlock_irqrestore(&path->tx_lock, flags);
	wait_var_event(&path->tx_cancel_users,
		       !atomic_read(&path->tx_cancel_users));

	/* Build jobs hold rail references, so none is left by now. */
	cancel_delayed_work_sync(&path->build_work);
	cancel_delayed_work_sync(&path->tx_poll_work);
	cancel_delayed_work_sync(&path->rx_supp_poll_work);
	tbv_path_rx_progress_disable(path);
	cancel_delayed_work_sync(&path->rx_watch_work);
	cancel_delayed_work_sync(&path->credit_probe_work);

	if (tunnel_enabled && xd) {
		int ret = tbv_path_disable_tunnel(path, xd);

		if (ret)
			pr_warn("disable tunnel route path tx=%d rx=%d failed: %d\n",
				path->local_transmit_path,
				path->remote_transmit_path, ret);
		if (ret && path->remote_transmit_path >= 0) {
			tb_xdomain_release_in_hopid(xd, path->remote_transmit_path);
			path->remote_transmit_path = -1;
		}
	}
	if (rings_started) {
		/* The DMA-BUF engine may already have stopped these rings after
		 * a data error or for shutdown. Preserve tunnel teardown without
		 * stopping them a second time. */
		bool stopped = path->rail && READ_ONCE(path->rail->rings_stopped);

		if (path->rx_ring && !stopped)
			path->ring_ops->stop(path->rx_ring);
		if (path->tx_ring && !stopped)
			path->ring_ops->stop(path->tx_ring);
		tbv_path_set_state(path, TBV_PATH_RING_ALLOCATED);
	}
	/*
	 * The TX pump may have armed it again before the state left
	 * TUNNEL_ENABLED; it checks the state under tx_lock, so it cannot
	 * arm it after this.
	 */
	cancel_delayed_work_sync(&path->credit_probe_work);
	if (xd && !tunnel_enabled && path->remote_transmit_path >= 0) {
		tb_xdomain_release_in_hopid(xd, path->remote_transmit_path);
		path->remote_transmit_path = -1;
	}

	tbv_path_flush_tx_queue(path, tbv_path_tx_cancel_status(path), false);
	/*
	 * Stopping the rings completed their frames as canceled, and those
	 * completions (and the flush) can queue the poll and build work
	 * again, with a timer for the delayed polls. Cancel once more now
	 * that nothing completes any longer, and again after the rings are
	 * freed: a timer left pending in the freed rail fired with a NULL
	 * function (timer.c WARN) after an unbind under traffic.
	 */
	tbv_path_cancel_works(path);

	if (path->rx_ring) {
		tbv_path_free_frames(path, false);
		path->ring_ops->free(path->rx_ring);
		path->rx_ring = NULL;
		path->local_rx_hop = -1;
	}

	if (xd && path->local_transmit_path >= 0) {
		tb_xdomain_release_out_hopid(xd, path->local_transmit_path);
		path->local_transmit_path = -1;
	}

	if (path->tx_ring) {
		tbv_path_free_frames(path, true);
		path->ring_ops->free(path->tx_ring);
		path->tx_ring = NULL;
		path->local_tx_hop = -1;
	}
	tbv_path_free_control_packets(path);
	tbv_path_cancel_works(path);

	path->state = TBV_PATH_STOPPED;
}
