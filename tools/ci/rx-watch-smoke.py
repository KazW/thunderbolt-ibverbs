#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0
"""Run the production RX ring watch and the RX path sequence check: a tail
that comes round the ring with frames still taken is no stall, a frozen ring
queues the ring's work instead of polling beside it, a ring whose work is
still pending is late work and not re-armed, frames taken out of order
return no credit twice and leave data_rx_lost as it was (it never goes
down), and only frames counted lost count as reordered: anything else
behind restarts the sequence."""
import re
from smoke_support import ROOT, declaration, run_c


def definitions(source, names):
    # Only definitions: comments name these functions too.
    return "\n".join(declaration(
        source, rf"^static [^\n]*\b{name}\([^;{{]*?^\{{[\s\S]*?^\}}"
    ) for name in names)


def define(source, name):
    return declaration(source, rf"^#define {name} [^\n]*$")


path = (ROOT / 'kernel/path.c').read_text()
debugfs = (ROOT / 'kernel/debugfs.c').read_text()
tbv_h = (ROOT / 'kernel/tbv.h').read_text()

# The debugfs lines show the new counters.
irq_line = re.search(r'"    rx_ring_irq [^"]*"[^;]*;', debugfs)
assert irq_line and 'watch_alias=%lld' in irq_line[0], 'rx_ring_irq line lacks watch_alias'
assert 'rail->path.rx_watch_alias' in irq_line[0], 'rx_ring_irq line does not print rx_watch_alias'
assert 'work_late=%lld' in irq_line[0] and 'rail->path.rx_watch_work_late' in irq_line[0], \
    'rx_ring_irq line lacks work_late'
rx_line = re.search(r'"    data_rx_completed=[^"]*"[^;]*;', debugfs)
assert rx_line and 'data_rx_reordered=%lld' in rx_line[0], 'data_rx line lacks data_rx_reordered'
assert 'rail->path.data_rx_reordered' in rx_line[0]
assert 'data_rx_seq_restart=%lld' in rx_line[0], 'data_rx line lacks data_rx_seq_restart'
assert 'rail->path.data_rx_seq_restart' in rx_line[0]
counters = (ROOT / 'kernel/counters.h').read_text()
for name in ('data_rx_reordered', 'data_rx_seq_restart'):
    assert re.search(rf'^\tC\({name}\) \\$', counters, re.M), f'no global {name}'
# Every place that forgets the sequence forgets what was lost with it.
assert not re.search(r'rx_data_seq_valid = false', path.replace(
    declaration(path, r'^static void tbv_path_rx_seq_forget\([^;{]*?^\{[\s\S]*?^\}'), '')), \
    'rx_data_seq_valid cleared without tbv_path_rx_seq_forget()'

defines = define(tbv_h, 'TBV_RX_SEQ_LOST_BITS') + "\n" + "\n".join(define(path, name) for name in (
    'TBV_DATA_CREDIT_CONTROL_RESERVE', 'TBV_RX_WATCH_MS', 'TBV_PATH_TX_STALE_MS', 'TBV_TX_IRQ_WATCH_MS',
    'TBV_TX_IRQ_WATCH_PERIODS', 'TBV_TX_IRQ_WATCH_MIN_FRAMES'))
code = definitions(path, (
    'tbv_ring_desc_completed', 'tbv_path_rx_watch_stalled', 'tbv_path_rx_watch_work',
    'tbv_path_data_credit_window', 'tbv_path_rx_seq_mark_lost', 'tbv_path_rx_seq_forget',
    'tbv_path_answer_credit_request', 'tbv_path_rx_note_seq', 'tbv_path_rx_take_credits'))

shim = r'''
#include <assert.h>
#include <stdarg.h>
#include <stddef.h>
#include <stdio.h>
#include <string.h>
#include "proto/native_data.h"
#include "proto/tx_liveness.h"
typedef uint64_t u64;
typedef uint32_t u32;
typedef uint16_t u16;
typedef uint8_t u8;
typedef uint32_t __le32;
typedef long long atomic64_t;
#define atomic64_read(p) (*(p))
#define atomic64_inc(p) (++*(p))
#define atomic64_add(n, p) (*(p) += (n))
#define atomic64_dec_if_positive(p) do { if (*(p) > 0) --*(p); } while (0)
#define BITS_PER_LONG (8 * (int)sizeof(long))
#define DECLARE_BITMAP(name, bits) unsigned long name[(bits) / BITS_PER_LONG]
#define __set_bit(b, a) ((a)[(b) / BITS_PER_LONG] |= 1UL << ((b) % BITS_PER_LONG))
#define __clear_bit(b, a) ((a)[(b) / BITS_PER_LONG] &= ~(1UL << ((b) % BITS_PER_LONG)))
#define test_bit(b, a) (!!((a)[(b) / BITS_PER_LONG] & (1UL << ((b) % BITS_PER_LONG))))
#define bitmap_zero(a, bits) memset((a), 0, (bits) / 8)
#define READ_ONCE(x) (x)
#define le32_to_cpu(x) (x)
#define container_of(p, t, m) ((t *)((char *)(p) - offsetof(t, m)))
#define RING_DESC_COMPLETED 0x2
#define TBV_PATH_RING_ALLOCATED 1
#define TBV_PATH_RING_STARTED 2
#define TBV_PATH_TUNNEL_ENABLED 3
#define msecs_to_jiffies(ms) (ms)
static int warns;
static char last_warn[256];
__attribute__((format(printf, 1, 2)))
static void warn_log(const char *fmt, ...)
{
	va_list ap;

	va_start(ap, fmt);
	vsnprintf(last_warn, sizeof(last_warn), fmt, ap);
	va_end(ap);
	warns++;
}
#define pr_warn_ratelimited(...) warn_log(__VA_ARGS__)

struct work_struct { int pending; };
#define work_pending(w) ((w)->pending)
struct delayed_work { struct work_struct work; };
#define to_delayed_work(w) container_of(w, struct delayed_work, work)
typedef int spinlock_t;
static int locked;
#define spin_lock_irqsave(l, f) do { assert(!locked); locked = 1; (f) = 0; } while (0)
#define spin_unlock_irqrestore(l, f) do { assert(locked); locked = 0; (void)(f); } while (0)

struct ring_frame;
struct tb_ring {
	spinlock_t lock;
	bool running;
	int head, tail, size;
	void *descriptors;
	struct work_struct work;
};
struct tbv_peer { int unused; };
struct tbv_rail { u32 rail_id; struct tbv_peer *peer; };
struct tbv_state { atomic64_t data_rx_lost, data_rx_reordered, data_rx_seq_restart,
			     data_rx_credit_send_error, data_rx_credit_sent; };
struct tbv_ring_ops { struct ring_frame *(*poll)(struct tb_ring *ring); };
struct tbv_path {
	struct tbv_rail *rail;
	const struct tbv_ring_ops *ring_ops;
	struct tb_ring *rx_ring;
	int state;
	bool rx_progress_use;
	u32 rx_frame_count;
	struct { u32 rx_ring_size; } cfg;
	struct delayed_work rx_watch_work;
	int rx_watch_tail;
	bool rx_watch_seen;
	u64 rx_watch_completed;
	atomic64_t rx_watch_alias;
	atomic64_t rx_watch_work_late;
	atomic64_t rx_irq_rearmed;
	atomic64_t rx_irq_rearm_why[3];
	atomic64_t rx_poll_reaped;
	atomic64_t data_rx_completed;
	atomic64_t data_rx_lost, data_rx_reordered, data_rx_unstamped, data_rx_seq_restart;
	bool rx_data_seq_valid;
	u16 rx_data_seq_next;
	DECLARE_BITMAP(rx_data_seq_lost, TBV_RX_SEQ_LOST_BITS);
	/* tbv_path_answer_credit_request() */
	spinlock_t tx_lock;
	bool credit_sync;
	u32 rx_data_credit_pending;
	u64 rx_credit_total;
	atomic64_t credit_requests_ignored, credit_requests_answered, credit_tail_lost;
	atomic64_t data_rx_credit_send_error, data_rx_credit_sent;
};

static struct tbv_state gstate;
static struct tbv_state *tbv_path_state(struct tbv_path *p) { (void)p; return &gstate; }

static int polls, schedules, rearms, progress_wakes, requeues, tx_watches;
static bool stop_on_rearm;
__attribute__((unused))
static struct ring_frame *shim_poll(struct tb_ring *ring) { (void)ring; polls++; return NULL; }
static const struct tbv_ring_ops ops = { .poll = shim_poll };
/* Unused attributes: a mutant that drops a call must fail an assertion. */
__attribute__((unused))
static unsigned int tbv_ring_rearm_int(struct tb_ring *ring, bool enable)
{
	assert(!locked);
	rearms++;
	/* tb_ring_stop() on another CPU between the re-arm and the queueing. */
	if (stop_on_rearm)
		ring->running = false;
	return enable ? 0 : 1;
}
__attribute__((unused))
static void tbv_ring_count_rearm(atomic64_t *why, unsigned int found) { if (found) why[0]++; }
__attribute__((unused))
static bool schedule_work(struct work_struct *w)
{
	assert(locked);	/* under the ring's lock, as the interrupt queues it */
	schedules++;
	if (w->pending)
		return false;
	w->pending = 1;
	return true;
}
__attribute__((unused))
static void tbv_path_rx_progress_queue(struct tbv_path *p, unsigned long d, bool now)
{
	(void)p; (void)d; assert(now); progress_wakes++;
}
static void tbv_path_tx_irq_watch(struct tbv_path *p) { (void)p; tx_watches++; }
static int credit_frames;
__attribute__((unused))
static int tbv_path_send_credit_frame(struct tbv_path *p, int flags, u32 n)
{
	(void)p; (void)flags; (void)n; credit_frames++; return 0;
}
static void tbv_path_tx_watch(struct tbv_path *p) { (void)p; }
static void tbv_path_queue_delayed_work(struct tbv_path *p, struct delayed_work *w,
					unsigned long delay)
{
	(void)p; (void)w; assert(delay == TBV_RX_WATCH_MS); requeues++;
}
'''

test = r'''
#define RING 1024
static u32 desc[RING][4];
static struct tb_ring ring = { .running = true, .size = RING, .descriptors = desc };
static struct tbv_peer peer;
static struct tbv_rail rail = { .rail_id = 7, .peer = &peer };
static struct tbv_path p;

static void reset(void)
{
	memset(&p, 0, sizeof(p));
	memset(&gstate, 0, sizeof(gstate));
	memset(desc, 0, sizeof(desc));
	p.rail = &rail;
	p.ring_ops = &ops;
	p.rx_ring = &ring;
	p.state = TBV_PATH_TUNNEL_ENABLED;
	p.rx_frame_count = 960;
	p.cfg.rx_ring_size = RING;
	ring.running = true;
	ring.work.pending = 0;
	polls = schedules = rearms = progress_wakes = requeues = warns = credit_frames = 0;
	stop_on_rearm = false;
}

/* The ring as the watch finds it: frames posted, the one at @tail done or not. */
static void ring_at(int tail, bool completed)
{
	memset(desc, 0, sizeof(desc));
	ring.tail = tail;
	ring.head = (tail + 100) % RING;
	if (completed)
		desc[tail][2] = (u32)RING_DESC_COMPLETED << 20;
}

static void tick(void) { tbv_path_rx_watch_work(&p.rx_watch_work.work); }

static void frame(unsigned char *b, int seq)
{
	memset(b, 0, TBV_NATIVE_DATA_HDR_SIZE);
	tbv_wire_put_le16(b + TBV_NATIVE_DATA_PATH_SEQ_OFFSET,
			  (u16)(TBV_NATIVE_DATA_PATH_SEQ_PRESENT | (seq & TBV_NATIVE_DATA_PATH_SEQ_MASK)));
}

static u32 rx(int seq)
{
	unsigned char b[TBV_NATIVE_DATA_HDR_SIZE];

	frame(b, seq);
	return tbv_path_rx_take_credits(&p, b);
}

int main(void)
{
	u32 window, credits;
	int i;
	bool alias;

	/* The period, and the TX interrupt watch it runs keeps its 2 s window and 64 frames/s. */
	assert(TBV_RX_WATCH_MS == 250);
	assert(TBV_TX_IRQ_WATCH_PERIODS * TBV_RX_WATCH_MS == TBV_TX_IRQ_WATCH_MS);
	assert(TBV_TX_IRQ_WATCH_MS == 2000);
	assert(TBV_TX_IRQ_WATCH_MIN_FRAMES * 1000 / TBV_RX_WATCH_MS == 64);

	/*
	 * TX liveness, run by the same work, keeps the old stale window's 3 s
	 * top: the check at 0 saw the last progress, which came up to a
	 * period before it, and the path goes stale at the check at t.
	 */
	{
		tbv_live_u64 mark = 0;
		tbv_live_u32 ticks = 0;
		u32 t;

		assert(!tbv_tx_liveness_tick(&mark, &ticks, true, 1, TBV_RX_WATCH_MS,
					     TBV_PATH_TX_STALE_MS));
		for (t = TBV_RX_WATCH_MS;
		     !tbv_tx_liveness_tick(&mark, &ticks, true, 1, TBV_RX_WATCH_MS,
					   TBV_PATH_TX_STALE_MS);
		     t += TBV_RX_WATCH_MS)
			assert(t < 10000);
		/* 2.75-3 s after the progress; at 1 s and 2000 ms it was 2-3 s. */
		assert(t == 2750 && t + TBV_RX_WATCH_MS == 3000);
	}

	/* The decision alone. */
	assert(!tbv_path_rx_watch_stalled(false, 5, 100, true, 5, 100, &alias) && !alias);
	assert(!tbv_path_rx_watch_stalled(true, 5, 100, false, 5, 100, &alias) && !alias);
	assert(!tbv_path_rx_watch_stalled(true, 5, 100, true, 6, 100, &alias) && !alias);
	assert(!tbv_path_rx_watch_stalled(true, 5, 100, true, 5, 1124, &alias) && alias);
	assert(tbv_path_rx_watch_stalled(true, 5, 100, true, 5, 100, &alias) && !alias);

	/*
	 * The false alarm on hardware: the receiver is the bottleneck, so a
	 * completed frame always waits, and the tail comes back to the same
	 * index after a whole ring of frames. Frames were taken: no action.
	 */
	reset();
	ring_at(5, true);
	p.data_rx_completed = 1000;
	tick();
	assert(p.rx_watch_seen && p.rx_watch_tail == 5 && p.rx_watch_completed == 1000);
	p.data_rx_completed += RING;
	tick();
	assert(p.rx_watch_alias == 1 && !rearms && !schedules && !polls);
	assert(!p.rx_irq_rearmed && !warns && requeues == 2);
	/* Again and again, as at 565k frames/s: never a re-arm. */
	for (i = 0; i < 100; i++) {
		p.data_rx_completed += RING;
		tick();
	}
	assert(p.rx_watch_alias == 101 && !rearms && !schedules && !polls);
	/* The tail moves: nothing either. */
	ring_at(6, true);
	p.data_rx_completed += 1;
	tick();
	assert(p.rx_watch_alias == 101 && !rearms && !schedules);

	/*
	 * A real stall: the same completed frame waits and no frame was
	 * taken. Re-arm and queue the ring's own work; never poll here.
	 */
	reset();
	ring_at(5, true);
	p.data_rx_completed = 1000;
	tick();
	assert(!rearms && p.rx_watch_seen);
	tick();
	assert(rearms == 1 && p.rx_irq_rearmed == 1 && schedules == 1 && ring.work.pending);
	assert(!polls && !p.rx_poll_reaped && !progress_wakes && !p.rx_watch_alias);
	assert(warns == 1 && strstr(last_warn, "queued the ring's work"));
	/* Two observations again before the next action. */
	assert(!p.rx_watch_seen);
	tick();
	assert(rearms == 1 && schedules == 1);
	/*
	 * Still stuck, but the work it queued is still pending: the work
	 * is late, not the interrupt. Counted; no re-arm, no warning.
	 */
	tick();
	assert(rearms == 1 && schedules == 1 && p.rx_irq_rearmed == 1);
	assert(p.rx_watch_work_late == 1 && warns == 1 && !polls);
	assert(!p.rx_watch_seen);
	/* The work ran: the counter moved, the tail stays; an alias, no action. */
	ring.work.pending = 0;
	tick();
	p.data_rx_completed += 3;
	tick();
	assert(rearms == 1 && schedules == 1 && p.rx_watch_alias == 1);
	assert(p.rx_watch_work_late == 1);

	/*
	 * The interrupt ran and queued the work, which waits a whole
	 * period for its CPU: never a re-arm or an interrupt warning.
	 */
	reset();
	ring_at(5, true);
	ring.work.pending = 1;
	tick();
	tick();
	assert(!rearms && !schedules && !warns && !p.rx_irq_rearmed);
	assert(p.rx_watch_work_late == 1 && !p.rx_watch_seen);
	tick();
	tick();
	assert(!rearms && p.rx_watch_work_late == 2);
	/* The work drops out of the queue but takes nothing: a real stall. */
	ring.work.pending = 0;
	tick();
	tick();
	assert(rearms == 1 && schedules == 1 && warns == 1);
	assert(strstr(last_warn, "did not run"));

	/* The ring stopped while the watch re-armed: no work queued on it. */
	reset();
	ring_at(9, true);
	tick();
	stop_on_rearm = true;
	tick();
	assert(rearms == 1 && !schedules && !polls && !warns);
	/* A stopped ring is never looked at. */
	tick();
	tick();
	assert(rearms == 1 && !schedules);

	/* A stopping or freed path: the watch neither acts nor comes back. */
	reset();
	ring_at(9, true);
	tick();
	p.state = TBV_PATH_RING_ALLOCATED;
	tick();
	assert(!rearms && !schedules && requeues == 1);
	reset();
	p.rx_ring = NULL;
	tick();
	assert(!rearms && !schedules && !requeues);

	/* native_rx_progress: its worker is woken; the ring's work is not queued. */
	reset();
	p.rx_progress_use = true;
	ring_at(3, true);
	tick();
	tick();
	assert(rearms == 1 && progress_wakes == 1 && !schedules && !polls);
	/* ... and the ring's work, not its consumer then, does not count. */
	reset();
	p.rx_progress_use = true;
	ring.work.pending = 1;
	ring_at(3, true);
	tick();
	tick();
	assert(rearms == 1 && progress_wakes == 1 && !p.rx_watch_work_late);

	/* Nothing completed at the tail: never a stall. */
	reset();
	ring_at(3, false);
	tick();
	tick();
	assert(!rearms && !schedules && !p.rx_watch_alias);

	/* ---- Path sequence numbers. ---- */
	window = tbv_path_data_credit_window(RING);
	assert(window == 768);

	/* In order: one credit each. */
	reset();
	for (i = 0; i < 10; i++)
		assert(rx(i) == 1);
	assert(!p.data_rx_lost && !p.data_rx_reordered && p.rx_data_seq_next == 10);

	/*
	 * Two consumers on one ring: frames 10..14 handed out, 15..19 taken
	 * beside them and handled first. The gap counts 5 lost (their credits
	 * go back with frame 15); when 10..14 come they are reordered, return
	 * nothing more and are no longer lost. Every frame returns exactly
	 * one credit in all, and the next frame shows no gap.
	 */
	credits = 0;
	for (i = 15; i < 20; i++)
		credits += rx(i);
	assert(credits == 10 && p.data_rx_lost == 5 && gstate.data_rx_lost == 5);
	for (i = 10; i < 15; i++)
		assert(rx(i) == 0);
	assert(p.data_rx_reordered == 5 && gstate.data_rx_reordered == 5);
	/* data_rx_lost never goes down: net loss is lost minus reordered. */
	assert(p.data_rx_lost == 5 && gstate.data_rx_lost == 5);
	assert(p.data_rx_lost - p.data_rx_reordered == 0);
	assert(p.rx_data_seq_next == 20);
	assert(rx(20) == 1 && p.data_rx_lost == 5);

	/*
	 * The hardware pattern: a batch of 316 handed out, newer frames
	 * first. The old code moved the expected number back and counted
	 * the next newer frame as 316 lost again.
	 */
	reset();
	assert(rx(0) == 1);
	credits = 0;
	for (i = 317; i < 400; i++)
		credits += rx(i);
	for (i = 1; i < 317; i++)
		credits += rx(i);
	for (i = 400; i < 500; i++)
		credits += rx(i);
	assert(credits == 499);
	assert(p.data_rx_lost == 316 && p.data_rx_reordered == 316);
	assert(gstate.data_rx_lost == 316 && gstate.data_rx_reordered == 316);

	/* A real gap is loss, and its credits go back with the next frame. */
	reset();
	assert(rx(100) == 1);
	assert(rx(104) == 4 && p.data_rx_lost == 3 && !p.data_rx_reordered);
	assert(rx(105) == 1 && p.data_rx_lost == 3);
	/* A gap of exactly the window still is; one more is a restart. */
	assert(rx(105 + 1 + window) == 1 + window && p.data_rx_lost == 3 + window);
	assert(rx(2000 + 105 + 1 + window + 1) == 1 && p.data_rx_lost == 3 + window);

	/*
	 * Counted lost and behind by exactly the window: reordered; one
	 * more, though counted lost too: a restart.
	 */
	reset();
	assert(rx(999 - window) == 1);
	assert(rx(1000) == 1 + window && p.data_rx_lost == window);
	assert(rx(1001 - window) == 0 && p.data_rx_reordered == 1);
	assert(p.rx_data_seq_next == 1001 && !p.data_rx_seq_restart);
	assert(rx(1000 - window) == 1 && p.data_rx_reordered == 1);
	assert((u32)p.rx_data_seq_next == 1001 - window && p.data_rx_seq_restart == 1);
	assert(p.data_rx_lost == window && gstate.data_rx_lost == window);
	assert(gstate.data_rx_reordered == 1 && gstate.data_rx_seq_restart == 1);

	/* Across the 15-bit wrap: loss forward, reorder backward. */
	reset();
	assert(rx(0x7ffd) == 1);
	assert(rx(0x7ffe) == 1);
	assert(rx(2) == 4 && p.data_rx_lost == 3 && p.rx_data_seq_next == 3);
	assert(rx(0x7fff) == 0 && rx(0) == 0 && rx(1) == 0);
	assert(p.data_rx_reordered == 3 && p.data_rx_lost == 3 && p.rx_data_seq_next == 3);
	assert(rx(3) == 1 && p.data_rx_lost == 3);
	/* Reordered right at the wrap, from the other side. */
	reset();
	assert(rx(0x7ffe) == 1);
	assert(rx(1) == 3 && p.data_rx_lost == 2);
	assert(rx(0x7fff) == 0 && rx(0) == 0 && p.data_rx_lost == 2 && p.data_rx_reordered == 2);
	assert(p.rx_data_seq_next == 2);

	/*
	 * Behind but never counted lost: a remote that numbers from 0 again
	 * without a path reset here (a reload without the rail-down
	 * capability). Before the record each of its first 500 frames
	 * looked reordered and returned no credit, lost for good.
	 */
	reset();
	assert(rx(500) == 1);
	assert(rx(0) == 1 && p.data_rx_seq_restart == 1 && gstate.data_rx_seq_restart == 1);
	assert(!p.data_rx_reordered && !p.data_rx_lost && p.rx_data_seq_next == 1);
	assert(rx(1) == 1 && p.data_rx_seq_restart == 1);
	reset();
	credits = 0;
	for (i = 0; i < 500; i++)
		credits += rx(i);
	for (i = 0; i < 500; i++)
		credits += rx(i);
	assert(credits == 1000 && p.data_rx_seq_restart == 1 && !p.data_rx_reordered);
	/* The first frame of a path is a start, not a restart. */
	reset();
	assert(rx(42) == 1 && !p.data_rx_seq_restart);
	/* A duplicate of a frame taken in order is no reordered frame. */
	reset();
	assert(rx(5) == 1 && rx(6) == 1);
	assert(rx(5) == 1 && p.data_rx_seq_restart == 1 && !p.data_rx_reordered);
	/* A reordered frame counts once; a second copy is a restart. */
	reset();
	assert(rx(10) == 1 && rx(13) == 3);
	assert(rx(11) == 0 && p.data_rx_reordered == 1);
	assert(rx(11) == 1 && p.data_rx_reordered == 1 && p.data_rx_seq_restart == 1);
	/*
	 * A restart forgets what the old sequence lost: 1035 shares 11's
	 * slot and is 16 behind, but the new sequence never lost it.
	 */
	reset();
	assert(rx(10) == 1 && rx(13) == 3);
	assert(rx(1050) == 1 && p.data_rx_seq_restart == 1);
	assert(rx(1035) == 1 && !p.data_rx_reordered && p.data_rx_seq_restart == 2);
	/* So does a path reset. */
	reset();
	assert(rx(10) == 1 && rx(13) == 3);
	tbv_path_rx_seq_forget(&p);
	assert(!p.rx_data_seq_valid);
	assert(rx(1050) == 1 && !p.data_rx_seq_restart);
	assert(rx(1035) == 1 && !p.data_rx_reordered && p.data_rx_seq_restart == 1);
	/* A slot is taken over by the number a ring later: in order, not lost. */
	reset();
	assert(rx(10) == 1 && rx(13) == 3);
	for (i = 14; i < 14 + TBV_RX_SEQ_LOST_BITS; i++)
		assert(rx(i) == 1);
	assert(rx(11 + TBV_RX_SEQ_LOST_BITS) == 1 && p.data_rx_seq_restart == 1);
	assert(!p.data_rx_reordered);
	/*
	 * The record wraps with the 15-bit sequence: 0x7fff, lost, comes
	 * 602 numbers late, after 0..600 were taken in order. A record size
	 * that does not divide 0x8000 (768) or is smaller than the window
	 * (512) has let one of those clear its slot.
	 */
	reset();
	assert(rx(0x7ffe) == 1 && rx(0) == 2 && p.data_rx_lost == 1);
	for (i = 1; i <= 600; i++)
		assert(rx(i) == 1);
	assert(rx(0x7fff) == 0 && p.data_rx_reordered == 1 && !p.data_rx_seq_restart);

	/*
	 * Lost at the tail of a burst: the answer to the credit request
	 * returns their credits, so when they come late they return none.
	 */
	reset();
	p.credit_sync = true;
	assert(rx(0) == 1 && rx(1) == 1);
	tbv_path_answer_credit_request(&p, 5);
	assert(p.rx_credit_total == 3 && p.credit_tail_lost == 3 && p.data_rx_lost == 3);
	assert(p.rx_data_seq_next == 5 && credit_frames == 1);
	assert(rx(2) == 0 && rx(3) == 0 && rx(4) == 0 && p.data_rx_reordered == 3);
	assert(p.data_rx_lost == 3 && gstate.data_rx_lost == 3 && gstate.data_rx_reordered == 3);
	assert(rx(5) == 1 && !p.data_rx_seq_restart);
	/* Never counted lost (the request after the frames came): a restart. */
	assert(rx(3) == 1 && p.data_rx_seq_restart == 1 && p.data_rx_reordered == 3);

	/* A credit-free frame still returns nothing and keeps the sequence. */
	reset();
	assert(rx(5) == 1);
	{
		unsigned char b[TBV_NATIVE_DATA_HDR_SIZE];

		memset(b, 0, sizeof(b));
		assert(tbv_path_rx_take_credits(&p, b) == 0 && p.data_rx_unstamped == 1);
	}
	assert(p.rx_data_seq_next == 6 && rx(6) == 1);
	/* A path without a peer (ring loop) numbers nothing: one credit each. */
	reset();
	rail.peer = NULL;
	{
		unsigned char b[TBV_NATIVE_DATA_HDR_SIZE];

		memset(b, 0, sizeof(b));
		for (i = 0; i < 3; i++)
			assert(tbv_path_rx_take_credits(&p, b) == 1);
	}
	assert(!p.data_rx_reordered && !p.data_rx_lost && !p.data_rx_unstamped);
	assert(!p.data_rx_seq_restart && !p.rx_data_seq_valid);
	rail.peer = &peer;

	puts("RX watch: index alias with frames taken does not act; a frozen ring is re-armed and its own work queued, never polled; late work is not re-armed; TX stale at 2.75-3 s; RX sequence: only frames counted lost are reordered, return no credit twice and leave data_rx_lost alone, anything else behind restarts, gaps are loss, across the 15-bit wrap");
	return 0;
}
'''
run_c('rx-watch', defines + '\n' + shim + code + test)
