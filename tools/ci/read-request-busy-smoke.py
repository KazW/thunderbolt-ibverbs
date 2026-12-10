#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0
"""Run the production READ request dispatch against a path out of TX frames."""
from smoke_support import ROOT, functions, run_c

ibdev = (ROOT / 'kernel/ibdev.c').read_text()
body = functions(ibdev, ('tbv_psn_delta', 'tbv_qp_read_limit',
                         'tbv_qp_entry_expired',
                         'tbv_qp_pace_can_admit_locked',
                         'tbv_pace_charge_locked',
                         'tbv_pace_uncharge_locked',
                         'tbv_qp_read_waits_before_locked',
                         'tbv_qp_held_send_before_locked',
                         'tbv_qp_hold_send_locked',
                         'tbv_qp_held_send_ready_locked',
                         'tbv_qp_kick_held_sends_locked',
                         'tbv_qp_release_held_sends',
                         'tbv_qp_requeue_busy_read',
                         'tbv_read_requeue_decide',
                         'tbv_qp_dispatch_pending_reads'))
shim = r'''
#include <assert.h>
#include <stdio.h>
#include "proto/native_data.h"
typedef uint16_t u16;
typedef uint32_t u32;
typedef uint64_t u64;
typedef int32_t s32;
typedef uint8_t u8;
#define TBV_PSN_MASK 0x00ffffffu
#define lockdep_assert_held(l) ((void)(l))
#define WARN_ON_ONCE(c) (c)
static u64 ktime_get_ns(void) { return 1000000ULL; }
#define TBV_IBDEV_MAX_QP_RD_ATOM 16
#define min_t(t,a,b) ((t)(a) < (t)(b) ? (t)(a) : (t)(b))
#define container_of(p,t,m) ((t *)((char *)(p) - offsetof(t,m)))
#define atomic64_inc(p) (++*(p))
#define spin_lock_irqsave(l,f) ((f) = 0, (void)(l))
#define spin_unlock_irqrestore(l,f) ((void)(l), (void)(f))
#define mutex_lock(l) ((void)(l))
#define mutex_unlock(l) ((void)(l))
enum { IB_QPS_RESET = 0, IB_QPS_RTS = 3, IB_QPS_ERR = 6 };
struct list_head { struct list_head *next, *prev; };
static void INIT_LIST_HEAD(struct list_head *h) { h->next = h->prev = h; }
static bool list_empty(const struct list_head *h) { return h->next == h; }
static void list_add_tail(struct list_head *n, struct list_head *h)
{ n->next = h; n->prev = h->prev; h->prev->next = n; h->prev = n; }
static void list_del_init(struct list_head *n)
{ n->prev->next = n->next; n->next->prev = n->prev; INIT_LIST_HEAD(n); }
static void list_add(struct list_head *n, struct list_head *h)
{ n->next = h->next; n->prev = h; h->next->prev = n; h->next = n; }
#define list_first_entry(h, t, m) container_of((h)->next, t, m)
#define LIST_HEAD(n) struct list_head n = { &(n), &(n) }
#define time_after_eq(a, b) ((long)((a) - (b)) >= 0)
#define list_first_entry_or_null(h, t, m) \
	(list_empty(h) ? NULL : container_of((h)->next, t, m))
#define list_for_each_entry(p, h, m) \
	for (p = container_of((h)->next, __typeof__(*p), m); &p->m != (h); \
	     p = container_of(p->m.next, __typeof__(*p), m))
static unsigned long jiffies = 1000;
struct tbv_state {
	int lock;
	long data_wr_no_path, data_wr_path_send, data_wr_path_send_error,
	     data_read_req_send_busy, data_wr_reset_resend,
	     data_wr_held_for_read, data_wr_held_send_busy,
	     data_wr_pace_deferred,
	     data_wr_retry_exhausted, data_wr_timeout;
};
struct tbv_qp {
	int lock;
	bool closing;
	int state;
	u16 route_dst;
	u32 pace_window;
	u32 pace_inflight;
	u32 reads_inflight;
	bool reads_redispatch;
	struct list_head pending_reads;
	struct list_head held_sends;
	bool held_releasing;
	struct list_head pending_sends;
	unsigned long tx_timeout;
	struct tbv_state *owner;
	struct { u32 dest_qp_num, max_rd_atomic; } attr;
	struct { u32 qp_num; } base;
	u32 reset_gen;
	unsigned long scheduled_delay;
	int schedules;
};
struct tbv_read_ctx {
	struct list_head node;
	struct tbv_qp *tqp;
	unsigned long queued_jiffies, busy_jiffies;
	unsigned long long remote_addr;
	u32 rkey, psn, total_len, nfrags;
	u64 sent_ns;
	bool dispatched, ready, pace_deferred, pace_charged;
	u8 tx_pending, retries, reset_retries;
	int refs, completions, status;
};
struct tbv_send_ctx {
	struct list_head node;
	struct list_head hold_node;
	u32 psn, nfrags;
	u64 sent_ns;
	bool pending, ready, retrying, rnr_waiting, pace_deferred, pace_charged;
	int tx_pending, completion_status, completions;
	unsigned long queued_jiffies, busy_jiffies;
	int refs;
};
static unsigned long tbv_qp_tx_timeout_jiffies_locked(struct tbv_qp *q)
{ return q->tx_timeout; }
/* Mirrors tbv_qp_resends_after_reset_locked. */
static bool tbv_qp_resends_after_reset_locked(struct tbv_qp *q)
{
	return !q->closing && q->state != IB_QPS_RESET &&
	       q->state != IB_QPS_ERR && tbv_qp_tx_timeout_jiffies_locked(q);
}
/*
 * No post here waits for a link (its QP unbound, or on a link going away
 * or resetting): device-keep-smoke runs that.
 */
static bool tbv_qp_post_waits_locked(const struct tbv_qp *q)
{ (void)q; return false; }
/* retry_cnt 7: ACK timeout x 8. */
static unsigned long tbv_qp_rx_timeout_jiffies_locked(struct tbv_qp *q,
						      unsigned long t)
{ (void)q; return t * 8; }
static void list_move_tail(struct list_head *n, struct list_head *h)
{ list_del_init(n); list_add_tail(n, h); }
/* Mirrors tbv_qp_drain_ready_sends_locked: the ready sends at the head. */
static void tbv_qp_drain_ready_sends_locked(struct tbv_qp *q,
					    struct list_head *complete)
{
	while (!list_empty(&q->pending_sends)) {
		struct tbv_send_ctx *s = list_first_entry(&q->pending_sends,
							  struct tbv_send_ctx, node);
		if (!s->ready)
			break;
		list_move_tail(&s->node, complete);
		list_del_init(&s->hold_node);
		s->pending = false;
	}
}
static bool tbv_send_complete(struct tbv_send_ctx *s, int status)
{ s->completions++; s->completion_status = status; return true; }
static bool tbv_qp_mark_error_gen(struct tbv_qp *q, u32 gen)
{ (void)gen; q->state = IB_QPS_ERR; return true; }
enum tbv_send_post_reason { TBV_SEND_POST_INITIAL };
struct tbv_path { int unused; };
static struct tbv_path the_path;
static int send_ret, sends, send_order[8];
static int post_ret, posts, order[16], events;
static int force_busy;
#define atomic_read(p) (*(p))
static bool tbv_dev_force_tx_busy(void)
{
	if (!force_busy)
		return false;
	force_busy--;
	return true;
}
static void tbv_send_ctx_get(struct tbv_send_ctx *s) { s->refs++; }
static void tbv_send_ctx_put(struct tbv_send_ctx *s) { s->refs--; assert(s->refs >= 0); }
static int tbv_native_send_ctx_post_frames(struct tbv_send_ctx *s,
					   enum tbv_send_post_reason r)
{
	(void)r;
	posts++;
	if (post_ret)
		return post_ret;
	order[events++] = s->psn;
	return 0;
}
static void tbv_read_ctx_get(struct tbv_read_ctx *r) { r->refs++; }
static void tbv_read_ctx_put(struct tbv_read_ctx *r) { r->refs--; assert(r->refs >= 0); }
static void tbv_read_tx_done(void *ctx, int status) { (void)ctx; (void)status; }
static struct tbv_path *tbv_select_native_data_path_for_qp_locked(struct tbv_qp *q)
{ (void)q; return &the_path; }
static void tbv_release_path_refs(struct tbv_path **p, int n) { (void)p; (void)n; }
static int tbv_path_send(struct tbv_path *p, const void *f, u32 len, unsigned flags,
			 void (*done)(void *, int), void *ctx)
{
	struct tbv_native_data_header h;

	(void)p; (void)flags; (void)done; (void)ctx;
	assert(!tbv_native_data_parse_header(f, len, &h));
	assert(h.opcode == TBV_NATIVE_DATA_OP_RDMA_READ_REQ);
	if (send_ret)
		return send_ret;
	send_order[sends++] = h.psn;
	order[events++] = h.psn;
	return 0;
}
static bool tbv_qp_unqueue_read(struct tbv_qp *q, struct tbv_read_ctx *r)
{ (void)q; if (list_empty(&r->node)) return false; list_del_init(&r->node); return true; }
/* The test's requests are the last numbered: a failed first post unposts. */
static bool tbv_qp_unpost_read(struct tbv_qp *q, struct tbv_read_ctx *r)
{ return tbv_qp_unqueue_read(q, r); }
static bool tbv_read_complete(struct tbv_read_ctx *r, int status)
{ r->completions++; r->status = status; return true; }
static void tbv_qp_schedule_timeout_delay_locked(struct tbv_qp *q, unsigned long d, bool replace)
{ (void)replace; q->scheduled_delay = d; q->schedules++; }
static void tbv_qp_schedule_timeout_locked(struct tbv_qp *q)
{ q->schedules++; }
static int tbv_qp_dispatch_pending_reads(struct tbv_qp *tqp,
					 struct tbv_read_ctx *initial);
static void __attribute__((unused)) tbv_qp_route_header(struct tbv_qp *q,
						       struct tbv_native_data_header *h)
{ (void)q; (void)h; }
'''
test = r'''
static void queue(struct tbv_qp *q, struct tbv_read_ctx *r, u32 psn)
{
	*r = (struct tbv_read_ctx){ .tqp = q, .psn = psn, .total_len = 4096,
				    .rkey = 7, .refs = 1 };
	list_add_tail(&r->node, &q->pending_reads);
}

static void reset(struct tbv_qp *q)
{
	while (!list_empty(&q->pending_reads))
		list_del_init(q->pending_reads.next);
	while (!list_empty(&q->held_sends))
		list_del_init(q->held_sends.next);
	q->reads_inflight = 0;
	q->reads_redispatch = false;
	q->closing = false;
	q->state = IB_QPS_RTS;
	events = 0;
	posts = 0;
}

int main(void)
{
	struct tbv_state st = {0};
	struct tbv_qp q = { .state = IB_QPS_RTS, .owner = &st,
			    .attr = { .dest_qp_num = 2, .max_rd_atomic = 16 } };
	struct tbv_read_ctx a, b, c;
	struct tbv_send_ctx w9 = { .psn = 9, .pending = true },
			    w11 = { .psn = 11, .pending = true },
			    w13 = { .psn = 13, .pending = true };

	INIT_LIST_HEAD(&q.pending_reads);
	INIT_LIST_HEAD(&q.held_sends);
	INIT_LIST_HEAD(&q.pending_sends);
	/* The post that finds no TX frame is accepted and waits. */
	queue(&q, &a, 10);
	send_ret = -ENOMEM;
	assert(tbv_qp_dispatch_pending_reads(&q, &a) == 0);
	assert(!list_empty(&a.node) && !a.dispatched && !a.completions);
	assert(q.reads_inflight == 0 && q.reads_redispatch);
	assert(q.scheduled_delay == 1 && st.data_read_req_send_busy == 1);
	assert(a.busy_jiffies == 1000 && a.queued_jiffies == 1000 && a.refs == 1);
	assert(!st.data_wr_path_send_error);

	/* Still busy: the older request is tried first, the later waits. */
	queue(&q, &b, 11);
	jiffies = 1001;
	assert(tbv_qp_dispatch_pending_reads(&q, NULL) == 0);
	assert(!a.dispatched && !b.dispatched && !a.completions && !b.completions);
	assert(a.busy_jiffies == 1000 && a.queued_jiffies == 1000);
	assert(st.data_read_req_send_busy == 2 && !sends);

	/* Frames free again: both leave in order, timers armed at send. */
	send_ret = 0;
	q.reads_redispatch = false;
	assert(tbv_qp_dispatch_pending_reads(&q, NULL) == 0);
	assert(sends == 2 && send_order[0] == 10 && send_order[1] == 11);
	assert(a.dispatched && b.dispatched && q.reads_inflight == 2);
	assert(!a.busy_jiffies && !a.queued_jiffies && a.refs == 2 && b.refs == 2);

	/* A real send error still fails the READ: posted, and queued. */
	queue(&q, &c, 12);
	send_ret = -EIO;
	assert(tbv_qp_dispatch_pending_reads(&q, &c) == -EIO);
	assert(list_empty(&c.node) && !c.completions);
	queue(&q, &c, 12);
	assert(tbv_qp_dispatch_pending_reads(&q, NULL) == 0);
	assert(list_empty(&c.node) && c.completions == 1 && c.status == -EIO);
	assert(st.data_wr_path_send_error == 2 && st.data_read_req_send_busy == 2);
	/*
	 * Sends do not pass a waiting READ: one posted after it is held,
	 * one before it is not; a later READ waits behind the held send.
	 */
	while (!list_empty(&q.pending_reads))
		list_del_init(q.pending_reads.next);
	q.reads_inflight = 0;
	sends = 0;
	queue(&q, &a, 10);
	send_ret = -ENOMEM;
	assert(tbv_qp_dispatch_pending_reads(&q, &a) == 0);
	assert(a.busy_jiffies && !a.dispatched);
	assert(!tbv_qp_hold_send_locked(&q, &w9));
	assert(tbv_qp_hold_send_locked(&q, &w11));
	queue(&q, &b, 12);
	send_ret = 0;
	q.schedules = 0;
	assert(tbv_qp_dispatch_pending_reads(&q, NULL) == 0);
	assert(sends == 1 && send_order[0] == 10 && a.dispatched && !a.busy_jiffies);
	assert(!b.dispatched && q.schedules && q.scheduled_delay == 1);
	/* The held send leaves (timeout_work); then the later READ. */
	list_del_init(&w11.hold_node);
	assert(tbv_qp_dispatch_pending_reads(&q, NULL) == 0);
	assert(sends == 2 && send_order[1] == 12 && b.dispatched);

	/* Only a pending send of a live QP is held (a flush took the rest). */
	reset(&q);
	queue(&q, &a, 20);
	send_ret = -ENOMEM;
	assert(tbv_qp_dispatch_pending_reads(&q, &a) == 0);
	w11 = (struct tbv_send_ctx){ .psn = 21 };
	assert(!tbv_qp_hold_send_locked(&q, &w11) && list_empty(&q.held_sends));
	w11.pending = true;
	q.closing = true;
	assert(!tbv_qp_hold_send_locked(&q, &w11));
	q.closing = false;
	q.state = IB_QPS_ERR;
	assert(!tbv_qp_hold_send_locked(&q, &w11));
	q.state = IB_QPS_RTS;
	assert(tbv_qp_hold_send_locked(&q, &w11));

	/*
	 * A READ that waited behind a held send is not passed by the held
	 * send after it: W21, R22, W23 leave in that order.
	 */
	queue(&q, &b, 22);
	w13 = (struct tbv_send_ctx){ .psn = 23, .pending = true };
	assert(tbv_qp_hold_send_locked(&q, &w13));
	assert(tbv_qp_dispatch_pending_reads(&q, NULL) == 0);
	assert(!b.dispatched);
	send_ret = 0;
	q.reads_redispatch = false;
	assert(tbv_qp_dispatch_pending_reads(&q, NULL) == 0);
	assert(a.dispatched && !b.dispatched && order[events - 1] == 20);
	events = 0;
	tbv_qp_release_held_sends(&q);
	assert(events == 3 && order[0] == 21 && order[1] == 22 && order[2] == 23);
	assert(list_empty(&q.held_sends) && b.dispatched && !q.held_releasing);
	assert(w11.refs == 0 && w13.refs == 0);

	/*
	 * Same order when the READ cannot leave at once: it waits for a
	 * max_rd_atomic slot, and the held send after it waits too.
	 */
	reset(&q);
	q.attr.max_rd_atomic = 1;
	queue(&q, &a, 30);
	send_ret = -ENOMEM;
	assert(tbv_qp_dispatch_pending_reads(&q, &a) == 0);
	w11 = (struct tbv_send_ctx){ .psn = 31, .pending = true };
	assert(tbv_qp_hold_send_locked(&q, &w11));
	queue(&q, &b, 32);
	w13 = (struct tbv_send_ctx){ .psn = 33, .pending = true };
	assert(tbv_qp_hold_send_locked(&q, &w13));
	send_ret = 0;
	q.reads_redispatch = false;
	assert(tbv_qp_dispatch_pending_reads(&q, NULL) == 0);
	assert(a.dispatched && q.reads_inflight == 1);
	events = 0;
	tbv_qp_release_held_sends(&q);
	assert(events == 1 && order[0] == 31 && !b.dispatched);
	assert(!list_empty(&w13.hold_node));
	/* A's response frees the slot: R32 leaves, then W33. */
	a.ready = true;
	q.reads_inflight = 0;
	assert(tbv_qp_dispatch_pending_reads(&q, NULL) == 0);
	assert(b.dispatched && order[1] == 32);
	tbv_qp_release_held_sends(&q);
	assert(events == 3 && order[2] == 33 && list_empty(&q.held_sends));
	q.attr.max_rd_atomic = 16;

	/*
	 * A held send that finds no TX frame goes back at the head and is
	 * tried again a tick later: no ACK timer, no retry, order kept.
	 */
	reset(&q);
	queue(&q, &a, 40);
	send_ret = -ENOMEM;
	assert(tbv_qp_dispatch_pending_reads(&q, &a) == 0);
	w11 = (struct tbv_send_ctx){ .psn = 41, .pending = true };
	w13 = (struct tbv_send_ctx){ .psn = 43, .pending = true };
	assert(tbv_qp_hold_send_locked(&q, &w11));
	assert(tbv_qp_hold_send_locked(&q, &w13));
	send_ret = 0;
	q.reads_redispatch = false;
	assert(tbv_qp_dispatch_pending_reads(&q, NULL) == 0);
	events = 0;
	q.schedules = 0;
	q.scheduled_delay = 0;
	post_ret = -ENOMEM;
	tbv_qp_release_held_sends(&q);
	assert(!events && posts && !w11.queued_jiffies && w11.refs == 0);
	assert(q.held_sends.next == &w11.hold_node);
	assert(w11.hold_node.next == &w13.hold_node);
	assert(q.schedules == 1 && q.scheduled_delay == 1 && !q.held_releasing);
	assert(st.data_wr_held_send_busy == 1);
	/* The test hook acts alike, without reaching the path. */
	post_ret = 0;
	posts = 0;
	force_busy = 1;
	tbv_qp_release_held_sends(&q);
	assert(!posts && !events && st.data_wr_held_send_busy == 2);
	assert(q.held_sends.next == &w11.hold_node);
	tbv_qp_release_held_sends(&q);
	assert(events == 2 && order[0] == 41 && order[1] == 43);
	assert(list_empty(&q.held_sends) && !w11.queued_jiffies);

	/* Another error arms the ACK timer, as for a send lost on the way. */
	reset(&q);
	queue(&q, &a, 50);
	send_ret = -ENOMEM;
	assert(tbv_qp_dispatch_pending_reads(&q, &a) == 0);
	w11 = (struct tbv_send_ctx){ .psn = 51, .pending = true };
	assert(tbv_qp_hold_send_locked(&q, &w11));
	send_ret = 0;
	q.reads_redispatch = false;
	assert(tbv_qp_dispatch_pending_reads(&q, NULL) == 0);
	post_ret = -ENOTCONN;
	jiffies = 2000;
	tbv_qp_release_held_sends(&q);
	assert(list_empty(&q.held_sends) && w11.queued_jiffies == 2000);
	post_ret = 0;

	/*
	 * A held send that finds no TX frame for the whole retry budget
	 * (ACK timeout x (retry_cnt + 1)) from its first try fails as
	 * retries exhausted, and is completed; before that it waits again.
	 */
	reset(&q);
	sends = 0;
	q.tx_timeout = 10;
	queue(&q, &a, 60);
	send_ret = -ENOMEM;
	assert(tbv_qp_dispatch_pending_reads(&q, &a) == 0);
	w11 = (struct tbv_send_ctx){ .psn = 61, .pending = true, .refs = 1 };
	INIT_LIST_HEAD(&w11.node);
	list_add_tail(&w11.node, &q.pending_sends);
	assert(tbv_qp_hold_send_locked(&q, &w11));
	send_ret = 0;
	q.reads_redispatch = false;
	assert(tbv_qp_dispatch_pending_reads(&q, NULL) == 0);
	post_ret = -ENOMEM;
	jiffies = 3000;
	tbv_qp_release_held_sends(&q);
	assert(w11.busy_jiffies == 3000 && !w11.completions);
	assert(q.held_sends.next == &w11.hold_node);
	jiffies = 3079;
	tbv_qp_release_held_sends(&q);
	assert(!w11.completions && w11.busy_jiffies == 3000);
	jiffies = 3080;
	tbv_qp_release_held_sends(&q);
	assert(w11.completions == 1 && w11.completion_status == -ETIMEDOUT);
	assert(list_empty(&q.held_sends) && list_empty(&q.pending_sends));
	assert(st.data_wr_retry_exhausted == 1 && st.data_wr_timeout == 1);
	assert(w11.refs == 0 && !q.held_releasing);
	post_ret = 0;
	q.tx_timeout = 0;

	/*
	 * A send posted after a READ that waits for a max_rd_atomic slot is
	 * held (the release makes the same test), so it cannot pass it.
	 */
	reset(&q);
	sends = 0;
	q.attr.max_rd_atomic = 1;
	send_ret = 0;
	queue(&q, &a, 70);
	assert(tbv_qp_dispatch_pending_reads(&q, &a) == 0 && a.dispatched);
	queue(&q, &b, 71);
	assert(tbv_qp_dispatch_pending_reads(&q, &b) == 0 && !b.dispatched);
	w11 = (struct tbv_send_ctx){ .psn = 72, .pending = true };
	assert(tbv_qp_hold_send_locked(&q, &w11));
	q.attr.max_rd_atomic = 16;
	puts("READ request on a busy path: waits undispatched in order, leaves when frames free; send errors still fail; held sends keep PSN order, wait again for a TX frame and fail after the retry budget; sends wait behind a READ waiting for a slot");
	return 0;
}
'''
run_c('read-request-busy', shim + body + test)
