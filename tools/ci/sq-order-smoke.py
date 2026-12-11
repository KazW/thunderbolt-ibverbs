#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0
"""Run the production send queue completion order against finish orders."""
import re

from smoke_support import ROOT, functions, run_c

ibdev = (ROOT / 'kernel/ibdev.c').read_text()
# Every send WR the posts number takes its signaled bit from
# tbv_qp_send_wr_signaled(), which honours the QP's sq_sig_type: the
# posts are too large to run here.
signaled = re.findall(r"ctx->signaled = ([^;]*);", ibdev)
assert signaled == ['tbv_qp_send_wr_signaled(tqp, wr)'] * 3, signaled
assert ibdev.count("IB_SEND_SIGNALED)") == 1
assert ibdev.count("sq_sig_type == IB_SIGNAL_ALL_WR") == 1
body = functions(ibdev, ('tbv_psn_next', 'tbv_qp_release_sendq_counted_locked',
                         'tbv_sq_entry_put', 'tbv_sq_entry_counted',
                         'tbv_qp_takes_posts_locked',
                         'tbv_qp_sq_add_locked', 'tbv_qp_sq_release',
                         'tbv_qp_sq_finish', 'tbv_qp_sq_cancel_locked',
                         'tbv_qp_sq_discard_locked', 'tbv_qp_can_unpost_locked',
                         'tbv_pace_uncharge_locked',
                         'tbv_qp_unpost_read', 'tbv_qp_flush_reads',
                         'tbv_qp_send_wr_signaled'))
shim = r'''
#include <assert.h>
#include <errno.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
typedef uint32_t u32;
typedef uint64_t u64;
#define TBV_PSN_MASK 0x00ffffffu
#define lockdep_assert_held(l) ((void)(l))
#define container_of(p,t,m) ((t *)((char *)(p) - offsetof(t,m)))
#define spin_lock_irqsave(l,f) ((f) = 0, (void)(l))
#define spin_unlock_irqrestore(l,f) ((void)(l), (void)(f))
#define WARN_ON_ONCE(c) (c)
struct list_head { struct list_head *next, *prev; };
static void INIT_LIST_HEAD(struct list_head *h) { h->next = h->prev = h; }
static bool list_empty(const struct list_head *h) { return h->next == h; }
static void list_add_tail(struct list_head *n, struct list_head *h)
{ n->next = h; n->prev = h->prev; h->prev->next = n; h->prev = n; }
static void list_del_init(struct list_head *n)
{ n->prev->next = n->next; n->next->prev = n->prev; INIT_LIST_HEAD(n); }
static void list_splice_init(struct list_head *l, struct list_head *h)
{
	if (list_empty(l))
		return;
	l->next->prev = h->prev; h->prev->next = l->next;
	l->prev->next = h; h->prev = l->prev;
	INIT_LIST_HEAD(l);
}
#define list_first_entry_or_null(h, t, m) \
	(list_empty(h) ? NULL : container_of((h)->next, t, m))
#define list_for_each_entry(pos, h, m) \
	for (pos = container_of((h)->next, typeof(*pos), m); \
	     &pos->m != (h); \
	     pos = container_of(pos->m.next, typeof(*pos), m))
enum ib_qp_state { IB_QPS_RESET, IB_QPS_INIT, IB_QPS_RTR, IB_QPS_RTS,
		   IB_QPS_ERR = 6 };
enum ib_wc_status { IB_WC_SUCCESS, IB_WC_RETRY_EXC_ERR = 12,
		    IB_WC_WR_FLUSH_ERR = 5 };
enum ib_wc_opcode { IB_WC_SEND, IB_WC_RDMA_WRITE, IB_WC_RDMA_READ };
struct ib_wc { u64 wr_id; enum ib_wc_status status; enum ib_wc_opcode opcode;
	       u32 byte_len; };
struct ib_cq { int unused; };
struct ib_qp { struct ib_cq *send_cq; };
enum ib_sig_type { IB_SIGNAL_ALL_WR, IB_SIGNAL_REQ_WR };
enum ib_send_flags { IB_SEND_FENCE = 1, IB_SEND_SIGNALED = 2,
		     IB_SEND_SOLICITED = 4 };
struct ib_qp_init_attr { enum ib_sig_type sq_sig_type; };
struct ib_send_wr { u64 wr_id; unsigned int send_flags; };
struct tbv_cq { struct ib_cq base; struct ib_wc wc[64]; int count; };
struct tbv_sq_entry {
	struct list_head node;
	struct ib_wc wc;
	bool is_read;
	bool done;
	bool report;
	bool discard;
};
struct tbv_qp {
	struct ib_qp base;
	struct ib_qp_init_attr init_attr;
	int lock;
	enum ib_qp_state state;
	u32 sendq_count;
	u32 send_psn;
	struct list_head pending_reads;
	u32 reads_inflight;
	u32 pace_inflight;
	struct list_head sq_order;
	bool sq_releasing;
	bool sq_flushing;
	bool closing;
	u32 reset_gen;
	int errors_queued;
};
struct tbv_send_ctx { struct tbv_sq_entry sqe; int refs; bool sq_counted; };
struct tbv_read_ctx {
	struct list_head node;
	struct tbv_sq_entry sqe;
	int refs;
	u32 psn;
	u32 nfrags;
	bool sq_counted;
	bool ready;
	bool dispatched;
	bool pace_deferred;
	bool pace_charged;
};
static void tbv_send_ctx_put(struct tbv_send_ctx *s) { assert(s->refs-- > 0); }
static void tbv_read_ctx_put(struct tbv_read_ctx *r) { assert(r->refs-- > 0); }
static void tbv_qp_queue_error_gen(struct tbv_qp *tqp, u32 gen)
{
	assert(gen == tqp->reset_gen);
	tqp->errors_queued++;
}
/* A finish from inside a push stands for another CPU finishing meanwhile. */
static struct tbv_qp *nested_qp;
static struct tbv_sq_entry *nested_entry;
static void tbv_qp_sq_finish(struct tbv_qp *tqp, struct tbv_sq_entry *e,
			     const struct ib_wc *wc, bool report);
/*
 * A poster that keeps a fixed number of requests out (perftest): when it
 * sees the WC of the request it posted @wr_id-th, every request up to it
 * is done, and it posts again at once. Its slot must be free by then.
 */
static struct tbv_qp *poller_qp;
static u32 poller_posted;
static int tbv_cq_push(struct tbv_cq *cq, const struct ib_wc *wc)
{
	assert(cq->count < 64);
	cq->wc[cq->count++] = *wc;
	if (poller_qp)
		assert(poller_qp->sendq_count == poller_posted - (wc->wr_id + 1));
	if (nested_entry) {
		struct tbv_sq_entry *e = nested_entry;
		struct ib_wc nwc = { .wr_id = 99, .status = IB_WC_SUCCESS };

		nested_entry = NULL;
		tbv_qp_sq_finish(nested_qp, e, &nwc, true);
	}
	return 0;
}
'''
test = r'''
static struct tbv_cq cq;
static struct tbv_qp qp;
static struct tbv_send_ctx sends[8];
static struct tbv_read_ctx reads[8];

static void reset(void)
{
	cq.count = 0;
	qp = (struct tbv_qp){ .base.send_cq = &cq.base, .send_psn = 100,
			      .state = IB_QPS_RTS };
	INIT_LIST_HEAD(&qp.sq_order);
	INIT_LIST_HEAD(&qp.pending_reads);
	for (int i = 0; i < 8; i++) {
		sends[i] = (struct tbv_send_ctx){ .refs = 1 };
		reads[i] = (struct tbv_read_ctx){ .refs = 1 };
		INIT_LIST_HEAD(&sends[i].sqe.node);
		INIT_LIST_HEAD(&reads[i].sqe.node);
		INIT_LIST_HEAD(&reads[i].node);
	}
}

/* Posts @e as tbv_post_*() do: a send queue slot, then posting order. */
static u32 add(struct tbv_sq_entry *e, bool is_read)
{
	*(is_read ? &container_of(e, struct tbv_read_ctx, sqe)->sq_counted :
		    &container_of(e, struct tbv_send_ctx, sqe)->sq_counted) = true;
	qp.sendq_count++;
	u32 psn;

	assert(!tbv_qp_sq_add_locked(&qp, e, is_read, &psn));
	return psn;
}

static void finish(struct tbv_sq_entry *e, u64 wr_id,
		   enum ib_wc_status status, bool signaled)
{
	struct ib_wc wc = { .wr_id = wr_id, .status = status, .byte_len = 8 };

	tbv_qp_sq_finish(&qp, e, &wc, signaled || status);
}

static void expect(const u64 *ids, const enum ib_wc_status *st, int n)
{
	assert(cq.count == n);
	for (int i = 0; i < n; i++) {
		assert(cq.wc[i].wr_id == ids[i]);
		assert(cq.wc[i].status == st[i]);
	}
}

/* mh_pipe: WRITE, READ, SEND, SEND; transport finishes S S W R. */
static void test_pipe_order(void)
{
	static const u64 ids[] = { 1, 2, 3, 4 };
	static const enum ib_wc_status ok[4];

	reset();
	assert(add(&sends[0].sqe, false) == 100);
	assert(add(&reads[0].sqe, true) == 101);
	assert(add(&sends[1].sqe, false) == 102);
	assert(add(&sends[2].sqe, false) == 103);
	assert(qp.send_psn == 104);
	finish(&sends[1].sqe, 3, IB_WC_SUCCESS, true);
	finish(&sends[2].sqe, 4, IB_WC_SUCCESS, true);
	assert(cq.count == 0);
	finish(&sends[0].sqe, 1, IB_WC_SUCCESS, true);
	assert(cq.count == 1);
	finish(&reads[0].sqe, 2, IB_WC_SUCCESS, true);
	expect(ids, ok, 4);
	assert(list_empty(&qp.sq_order) && !qp.sq_releasing);
	assert(!sends[0].refs && !sends[1].refs && !sends[2].refs &&
	       !reads[0].refs);
	assert(!qp.errors_queued);
	assert(!qp.sendq_count);
}

/*
 * A request keeps its send queue slot until its WC is reported: requests
 * that finished behind a slow READ still count against max_send_wr, so
 * they cannot be posted past it and flood the CQ once the READ finishes.
 */
static void test_slot_held_until_report(void)
{
	reset();
	add(&reads[0].sqe, true);
	for (int i = 0; i < 4; i++)
		add(&sends[i].sqe, false);
	for (int i = 0; i < 4; i++)
		finish(&sends[i].sqe, 2 + i, IB_WC_SUCCESS, i & 1);
	assert(cq.count == 0 && qp.sendq_count == 5);
	for (int i = 0; i < 4; i++)
		assert(sends[i].sq_counted);
	finish(&reads[0].sqe, 1, IB_WC_SUCCESS, true);
	assert(cq.count == 3 && !qp.sendq_count);
	assert(!reads[0].sq_counted && !sends[3].sq_counted);
}

/* An unsignaled request reports nothing but still holds the later ones. */
static void test_unsignaled_gates(void)
{
	static const u64 ids[] = { 2, 3 };
	static const enum ib_wc_status ok[2];

	reset();
	add(&sends[0].sqe, false);
	add(&reads[0].sqe, true);
	add(&sends[1].sqe, false);
	finish(&sends[1].sqe, 3, IB_WC_SUCCESS, true);
	finish(&reads[0].sqe, 2, IB_WC_SUCCESS, true);
	assert(cq.count == 0);
	finish(&sends[0].sqe, 1, IB_WC_SUCCESS, false);
	expect(ids, ok, 2);
	assert(!sends[0].refs);
}

/*
 * A READ fails after the SEND behind it succeeded: the READ's error is
 * reported in its place, the SEND is a flush error, unsignaled or not, and
 * so is everything finished after, until a reset; the QP goes to ERR once.
 */
static void test_error_flushes_later(void)
{
	static const u64 ids[] = { 1, 2, 3, 4 };
	static const enum ib_wc_status st[] = {
		IB_WC_SUCCESS, IB_WC_RETRY_EXC_ERR, IB_WC_WR_FLUSH_ERR,
		IB_WC_WR_FLUSH_ERR };

	reset();
	add(&sends[0].sqe, false);
	add(&reads[0].sqe, true);
	add(&sends[1].sqe, false);
	add(&sends[2].sqe, false);
	finish(&sends[1].sqe, 3, IB_WC_SUCCESS, false);
	finish(&sends[0].sqe, 1, IB_WC_SUCCESS, true);
	finish(&reads[0].sqe, 2, IB_WC_RETRY_EXC_ERR, true);
	finish(&sends[2].sqe, 4, IB_WC_SUCCESS, true);
	expect(ids, st, 4);
	assert(cq.wc[2].byte_len == 0);
	assert(qp.errors_queued == 1 && qp.sq_flushing);
}

/*
 * A reset while an error is being flushed: what is left in posting order
 * leaves without a WC however it finishes, a success included (no
 * SUCCESS after the error), and nothing queues another error. Requests
 * posted after the reset report normally, also while older ones are
 * still in posting order ahead of them.
 */
static void test_reset_discards(void)
{
	static const u64 ids[] = { 1, 2, 7 };
	static const enum ib_wc_status st[] = {
		IB_WC_RETRY_EXC_ERR, IB_WC_WR_FLUSH_ERR, IB_WC_SUCCESS };

	reset();
	add(&sends[0].sqe, false);
	add(&sends[1].sqe, false);
	add(&reads[0].sqe, true);
	add(&sends[2].sqe, false);
	finish(&sends[0].sqe, 1, IB_WC_RETRY_EXC_ERR, true);
	finish(&sends[1].sqe, 2, IB_WC_SUCCESS, true);
	assert(cq.count == 2 && qp.sq_flushing && qp.errors_queued == 1);
	/* modify_qp(RESET) while the flush still holds the READ. */
	qp.state = IB_QPS_RESET;
	tbv_qp_sq_discard_locked(&qp);
	assert(!qp.sq_flushing);
	/* RESET -> RTS: a new request queues behind the discarded ones. */
	qp.state = IB_QPS_RTS;
	add(&sends[3].sqe, false);
	finish(&sends[2].sqe, 4, IB_WC_SUCCESS, true);
	finish(&sends[3].sqe, 7, IB_WC_SUCCESS, true);
	assert(cq.count == 2);
	finish(&reads[0].sqe, 3, IB_WC_WR_FLUSH_ERR, true);
	expect(ids, st, 3);
	assert(qp.errors_queued == 1 && !qp.sq_flushing);
	assert(list_empty(&qp.sq_order) && !qp.sendq_count);
	assert(!reads[0].refs && !sends[2].refs && !sends[3].refs);
	/*
	 * A post that took its slot before the QP went to RESET is not
	 * numbered: no PSN, no place in posting order.
	 */
	qp.state = IB_QPS_RESET;
	{
		u32 psn = 0;
		u32 next = qp.send_psn;

		assert(tbv_qp_sq_add_locked(&qp, &sends[4].sqe, false,
					    &psn) == -EINVAL);
		assert(!psn && qp.send_psn == next);
		assert(list_empty(&sends[4].sqe.node));
	}
}

/* Queues @read as tbv_qp_queue_read() does: numbered, then pending. */
static u32 add_read(struct tbv_read_ctx *read)
{
	read->psn = add(&read->sqe, true);
	list_add_tail(&read->node, &qp.pending_reads);
	return read->psn;
}

/*
 * A post that failed leaves order without a WC, gives its slot and PSN
 * back and frees the later ones; only the last request on its queue and
 * in PSN order can.
 */
static void test_cancel(void)
{
	static const u64 ids[] = { 1, 3 };
	static const enum ib_wc_status ok[2];
	bool put;

	reset();
	add(&sends[0].sqe, false);
	add_read(&reads[0]);
	add_read(&reads[1]);
	/* Not the last PSN or on its queue: it cannot give its PSN back. */
	assert(!tbv_qp_unpost_read(&qp, &reads[0]));
	assert(!tbv_qp_can_unpost_locked(&qp, &qp.pending_reads,
					 &reads[0].node, 101));
	assert(tbv_qp_can_unpost_locked(&qp, &qp.pending_reads,
					 &reads[1].node, 102));
	finish(&reads[0].sqe, 3, IB_WC_SUCCESS, true);
	finish(&sends[0].sqe, 1, IB_WC_SUCCESS, true);
	assert(cq.count == 2 && qp.sendq_count == 1);
	reads[1].dispatched = true;
	qp.reads_inflight = 1;
	assert(tbv_qp_unpost_read(&qp, &reads[1]));
	expect(ids, ok, 2);
	assert(qp.send_psn == 102 && !qp.sendq_count && !qp.reads_inflight);
	assert(!reads[1].refs && list_empty(&reads[1].node));
	assert(list_empty(&qp.sq_order));
	/* Cancelling twice puts once. */
	tbv_qp_sq_cancel_locked(&qp, &reads[1].sqe, &put);
	assert(!put);
}

/*
 * The race of the fix4 review: a flush moves pending_reads to its own list
 * under the lock, and then the poster whose first dispatch of the last
 * READ failed tries to unpost it. The flush owns it now: the unpost must
 * leave it on the flush's list, in posting order and holding its PSN,
 * slot and references, for the flush to finish and report it.
 */
static void test_unpost_after_flush(void)
{
	struct list_head flush;

	reset();
	INIT_LIST_HEAD(&flush);
	add_read(&reads[0]);
	add_read(&reads[1]);
	reads[1].dispatched = true;
	qp.reads_inflight = 1;
	tbv_qp_flush_reads(&qp, &flush);
	assert(!tbv_qp_unpost_read(&qp, &reads[1]));
	assert(flush.next == &reads[0].node && flush.prev == &reads[1].node);
	assert(reads[1].node.next == &flush);
	assert(reads[1].refs == 1 && reads[1].sq_counted);
	assert(qp.send_psn == 102 && qp.sendq_count == 2);
	assert(qp.sq_order.prev == &reads[1].sqe.node);
	/* The flush finishes both, in order, as tbv_qp_flush_error() does. */
	list_del_init(&reads[0].node);
	finish(&reads[0].sqe, 1, IB_WC_WR_FLUSH_ERR, true);
	list_del_init(&reads[1].node);
	finish(&reads[1].sqe, 2, IB_WC_WR_FLUSH_ERR, false);
	assert(cq.count == 2 && !qp.sendq_count && list_empty(&flush));
	assert(!reads[0].refs && !reads[1].refs);
}

/*
 * A request finished while another caller reports (its push): that caller
 * reports it too, in order, and the nested finish returns at once.
 */
static void test_concurrent_finish(void)
{
	reset();
	add(&sends[0].sqe, false);
	add(&reads[0].sqe, true);
	nested_qp = &qp;
	nested_entry = &reads[0].sqe;
	finish(&sends[0].sqe, 1, IB_WC_SUCCESS, true);
	assert(cq.count == 2 && cq.wc[0].wr_id == 1 && cq.wc[1].wr_id == 99);
	assert(list_empty(&qp.sq_order) && !qp.sq_releasing);
}

/* A request outside posting order is reported at once. */
static void test_unordered(void)
{
	reset();
	add(&sends[0].sqe, false);
	finish(&sends[1].sqe, 7, IB_WC_SUCCESS, true);
	assert(cq.count == 1 && cq.wc[0].wr_id == 7);
}

/*
 * The ENOMEM of 26a11c0 (ib_write_bw, tx_depth 128): a slot given back only
 * after its WC was in the CQ, so a poster that polled the WC and posted
 * at once found every slot taken. Every request signaled, and one in four
 * as with CQ moderation, finishing in order and out of it.
 */
static void test_slot_free_when_polled(void)
{
	for (int every = 1; every <= 4; every *= 4) {
		reset();
		for (int i = 0; i < 8; i++)
			add(&sends[i].sqe, false);
		poller_qp = &qp;
		poller_posted = 8;
		finish(&sends[1].sqe, 1, IB_WC_SUCCESS, (1 % every) == every - 1);
		for (int i = 0; i < 8; i++)
			if (i != 1)
				finish(&sends[i].sqe, i, IB_WC_SUCCESS,
				       (i % every) == every - 1);
		poller_qp = NULL;
		assert(cq.count == 8 / every && !qp.sendq_count);
	}
}

/*
 * A QP created with sq_sig_type IB_SIGNAL_ALL_WR reports a WC for every
 * send WR, IB_SEND_SIGNALED or not (ucmatose's server waited forever in
 * "completing sends"); an IB_SIGNAL_REQ_WR QP only for those that ask,
 * and for a failure. Posted as tbv_post_*() set ctx->signaled.
 */
static void test_sig_all(void)
{
	static const unsigned int flags[] = { 0, IB_SEND_SIGNALED,
					      IB_SEND_FENCE, 0 };
	static const enum ib_wc_status ok[4];
	static const u64 all[] = { 0, 1, 2, 3 };
	static const u64 req[] = { 1, 3 };

	for (int sig = IB_SIGNAL_ALL_WR; sig <= IB_SIGNAL_REQ_WR; sig++) {
		reset();
		qp.init_attr.sq_sig_type = sig;
		for (int i = 0; i < 4; i++)
			add(&sends[i].sqe, false);
		for (int i = 3; i >= 0; i--) {
			struct ib_send_wr wr = { .wr_id = i,
						 .send_flags = flags[i] };

			finish(&sends[i].sqe, i, i == 3 && sig ==
			       IB_SIGNAL_REQ_WR ? IB_WC_RETRY_EXC_ERR :
			       IB_WC_SUCCESS,
			       tbv_qp_send_wr_signaled(&qp, &wr));
		}
		if (sig == IB_SIGNAL_ALL_WR) {
			expect(all, ok, 4);
		} else {
			assert(cq.count == 2 && cq.wc[0].wr_id == req[0] &&
			       cq.wc[1].wr_id == req[1] &&
			       cq.wc[0].status == IB_WC_SUCCESS &&
			       cq.wc[1].status == IB_WC_RETRY_EXC_ERR);
		}
		assert(list_empty(&qp.sq_order) && !qp.sendq_count);
	}
}

int main(void)
{
	test_sig_all();
	test_pipe_order();
	test_slot_held_until_report();
	test_unsignaled_gates();
	test_error_flushes_later();
	test_reset_discards();
	test_cancel();
	test_unpost_after_flush();
	test_concurrent_finish();
	test_unordered();
	test_slot_free_when_polled();
	puts("sq-order smoke passed");
	return 0;
}
'''
run_c('sq-order', shim + body + test)
