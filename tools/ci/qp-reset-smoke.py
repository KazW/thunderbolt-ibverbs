#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0
"""Run the production QP reset and error generation code through a re-use cycle."""
from smoke_support import ROOT, functions, run_c

ibdev = (ROOT / 'kernel/ibdev.c').read_text()
body = functions(ibdev, ('tbv_psn_next', 'tbv_qp_reset_gen',
                         'tbv_qp_takes_posts_locked', 'tbv_qp_mark_error_gen',
                         'tbv_qp_mark_error', 'tbv_qp_error_work',
                         'tbv_qp_queue_error_gen', 'tbv_qp_queue_recv_flush',
                         'tbv_qp_sq_add_locked',
                         'tbv_qp_queue_read', 'tbv_qp_sq_discard_locked',
                         'tbv_qp_pace_init_locked',
                         'tbv_qp_reset_locked', 'tbv_rx_reorder_free_msg',
                         'tbv_qp_flush_reorder', 'tbv_qp_flush_active_rx',
                         'tbv_qp_flush_recv_wqes', 'tbv_qp_flush_recv_half',
                         'tbv_qp_flush_error',
                         'tbv_qp_reset_finish'))
shim = r'''
#include <assert.h>
#include <errno.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
typedef uint16_t u16;
typedef uint32_t u32;
typedef uint64_t u64;
#define TBV_PSN_MASK 0x00ffffffu
#define TBV_ACK_HISTORY_SIZE 8
#define TBV_REACK_SLOTS 4
#define TBV_PACE_INIT_WINDOW 256u
#define TBV_PACE_MAX_WINDOW 1024u
#define READ_ONCE(x) (x)
#define WRITE_ONCE(x, v) ((x) = (v))
#define lockdep_assert_held(l) ((void)(l))
#define container_of(p,t,m) ((t *)((char *)(p) - offsetof(t,m)))
#define spin_lock_irqsave(l,f) ((f) = 0, (void)(l))
#define spin_unlock_irqrestore(l,f) ((void)(l), (void)(f))
#define pr_warn_ratelimited(...) ((void)0)
#define kfree free
struct mutex { int held; };
/* One thread: a lock already held would never be taken. */
static void mutex_lock(struct mutex *m) { assert(!m->held); m->held = 1; }
static void mutex_unlock(struct mutex *m) { assert(m->held); m->held = 0; }
typedef struct { int counter; } atomic_t;
typedef struct { long counter; } atomic64_t;
static void atomic_sub(int i, atomic_t *v) { v->counter -= i; }
static void atomic_dec(atomic_t *v) { v->counter--; }
static void atomic64_add(long i, atomic64_t *v) { v->counter += i; }
struct list_head { struct list_head *next, *prev; };
struct hlist_node { int hashed; };
static void hash_del(struct hlist_node *n) { n->hashed = 0; }
static void INIT_LIST_HEAD(struct list_head *h) { h->next = h->prev = h; }
static bool list_empty(const struct list_head *h) { return h->next == h; }
static void list_add_tail(struct list_head *n, struct list_head *h)
{ n->next = h; n->prev = h->prev; h->prev->next = n; h->prev = n; }
static void list_del(struct list_head *n)
{ n->prev->next = n->next; n->next->prev = n->prev; }
#define list_for_each_entry(pos, h, m) \
	for (pos = container_of((h)->next, typeof(*pos), m); \
	     &pos->m != (h); \
	     pos = container_of(pos->m.next, typeof(*pos), m))
#define list_for_each_entry_safe(pos, n, h, m) \
	for (pos = container_of((h)->next, typeof(*pos), m), \
	     n = container_of(pos->m.next, typeof(*pos), m); \
	     &pos->m != (h); \
	     pos = n, n = container_of(n->m.next, typeof(*n), m))
enum ib_qp_state { IB_QPS_RESET, IB_QPS_INIT, IB_QPS_RTR, IB_QPS_RTS,
		   IB_QPS_ERR = 6 };
enum ib_wc_status { IB_WC_SUCCESS, IB_WC_WR_FLUSH_ERR = 5 };
enum ib_wc_opcode { IB_WC_SEND, IB_WC_RECV = 128 };
struct ib_qp;
struct ib_wc { u64 wr_id; enum ib_wc_status status; enum ib_wc_opcode opcode;
	       struct ib_qp *qp; int port_num; };
struct ib_cq { int unused; };
struct ib_qp { struct ib_cq *recv_cq; u32 qp_num; };
struct ib_qp_attr { enum ib_qp_state qp_state; };
struct tbv_cq { struct ib_cq base; struct ib_wc wc[64]; int count; };
static int tbv_cq_push(struct tbv_cq *cq, const struct ib_wc *wc)
{
	assert(cq->count < 64);
	cq->wc[cq->count++] = *wc;
	return 0;
}
struct work_struct { int pending; };
struct workqueue_struct { int unused; };
static struct workqueue_struct *system_wq;
static bool queue_work(struct workqueue_struct *wq, struct work_struct *w)
{
	if (w->pending)
		return false;
	w->pending = 1;
	return true;
}
static bool cancel_work_sync(struct work_struct *w)
{
	bool was = w->pending;

	w->pending = 0;
	return was;
}
struct tbv_state { atomic_t verbs_recv_wqes; atomic64_t data_rx_pending_discarded;
		   struct workqueue_struct *workqueue; };
struct tbv_recv_wqe { u64 wr_id; u32 length; };
static void tbv_wc_set_recv_wr(struct ib_wc *wc, const struct tbv_recv_wqe *w)
{ wc->wr_id = w->wr_id; }
struct tbv_rx_message { u32 psn, src_qp, received, total_len; u16 frags_received,
			frag_count; struct tbv_recv_wqe wqe; bool active; };
struct tbv_rx_write { struct tbv_recv_wqe imm_wqe; u64 remote_addr; u32 psn,
		      src_qp, received; bool with_imm, active; };
struct tbv_rx_reorder_frag { struct list_head node; };
struct tbv_rx_reorder_msg { struct list_head node; struct hlist_node hnode;
			    struct list_head frags; u32 psn, received,
			    buffered_bytes; u16 frag_count, frags_received;
			    int kind; bool complete; };
struct tbv_ack_history_entry { u32 psn; int status; bool valid; };
struct tbv_sq_entry { struct list_head node; bool is_read, done, report,
		      discard; };
struct tbv_qp {
	struct ib_qp base;
	struct tbv_state *owner;
	int lock;
	struct mutex rx_lock;
	struct mutex flush_mutex;
	int credit_wait;
	int refs;
	struct work_struct error_work;
	struct work_struct recv_flush_work;
	struct ib_qp_attr attr;
	enum ib_qp_state state;
	bool closing;
	u32 reset_gen;
	u32 error_gen;
	u32 recv_flush_gen;
	struct list_head sq_order;
	struct list_head pending_sends;
	struct list_head pending_reads;
	struct list_head pending_read_resps;
	u16 route_dst, route_via;
	u32 route_bw_mbps;
	u32 pace_window, pace_max_window, pace_inflight, pace_acked_frames;
	u64 pace_rtt_us, pace_last_reduce_ns;
	u32 read_resp_window, read_resp_inflight, read_resp_acked_frames;
	u64 read_resp_last_reduce_ns;
	bool sq_flushing;
	u32 send_psn;
	struct tbv_recv_wqe *recvq;
	u32 recvq_size;
	u32 recv_head;
	u32 recv_tail;
	u32 recv_count;
	u64 recv_popped;
	u32 recv_credits_advertised;
	u32 remote_recv_credits;
	u32 early_remote_recv_credit_src_qp;
	bool early_remote_recv_credit_src_known;
	bool dest_qp_known;
	u32 rx_expected_psn;
	struct tbv_rx_message rx_msg;
	struct tbv_rx_write rx_write;
	struct list_head rx_reorder;
	u32 rx_reorder_count;
	u32 rx_reorder_bytes;
	struct tbv_ack_history_entry ack_history[TBV_ACK_HISTORY_SIZE];
	struct { u64 ns; u32 psn; bool first_last; bool second; }
		reack[TBV_REACK_SLOTS];
	bool rx_rnr_active;
	/* Test hooks. */
	int flushes_sq;
	void (*during_flush_sq)(struct tbv_qp *tqp);
};
struct tbv_send_ctx { struct list_head node; bool pace_deferred, pace_charged; };
struct tbv_read_ctx { struct list_head node; struct tbv_sq_entry sqe; int refs;
		      u32 psn; unsigned long queued_jiffies;
		      bool pace_deferred, pace_charged; };
struct tbv_read_resp_ctx { struct list_head node; bool pace_deferred, pace_charged; };
static void tbv_read_ctx_get(struct tbv_read_ctx *r) { r->refs++; }
static bool tbv_qp_get_live(struct tbv_qp *tqp)
{
	if (tqp->closing)
		return false;
	tqp->refs++;
	return true;
}
static void tbv_qp_put(struct tbv_qp *tqp) { assert(tqp->refs-- > 1); }
static void wake_up_all(int *wq) { (void)wq; }
static void tbv_dmabuf_cancel_recv(struct tbv_qp *tqp) { (void)tqp; }
static void tbv_qp_flush_sq(struct tbv_qp *tqp)
{
	tqp->flushes_sq++;
	if (tqp->during_flush_sq) {
		void (*hook)(struct tbv_qp *) = tqp->during_flush_sq;

		tqp->during_flush_sq = NULL;
		hook(tqp);
	}
}
static void tbv_rx_fail_active_send(struct tbv_state *state,
				    struct tbv_qp *tqp, void *rx_path,
				    enum ib_wc_status status)
{
	struct ib_wc wc = { .status = status, .opcode = IB_WC_RECV };

	if (!tqp->rx_msg.active)
		return;
	wc.wr_id = tqp->rx_msg.wqe.wr_id;
	tbv_cq_push(container_of(tqp->base.recv_cq, struct tbv_cq, base), &wc);
	memset(&tqp->rx_msg, 0, sizeof(tqp->rx_msg));
}
static void tbv_qp_flush_error(struct tbv_qp *tqp, u32 gen);
static void tbv_rx_fail_active_write_locked(struct tbv_state *state,
					    struct tbv_qp *tqp, void *rx_path,
					    enum ib_wc_status status)
{
	if (tqp->rx_write.active)
		memset(&tqp->rx_write, 0, sizeof(tqp->rx_write));
}
'''
test = r'''
static struct tbv_cq rcq;
static struct tbv_qp qp;
static struct tbv_recv_wqe rq[8];
static struct tbv_read_ctx reads[4];

static void setup(void)
{
	rcq.count = 0;
	qp = (struct tbv_qp){ .base.recv_cq = &rcq.base, .base.qp_num = 9,
			      .refs = 1, .state = IB_QPS_RESET,
			      .recvq = rq, .recvq_size = 8 };
	memset(rq, 0, sizeof(rq));
	INIT_LIST_HEAD(&qp.sq_order);
	INIT_LIST_HEAD(&qp.pending_sends);
	INIT_LIST_HEAD(&qp.pending_reads);
	INIT_LIST_HEAD(&qp.pending_read_resps);
	INIT_LIST_HEAD(&qp.rx_reorder);
	for (int i = 0; i < 4; i++) {
		reads[i] = (struct tbv_read_ctx){ .refs = 1 };
		INIT_LIST_HEAD(&reads[i].node);
		INIT_LIST_HEAD(&reads[i].sqe.node);
	}
}

/* Moves to @state as tbv_modify_qp() does in its hold of the lock. */
static void modify(enum ib_qp_state state)
{
	bool reset = qp.state != IB_QPS_RESET && state == IB_QPS_RESET;
	bool flush = qp.state != IB_QPS_ERR && state == IB_QPS_ERR;
	u32 gen;

	qp.state = state;
	qp.attr.qp_state = state;
	if (reset)
		tbv_qp_reset_locked(&qp);
	gen = qp.reset_gen;
	if (flush)
		tbv_qp_flush_error(&qp, gen);
	if (reset)
		tbv_qp_reset_finish(&qp, gen);
}

static void post_recv(u64 wr_id)
{
	qp.recvq[qp.recv_tail] = (struct tbv_recv_wqe){ .wr_id = wr_id };
	qp.recv_tail = (qp.recv_tail + 1) % qp.recvq_size;
	qp.recv_count++;
}

/* RX state a message in progress, out of order ones and ACKs leave. */
static void dirty_rx(u32 psn)
{
	struct tbv_rx_reorder_msg *msg = calloc(1, sizeof(*msg));

	INIT_LIST_HEAD(&msg->frags);
	msg->psn = psn + 2;
	msg->hnode.hashed = 1;
	list_add_tail(&msg->node, &qp.rx_reorder);
	qp.rx_reorder_count = 1;
	qp.rx_reorder_bytes = 4096;
	qp.rx_msg = (struct tbv_rx_message){ .active = true, .psn = psn,
					     .wqe.wr_id = 77 };
	qp.rx_write = (struct tbv_rx_write){ .active = true, .psn = psn + 1 };
	qp.ack_history[psn % TBV_ACK_HISTORY_SIZE] =
		(struct tbv_ack_history_entry){ .psn = psn, .valid = true };
	qp.reack[psn % TBV_REACK_SLOTS].ns = 1;
	qp.reack[psn % TBV_REACK_SLOTS].psn = psn;
	qp.rx_rnr_active = true;
}

/* Receive credits both ways, and the peer early ones came from. */
static void dirty_credits(void)
{
	qp.recv_credits_advertised = 2;
	qp.remote_recv_credits = 5;
	qp.early_remote_recv_credit_src_known = true;
	qp.early_remote_recv_credit_src_qp = 3;
}

static void connect(u32 sq_psn)
{
	modify(IB_QPS_INIT);
	modify(IB_QPS_RTR);
	qp.dest_qp_known = true;
	modify(IB_QPS_RTS);
	qp.send_psn = sq_psn;
}

static void assert_clean(void)
{
	static const struct tbv_ack_history_entry none[TBV_ACK_HISTORY_SIZE];
	static const typeof(qp.reack) no_reack;

	assert(!qp.recv_count && !qp.recv_head && !qp.recv_tail);
	for (u32 i = 0; i < qp.recvq_size; i++)
		assert(!qp.recvq[i].wr_id);
	assert(!qp.rx_msg.active && !qp.rx_write.active);
	assert(list_empty(&qp.rx_reorder) && !qp.rx_reorder_count &&
	       !qp.rx_reorder_bytes);
	assert(!memcmp(qp.ack_history, none, sizeof(none)));
	assert(!memcmp(qp.reack, no_reack, sizeof(no_reack)));
	assert(!qp.rx_rnr_active);
	assert(!qp.recv_credits_advertised && !qp.remote_recv_credits);
	assert(!qp.early_remote_recv_credit_src_known);
	assert(!qp.dest_qp_known && !qp.sq_flushing);
	assert(!qp.error_work.pending && qp.refs == 1);
	assert(!qp.flush_mutex.held && !qp.rx_lock.held);
}

/*
 * ERR -> RESET -> INIT -> RTR -> RTS: the QP used again has none of what
 * it held before the reset, takes no WC for it, and errors decided before
 * the reset do nothing to it, whether they arrive as a mark, a queued
 * work, a work that already ran its queue step, or a flush.
 */
static void test_reuse_cycle(void)
{
	u32 old;
	u32 psn;

	setup();
	connect(100);
	post_recv(1);
	post_recv(2);
	dirty_rx(40);
	dirty_credits();
	old = tbv_qp_reset_gen(&qp);
	/* An error decided now; its work is still queued at the reset. */
	tbv_qp_queue_error_gen(&qp, old);
	assert(qp.error_work.pending && qp.refs == 2);
	assert(tbv_qp_mark_error(&qp));
	assert(qp.state == IB_QPS_ERR);
	/* ERR flushes the RQ and the active SEND with FLUSH_ERR WCs. */
	assert(rcq.count == 3 && !qp.recv_count);
	rcq.count = 0;
	post_recv(3);
	dirty_rx(50);
	dirty_credits();
	modify(IB_QPS_RESET);
	assert(qp.reset_gen == old + 1);
	assert(rcq.count == 0);
	assert_clean();
	connect(500);
	post_recv(11);
	post_recv(12);
	qp.remote_recv_credits = 2;
	/* Stale decisions: none moves, flushes or queues. */
	assert(!tbv_qp_mark_error_gen(&qp, old));
	tbv_qp_queue_error_gen(&qp, old);
	assert(!qp.error_work.pending && qp.refs == 1);
	qp.refs++;
	qp.error_gen = old;
	tbv_qp_error_work(&qp.error_work);
	tbv_qp_flush_error(&qp, old);
	assert(qp.state == IB_QPS_RTS && qp.recv_count == 2);
	assert(qp.remote_recv_credits == 2 && rcq.count == 0);
	assert(qp.refs == 1);
	/* The QP used again numbers from its new SQ PSN. */
	assert(!tbv_qp_sq_add_locked(&qp, &reads[0].sqe, true, &psn));
	assert(psn == 500 && qp.send_psn == 501 && !reads[0].sqe.discard);
	/* An error of the new generation still works. */
	tbv_qp_queue_error_gen(&qp, tbv_qp_reset_gen(&qp));
	assert(qp.error_work.pending);
	qp.error_work.pending = 0;
	tbv_qp_error_work(&qp.error_work);
	assert(qp.state == IB_QPS_ERR && rcq.count == 2 && !qp.recv_count);
}

/*
 * A flush to ERR still running when the QP is reset (another CPU): the
 * reset waits for it on flush_mutex, and from the reset on the flush
 * touches nothing, so nothing the QP is given after it is flushed.
 */
static void reset_during_flush(struct tbv_qp *tqp)
{
	assert(tqp->flush_mutex.held);
	tqp->state = IB_QPS_RESET;
	tbv_qp_reset_locked(tqp);
	/* What the flush must leave alone: as if given after the reset. */
	post_recv(21);
	dirty_rx(60);
}

static void test_reset_during_flush(void)
{
	u32 gen;

	setup();
	connect(100);
	post_recv(1);
	gen = tbv_qp_reset_gen(&qp);
	qp.during_flush_sq = reset_during_flush;
	assert(tbv_qp_mark_error_gen(&qp, gen));
	assert(qp.flushes_sq == 1 && rcq.count == 0);
	assert(qp.recv_count == 1 && qp.rx_msg.active && qp.rx_write.active);
	assert(!list_empty(&qp.rx_reorder));
	/* The reset's own call goes on once the flush let go. */
	assert(!qp.flush_mutex.held);
	tbv_qp_reset_finish(&qp, tbv_qp_reset_gen(&qp));
	assert(rcq.count == 0);
	qp.recv_count = 0;
	qp.recv_tail = 0;
	memset(rq, 0, sizeof(rq));
	assert_clean();
}

/*
 * A post that took its send queue slot before the QP left RTS, and
 * numbers it after: refused in the numbering hold, with no PSN taken, no
 * entry in posting order and no reference, in RESET, in ERR and closing.
 */
static void test_post_racing_reset(void)
{
	u32 psn = 0;

	setup();
	connect(100);
	modify(IB_QPS_RESET);
	assert(tbv_qp_queue_read(&qp, &reads[0]) == -EINVAL);
	assert(qp.send_psn == 100 && list_empty(&qp.sq_order));
	assert(list_empty(&qp.pending_reads) && reads[0].refs == 1);
	assert(tbv_qp_sq_add_locked(&qp, &reads[1].sqe, true, &psn) ==
	       -EINVAL);
	assert(!psn && list_empty(&reads[1].sqe.node));
	connect(200);
	assert(!tbv_qp_queue_read(&qp, &reads[0]));
	assert(reads[0].psn == 200 && reads[0].refs == 2);
	modify(IB_QPS_ERR);
	assert(tbv_qp_queue_read(&qp, &reads[1]) == -EINVAL);
	assert(qp.send_psn == 201 && reads[1].refs == 1);
	setup();
	connect(300);
	qp.closing = true;
	assert(tbv_qp_queue_read(&qp, &reads[2]) == -EINVAL);
	assert(qp.send_psn == 300 && list_empty(&qp.sq_order));
}

/*
 * Two resets at once (a caller's error): A's modify_qp(RESET) has run
 * tbv_qp_reset_locked() but not tbv_qp_reset_finish() when B resets the
 * QP again, finishes, and uses it in the newer generation. A's finish,
 * late, must leave that generation alone: no send queue flush, and RX's
 * message, out-of-order ones and ACK history kept. B's finish already
 * cleared what A's reset left.
 */
static void test_late_finish_newer_gen(void)
{
	u32 a_gen;

	setup();
	connect(100);
	post_recv(1);
	dirty_rx(40);
	/* A: tbv_qp_reset_locked() under the lock, its finish not yet. */
	qp.state = IB_QPS_RESET;
	tbv_qp_reset_locked(&qp);
	a_gen = tbv_qp_reset_gen(&qp);
	/* B: INIT, then a reset of its own, finished; then used again. */
	modify(IB_QPS_INIT);
	modify(IB_QPS_RESET);
	assert(tbv_qp_reset_gen(&qp) == a_gen + 1);
	assert(qp.flushes_sq == 1);
	assert_clean();
	connect(500);
	post_recv(11);
	dirty_rx(70);
	/* A's finish, late. */
	tbv_qp_reset_finish(&qp, a_gen);
	assert(qp.flushes_sq == 1 && rcq.count == 0);
	assert(qp.state == IB_QPS_RTS && qp.recv_count == 1);
	assert(qp.rx_msg.active && qp.rx_msg.psn == 70 && qp.rx_write.active);
	assert(!list_empty(&qp.rx_reorder) && qp.rx_reorder_count == 1);
	assert(qp.ack_history[70 % TBV_ACK_HISTORY_SIZE].valid);
	assert(qp.reack[70 % TBV_REACK_SLOTS].psn == 70 && qp.rx_rnr_active);
	assert(!qp.flush_mutex.held && !qp.rx_lock.held && qp.refs == 1);
	/* The current generation's reset still clears everything. */
	modify(IB_QPS_RESET);
	assert(qp.flushes_sq == 2);
	assert_clean();
}

int main(void)
{
	test_reuse_cycle();
	test_reset_during_flush();
	test_late_finish_newer_gen();
	test_post_racing_reset();
	puts("qp-reset smoke passed");
	return 0;
}
'''
run_c('qp-reset', shim + body + test)
