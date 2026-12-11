#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0
"""Run the production receive queue paths of a QP that goes to ERR."""
from smoke_support import ROOT, declaration, functions, run_c

ibdev = (ROOT / 'kernel/ibdev.c').read_text()
body = declaration(ibdev, r"^enum tbv_recv_pop \{[\s\S]*?^\};") + "\n" + \
    functions(ibdev, ('tbv_qp_reset_gen', 'tbv_wc_set_recv_wr',
                      'tbv_recv_wqe_set_wr', 'tbv_qp_pop_recv',
                      'tbv_rx_fail_active_send', 'tbv_qp_flush_recv_wqes',
                      'tbv_qp_flush_recv_half', 'tbv_qp_flush_error',
                      'tbv_qp_recv_flush_work', 'tbv_qp_queue_recv_flush',
                      'tbv_qp_queue_error_gen', 'tbv_qp_reset_finish',
                      'tbv_post_recv_impl'))
shim = r'''
#include <assert.h>
#include <errno.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
typedef uint32_t u32;
typedef uint64_t u64;
#define READ_ONCE(x) (x)
#define container_of(p,t,m) ((t *)((char *)(p) - offsetof(t,m)))
#define spin_lock_irqsave(l,f) ((f) = 0, (void)(l))
#define spin_unlock_irqrestore(l,f) ((void)(l), (void)(f))
#define lockdep_assert_held(l) ((void)(l))
/* Set while a caller may not sleep (a softirq completion handler). */
static bool atomic_ctx;
struct mutex { int held; };
/* One thread: a lock already held would never be taken. */
static void mutex_lock(struct mutex *m)
{
	assert(!atomic_ctx);
	assert(!m->held);
	m->held = 1;
}
static void mutex_unlock(struct mutex *m) { assert(m->held); m->held = 0; }
typedef struct { int counter; } atomic_t;
static void atomic_dec(atomic_t *v) { v->counter--; }
static void atomic_inc(atomic_t *v) { v->counter++; }
enum ib_qp_state { IB_QPS_RESET, IB_QPS_INIT, IB_QPS_RTR, IB_QPS_RTS,
		   IB_QPS_ERR = 6 };
enum ib_qp_type { IB_QPT_GSI = 1, IB_QPT_RC = 2 };
enum ib_wc_status { IB_WC_SUCCESS, IB_WC_WR_FLUSH_ERR = 5 };
enum ib_wc_opcode { IB_WC_SEND, IB_WC_RECV = 128 };
struct ib_cqe { int unused; };
struct ib_qp;
struct ib_wc { u64 wr_id; struct ib_cqe *wr_cqe; enum ib_wc_status status;
	       enum ib_wc_opcode opcode; struct ib_qp *qp; int port_num; };
struct ib_cq { int unused; };
struct ib_qp { struct ib_cq *recv_cq; void *uobject; };
struct ib_sge { u64 addr; u32 length; u32 lkey; };
struct ib_recv_wr { const struct ib_recv_wr *next; u64 wr_id;
		    struct ib_cqe *wr_cqe; const struct ib_sge *sg_list;
		    int num_sge; };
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
/* Nothing runs a work here but the test: a pending one is taken off. */
static bool cancel_work_sync(struct work_struct *w)
{
	bool pending = w->pending;

	w->pending = 0;
	return pending;
}
struct tbv_cq { struct ib_cq base; struct ib_wc wc[64]; int count; };
static int tbv_cq_push(struct tbv_cq *cq, const struct ib_wc *wc)
{
	assert(cq->count < 64);
	cq->wc[cq->count++] = *wc;
	return 0;
}
struct tbv_path;
struct tbv_state { atomic_t verbs_recv_wqes;
		   struct workqueue_struct *workqueue; };
struct tbv_recv_wqe { u64 wr_id; struct ib_cqe *wr_cqe; u64 addr;
		      u32 length; u32 lkey; bool kernel_cqe; bool kernel_dma; };
static void tbv_wc_set_recv_wr(struct ib_wc *wc,
			       const struct tbv_recv_wqe *wqe);
struct tbv_rx_message { struct tbv_recv_wqe wqe; int status; bool active; };
struct tbv_qp {
	struct ib_qp base;
	struct tbv_state *owner;
	int lock;
	struct mutex rx_lock;
	struct mutex flush_mutex;
	int credit_wait;
	int refs;
	struct work_struct recv_flush_work;
	struct work_struct error_work;
	enum ib_qp_state state;
	enum ib_qp_type type;
	bool closing;
	u32 reset_gen;
	u32 recv_flush_gen;
	u32 error_gen;
	int ack_history[4];
	int reack[4];
	bool rx_rnr_active;
	struct tbv_recv_wqe *recvq;
	u32 recvq_size;
	u32 recv_head;
	u32 recv_tail;
	u32 recv_count;
	u64 recv_popped;
	u32 recv_credits_advertised;
	struct tbv_rx_message rx_msg;
	int flushes_sq;
	int advertised;
	int reorder_drains;
};
static bool tbv_qp_get_live(struct tbv_qp *tqp)
{
	if (tqp->closing)
		return false;
	tqp->refs++;
	return true;
}
static void tbv_qp_put(struct tbv_qp *tqp) { assert(tqp->refs-- > 1); }
static int tbv_validate_recv_sge(struct tbv_qp *tqp, const struct ib_sge *s)
{
	return 0;
}
static bool tbv_qp_accepts_kernel_dma_lkey(const struct tbv_qp *tqp, u32 lkey)
{
	(void)tqp;
	(void)lkey;
	return false;
}
static void tbv_qp_advertise_recv_credits(struct tbv_qp *tqp)
{
	tqp->advertised++;
}
static void tbv_dmabuf_recv_posted(struct tbv_qp *tqp) { (void)tqp; }
static void tbv_rx_drain_reorder_locked(struct tbv_state *state,
					struct tbv_qp *tqp,
					struct tbv_path *rx_path)
{
	assert(tqp->rx_lock.held);
	tqp->reorder_drains++;
}
static void wake_up_all(int *wq) { (void)wq; }
static void tbv_dmabuf_cancel_recv(struct tbv_qp *tqp) { (void)tqp; }
static void tbv_qp_flush_sq(struct tbv_qp *tqp) { tqp->flushes_sq++; }
static void tbv_qp_flush_reorder(struct tbv_qp *tqp)
{
	assert(tqp->rx_lock.held);
}
/* A reset drops the message RX was taking, without a WC. */
static void tbv_qp_flush_active_rx(struct tbv_qp *tqp)
{
	assert(tqp->rx_lock.held);
	memset(&tqp->rx_msg, 0, sizeof(tqp->rx_msg));
}
/* The active SEND's WC, as tbv_rx_finish_send() reports it. */
static void tbv_rx_finish_send(struct tbv_state *state, struct tbv_qp *tqp,
			       struct tbv_path *rx_path)
{
	struct ib_wc wc = { .status = tqp->rx_msg.status,
			    .opcode = IB_WC_RECV };

	assert(tqp->rx_lock.held);
	tbv_wc_set_recv_wr(&wc, &tqp->rx_msg.wqe);
	tbv_cq_push(container_of(tqp->base.recv_cq, struct tbv_cq, base), &wc);
	memset(&tqp->rx_msg, 0, sizeof(tqp->rx_msg));
}
static void tbv_rx_fail_active_write_locked(struct tbv_state *state,
					    struct tbv_qp *tqp,
					    struct tbv_path *rx_path,
					    enum ib_wc_status status)
{
	assert(tqp->rx_lock.held);
}
'''
test = r'''
static struct tbv_cq rcq;
static struct tbv_state state;
static struct tbv_qp qp;
static struct tbv_recv_wqe rq[8];

static void setup(void)
{
	rcq.count = 0;
	state.verbs_recv_wqes.counter = 0;
	/* A user QP: its WCs carry the wr_id (tbv_wc_set_recv_wr()). */
	qp = (struct tbv_qp){ .base.recv_cq = &rcq.base, .owner = &state,
			      .base.uobject = &state,
			      .state = IB_QPS_RTS, .type = IB_QPT_RC,
			      .refs = 1, .recvq = rq, .recvq_size = 8 };
	memset(rq, 0, sizeof(rq));
}

/* What tbv_post_recv_impl() puts in the ring. */
static void post_recv(u64 wr_id)
{
	qp.recvq[qp.recv_tail] = (struct tbv_recv_wqe){ .wr_id = wr_id };
	qp.recv_tail = (qp.recv_tail + 1) % qp.recvq_size;
	qp.recv_count++;
	state.verbs_recv_wqes.counter++;
}

static void assert_wcs(const u64 *ids, int n)
{
	assert(rcq.count == n);
	for (int i = 0; i < n; i++)
		assert(rcq.wc[i].wr_id == ids[i] &&
		       rcq.wc[i].status == IB_WC_WR_FLUSH_ERR);
}

/*
 * A SEND handler takes rx_lock while the QP runs and starts a message on
 * the head WQE; the QP goes to ERR (another CPU) before the handler's next
 * message, whose pop finds ERR and takes nothing. The flush then fails the
 * active receive first, and the queue behind it, in posting order.
 */
static void test_pop_after_err(void)
{
	struct tbv_recv_wqe wqe;
	static const u64 order[] = { 1, 2, 3 };

	setup();
	post_recv(1);
	post_recv(2);
	post_recv(3);
	mutex_lock(&qp.rx_lock);
	assert(tbv_qp_pop_recv(&qp, &qp.rx_msg.wqe) == TBV_RECV_POPPED);
	qp.rx_msg.active = true;
	qp.state = IB_QPS_ERR;
	assert(tbv_qp_pop_recv(&qp, &wqe) == TBV_RECV_QP_ERROR);
	assert(qp.recv_count == 2 && state.verbs_recv_wqes.counter == 2);
	mutex_unlock(&qp.rx_lock);
	tbv_qp_flush_error(&qp, tbv_qp_reset_gen(&qp));
	assert_wcs(order, 3);
	assert(!qp.recv_count && !qp.rx_msg.active);
	assert(!state.verbs_recv_wqes.counter);
}

/*
 * After the flush: ib_drain_rq()'s marker, posted in ERR, stays in the
 * queue for a late handler (validated before ERR) and is flushed.
 */
static void test_marker_not_taken(void)
{
	struct tbv_recv_wqe wqe;
	static const u64 marker[] = { 99 };

	setup();
	qp.state = IB_QPS_ERR;
	tbv_qp_flush_error(&qp, tbv_qp_reset_gen(&qp));
	assert(rcq.count == 0);
	post_recv(99);
	mutex_lock(&qp.rx_lock);
	assert(tbv_qp_pop_recv(&qp, &wqe) == TBV_RECV_QP_ERROR);
	mutex_unlock(&qp.rx_lock);
	assert(qp.recv_count == 1);
	tbv_qp_flush_error(&qp, tbv_qp_reset_gen(&qp));
	assert_wcs(marker, 1);
}

/* Running, a pop takes the head; closing, none. */
static void test_states(void)
{
	struct tbv_recv_wqe wqe;

	setup();
	post_recv(5);
	post_recv(6);
	assert(tbv_qp_pop_recv(&qp, &wqe) == TBV_RECV_POPPED &&
	       wqe.wr_id == 5);
	assert(qp.recv_count == 1 && qp.recv_popped == 1);
	qp.closing = true;
	assert(tbv_qp_pop_recv(&qp, &wqe) == TBV_RECV_QP_ERROR &&
	       qp.recv_count == 1);
	setup();
	assert(tbv_qp_pop_recv(&qp, &wqe) == TBV_RECV_EMPTY);
}

/* ib_post_recv() of one WR, from a context that may not sleep. */
static int post_recv_verbs(u64 wr_id, bool no_sleep)
{
	struct ib_recv_wr wr = { .wr_id = wr_id };
	const struct ib_recv_wr *bad = NULL;
	int ret;

	atomic_ctx = no_sleep;
	ret = tbv_post_recv_impl(&qp.base, &wr, &bad);
	atomic_ctx = false;
	assert(!ret == !bad);
	return ret;
}

static void run_recv_flush_work(void)
{
	assert(qp.recv_flush_work.pending);
	qp.recv_flush_work.pending = 0;
	tbv_qp_recv_flush_work(&qp.recv_flush_work);
}

/*
 * The QP went to ERR asynchronously (the ACK timer, the error work, another
 * thread's modify_qp) and its own flush has not run yet; RX holds a message
 * it started on the head WQE. ib_drain_rq() posts its marker from softirq:
 * the post takes no sleeping lock and reports nothing itself, and the
 * work then reports the active receive, the queue, and the marker last.
 * The QP's own flush after it finds nothing left.
 */
static void test_post_in_err_order(void)
{
	static const u64 order[] = { 1, 2, 99 };

	setup();
	assert(!post_recv_verbs(1, false));
	assert(!post_recv_verbs(2, false));
	assert(qp.advertised == 2 && qp.reorder_drains == 2);
	mutex_lock(&qp.rx_lock);
	assert(tbv_qp_pop_recv(&qp, &qp.rx_msg.wqe) == TBV_RECV_POPPED);
	qp.rx_msg.active = true;
	mutex_unlock(&qp.rx_lock);
	qp.state = IB_QPS_ERR;
	assert(!post_recv_verbs(99, true));
	assert(rcq.count == 0 && qp.recv_count == 2 && qp.refs == 2);
	assert(qp.advertised == 2 && qp.reorder_drains == 2);
	run_recv_flush_work();
	assert_wcs(order, 3);
	assert(qp.refs == 1 && !qp.flush_mutex.held && !qp.rx_lock.held);
	tbv_qp_flush_error(&qp, tbv_qp_reset_gen(&qp));
	assert(rcq.count == 3 && qp.flushes_sq == 1);
}

/*
 * Posts while the work is queued share it and its reference; one queued
 * while it runs (it already took its generation) runs it again.
 */
static void test_post_in_err_coalesce(void)
{
	static const u64 order[] = { 7, 8, 9 };

	setup();
	qp.state = IB_QPS_ERR;
	assert(!post_recv_verbs(7, true));
	assert(!post_recv_verbs(8, true));
	assert(qp.refs == 2 && qp.recv_count == 2);
	run_recv_flush_work();
	assert(rcq.count == 2 && qp.refs == 1);
	assert(!post_recv_verbs(9, true));
	run_recv_flush_work();
	assert_wcs(order, 3);
	assert(qp.refs == 1 && !qp.recv_count);
}

/*
 * A reset before the work runs: it reports nothing for the QP used
 * again (tbv_qp_reset_finish() cancels it; one already running finds the
 * new generation). RESET, closing and the GSI QP in ERR refuse a post.
 */
static void test_post_in_err_reset(void)
{
	setup();
	qp.state = IB_QPS_ERR;
	assert(!post_recv_verbs(4, true));
	qp.reset_gen++;
	run_recv_flush_work();
	assert(rcq.count == 0 && qp.recv_count == 1 && qp.refs == 1);
	setup();
	qp.state = IB_QPS_RESET;
	assert(post_recv_verbs(4, true) == -EINVAL);
	setup();
	qp.state = IB_QPS_ERR;
	qp.closing = true;
	assert(post_recv_verbs(4, true) == -EINVAL);
	setup();
	qp.state = IB_QPS_ERR;
	qp.type = IB_QPT_GSI;
	assert(post_recv_verbs(4, true) == -EINVAL);
	assert(!qp.recv_count && !qp.recv_flush_work.pending && qp.refs == 1);
}

/*
 * What tbv_qp_reset_locked() does under the lock: a new generation, the
 * receive queue emptied without WCs.
 */
static void reset_locked(void)
{
	qp.reset_gen++;
	state.verbs_recv_wqes.counter -= qp.recv_count;
	qp.recv_head = qp.recv_tail = qp.recv_count = 0;
	qp.state = IB_QPS_RESET;
}

/*
 * Two modify_qp calls at once (a caller's error): A's reset has run
 * tbv_qp_reset_locked() but not tbv_qp_reset_finish(), with a receive
 * flush work of the old generation still queued, when B moves the QP on
 * to ERR and ib_drain_rq() posts its marker, which shares that work. A's
 * cancel then must not lose the marker: the work is queued again for the
 * new generation and reports it. One of the old generation alone is
 * canceled and not queued again (test_post_in_err_reset covers its run).
 */
static void test_reset_finish_requeue(void)
{
	static const u64 marker[] = { 99 };

	setup();
	qp.state = IB_QPS_ERR;
	assert(!post_recv_verbs(1, true));
	assert(qp.recv_flush_work.pending && qp.refs == 2);
	reset_locked();
	qp.state = IB_QPS_INIT;
	qp.state = IB_QPS_ERR;
	tbv_qp_flush_error(&qp, tbv_qp_reset_gen(&qp));
	assert(!post_recv_verbs(99, true));
	assert(qp.refs == 2);
	tbv_qp_reset_finish(&qp, tbv_qp_reset_gen(&qp));
	assert(qp.refs == 2 && !qp.flush_mutex.held && !qp.rx_lock.held);
	run_recv_flush_work();
	assert_wcs(marker, 1);
	assert(qp.refs == 1 && !qp.recv_count);

	/* The old generation's alone: canceled, its reference dropped. */
	setup();
	qp.state = IB_QPS_ERR;
	assert(!post_recv_verbs(1, true));
	reset_locked();
	tbv_qp_reset_finish(&qp, tbv_qp_reset_gen(&qp));
	assert(!qp.recv_flush_work.pending && qp.refs == 1 && !rcq.count);

	/*
	 * An error work of the old generation, shared by an error the new
	 * one decided (B moved the QP on to RTS): queued again.
	 */
	setup();
	tbv_qp_queue_error_gen(&qp, tbv_qp_reset_gen(&qp));
	assert(qp.error_work.pending && qp.refs == 2);
	reset_locked();
	qp.state = IB_QPS_RTS;
	tbv_qp_queue_error_gen(&qp, tbv_qp_reset_gen(&qp));
	assert(qp.error_gen == qp.reset_gen && qp.refs == 2);
	tbv_qp_reset_finish(&qp, tbv_qp_reset_gen(&qp));
	assert(qp.error_work.pending && qp.refs == 2);

	/* The old generation's alone: canceled, its reference dropped. */
	setup();
	tbv_qp_queue_error_gen(&qp, tbv_qp_reset_gen(&qp));
	reset_locked();
	tbv_qp_reset_finish(&qp, tbv_qp_reset_gen(&qp));
	assert(!qp.error_work.pending && qp.refs == 1);
}

int main(void)
{
	test_pop_after_err();
	test_marker_not_taken();
	test_states();
	test_post_in_err_order();
	test_post_in_err_coalesce();
	test_post_in_err_reset();
	test_reset_finish_requeue();
	puts("recv drain: PASS (no receive WQE is taken in ERR; a post in ERR sleeps on nothing; the flush reports the active receive, then the queue, in order)");
	return 0;
}
'''
run_c('recv-drain', shim + body + test)
