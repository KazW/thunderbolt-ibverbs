#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0
"""Run the production receive queue paths of a QP that goes to ERR."""
from smoke_support import ROOT, functions, run_c

ibdev = (ROOT / 'kernel/ibdev.c').read_text()
body = functions(ibdev, ('tbv_qp_reset_gen', 'tbv_wc_set_recv_wr',
                         'tbv_qp_pop_recv', 'tbv_rx_fail_active_send',
                         'tbv_qp_flush_recv_wqes', 'tbv_qp_flush_error'))
shim = r'''
#include <assert.h>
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
struct mutex { int held; };
/* One thread: a lock already held would never be taken. */
static void mutex_lock(struct mutex *m) { assert(!m->held); m->held = 1; }
static void mutex_unlock(struct mutex *m) { assert(m->held); m->held = 0; }
typedef struct { int counter; } atomic_t;
static void atomic_dec(atomic_t *v) { v->counter--; }
enum ib_qp_state { IB_QPS_RESET, IB_QPS_INIT, IB_QPS_RTR, IB_QPS_RTS,
		   IB_QPS_ERR = 6 };
enum ib_wc_status { IB_WC_SUCCESS, IB_WC_WR_FLUSH_ERR = 5 };
enum ib_wc_opcode { IB_WC_SEND, IB_WC_RECV = 128 };
struct ib_cqe { int unused; };
struct ib_qp;
struct ib_wc { u64 wr_id; struct ib_cqe *wr_cqe; enum ib_wc_status status;
	       enum ib_wc_opcode opcode; struct ib_qp *qp; int port_num; };
struct ib_cq { int unused; };
struct ib_qp { struct ib_cq *recv_cq; };
struct tbv_cq { struct ib_cq base; struct ib_wc wc[64]; int count; };
static int tbv_cq_push(struct tbv_cq *cq, const struct ib_wc *wc)
{
	assert(cq->count < 64);
	cq->wc[cq->count++] = *wc;
	return 0;
}
struct tbv_path;
struct tbv_state { atomic_t verbs_recv_wqes; };
struct tbv_recv_wqe { u64 wr_id; struct ib_cqe *wr_cqe; u64 addr;
		      u32 length; u32 lkey; bool kernel_cqe; };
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
	enum ib_qp_state state;
	bool closing;
	u32 reset_gen;
	struct tbv_recv_wqe *recvq;
	u32 recvq_size;
	u32 recv_head;
	u32 recv_tail;
	u32 recv_count;
	u64 recv_popped;
	u32 recv_credits_advertised;
	struct tbv_rx_message rx_msg;
	int flushes_sq;
};
static void wake_up_all(int *wq) { (void)wq; }
static void tbv_dmabuf_cancel_recv(struct tbv_qp *tqp) { (void)tqp; }
static void tbv_qp_flush_sq(struct tbv_qp *tqp) { tqp->flushes_sq++; }
static void tbv_qp_flush_reorder(struct tbv_qp *tqp)
{
	assert(tqp->rx_lock.held);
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
	qp = (struct tbv_qp){ .base.recv_cq = &rcq.base, .owner = &state,
			      .state = IB_QPS_RTS, .recvq = rq,
			      .recvq_size = 8 };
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
	assert(tbv_qp_pop_recv(&qp, &qp.rx_msg.wqe));
	qp.rx_msg.active = true;
	qp.state = IB_QPS_ERR;
	assert(!tbv_qp_pop_recv(&qp, &wqe));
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
	assert(!tbv_qp_pop_recv(&qp, &wqe));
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
	assert(tbv_qp_pop_recv(&qp, &wqe) && wqe.wr_id == 5);
	assert(qp.recv_count == 1 && qp.recv_popped == 1);
	qp.closing = true;
	assert(!tbv_qp_pop_recv(&qp, &wqe) && qp.recv_count == 1);
	setup();
	assert(!tbv_qp_pop_recv(&qp, &wqe));
}

int main(void)
{
	test_pop_after_err();
	test_marker_not_taken();
	test_states();
	puts("recv drain: PASS (no receive WQE is taken in ERR; the flush reports the active receive, then the queue, in order)");
	return 0;
}
'''
run_c('recv-drain', shim + body + test)
