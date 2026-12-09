#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0
"""Run the production status of a TX frame a ring stop or flush took back."""
from smoke_support import ROOT, functions, run_c

path = (ROOT / 'kernel/path.c').read_text()
ibdev = (ROOT / 'kernel/ibdev.c').read_text()
body = functions(path, ('tbv_path_tx_cancel_status',)) + "\n" + functions(
    ibdev, ('tbv_qp_resends_after_reset_locked',
            'tbv_qp_reset_loss_status_locked', 'tbv_send_tx_status',
            'tbv_read_tx_done_locked'))
shim = r'''
#include <assert.h>
#include <errno.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
typedef uint8_t u8;
#define READ_ONCE(x) (x)
#define lockdep_assert_held(l) ((void)(l))
#define spin_lock_irqsave(l,f) ((f) = 0, (void)(l))
#define spin_unlock_irqrestore(l,f) ((void)(l), (void)(f))
typedef struct { long counter; } atomic64_t;
static void atomic64_inc(atomic64_t *v) { v->counter++; }
enum ib_qp_state { IB_QPS_RESET, IB_QPS_INIT, IB_QPS_RTR, IB_QPS_RTS,
		   IB_QPS_ERR = 6 };
enum ib_qp_type { IB_QPT_GSI = 1, IB_QPT_RC = 2, IB_QPT_UC = 3 };
struct tbv_rail { bool removing; };
struct tbv_path { bool tx_reset_cancel; struct tbv_rail *rail; };
struct tbv_state { atomic64_t data_wr_reset_resend; };
struct tbv_qp {
	int lock;
	bool closing;
	enum ib_qp_type type;
	enum ib_qp_state state;
	unsigned long timeout;
	struct tbv_state *owner;
};
struct tbv_send_ctx { struct tbv_qp *tqp; bool retryable; };
static unsigned long tbv_qp_tx_timeout_jiffies_locked(struct tbv_qp *tqp)
{
	return tqp->timeout;
}
struct list_head { struct list_head *next, *prev; };
static bool list_empty(const struct list_head *h) { return h->next == h; }
struct tbv_read_ctx {
	struct list_head node;
	unsigned int tx_pending;
	unsigned long queued_jiffies;
	u8 retries;
	bool ready;
	bool dispatched;
	bool resent;
};
static u8 tbv_qp_send_max_retries(const struct tbv_qp *tqp) { return 7; }
static void tbv_qp_resend_read_locked(struct tbv_qp *tqp,
				      struct tbv_read_ctx *read)
{
	read->retries++;
	read->resent = true;
}
static void tbv_qp_schedule_timeout_locked(struct tbv_qp *tqp) { }
static void tbv_qp_schedule_timeout_now_locked(struct tbv_qp *tqp) { }
static unsigned long jiffies = 1;
'''
test = r'''
int main(void)
{
	struct tbv_state state = { 0 };
	struct tbv_qp qp = { .type = IB_QPT_RC, .state = IB_QPS_RTS,
			     .timeout = 10, .owner = &state };
	struct tbv_send_ctx send = { .tqp = &qp, .retryable = true };
	struct tbv_rail rail = { 0 };
	struct tbv_path p = { .rail = &rail };

	/* A ring stop of a live rail: a QP destroy or flush, canceled. */
	assert(tbv_path_tx_cancel_status(&p) == -ECANCELED);
	assert(tbv_send_tx_status(&send, tbv_path_tx_cancel_status(&p)) ==
	       -ECANCELED);

	/* A rail going away loses the frame, as a reset does: sent again. */
	rail.removing = true;
	assert(tbv_path_tx_cancel_status(&p) == -ENETRESET);
	assert(tbv_send_tx_status(&send, tbv_path_tx_cancel_status(&p)) == 0);
	assert(state.data_wr_reset_resend.counter == 1);
	rail.removing = false;
	p.tx_reset_cancel = true;
	assert(tbv_send_tx_status(&send, tbv_path_tx_cancel_status(&p)) == 0);
	assert(state.data_wr_reset_resend.counter == 2);
	p.tx_reset_cancel = false;
	rail.removing = true;

	/* Nothing would send it again: it fails. */
	qp.closing = true;
	assert(tbv_send_tx_status(&send, -ENETRESET) == -ECANCELED);
	qp.closing = false;
	qp.state = IB_QPS_ERR;
	assert(tbv_send_tx_status(&send, -ENETRESET) == -ECANCELED);
	qp.state = IB_QPS_RTS;
	send.retryable = false;
	assert(tbv_send_tx_status(&send, -ENETRESET) == -ECANCELED);
	send.retryable = true;
	assert(state.data_wr_reset_resend.counter == 2);

	/*
	 * A running RC QP without an ACK timeout (no IB_QP_TIMEOUT,
	 * qp_timeout_ms=0) has nothing to send it again: it fails as
	 * retries exhausted, an error its WC moves the QP to ERR for, not
	 * as a flush of a QP in ERR. Closing, reset, in ERR or UC: a flush.
	 */
	qp.timeout = 0;
	assert(tbv_send_tx_status(&send, -ENETRESET) == -ETIMEDOUT);
	qp.closing = true;
	assert(tbv_send_tx_status(&send, -ENETRESET) == -ECANCELED);
	qp.closing = false;
	qp.state = IB_QPS_ERR;
	assert(tbv_send_tx_status(&send, -ENETRESET) == -ECANCELED);
	qp.state = IB_QPS_RESET;
	assert(tbv_send_tx_status(&send, -ENETRESET) == -ECANCELED);
	qp.state = IB_QPS_RTS;
	qp.type = IB_QPT_UC;
	assert(tbv_send_tx_status(&send, -ENETRESET) == -ECANCELED);
	qp.type = IB_QPT_RC;
	assert(state.data_wr_reset_resend.counter == 2);

	/* A READ request frame the same: sent again, or failed so. */
	{
		struct tbv_read_ctx read = { .tx_pending = 1,
					     .dispatched = true };
		struct list_head pending_reads;

		/* Pending, its request dispatched, the only copy lost. */
		pending_reads.next = pending_reads.prev = &read.node;
		read.node.next = read.node.prev = &pending_reads;
		assert(tbv_read_tx_done_locked(&qp, &read, -ENETRESET) ==
		       -ETIMEDOUT && !read.resent);
		read.tx_pending = 1;
		qp.state = IB_QPS_ERR;
		assert(tbv_read_tx_done_locked(&qp, &read, -ENETRESET) ==
		       -ECANCELED);
		read.tx_pending = 1;
		qp.state = IB_QPS_RTS;
		qp.timeout = 10;
		assert(!tbv_read_tx_done_locked(&qp, &read, -ENETRESET) &&
		       read.resent);
		assert(state.data_wr_reset_resend.counter == 3);
	}
	qp.timeout = 10;

	/* A path without a rail (none yet) cancels. */
	p.rail = NULL;
	assert(tbv_path_tx_cancel_status(&p) == -ECANCELED);

	puts("rail removal: PASS (frames of a link going away are sent again; closing, ERR and unretryable flush; a running RC QP without a timeout fails as retries exhausted)");
	return 0;
}
'''
run_c('rail-removal', shim + body + test)
