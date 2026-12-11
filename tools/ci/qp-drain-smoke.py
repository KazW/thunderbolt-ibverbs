#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0
"""Run the production post-in-ERR path the way ib_drain_sq() uses it."""
from smoke_support import ROOT, functions, run_c

ibdev = (ROOT / 'kernel/ibdev.c').read_text()
body = functions(ibdev, ('tbv_psn_next', 'tbv_qp_release_sendq_counted_locked',
                         'tbv_sq_entry_put', 'tbv_sq_entry_counted',
                         'tbv_qp_takes_posts_locked', 'tbv_qp_sq_add_locked',
                         'tbv_qp_sq_release', 'tbv_qp_sq_finish',
                         'tbv_wr_wc_opcode', 'tbv_post_send_flushed'))
shim = r'''
#include <assert.h>
#include <errno.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
typedef uint32_t u32;
typedef uint64_t u64;
#define TBV_PSN_MASK 0x00ffffffu
#define GFP_KERNEL 0
#define lockdep_assert_held(l) ((void)(l))
#define READ_ONCE(x) (x)
#define container_of(p,t,m) ((t *)((char *)(p) - offsetof(t,m)))
#define spin_lock_irqsave(l,f) ((f) = 0, (void)(l))
#define spin_unlock_irqrestore(l,f) ((void)(l), (void)(f))
#define spin_lock_init(l) ((void)(l))
#define WARN_ON_ONCE(c) (c)
struct list_head { struct list_head *next, *prev; };
static void INIT_LIST_HEAD(struct list_head *h) { h->next = h->prev = h; }
static bool list_empty(const struct list_head *h) { return h->next == h; }
static void list_add_tail(struct list_head *n, struct list_head *h)
{ n->next = h; n->prev = h->prev; h->prev->next = n; h->prev = n; }
static void list_del_init(struct list_head *n)
{ n->prev->next = n->next; n->next->prev = n->prev; INIT_LIST_HEAD(n); }
#define list_first_entry_or_null(h, t, m) \
	(list_empty(h) ? NULL : container_of((h)->next, t, m))
typedef struct { long counter; } atomic64_t;
static void atomic64_inc(atomic64_t *v) { v->counter++; }
static void atomic64_dec(atomic64_t *v) { v->counter--; }
typedef struct { int refs; } refcount_t;
static void refcount_set(refcount_t *r, int n) { r->refs = n; }
static void *kzalloc(size_t n, int flags) { (void)flags; return calloc(1, n); }
enum ib_qp_state { IB_QPS_RESET, IB_QPS_INIT, IB_QPS_RTR, IB_QPS_RTS,
		   IB_QPS_ERR = 6 };
enum ib_qp_type { IB_QPT_GSI = 1, IB_QPT_RC = 2 };
enum ib_wc_status { IB_WC_SUCCESS, IB_WC_WR_FLUSH_ERR = 5 };
enum ib_wc_opcode {
	IB_WC_SEND, IB_WC_RDMA_WRITE, IB_WC_RDMA_READ,
	IB_WC_REG_MR, IB_WC_LOCAL_INV,
};
enum ib_wr_opcode {
	IB_WR_RDMA_WRITE, IB_WR_RDMA_WRITE_WITH_IMM, IB_WR_SEND,
	IB_WR_RDMA_READ = 4, IB_WR_LOCAL_INV, IB_WR_REG_MR,
};
struct ib_send_wr { u64 wr_id; enum ib_wr_opcode opcode; };
struct ib_qp;
struct ib_wc { u64 wr_id; enum ib_wc_status status; enum ib_wc_opcode opcode;
	       u32 byte_len; struct ib_qp *qp; int port_num; };
struct ib_cq { int unused; };
struct ib_qp { struct ib_cq *send_cq; };
struct tbv_cq { struct ib_cq base; struct ib_wc wc[64]; int count; };
struct tbv_sq_entry {
	struct list_head node;
	struct ib_wc wc;
	bool is_read;
	bool done;
	bool report;
	bool discard;
};
struct tbv_state { atomic64_t data_wr_live, data_wr_flushed_post; };
struct tbv_qp {
	struct ib_qp base;
	struct tbv_state *owner;
	enum ib_qp_type type;
	int lock;
	enum ib_qp_state state;
	struct { struct { u32 max_send_wr; } cap; } init_attr;
	u32 sendq_count;
	u32 send_psn;
	struct list_head sq_order;
	bool sq_releasing;
	bool sq_flushing;
	bool closing;
	u32 reset_gen;
	int errors_queued;
	int refs;
};
struct tbv_send_ctx {
	struct list_head node;
	struct tbv_sq_entry sqe;
	struct list_head retry_node;
	struct list_head hold_node;
	struct tbv_qp *tqp;
	refcount_t refs;
	int lock;
	u64 wr_id;
	enum ib_wc_opcode wc_opcode;
	bool completed;
	bool sq_counted;
};
struct tbv_read_ctx { struct tbv_sq_entry sqe; bool sq_counted; };
static bool tbv_qp_get_live(struct tbv_qp *tqp)
{
	if (tqp->closing)
		return false;
	tqp->refs++;
	return true;
}
static void tbv_qp_put(struct tbv_qp *tqp) { assert(tqp->refs-- > 0); }
static void tbv_send_ctx_put(struct tbv_send_ctx *s)
{
	assert(s->refs.refs > 0);
	if (--s->refs.refs)
		return;
	atomic64_dec(&s->tqp->owner->data_wr_live);
	tbv_qp_put(s->tqp);
	free(s);
}
static void tbv_read_ctx_put(struct tbv_read_ctx *r) { (void)r; assert(0); }
static void tbv_qp_queue_error_gen(struct tbv_qp *tqp, u32 gen)
{
	assert(gen == tqp->reset_gen);
	tqp->errors_queued++;
}
static int tbv_cq_push(struct tbv_cq *cq, const struct ib_wc *wc)
{
	assert(cq->count < 64);
	cq->wc[cq->count++] = *wc;
	return 0;
}
'''
test = r'''
static struct tbv_cq cq;
static struct tbv_state state;
static struct tbv_qp qp;
static struct tbv_send_ctx sends[4];

static void reset(void)
{
	cq.count = 0;
	qp = (struct tbv_qp){ .base.send_cq = &cq.base, .owner = &state,
			      .type = IB_QPT_RC, .state = IB_QPS_RTS,
			      .init_attr.cap.max_send_wr = 4 };
	INIT_LIST_HEAD(&qp.sq_order);
	for (int i = 0; i < 4; i++) {
		sends[i] = (struct tbv_send_ctx){ .refs = { 2 }, .tqp = &qp };
		INIT_LIST_HEAD(&sends[i].sqe.node);
	}
}

/* A request posted while the QP runs, as tbv_post_send_one() numbers it. */
static void post(int i)
{
	u32 psn;

	qp.sendq_count++;
	sends[i].sq_counted = true;
	assert(!tbv_qp_sq_add_locked(&qp, &sends[i].sqe, false, &psn));
}

static void finish(int i, enum ib_wc_status status)
{
	struct ib_wc wc = { .wr_id = (u64)i, .status = status };

	tbv_qp_sq_finish(&qp, &sends[i].sqe, &wc, true);
}

int main(void)
{
	struct ib_send_wr marker = { .wr_id = 77, .opcode = IB_WR_RDMA_WRITE };

	/* Running: a post is not a flush one. */
	reset();
	assert(tbv_post_send_flushed(&qp, &marker) == -EINVAL);
	assert(qp.refs == 0 && !state.data_wr_live.counter);

	/* ib_drain_sq(): ERR, then a marker behind two unfinished sends. */
	reset();
	post(0);
	post(1);
	qp.state = IB_QPS_ERR;
	assert(tbv_post_send_flushed(&qp, &marker) == 0);
	assert(cq.count == 0 && qp.sendq_count == 3);
	finish(1, IB_WC_WR_FLUSH_ERR);
	assert(cq.count == 0);
	finish(0, IB_WC_WR_FLUSH_ERR);
	assert(cq.count == 3);
	assert(cq.wc[0].wr_id == 0 && cq.wc[1].wr_id == 1);
	assert(cq.wc[2].wr_id == 77 &&
	       cq.wc[2].status == IB_WC_WR_FLUSH_ERR &&
	       cq.wc[2].opcode == IB_WC_RDMA_WRITE);
	assert(qp.sendq_count == 0 && qp.refs == 0 &&
	       !state.data_wr_live.counter);
	assert(state.data_wr_flushed_post.counter == 1);
	assert(qp.errors_queued == 0);

	/* The send queue size still holds; with nothing before it, at once. */
	reset();
	qp.init_attr.cap.max_send_wr = 1;
	post(0);
	qp.state = IB_QPS_ERR;
	marker.opcode = IB_WR_RDMA_READ;
	assert(tbv_post_send_flushed(&qp, &marker) == -ENOMEM);
	finish(0, IB_WC_WR_FLUSH_ERR);
	assert(cq.count == 1);
	assert(tbv_post_send_flushed(&qp, &marker) == 0);
	assert(cq.count == 2 && cq.wc[1].wr_id == 77 &&
	       cq.wc[1].opcode == IB_WC_RDMA_READ);
	assert(qp.sendq_count == 0 && qp.refs == 0);

	/* RESET, closing and the GSI QP refuse. */
	reset();
	qp.state = IB_QPS_RESET;
	assert(tbv_post_send_flushed(&qp, &marker) == -EINVAL);
	reset();
	qp.state = IB_QPS_ERR;
	qp.closing = true;
	assert(tbv_post_send_flushed(&qp, &marker) == -EINVAL);
	reset();
	qp.state = IB_QPS_ERR;
	qp.type = IB_QPT_GSI;
	assert(tbv_post_send_flushed(&qp, &marker) == -EINVAL);
	assert(qp.refs == 0 && !state.data_wr_live.counter);

	puts("qp drain: PASS (a post in ERR completes as a flush error after the requests before it; RESET, closing, GSI refuse)");
	return 0;
}
'''
run_c('qp-drain', shim + body + test)
