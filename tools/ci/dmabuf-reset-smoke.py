#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0
"""Run production DMA-BUF send/receive alive, finish, and claim across QP reset/reuse."""
from smoke_support import ROOT, declaration, functions, run_c

ibdev = (ROOT / 'kernel/ibdev.c').read_text()
recv_ctx_decl = declaration(ibdev, r"^struct tbv_dmabuf_recv_ctx \{[\s\S]*?^\};")
body = functions(ibdev, (
    'tbv_psn_next',
    'tbv_wc_set_recv_wr',
    'tbv_qp_reset_gen',
    'tbv_qp_takes_posts_locked',
    'tbv_qp_allows_post',
    'tbv_qp_ack_history_store_locked',
    'tbv_send_is_completed',
    'tbv_dmabuf_send_alive',
    'tbv_dmabuf_send_finish',
    'tbv_dmabuf_recv_alive',
    'tbv_dmabuf_recv_finish',
    'tbv_ibdev_dmabuf_claim',
))

shim = r'''
#include <assert.h>
#include <errno.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "proto/native_data.h"

typedef uint8_t u8;
typedef uint16_t u16;
typedef uint32_t u32;
typedef uint64_t u64;

#define TBV_PSN_MASK 0x00ffffffu
#define TBV_ACK_HISTORY_SIZE 8
#define READ_ONCE(x) (x)
#define lockdep_assert_held(l) ((void)(l))
#define container_of(p,t,m) ((t *)((char *)(p) - offsetof(t,m)))
#define spin_lock_irqsave(l,f) ((f) = 0, (void)(l))
#define spin_unlock_irqrestore(l,f) ((void)(l), (void)(f))
#define cpu_to_be32(x) __builtin_bswap32(x)
#define kfree free

struct mutex { int held; };
static void mutex_lock(struct mutex *m) { assert(!m->held); m->held = 1; }
static void mutex_unlock(struct mutex *m) { assert(m->held); m->held = 0; }

typedef struct { int counter; } atomic_t;
typedef struct { long counter; } atomic64_t;
static void atomic_dec(atomic_t *v) { v->counter--; }
static void atomic64_inc(atomic64_t *v) { v->counter++; }

struct list_head { struct list_head *next, *prev; };
#define LIST_HEAD(n) struct list_head n = { &(n), &(n) }
static void INIT_LIST_HEAD(struct list_head *h) { h->next = h->prev = h; }
static bool list_empty(const struct list_head *h) { return h->next == h; }
static void list_add_tail(struct list_head *n, struct list_head *h)
{ n->next = h; n->prev = h->prev; h->prev->next = n; h->prev = n; }
static void list_del_init(struct list_head *n)
{ n->prev->next = n->next; n->next->prev = n->prev; INIT_LIST_HEAD(n); }
#define list_first_entry(h, t, m) container_of((h)->next, t, m)

enum ib_qp_state { IB_QPS_RESET, IB_QPS_INIT, IB_QPS_RTR, IB_QPS_RTS,
		   IB_QPS_ERR = 6 };
enum ib_wc_status {
	IB_WC_SUCCESS,
	IB_WC_LOC_PROT_ERR = 4,
	IB_WC_WR_FLUSH_ERR = 5,
};
enum ib_wc_opcode {
	IB_WC_SEND,
	IB_WC_RECV = 128,
	IB_WC_RECV_RDMA_WITH_IMM,
};
enum {
	IB_WC_WITH_IMM = 1 << 1,
};

struct ib_cq { int unused; };
struct ib_qp { struct ib_cq *recv_cq, *send_cq; u32 qp_num; };
struct ib_wc {
	u64 wr_id;
	void *wr_cqe;
	enum ib_wc_status status;
	enum ib_wc_opcode opcode;
	struct ib_qp *qp;
	u32 src_qp;
	u32 byte_len;
	int port_num;
	int wc_flags;
	struct { u32 imm_data; } ex;
};

struct tbv_cq {
	struct ib_cq base;
	struct ib_wc wc[16];
	int count;
	int push_ret;
};

static int tbv_cq_push(struct tbv_cq *cq, const struct ib_wc *wc)
{
	if (cq->push_ret)
		return cq->push_ret;
	assert(cq->count < 16);
	cq->wc[cq->count++] = *wc;
	return 0;
}

struct tbv_state {
	atomic_t verbs_recv_wqes;
	atomic64_t data_rx_ack;
};

struct tbv_mr { int refs; };
struct tbv_recv_wqe {
	u64 wr_id;
	void *wr_cqe;
	u64 addr;
	u32 length;
	u32 lkey;
	bool kernel_cqe;
};
struct tbv_ack_history_entry { u32 psn; int status; bool valid; bool congested; };

struct tbv_qp {
	struct ib_qp base;
	struct tbv_state *owner;
	int lock;
	struct mutex rx_lock;
	struct mutex ack_lock;
	enum ib_qp_state state;
	bool closing;
	u32 reset_gen;
	struct list_head pending_sends;
	struct tbv_recv_wqe *recvq;
	u32 recvq_size, recv_head, recv_tail, recv_count;
	u64 recv_popped;
	u32 recv_credits_advertised;
	u32 rx_expected_psn;
	struct tbv_ack_history_entry ack_history[TBV_ACK_HISTORY_SIZE];
	int errors_queued;
	u32 last_error_gen;
	int refs;
};

struct tbv_send_ctx {
	struct list_head node;
	struct tbv_qp *tqp;
	int lock;
	u32 psn;
	u32 gen;
	int completion_status;
	bool completed;
	int completions;
	int tx_done_calls;
	int refs;
};

struct tbv_dmabuf_buffer {
	void *mr;
	void *host_mr;
	void *owner;
	void *context;
	u64 offset;
	int (*copy)(void *, u32, void *, u32, bool);
	bool (*alive)(void *);
	int (*finish)(void *, int);
};

static void tbv_qp_put(struct tbv_qp *q) { assert(q->refs-- > 0); }
static void tbv_mr_put(struct tbv_mr *m) { if (m) assert(m->refs-- > 0); }
static void tbv_send_ctx_put(struct tbv_send_ctx *s) { assert(s->refs-- > 0); }

static void tbv_qp_complete_send_ordered(struct tbv_qp *tqp, u32 psn, int status,
					 bool congested,
					 struct list_head *complete,
					 struct tbv_send_ctx **matched,
					 bool *set)
{
	struct tbv_send_ctx *s = list_empty(&tqp->pending_sends) ? NULL :
		list_first_entry(&tqp->pending_sends, struct tbv_send_ctx, node);

	(void)congested;
	if (matched)
		*matched = NULL;
	if (set)
		*set = s && s->psn == psn;
	if (!s || s->psn != psn)
		return;
	s->completion_status = status;
	list_del_init(&s->node);
	list_add_tail(&s->node, complete);
}

static bool tbv_send_complete(struct tbv_send_ctx *send, int status)
{
	send->completed = true;
	send->completion_status = status;
	send->completions++;
	return true;
}

static void tbv_send_tx_done(void *ctx, int status)
{
	struct tbv_send_ctx *send = ctx;

	(void)status;
	send->tx_done_calls++;
	tbv_send_ctx_put(send);
}

static void tbv_qp_queue_error_gen(struct tbv_qp *tqp, u32 gen)
{
	tqp->errors_queued++;
	tqp->last_error_gen = gen;
}
'''

test = r'''
static void test_send_alive_and_finish(void)
{
	struct tbv_state state = { 0 };
	struct tbv_qp qp = {
		.owner = &state,
		.state = IB_QPS_RTS,
		.reset_gen = 2,
		.refs = 1,
	};
	struct tbv_send_ctx old_send = {
		.tqp = &qp,
		.psn = 10,
		.gen = 1,
		.refs = 2,
	};
	struct tbv_send_ctx new_send = {
		.tqp = &qp,
		.psn = 10,
		.gen = 2,
		.refs = 2,
	};

	INIT_LIST_HEAD(&qp.pending_sends);
	INIT_LIST_HEAD(&old_send.node);
	INIT_LIST_HEAD(&new_send.node);

	/* Alive checks state + generation + completion. */
	assert(tbv_dmabuf_send_alive(&new_send));
	assert(!tbv_dmabuf_send_alive(&old_send));

	qp.state = IB_QPS_RESET;
	assert(!tbv_dmabuf_send_alive(&new_send));
	qp.state = IB_QPS_ERR;
	assert(!tbv_dmabuf_send_alive(&new_send));
	qp.state = IB_QPS_RTS;
	qp.closing = true;
	assert(!tbv_dmabuf_send_alive(&new_send));
	qp.closing = false;
	new_send.completed = true;
	assert(!tbv_dmabuf_send_alive(&new_send));
	new_send.completed = false;

	/* Stale send_finish does not complete new_send at same PSN or queue error. */
	list_add_tail(&new_send.node, &qp.pending_sends);
	assert(tbv_dmabuf_send_finish(&old_send, -EIO) == -EIO);
	assert(!list_empty(&qp.pending_sends));
	assert(!new_send.completed && new_send.completions == 0);
	assert(qp.errors_queued == 0 && state.data_rx_ack.counter == 0);
	assert(old_send.tx_done_calls == 1 && old_send.refs == 1);

	/* Current-gen send_finish completes new_send and counts ACK. */
	assert(tbv_dmabuf_send_finish(&new_send, 0) == 0);
	assert(list_empty(&qp.pending_sends));
	assert(new_send.completed && new_send.completions == 1);
	assert(qp.errors_queued == 0 && state.data_rx_ack.counter == 1);
	assert(new_send.tx_done_calls == 1 && new_send.refs == 0);
}

static void test_recv_alive_finish_and_claim(void)
{
	struct tbv_state state = { .verbs_recv_wqes = { 2 } };
	struct tbv_cq rcq = { 0 };
	struct tbv_recv_wqe rq[4] = {
		{ .wr_id = 101, .length = 4096 },
		{ .wr_id = 202, .length = 4096 },
	};
	struct tbv_qp qp = {
		.base = { .recv_cq = &rcq.base, .qp_num = 5 },
		.owner = &state,
		.state = IB_QPS_RTS,
		.reset_gen = 7,
		.recvq = rq,
		.recvq_size = 4,
		.recv_count = 2,
		.recv_tail = 2,
		.recv_popped = 12,
		.recv_credits_advertised = 2,
		.rx_expected_psn = 55,
		.refs = 3,
	};
	struct tbv_mr mr_stale = { .refs = 1 };
	struct tbv_mr mr_peek = { .refs = 1 };
	struct tbv_mr mr_live = { .refs = 1 };
	struct tbv_dmabuf_recv_ctx *stale_ctx = calloc(1, sizeof(*stale_ctx));
	struct tbv_dmabuf_recv_ctx *peek_stale = calloc(1, sizeof(*peek_stale));
	struct tbv_dmabuf_recv_ctx *live_ctx = calloc(1, sizeof(*live_ctx));
	struct tbv_dmabuf_recv_ctx claim_ctx = {
		.tqp = &qp,
		.hdr = { .psn = 55, .length = 4096 },
		.recv_popped = 12,
		.gen = 7,
		.peeked = true,
	};
	struct tbv_dmabuf_buffer buf = { .context = &claim_ctx };
	struct tbv_native_data_header claim_hdr = {
		.psn = 55, .src_qp = 9, .length = 4096
	};

	*stale_ctx = (struct tbv_dmabuf_recv_ctx){
		.tqp = &qp,
		.mr = &mr_stale,
		.wqe = { .wr_id = 77 },
		.hdr = { .opcode = TBV_NATIVE_DATA_OP_SEND, .src_qp = 9,
			 .psn = 55, .length = 4096 },
		.gen = 6,
		.has_recv = true,
	};
	*peek_stale = (struct tbv_dmabuf_recv_ctx){
		.tqp = &qp,
		.mr = &mr_peek,
		.hdr = { .opcode = TBV_NATIVE_DATA_OP_SEND, .src_qp = 9,
			 .psn = 55, .length = 4096 },
		.gen = 6,
		.peeked = true,
	};
	*live_ctx = (struct tbv_dmabuf_recv_ctx){
		.tqp = &qp,
		.mr = &mr_live,
		.wqe = { .wr_id = 88 },
		.hdr = { .opcode = TBV_NATIVE_DATA_OP_SEND_IMM, .src_qp = 9,
			 .psn = 55, .length = 4096, .imm_data = 0x1234 },
		.gen = 7,
		.has_recv = true,
	};

	/* recv_alive checks allows_post and reset_gen. */
	assert(tbv_dmabuf_recv_alive(live_ctx));
	assert(!tbv_dmabuf_recv_alive(stale_ctx));
	qp.state = IB_QPS_ERR;
	assert(!tbv_dmabuf_recv_alive(live_ctx));
	qp.state = IB_QPS_RTS;

	/* Stale recv_finish returns -ECANCELED even when DMA succeeded (status 0),
	 * and leaves WC, rx_expected_psn, ack_history, and errors untouched. */
	assert(tbv_dmabuf_recv_finish(stale_ctx, 0) == -ECANCELED);
	assert(rcq.count == 0 && qp.rx_expected_psn == 55);
	assert(!qp.ack_history[55 % TBV_ACK_HISTORY_SIZE].valid);
	assert(qp.errors_queued == 0 && mr_stale.refs == 0 && qp.refs == 2);

	/* Stale unclaimed peeked ctx also returns -ECANCELED. */
	assert(tbv_dmabuf_recv_finish(peek_stale, 0) == -ECANCELED);
	assert(mr_peek.refs == 0 && qp.refs == 1);

	/* Live recv_finish pushes WC, advances rx_expected_psn, stores ack_history. */
	qp.refs++;
	assert(tbv_dmabuf_recv_finish(live_ctx, 0) == 0);
	assert(rcq.count == 1 && rcq.wc[0].wr_id == 88 &&
	       rcq.wc[0].status == IB_WC_SUCCESS);
	assert(qp.rx_expected_psn == 56);
	assert(qp.ack_history[55 % TBV_ACK_HISTORY_SIZE].valid &&
	       qp.ack_history[55 % TBV_ACK_HISTORY_SIZE].psn == 55 &&
	       qp.ack_history[55 % TBV_ACK_HISTORY_SIZE].status == TBV_NATIVE_SEND_ACK_OK);
	assert(mr_live.refs == 0 && qp.refs == 1);

	/* Claim rejects stale gen and bumped recv_popped without touching RQ. */
	claim_hdr.psn = 56;
	claim_ctx.gen = 6;
	assert(tbv_ibdev_dmabuf_claim(&buf, &claim_hdr) == -ESTALE);
	assert(qp.recv_count == 2 && qp.recv_head == 0 &&
	       qp.recv_popped == 12 && !claim_ctx.has_recv);

	claim_ctx.gen = 7;
	claim_ctx.recv_popped = 11;
	assert(tbv_ibdev_dmabuf_claim(&buf, &claim_hdr) == -ESTALE);
	assert(qp.recv_count == 2 && qp.recv_head == 0 &&
	       qp.recv_popped == 12 && !claim_ctx.has_recv);

	/* Matching gen and recv_popped claims head WQE cleanly. */
	claim_ctx.recv_popped = 12;
	assert(tbv_ibdev_dmabuf_claim(&buf, &claim_hdr) == 0);
	assert(claim_ctx.has_recv && qp.recv_count == 1 &&
	       qp.recv_head == 1 && qp.recv_popped == 13 &&
	       qp.recv_credits_advertised == 1 &&
	       state.verbs_recv_wqes.counter == 1);
}

int main(void)
{
	test_send_alive_and_finish();
	test_recv_alive_finish_and_claim();
	puts("dmabuf reset: PASS (alive, send/recv finish, and claim guard against QP reset and reuse)");
	return 0;
}
'''

run_c('dmabuf-reset', shim + recv_ctx_decl + "\n" + body + test)
