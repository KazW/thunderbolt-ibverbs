#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0
"""Run the production old-peer checks of a QP reset and used again."""
from smoke_support import ROOT, declaration, functions, run_c

ibdev = (ROOT / 'kernel/ibdev.c').read_text()
# Their return type is on the line before the name.
split = "\n".join(declaration(
    ibdev, rf"^static enum [^\n]*\n{name}\([^;{{]*?^\{{[\s\S]*?^\}}"
) for name in ('tbv_qp_validate_native_endpoint', 'tbv_qp_accept_recv_credit'))
body = split + "\n" + functions(ibdev, (
    'tbv_qp_reset_gen',
    'tbv_rx_lock_gen', 'tbv_qp_try_consume_remote_recv_credit',
    'tbv_qp_consume_remote_recv_credit', 'tbv_qp_return_remote_recv_credit',
    'tbv_qp_pace_init_locked', 'tbv_qp_pace_can_admit_locked',
    'tbv_pace_charge_locked', 'tbv_pace_uncharge_locked',
    'tbv_qp_queue_read_resp', 'tbv_qp_find_read_get',
    'tbv_qp_take_read_resp', 'tbv_qp_retry_read_resp',
    'tbv_read_req_workfn', 'tbv_qp_reset_locked', 'tbv_modify_qp'))
shim = r'''
#include <assert.h>
#include <errno.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
typedef uint8_t u8;
typedef uint16_t u16;
typedef uint32_t u32;
typedef uint64_t u64;
#define TBV_PSN_MASK 0x00ffffffu
#define TBV_NATIVE_DATA_MAX_MSG_SIZE (1u << 20)
#define IB_ACCESS_REMOTE_READ (1u << 2)
#define IB_QP_STATE (1 << 0)
#define IB_QP_CUR_STATE (1 << 1)
#define IB_QP_ACCESS_FLAGS (1 << 3)
#define IB_QP_PKEY_INDEX (1 << 5)
#define IB_QP_PORT (1 << 6)
#define IB_QP_QKEY (1 << 7)
#define IB_QP_AV (1 << 8)
#define IB_QP_PATH_MTU (1 << 9)
#define IB_QP_TIMEOUT (1 << 10)
#define IB_QP_RETRY_CNT (1 << 11)
#define IB_QP_RNR_RETRY (1 << 12)
#define IB_QP_RQ_PSN (1 << 13)
#define IB_QP_MAX_QP_RD_ATOMIC (1 << 14)
#define IB_QP_MIN_RNR_TIMER (1 << 16)
#define IB_QP_SQ_PSN (1 << 17)
#define IB_QP_MAX_DEST_RD_ATOMIC (1 << 18)
#define IB_QP_DEST_QPN (1 << 20)
#define TBV_IBDEV_MAX_READ_CTX 16
#define TBV_PACE_INIT_WINDOW 256u
#define TBV_PACE_MAX_WINDOW 1024u
#define READ_ONCE(x) (x)
#define WRITE_ONCE(x, v) ((x) = (v))
#define WARN_ON_ONCE(c) (c)
static u64 ktime_get_ns(void) { return 1000000ULL; }
#define lockdep_assert_held(l) ((void)(l))
#define container_of(p,t,m) ((t *)((char *)(p) - offsetof(t,m)))
#define spin_lock_irqsave(l,f) ((f) = 0, (void)(l))
#define spin_unlock_irqrestore(l,f) ((void)(l), (void)(f))
#define check_add_overflow(a,b,p) __builtin_add_overflow((a),(b),(p))
#define kfree free
static unsigned long jiffies = 100;
struct mutex { int held; };
static void mutex_lock(struct mutex *m) { assert(!m->held); m->held = 1; }
static void mutex_unlock(struct mutex *m) { assert(m->held); m->held = 0; }
typedef struct { int refs; } refcount_t;
static bool refcount_inc_not_zero(refcount_t *r)
{
	if (!r->refs)
		return false;
	r->refs++;
	return true;
}
typedef struct { int counter; } atomic_t;
typedef struct { long counter; } atomic64_t;
static void atomic_sub(int i, atomic_t *v) { v->counter -= i; }
static void atomic64_inc(atomic64_t *v) { v->counter++; }
static void wake_up_all(int *w) { (void)w; }
struct list_head { struct list_head *next, *prev; };
static void INIT_LIST_HEAD(struct list_head *h) { h->next = h->prev = h; }
static bool list_empty(const struct list_head *h) { return h->next == h; }
static void list_add_tail(struct list_head *n, struct list_head *h)
{ n->next = h; n->prev = h->prev; h->prev->next = n; h->prev = n; }
static void list_del_init(struct list_head *n)
{ n->prev->next = n->next; n->next->prev = n->prev; INIT_LIST_HEAD(n); }
#define list_for_each_entry(pos, h, m) \
	for (pos = container_of((h)->next, typeof(*pos), m); \
	     &pos->m != (h); \
	     pos = container_of(pos->m.next, typeof(*pos), m))
struct work_struct { int unused; };
enum ib_qp_state { IB_QPS_RESET, IB_QPS_INIT, IB_QPS_RTR, IB_QPS_RTS,
		   IB_QPS_ERR = 6 };
enum tbv_rx_endpoint_status {
	TBV_RX_ENDPOINT_OK,
	TBV_RX_ENDPOINT_UNCONNECTED,
	TBV_RX_ENDPOINT_BAD_PEER,
	TBV_RX_ENDPOINT_QP_ERROR,
};
struct tbv_native_data_header {
	u32 dest_qp, src_qp, psn, imm_data, rkey;
	u64 remote_addr;
};
struct tbv_state {
	struct mutex lock;
	bool verbs_registered;
	atomic_t verbs_recv_wqes;
	atomic64_t data_rx_unconnected_qp;
	atomic64_t data_rx_read_req_no_access;
	atomic64_t data_rx_read_req_no_mr;
	atomic64_t data_rx_read_req_mr_access;
	atomic64_t data_rx_read_req_too_large;
	atomic64_t data_rx_read_req_bad_iova;
	atomic64_t data_rx_read_req_alloc_error;
	atomic64_t data_rx_read_req_resp_busy;
	atomic64_t data_rx_read_req_resp_error;
	atomic64_t data_read_resp_pace_deferred;
};
struct tbv_ibdev { struct { int unused; } base; struct tbv_state *state; };
struct tbv_path { int refs; };
struct tbv_mr { struct { void *pd; } base; u32 access; int refs; };
struct ib_qp { struct { int unused; } *device; void *pd; u32 qp_num; };
struct ib_qp_attr {
	enum ib_qp_state qp_state, cur_qp_state;
	u32 qp_access_flags, dest_qp_num, rq_psn, sq_psn, qkey;
	u16 pkey_index;
	u8 port_num, path_mtu, timeout, retry_cnt, rnr_retry,
	   max_dest_rd_atomic, max_rd_atomic, min_rnr_timer;
	int ah_attr;
};
struct ib_udata { int unused; };
struct tbv_recv_wqe { u64 wr_id; };
struct tbv_qp {
	struct ib_qp base;
	struct ib_qp_attr attr;
	struct tbv_state *owner;
	struct tbv_rail *rail;
	int lock;
	struct mutex rx_lock;
	int credit_wait;
	enum ib_qp_state state;
	bool closing;
	bool dest_qp_known;
	bool ack_timeout_set;
	bool rail_binding_counted;
	bool early_remote_recv_credit_src_known;
	u32 early_remote_recv_credit_src_qp;
	u32 remote_recv_credits;
	u32 recv_credits_advertised;
	u32 reset_gen;
	u32 send_psn;
	u32 rx_expected_psn;
	struct tbv_recv_wqe *recvq;
	u32 recvq_size, recv_head, recv_tail, recv_count;
	u64 recv_popped;
	u16 route_dst, route_via;
	unsigned long route_rebind_since;
	u32 route_bw_mbps;
	u32 pace_window, pace_max_window, pace_inflight, pace_acked_frames;
	u64 pace_rtt_us, pace_last_reduce_ns;
	u32 read_resp_window, read_resp_inflight, read_resp_acked_frames;
	u64 read_resp_last_reduce_ns;
	struct list_head pending_sends;
	struct list_head pending_reads;
	struct list_head pending_read_resps;
	int refs;
	int flushes;
	int resets;
	int adverts;
};
struct tbv_send_ctx { struct list_head node; bool pace_deferred, pace_charged; };
struct tbv_read_ctx { struct list_head node; refcount_t refs; u32 psn;
		      bool pace_deferred, pace_charged; };
struct tbv_read_resp_ctx {
	struct list_head node;
	refcount_t refs;
	struct tbv_native_data_header req;
	u32 nfrags;
	u64 sent_ns;
	unsigned long queued_jiffies;
	unsigned long held_jiffies;
	bool closing;
	bool rerequested;
	bool pace_deferred;
	bool pace_charged;
};
struct tbv_read_req_work {
	struct work_struct work;
	struct tbv_state *state;
	struct tbv_qp *tqp;
	struct tbv_path *rx_path;
	struct tbv_native_data_header hdr;
	u32 gen;
};
static int status_sends, resp_sends, resp_puts, mr_puts, path_puts;
static struct tbv_mr mock_mr = { .access = IB_ACCESS_REMOTE_READ, .refs = 1 };
static struct tbv_read_resp_ctx mock_resp;
static int mock_resp_send_ret;
static void tbv_qp_sq_discard_locked(struct tbv_qp *tqp) { (void)tqp; }
static unsigned long tbv_qp_tx_timeout_jiffies_locked(const struct tbv_qp *tqp)
{ (void)tqp; return 10; }
static unsigned long tbv_read_resp_retry_jiffies(unsigned long t) { return t; }
static void tbv_qp_schedule_timeout_locked(struct tbv_qp *tqp) { (void)tqp; }
static void tbv_qp_schedule_timeout_now_locked(struct tbv_qp *tqp) { (void)tqp; }
static void tbv_qp_dispatch_deferred_read_resps(struct tbv_qp *tqp) { (void)tqp; }
static void tbv_read_resp_ctx_get(struct tbv_read_resp_ctx *c) { c->refs.refs++; }
static void tbv_read_resp_ctx_put(struct tbv_read_resp_ctx *c)
{ c->refs.refs--; resp_puts++; }
static struct tbv_mr *tbv_mr_get(struct tbv_state *s, u32 k)
{ (void)s; (void)k; mock_mr.refs++; return &mock_mr; }
static void tbv_mr_put(struct tbv_mr *m) { m->refs--; mr_puts++; }
static int tbv_umem_iova_to_addr(struct tbv_mr *m, u64 a, u32 l, u64 *out)
{ (void)m; (void)l; *out = a; return 0; }
static void tbv_send_read_status_on_path(struct tbv_qp *q, struct tbv_path *p,
					 u32 dst, u32 src, u32 psn, u32 len, int st)
{ (void)q; (void)p; (void)dst; (void)src; (void)psn; (void)len; (void)st; status_sends++; }
static struct tbv_read_resp_ctx *tbv_read_resp_ctx_alloc(
	struct tbv_qp *q, struct tbv_mr *m, struct tbv_path *p,
	const struct tbv_native_data_header *req, int *st)
{
	(void)q; (void)m; (void)p;
	if (st) *st = 0;
	mock_resp = (struct tbv_read_resp_ctx){ .refs = { 1 }, .req = *req };
	INIT_LIST_HEAD(&mock_resp.node);
	return &mock_resp;
}
static int tbv_send_read_response_ctx(struct tbv_read_resp_ctx *c)
{ (void)c; resp_sends++; return mock_resp_send_ret; }
static void tbv_qp_note_read_resp_sent(struct tbv_qp *q, struct tbv_read_resp_ctx *c)
{ (void)q; (void)c; }
static void tbv_qp_arm_read_resp_timeout(struct tbv_qp *q, struct tbv_read_resp_ctx *c)
{ (void)q; (void)c; }
static void tbv_qp_put(struct tbv_qp *q) { assert(q->refs-- > 0); }
static void tbv_path_put_response(struct tbv_path *p) { if (p) path_puts++; }
static bool tbv_qp_routes_by_dest(struct tbv_qp *q, struct tbv_ibdev *d, void *ah)
{ (void)q; (void)d; (void)ah; return false; }
static bool tbv_qp_prepare_dest(struct tbv_ibdev *d, void *ah)
{ (void)d; (void)ah; return false; }
/* An unbound QP at RTR: device-keep-smoke.py runs the real one. */
static bool tbv_qp_rtr_needs_dest(const struct tbv_qp *q, bool binds)
{ (void)q; (void)binds; return false; }
static int tbv_qp_select_dest_rail_locked(struct tbv_qp *q, struct tbv_ibdev *d, void *ah,
					  bool local, struct tbv_rail **r, bool *c,
					  u16 *dst, u16 *via, u32 *bw_mbps)
{ (void)q; (void)d; (void)ah; (void)local; (void)r; (void)c; (void)dst; (void)via; (void)bw_mbps; return 0; }
static int tbv_validate_modify_qp_locked(struct tbv_qp *q, struct ib_qp_attr *a,
					 int mask, enum ib_qp_state *cur,
					 enum ib_qp_state *next)
{ *cur = q->state; *next = (mask & IB_QP_STATE) ? a->qp_state : q->state; return 0; }
static void tbv_rail_release_binding(struct tbv_rail *r, bool c) { (void)r; (void)c; }
/* modify_qp waits for the RCU readers of an old binding: none here. */
static void synchronize_rcu(void) { }
static void tbv_qp_flush_error(struct tbv_qp *q, u32 g) { (void)g; q->flushes++; }
static u32 reset_finish_gen;
static void tbv_qp_reset_finish(struct tbv_qp *q, u32 g)
{ q->resets++; reset_finish_gen = g; }
static void tbv_qp_advertise_recv_credits(struct tbv_qp *q) { q->adverts++; }
'''
test = r'''
static void test_rdma_read_reset_gen(void)
{
	struct tbv_state state = { .verbs_registered = true };
	struct tbv_path path = { .refs = 1 };
	struct tbv_qp qp = {
		.base.qp_num = 7,
		.attr.qp_access_flags = IB_ACCESS_REMOTE_READ,
		.owner = &state,
		.state = IB_QPS_RTS,
		.dest_qp_known = true,
		.reset_gen = 4,
		.refs = 1,
	};
	struct tbv_read_ctx new_read = { .refs = { 1 }, .psn = 42 };
	struct tbv_read_resp_ctx new_resp = { .refs = { 1 }, .req.psn = 42 };
	struct tbv_read_req_work *work;

	INIT_LIST_HEAD(&qp.pending_sends);
	INIT_LIST_HEAD(&qp.pending_reads);
	INIT_LIST_HEAD(&qp.pending_read_resps);
	INIT_LIST_HEAD(&new_read.node);
	INIT_LIST_HEAD(&new_resp.node);
	list_add_tail(&new_read.node, &qp.pending_reads);
	list_add_tail(&new_resp.node, &qp.pending_read_resps);

	/* Stale generation at matching PSN on a reused QP is rejected. */
	assert(tbv_qp_find_read_get(&qp, 42, 3) == NULL);
	assert(new_read.refs.refs == 1);
	assert(tbv_qp_find_read_get(&qp, 42, 4) == &new_read);
	assert(new_read.refs.refs == 2);

	assert(!tbv_qp_retry_read_resp(&qp, 42, 3));
	assert(!new_resp.rerequested);
	assert(tbv_qp_retry_read_resp(&qp, 42, 4));
	assert(new_resp.rerequested);

	assert(tbv_qp_take_read_resp(&qp, 42, 3) == NULL);
	assert(!list_empty(&qp.pending_read_resps));
	assert(tbv_qp_take_read_resp(&qp, 42, 4) == &new_resp);
	assert(list_empty(&qp.pending_read_resps) && new_resp.closing);

	/* tbv_qp_queue_read_resp rejects stale gen and ERR/RESET/closing. */
	assert(!tbv_qp_queue_read_resp(&qp, &new_resp, 3, NULL));
	assert(list_empty(&qp.pending_read_resps));
	qp.state = IB_QPS_ERR;
	assert(!tbv_qp_queue_read_resp(&qp, &new_resp, 4, NULL));
	qp.state = IB_QPS_RTS;
	new_resp.closing = false;
	assert(tbv_qp_queue_read_resp(&qp, &new_resp, 4, NULL));
	assert(!list_empty(&qp.pending_read_resps) && new_resp.refs.refs == 2);

	/* Stale tbv_read_req_workfn drops without reading MR, queueing, or replying. */
	work = calloc(1, sizeof(*work));
	work->state = &state;
	work->tqp = &qp;
	work->rx_path = &path;
	work->hdr = (struct tbv_native_data_header){
		.dest_qp = 7, .src_qp = 9, .psn = 42, .imm_data = 4096
	};
	work->gen = 3;
	qp.refs++;
	status_sends = resp_sends = 0;
	tbv_read_req_workfn(&work->work);
	assert(status_sends == 0 && resp_sends == 0 && path_puts == 1 && qp.refs == 1);

	/* Current gen workfn executes normally; zero-length sends status once. */
	work = calloc(1, sizeof(*work));
	work->state = &state;
	work->tqp = &qp;
	work->rx_path = &path;
	work->hdr = (struct tbv_native_data_header){
		.dest_qp = 7, .src_qp = 9, .psn = 43, .imm_data = 0
	};
	work->gen = 4;
	qp.refs++;
	tbv_read_req_workfn(&work->work);
	assert(status_sends == 1 && path_puts == 2 && qp.refs == 1);
}

static void test_modify_qp_dest_qpn_early_credits(void)
{
	struct tbv_state state = { 0 };
	struct tbv_ibdev dev = { .state = &state };
	struct tbv_qp qp = {
		.base = { .device = (void *)&dev, .qp_num = 7 },
		.owner = &state,
		.state = IB_QPS_INIT,
		.remote_recv_credits = 6,
		.early_remote_recv_credit_src_known = true,
		.early_remote_recv_credit_src_qp = 99,
	};
	struct ib_qp_attr attr = { .qp_state = IB_QPS_RTR, .dest_qp_num = 100 };

	/* Mismatched early credit source zeroes remote_recv_credits. */
	assert(tbv_modify_qp(&qp.base, &attr, IB_QP_STATE | IB_QP_DEST_QPN, NULL) == 0);
	assert(qp.remote_recv_credits == 0);
	assert(!qp.early_remote_recv_credit_src_known);
	assert(qp.dest_qp_known && qp.attr.dest_qp_num == 100);

	/* Matching early credit source keeps remote_recv_credits. */
	qp.state = IB_QPS_INIT;
	qp.remote_recv_credits = 5;
	qp.early_remote_recv_credit_src_known = true;
	qp.early_remote_recv_credit_src_qp = 100;
	qp.dest_qp_known = false;
	assert(tbv_modify_qp(&qp.base, &attr, IB_QP_STATE | IB_QP_DEST_QPN, NULL) == 0);
	assert(qp.remote_recv_credits == 5);
	assert(!qp.early_remote_recv_credit_src_known);
	assert(qp.dest_qp_known);
}

int main(void)
{
	struct tbv_state state = { 0 };
	struct tbv_qp qp = { .base.qp_num = 7, .attr.dest_qp_num = 9,
			     .owner = &state, .state = IB_QPS_RTS,
			     .dest_qp_known = true };
	struct tbv_native_data_header old = { .dest_qp = 7, .src_qp = 9,
					      .imm_data = 4 };
	u32 gen, credit_gen;

	/* A data frame validated, then the QP reset: dropped under rx_lock. */
	assert(tbv_qp_validate_native_endpoint(&qp, &old, &gen) ==
	       TBV_RX_ENDPOINT_OK && gen == 0);
	assert(tbv_rx_lock_gen(&qp, gen) && qp.rx_lock.held);
	mutex_unlock(&qp.rx_lock);
	qp.reset_gen++;
	qp.state = IB_QPS_RESET;
	qp.dest_qp_known = false;
	assert(!tbv_rx_lock_gen(&qp, gen) && !qp.rx_lock.held);
	assert(state.data_rx_unconnected_qp.counter == 1);

	/* The old peer's credit in RESET: none taken. */
	assert(tbv_qp_accept_recv_credit(&qp, &old) ==
	       TBV_RX_ENDPOINT_UNCONNECTED);
	assert(!qp.remote_recv_credits &&
	       !qp.early_remote_recv_credit_src_known);

	/* In INIT, before the peer is known, an early credit counts. */
	qp.state = IB_QPS_INIT;
	assert(tbv_qp_accept_recv_credit(&qp, &old) == TBV_RX_ENDPOINT_OK);
	assert(qp.remote_recv_credits == 4 &&
	       qp.early_remote_recv_credit_src_qp == 9);

	/* A credit taken before a reset goes back only to that generation. */
	qp.state = IB_QPS_RTS;
	qp.dest_qp_known = true;
	assert(tbv_qp_consume_remote_recv_credit(&qp, &credit_gen) == 0);
	assert(qp.remote_recv_credits == 3 && credit_gen == 1);
	tbv_qp_return_remote_recv_credit(&qp, credit_gen);
	assert(qp.remote_recv_credits == 4);
	assert(tbv_qp_consume_remote_recv_credit(&qp, &credit_gen) == 0);
	qp.reset_gen++;
	qp.remote_recv_credits = 0;
	tbv_qp_return_remote_recv_credit(&qp, credit_gen);
	assert(qp.remote_recv_credits == 0);

	/*
	 * modify_qp(RESET) finishes the reset for the generation it
	 * started, so a newer reset meanwhile is left alone.
	 */
	{
		struct ib_qp_attr attr = { .qp_state = IB_QPS_RESET };
		u32 before = qp.reset_gen;

		INIT_LIST_HEAD(&qp.pending_sends);
		INIT_LIST_HEAD(&qp.pending_reads);
		INIT_LIST_HEAD(&qp.pending_read_resps);
		qp.state = IB_QPS_RTS;
		assert(!tbv_modify_qp(&qp.base, &attr, IB_QP_STATE, NULL));
		assert(qp.resets == 1 && qp.reset_gen == before + 1 &&
		       reset_finish_gen == before + 1);
	}

	test_rdma_read_reset_gen();
	test_modify_qp_dest_qpn_early_credits();

	puts("qp reuse: PASS (old-peer frames, credits, RDMA READs after reset dropped; early mismatched credits zeroed)");
	return 0;
}
'''
run_c('qp-reuse', shim + body + test)
