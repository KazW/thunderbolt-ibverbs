#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0
"""Run the production routed-QP end-to-end pacing helpers and state machine."""
import re
from smoke_support import ROOT, declaration, functions, run_c


def definitions(source, names):
    # Only definitions: comments name these functions too.
    return "\n".join(declaration(
        source, rf"^static [^\n]*\b{name}\([^;{{]*?^\{{[\s\S]*?^\}}"
    ) for name in names)


ibdev = (ROOT / 'kernel/ibdev.c').read_text()
path_src = (ROOT / 'kernel/path.c').read_text()
defines = '\n'.join(
    re.search(rf'^#define\s+{name}\s+\S+', ibdev, re.M).group(0)
    for name in (
        'TBV_PACE_INIT_WINDOW',
        'TBV_PACE_MIN_WINDOW',
        'TBV_PACE_MAX_WINDOW',
        'TBV_PACE_SLACK_FRAMES',
    )
)
body = functions(ibdev, (
    'tbv_psn_next',
    'tbv_psn_delta',
    'tbv_msg_nfrags',
    'tbv_pace_compute_max_window',
    'tbv_qp_pace_init_locked',
    'tbv_qp_pace_can_admit_locked',
    'tbv_pace_charge_locked',
    'tbv_pace_uncharge_locked',
    'tbv_pace_update_rtt_locked',
    'tbv_pace_backoff_locked',
    'tbv_pace_aimd_locked',
    'tbv_qp_read_limit',
    'tbv_qp_entry_expired',
    'tbv_qp_read_waits_before_locked',
    'tbv_qp_held_send_before_locked',
    'tbv_qp_hold_send_locked',
    'tbv_qp_held_send_ready_locked',
    'tbv_qp_kick_held_sends_locked',
    'tbv_qp_release_held_sends',
    'tbv_qp_requeue_busy_read',
    'tbv_read_requeue_decide',
    'tbv_qp_dispatch_pending_reads',
    'tbv_qp_can_unpost_locked',
    'tbv_unpost_send_decide',
    'tbv_qp_unpost_send',
    'tbv_qp_unqueue_read',
    'tbv_qp_drain_ready_sends_locked',
    'tbv_qp_complete_send_ordered',
    'tbv_qp_complete_read_ordered',
    'tbv_qp_note_rnr_ack',
    'tbv_qp_queue_read_resp',
    'tbv_qp_take_read_resp',
    'tbv_qp_cancel_read_resps',
    'tbv_qp_flush_sends',
    'tbv_qp_flush_reads',
    'tbv_qp_timeout_reap_tx',
    'tbv_qp_timeout_reap_read_resps',
    'tbv_qp_reset_locked',
)) + '\n' + functions(path_src, ('tbv_path_relay_send',)) + '\n' + definitions(ibdev, (
    'tbv_send_fail_posted',
    'tbv_qp_fail_unresent_on_exclusive',
))

shim = rf'''
#include <assert.h>
#include <errno.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include "proto/native_data.h"

typedef uint8_t u8;
typedef uint16_t u16;
typedef uint32_t u32;
typedef int32_t s32;
typedef uint64_t u64;

#define U8_MAX 0xffu
#define U32_MAX 0xffffffffu
#define TBV_PSN_MASK 0x00ffffffu
#define TBV_IBDEV_MAX_QP_RD_ATOM 16
#define TBV_READ_RESP_MAX_RETRIES 3
#define TBV_SEND_TX_STUCK_MIN_MS 5000
#define TBV_DATA_FRAME_SIZE 4096u
#define TBV_PATH_TUNNEL_ENABLED 2
#define TBV_DATA_PDF_FRAME_START 1
#define TBV_DATA_PDF_FRAME_END 2
{defines}

#define DIV_ROUND_UP(n, d) (((n) + (d) - 1u) / (d))
#define max_t(t, a, b) ((t)(a) > (t)(b) ? (t)(a) : (t)(b))
#define min_t(t, a, b) ((t)(a) < (t)(b) ? (t)(a) : (t)(b))
#define max(a, b) ((a) > (b) ? (a) : (b))
#define clamp_t(t, val, lo, hi) min_t(t, max_t(t, val, lo), hi)
#define div_u64(n, d) ((u64)(n) / (u64)(d))
#define container_of(p, t, m) ((t *)((char *)(p) - offsetof(t, m)))
#define READ_ONCE(x) (x)
#define WRITE_ONCE(x, v) ((x) = (v))
#define lockdep_assert_held(l) ((void)(l))
#define spin_lock_irqsave(l, f) ((f) = 0, (void)(l))
#define spin_unlock_irqrestore(l, f) ((void)(l), (void)(f))
#define mutex_lock(l) ((void)(l))
#define mutex_unlock(l) ((void)(l))
#define WARN_ON_ONCE(c) (warn_count += !!(c), !!(c))
#define pr_warn_ratelimited(...) ((void)0)
#define pr_info(...) ((void)0)
#define time_after_eq(a, b) ((long)((a) - (b)) >= 0)
#define msecs_to_jiffies(m) ((unsigned long)(m))
#define jiffies_to_msecs(j) ((unsigned int)(j))

typedef struct {{ int counter; }} atomic_t;
typedef struct {{ long counter; }} atomic64_t;
static int atomic_read(const atomic_t *v) {{ return v->counter; }}
static void atomic_inc(atomic_t *v) {{ v->counter++; }}
static void atomic_dec(atomic_t *v) {{ v->counter--; }}
static void atomic_sub(int i, atomic_t *v) {{ v->counter -= i; }}
static void atomic64_inc(atomic64_t *v) {{ v->counter++; }}

static unsigned long jiffies = 1000;
static u64 mock_ktime_ns = 1000000000ULL;
static int warn_count;
static u64 ktime_get_ns(void) {{ return mock_ktime_ns; }}

struct list_head {{ struct list_head *next, *prev; }};
#define LIST_HEAD(n) struct list_head n = {{ &(n), &(n) }}
static void INIT_LIST_HEAD(struct list_head *h) {{ h->next = h->prev = h; }}
static bool list_empty(const struct list_head *h) {{ return h->next == h; }}
static void list_add_tail(struct list_head *n, struct list_head *h)
{{ n->next = h; n->prev = h->prev; h->prev->next = n; h->prev = n; }}
static void list_add(struct list_head *n, struct list_head *h)
{{ n->next = h->next; n->prev = h; h->next->prev = n; h->next = n; }}
static void list_del_init(struct list_head *n)
{{ n->prev->next = n->next; n->next->prev = n->prev; INIT_LIST_HEAD(n); }}
static void list_move_tail(struct list_head *n, struct list_head *h)
{{ list_del_init(n); list_add_tail(n, h); }}
static void list_splice_init(struct list_head *l, struct list_head *h)
{{
	if (list_empty(l))
		return;
	l->next->prev = h->prev; h->prev->next = l->next;
	l->prev->next = h; h->prev = l->prev;
	INIT_LIST_HEAD(l);
}}
#define list_first_entry(h, t, m) container_of((h)->next, t, m)
#define list_first_entry_or_null(h, t, m) \
	(list_empty(h) ? NULL : container_of((h)->next, t, m))
#define list_for_each_entry(p, h, m) \
	for (p = container_of((h)->next, __typeof__(*p), m); &p->m != (h); \
	     p = container_of(p->m.next, __typeof__(*p), m))
#define list_for_each_entry_safe(p, n, h, m) \
	for (p = container_of((h)->next, __typeof__(*p), m), \
	     n = container_of(p->m.next, __typeof__(*p), m); \
	     &p->m != (h); \
	     p = n, n = container_of(n->m.next, __typeof__(*n), m))

enum ib_qp_state {{ IB_QPS_RESET, IB_QPS_INIT, IB_QPS_RTR, IB_QPS_RTS,
		   IB_QPS_ERR = 6 }};
enum tbv_unpost {{
	TBV_UNPOST_DONE,
	TBV_UNPOST_POSTED,
	TBV_UNPOST_FAIL,
}};
enum tbv_send_post_reason {{
	TBV_SEND_POST_INITIAL,
	TBV_SEND_POST_RETRY_TIMEOUT,
	TBV_SEND_POST_RETRY_RNR,
}};

struct tbv_state {{
	int lock;
	atomic_t verbs_recv_wqes;
	atomic64_t data_wr_no_path;
	atomic64_t data_wr_path_send;
	atomic64_t data_wr_path_send_error;
	atomic64_t data_read_req_send_busy;
	atomic64_t data_read_req_busy_expired;
	atomic64_t data_read_req_retransmit;
	atomic64_t data_wr_held_for_read;
	atomic64_t data_wr_held_send_busy;
	atomic64_t data_wr_pace_deferred;
	atomic64_t data_wr_pace_backoff_timeout;
	atomic64_t data_wr_pace_backoff_ecn;
	atomic64_t data_read_resp_pace_deferred;
	atomic64_t data_wr_retry_exhausted;
	atomic64_t data_wr_timeout;
	atomic64_t data_wr_tx_stuck;
}};

struct tbv_recv_wqe {{ u64 wr_id; }};
struct tbv_sq_entry {{ struct list_head node; bool is_read, done; }};

struct tbv_qp {{
	int lock;
	struct tbv_state *owner;
	enum ib_qp_state state;
	bool closing;
	bool dest_qp_known;
	bool held_releasing;
	bool reads_redispatch;
	bool early_remote_recv_credit_src_known;
	u32 early_remote_recv_credit_src_qp;
	u32 recvq_size, recv_head, recv_tail, recv_count;
	u64 recv_popped;
	u32 recv_credits_advertised, remote_recv_credits;
	struct tbv_recv_wqe *recvq;
	u32 reset_gen;
	u32 send_psn;
	u32 sendq_count;
	u32 reads_inflight;
	u16 route_dst, route_via;
	u32 route_bw_mbps;
	u32 pace_window, pace_max_window, pace_inflight, pace_acked_frames;
	u64 pace_rtt_us, pace_last_reduce_ns;
	u32 read_resp_window, read_resp_inflight, read_resp_acked_frames;
	u64 read_resp_last_reduce_ns;
	struct list_head pending_sends;
	struct list_head held_sends;
	struct list_head pending_reads;
	struct list_head pending_read_resps;
	struct list_head sq_order;
	bool no_resend;
	struct {{ u32 qp_num; }} base;
	struct {{ u32 dest_qp_num, max_rd_atomic; u8 min_rnr_timer; }} attr;
	unsigned long tx_timeout;
	unsigned long scheduled_delay;
	int schedules;
	int errors_marked;
}};

struct tbv_send_ctx {{
	struct list_head node;
	struct list_head retry_node;
	struct list_head hold_node;
	struct tbv_sq_entry sqe;
	struct tbv_qp *tqp;
	unsigned long queued_jiffies, first_queued_jiffies, busy_jiffies,
		      tx_progress_jiffies;
	u32 psn, nfrags;
	u64 sent_ns;
	atomic_t tx_pending;
	u8 retries, max_retries, rnr_retries, max_rnr_retries;
	enum tbv_send_post_reason retry_reason;
	int completion_status;
	bool ready, pending, retryable, retrying, rnr_waiting,
	     recv_credit_required, sq_counted, pace_deferred, pace_charged;
	int refs, completions;
}};

struct tbv_read_ctx {{
	struct list_head node;
	struct tbv_sq_entry sqe;
	struct tbv_qp *tqp;
	unsigned long queued_jiffies, busy_jiffies;
	u64 remote_addr, sent_ns;
	u32 rkey, psn, total_len, nfrags;
	bool dispatched, ready, sq_counted, pace_deferred, pace_charged,
	     congested;
	u8 tx_pending, retries, busy_expiries;
	int completion_status;
	int refs, completions, status;
}};

struct tbv_read_resp_ctx {{
	struct list_head node;
	struct list_head retry_node;
	struct tbv_qp *tqp;
	u32 nfrags;
	u64 sent_ns;
	unsigned long queued_jiffies, held_jiffies;
	u8 retries;
	bool response_sent, retrying, closing, rerequested,
	     pace_deferred, pace_charged;
	struct tbv_native_data_header req;
	int refs;
}};

typedef void (*tbv_path_tx_done_fn)(void *ctx, int status);
typedef void (*tbv_path_tx_done_batch_fn)(void *ctx, u32 frames, int status);
struct tbv_data_frame {{
	struct list_head node;
	void *packet;
	u32 start_credit_group_frames;
	u8 sof, eof;
	bool queued, inflight;
	u8 buf[TBV_DATA_FRAME_SIZE];
	u32 len;
	tbv_path_tx_done_fn done;
	tbv_path_tx_done_batch_fn done_batch;
	void *done_ctx, *owner_ctx;
}};
struct tbv_path {{
	int tx_lock, state;
	u32 tx_frame_count, tx_free_count, tx_claimed;
	atomic_t relay_queued;
	struct list_head tx_free;
}};
static u32 tbv_path_tx_control_frame_reserve(const struct tbv_path *p)
{{ (void)p; return 0; }}
static struct tbv_data_frame *mock_enqueued_frame;
static int mock_enqueue_ret;
static int tbv_path_enqueue_tx_frames(struct tbv_path *p, struct list_head *l,
				      u32 count, unsigned int flags)
{{
	(void)p; (void)count; (void)flags;
	if (mock_enqueue_ret)
		return mock_enqueue_ret;
	mock_enqueued_frame = list_first_entry(l, struct tbv_data_frame, node);
	return 0;
}}
static struct tbv_path the_path;
static int mock_send_post_ret;
static int mock_read_send_ret;
static u32 posted_psns[32];
static int posted_count;

static bool refcount_inc_not_zero(int *r)
{{
	if (*r <= 0)
		return false;
	(*r)++;
	return true;
}}
static void tbv_send_ctx_get(struct tbv_send_ctx *s) {{ s->refs++; }}
static void tbv_send_ctx_put(struct tbv_send_ctx *s) {{ s->refs--; assert(s->refs >= 0); }}
static void tbv_read_ctx_get(struct tbv_read_ctx *r) {{ r->refs++; }}
static void tbv_read_ctx_put(struct tbv_read_ctx *r) {{ r->refs--; assert(r->refs >= 0); }}
static void tbv_read_resp_ctx_get(struct tbv_read_resp_ctx *c) {{ c->refs++; }}
static void tbv_qp_sq_discard_locked(struct tbv_qp *tqp) {{ (void)tqp; }}
static void tbv_qp_release_sendq_counted_locked(struct tbv_qp *tqp, bool *c)
{{
	if (*c && tqp->sendq_count)
		tqp->sendq_count--;
	*c = false;
}}
static void tbv_qp_sq_cancel_locked(struct tbv_qp *tqp, struct tbv_sq_entry *e,
				    bool *put)
{{
	(void)tqp; (void)e;
	*put = false;
}}
static void tbv_sq_entry_put(struct tbv_sq_entry *e) {{ (void)e; }}
static unsigned long tbv_qp_tx_timeout_jiffies_locked(const struct tbv_qp *q)
{{ return q->tx_timeout; }}
static unsigned long tbv_qp_rx_timeout_jiffies_locked(const struct tbv_qp *q,
						      unsigned long t)
{{ (void)q; return t * 8; }}
static unsigned long tbv_send_retry_jiffies(unsigned long t, u8 max_retries)
{{ (void)max_retries; return t; }}
static unsigned long tbv_rnr_timer_jiffies(u8 min_rnr) {{ (void)min_rnr; return 10; }}
static bool tbv_send_rnr_retry_exhausted(const struct tbv_send_ctx *s)
{{ return s->rnr_retries >= s->max_rnr_retries; }}
static bool tbv_send_rnr_waits_for_recv_credit(const struct tbv_send_ctx *s)
{{ (void)s; return false; }}
static bool tbv_send_rnr_retry_allowed(const struct tbv_send_ctx *s)
{{ return s->rnr_retries < s->max_rnr_retries; }}
static void tbv_send_mark_queued(struct tbv_send_ctx *s, unsigned long now)
{{
	s->queued_jiffies = now;
	s->tx_progress_jiffies = now;
	if (!s->first_queued_jiffies)
		s->first_queued_jiffies = now;
}}
static void tbv_qp_schedule_timeout_delay_locked(struct tbv_qp *q, unsigned long d,
						 bool replace)
{{ (void)replace; q->scheduled_delay = d; q->schedules++; }}
static void tbv_qp_schedule_timeout_locked(struct tbv_qp *q) {{ q->schedules++; }}
static void tbv_qp_schedule_timeout_now_locked(struct tbv_qp *q) {{ q->schedules++; }}
static bool tbv_dev_force_tx_busy(void) {{ return false; }}
static u8 tbv_qp_send_max_retries(const struct tbv_qp *q) {{ (void)q; return 7; }}
static bool tbv_qp_resends_after_reset_locked(const struct tbv_qp *q)
{{ return !q->no_resend; }}
/*
 * No post here waits for a link (its QP unbound, or on a link going away
 * or resetting): device-keep-smoke runs that.
 */
static bool tbv_qp_post_waits_locked(const struct tbv_qp *q)
{{ (void)q; return false; }}
/* An RC QP: flushed in ERR or closing, failed as retries exhausted otherwise. */
static int tbv_qp_reset_loss_status_locked(const struct tbv_qp *q)
{{ return q->state == IB_QPS_ERR || q->closing ? -ECANCELED : -ETIMEDOUT; }}
static void tbv_pace_uncharge_locked(u32 *inflight, bool *charged, u32 nfrags);
static void tbv_qp_drain_ready_sends_locked(struct tbv_qp *tqp,
					    struct list_head *complete);
static void tbv_qp_resend_read_locked(struct tbv_qp *tqp, struct tbv_read_ctx *r)
{{
	r->retries++;
	if (r->dispatched) {{
		r->dispatched = false;
		if (tqp->reads_inflight)
			tqp->reads_inflight--;
	}}
	r->pace_deferred = false;
	r->sent_ns = 0;
	tbv_pace_uncharge_locked(&tqp->pace_inflight, &r->pace_charged, r->nfrags);
	r->queued_jiffies = jiffies;
	tqp->reads_redispatch = true;
}}
static int tbv_native_send_ctx_post_frames(struct tbv_send_ctx *s,
					   enum tbv_send_post_reason r)
{{
	(void)r;
	if (mock_send_post_ret)
		return mock_send_post_ret;
	posted_psns[posted_count++] = s->psn;
	return 0;
}}
static bool tbv_send_complete(struct tbv_send_ctx *s, int status)
{{ s->completions++; s->completion_status = status; return true; }}
static int tbv_qp_dispatch_pending_reads(struct tbv_qp *tqp,
					 struct tbv_read_ctx *initial);
static struct tbv_path *tbv_select_native_data_path_for_qp_locked(struct tbv_qp *q)
{{ (void)q; return &the_path; }}
static void tbv_release_path_refs(struct tbv_path **p, int n) {{ (void)p; (void)n; }}
static void tbv_qp_route_header(struct tbv_qp *q, struct tbv_native_data_header *h)
{{ (void)q; (void)h; }}
static void tbv_read_tx_done(void *ctx, int status) {{ (void)ctx; (void)status; }}
static int tbv_path_send(struct tbv_path *p, const void *f, u32 len, unsigned flags,
			 void (*done)(void *, int), void *ctx)
{{
	struct tbv_native_data_header h;

	(void)p; (void)flags; (void)done; (void)ctx;
	assert(!tbv_native_data_parse_header(f, len, &h));
	if (mock_read_send_ret)
		return mock_read_send_ret;
	posted_psns[posted_count++] = h.psn;
	return 0;
}}
static bool tbv_qp_unqueue_read(struct tbv_qp *tqp, struct tbv_read_ctx *read);
static bool tbv_qp_unpost_read(struct tbv_qp *q, struct tbv_read_ctx *r)
{{ return tbv_qp_unqueue_read(q, r); }}
static bool tbv_read_complete(struct tbv_read_ctx *r, int status)
{{ r->completions++; r->status = status; return true; }}
static bool tbv_qp_mark_error_gen(struct tbv_qp *q, u32 gen)
{{
	if (gen != q->reset_gen || q->state == IB_QPS_RESET ||
	    q->state == IB_QPS_ERR || q->closing)
		return false;
	q->state = IB_QPS_ERR;
	q->errors_marked++;
	return true;
}}
'''

test = r'''
static void init_qp(struct tbv_qp *q, struct tbv_state *st, u16 route_dst,
		    u32 bw_mbps)
{
	unsigned long flags;

	memset(q, 0, sizeof(*q));
	memset(st, 0, sizeof(*st));
	q->owner = st;
	q->state = IB_QPS_RTS;
	q->reset_gen = 1;
	q->send_psn = 100;
	q->tx_timeout = 100;
	q->attr.dest_qp_num = 2;
	q->attr.max_rd_atomic = 16;
	q->route_dst = route_dst;
	INIT_LIST_HEAD(&q->pending_sends);
	INIT_LIST_HEAD(&q->held_sends);
	INIT_LIST_HEAD(&q->pending_reads);
	INIT_LIST_HEAD(&q->pending_read_resps);
	INIT_LIST_HEAD(&q->sq_order);
	spin_lock_irqsave(&q->lock, flags);
	tbv_qp_pace_init_locked(q, bw_mbps);
	spin_unlock_irqrestore(&q->lock, flags);
}

static void init_send(struct tbv_qp *q, struct tbv_send_ctx *s, u32 psn,
		      u32 total_len)
{
	memset(s, 0, sizeof(*s));
	s->tqp = q;
	s->psn = psn;
	s->nfrags = tbv_msg_nfrags(total_len);
	s->pending = true;
	s->retryable = true;
	s->max_retries = 7;
	s->max_rnr_retries = 7;
	s->refs = 1;
	INIT_LIST_HEAD(&s->node);
	INIT_LIST_HEAD(&s->retry_node);
	INIT_LIST_HEAD(&s->hold_node);
	INIT_LIST_HEAD(&s->sqe.node);
	list_add_tail(&s->node, &q->pending_sends);
	q->send_psn = (psn + 1) & TBV_PSN_MASK;
}

static void init_read(struct tbv_qp *q, struct tbv_read_ctx *r, u32 psn,
		      u32 total_len)
{
	memset(r, 0, sizeof(*r));
	r->tqp = q;
	r->psn = psn;
	r->total_len = total_len;
	r->nfrags = tbv_msg_nfrags(total_len);
	r->refs = 1;
	INIT_LIST_HEAD(&r->node);
	INIT_LIST_HEAD(&r->sqe.node);
	list_add_tail(&r->node, &q->pending_reads);
	q->send_psn = (psn + 1) & TBV_PSN_MASK;
}

static void test_admit_and_large_msg(void)
{
	assert(TBV_PACE_INIT_WINDOW == 256u);
	assert(TBV_PACE_MIN_WINDOW == 16u);
	assert(TBV_PACE_MAX_WINDOW == 1024u);
	assert(TBV_PACE_SLACK_FRAMES == 64u);

	assert(tbv_msg_nfrags(0) == 1u);
	assert(tbv_msg_nfrags(1) == 1u);
	assert(tbv_msg_nfrags(TBV_NATIVE_DATA_MAX_PAYLOAD) == 1u);
	assert(tbv_msg_nfrags(TBV_NATIVE_DATA_MAX_PAYLOAD + 1u) == 2u);

	/* Large message > W is admitted when inflight == 0 (no deadlock). */
	assert(tbv_qp_pace_can_admit_locked(0, 16, 5000));
	/* Blocked as soon as any frames are in flight. */
	assert(!tbv_qp_pace_can_admit_locked(1, 16, 5000));
	/* Exact window fit vs overflow check. */
	assert(tbv_qp_pace_can_admit_locked(100, 256, 156));
	assert(!tbv_qp_pace_can_admit_locked(100, 256, 157));
	assert(!tbv_qp_pace_can_admit_locked(200, 256, U32_MAX));
}

static void test_send_deferral_and_ack_release(void)
{
	struct tbv_state st;
	struct tbv_qp q;
	struct tbv_send_ctx s1, s2, s3;
	LIST_HEAD(complete);

	init_qp(&q, &st, 0x10, 40000);
	q.pace_window = 4;
	posted_count = 0;
	mock_send_post_ret = 0;

	/* s1 (3 frags) fits; charged to pace_inflight = 3. */
	init_send(&q, &s1, 100, 3 * TBV_NATIVE_DATA_MAX_PAYLOAD);
	assert(!tbv_qp_hold_send_locked(&q, &s1));
	tbv_pace_charge_locked(&q.pace_inflight, &s1.pace_charged, s1.nfrags,
			       &s1.sent_ns);
	assert(q.pace_inflight == 3 && s1.pace_charged && !s1.pace_deferred);

	/* s2 (2 frags) exceeds window 4 -> deferred onto held_sends. */
	init_send(&q, &s2, 101, 2 * TBV_NATIVE_DATA_MAX_PAYLOAD);
	assert(tbv_qp_hold_send_locked(&q, &s2));
	assert(s2.pace_deferred && !s2.pace_charged && q.pace_inflight == 3);

	/* s3 (1 frag) would fit 3+1<=4, but held_sends non-empty -> held in PSN order. */
	init_send(&q, &s3, 102, TBV_NATIVE_DATA_MAX_PAYLOAD);
	assert(tbv_qp_hold_send_locked(&q, &s3));
	assert(!s3.pace_deferred && !list_empty(&s3.hold_node));
	assert(!tbv_qp_held_send_ready_locked(&q));

	/* ACK s1 after 100us -> uncharges, updates RTT/BDP max, releases s2+s3. */
	mock_ktime_ns += 100000ULL;
	assert(tbv_qp_complete_send_ordered(&q, 100, 0, false, &complete, NULL, NULL));
	assert(q.pace_inflight == 0 && !s1.pace_charged);
	assert(q.pace_rtt_us == 100);
	/* BDP(40000 Mbps, 100 us) = 40000*100/32768 + 64 = 122 + 64 = 186 */
	assert(q.pace_max_window == 186);

	/* Release hits -ENOMEM first: puts s2 back, uncharged and pace_deferred. */
	mock_send_post_ret = -ENOMEM;
	tbv_qp_release_held_sends(&q);
	assert(q.pace_inflight == 0 && !s2.pace_charged && s2.pace_deferred);
	assert(!list_empty(&q.held_sends));

	/* Now post succeeds: s2 and s3 release in PSN order. */
	mock_send_post_ret = 0;
	tbv_qp_release_held_sends(&q);
	assert(list_empty(&q.held_sends));
	assert(posted_count == 2 && posted_psns[0] == 101 && posted_psns[1] == 102);
	assert(q.pace_inflight == 3 && s2.pace_charged && s3.pace_charged);
	assert(!s2.pace_deferred && !s3.pace_deferred);
}

static void test_psn_order_sends_and_reads(void)
{
	struct tbv_state st;
	struct tbv_qp q;
	struct tbv_send_ctx s1, s2;
	struct tbv_read_ctx r1;
	LIST_HEAD(complete);

	/* Case A: SEND(100, 3) -> READ(101, 2, deferred) -> SEND(102, 1, held behind READ). */
	init_qp(&q, &st, 0x10, 0);
	q.pace_window = 4;
	posted_count = 0;
	mock_send_post_ret = 0;
	mock_read_send_ret = 0;

	init_send(&q, &s1, 100, 3 * TBV_NATIVE_DATA_MAX_PAYLOAD);
	assert(!tbv_qp_hold_send_locked(&q, &s1));
	tbv_pace_charge_locked(&q.pace_inflight, &s1.pace_charged, s1.nfrags,
			       &s1.sent_ns);

	init_read(&q, &r1, 101, 2 * TBV_NATIVE_DATA_MAX_PAYLOAD);
	assert(tbv_qp_dispatch_pending_reads(&q, &r1) == 0);
	assert(!r1.dispatched && r1.pace_deferred && st.data_wr_pace_deferred.counter == 1);

	init_send(&q, &s2, 102, TBV_NATIVE_DATA_MAX_PAYLOAD);
	assert(tbv_qp_hold_send_locked(&q, &s2));

	/* Complete s1, then release: r1 (101) MUST go before s2 (102). */
	assert(tbv_qp_complete_send_ordered(&q, 100, 0, false, &complete, NULL, NULL));
	tbv_qp_release_held_sends(&q);
	assert(posted_count == 2 && posted_psns[0] == 101 && posted_psns[1] == 102);
	assert(r1.dispatched && !r1.pace_deferred && r1.pace_charged);
	assert(q.pace_inflight == 3);

	/* Case B: SEND(103, 3, pace-held) ahead of READ(104, 1) -> READ waits behind SEND. */
	init_send(&q, &s1, 103, 3 * TBV_NATIVE_DATA_MAX_PAYLOAD);
	assert(tbv_qp_hold_send_locked(&q, &s1));
	assert(s1.pace_deferred);
	init_read(&q, &r1, 104, TBV_NATIVE_DATA_MAX_PAYLOAD);
	assert(tbv_qp_dispatch_pending_reads(&q, &r1) == 0);
	assert(!r1.dispatched);
}

static void test_rnr_unpost_flush_reset(void)
{
	struct tbv_state st;
	struct tbv_qp q;
	struct tbv_send_ctx s1, s2;
	struct tbv_read_ctx r1;
	struct tbv_read_resp_ctx rr1;
	LIST_HEAD(complete);
	LIST_HEAD(flush);

	init_qp(&q, &st, 0x10, 0);
	init_send(&q, &s1, 100, 4 * TBV_NATIVE_DATA_MAX_PAYLOAD);
	tbv_pace_charge_locked(&q.pace_inflight, &s1.pace_charged, s1.nfrags,
			       &s1.sent_ns);
	/* No double-charge. */
	tbv_pace_charge_locked(&q.pace_inflight, &s1.pace_charged, s1.nfrags,
			       &s1.sent_ns);
	assert(q.pace_inflight == 4);

	/* RNR ACK uncharges; duplicate RNR does not underflow. */
	assert(tbv_qp_note_rnr_ack(&q, 100, &complete, NULL));
	assert(s1.rnr_waiting && !s1.pace_charged && q.pace_inflight == 0);
	assert(tbv_qp_note_rnr_ack(&q, 100, &complete, NULL));
	assert(q.pace_inflight == 0 && warn_count == 0);

	/* Simulate RNR retry recharge + tail unpost. */
	tbv_pace_charge_locked(&q.pace_inflight, &s1.pace_charged, s1.nfrags,
			       &s1.sent_ns);
	init_send(&q, &s2, 101, 2 * TBV_NATIVE_DATA_MAX_PAYLOAD);
	tbv_pace_charge_locked(&q.pace_inflight, &s2.pace_charged, s2.nfrags,
			       &s2.sent_ns);
	assert(q.pace_inflight == 6);
	assert(tbv_qp_unpost_send(&q, &s2, false) == 0); /* TBV_UNPOST_DONE */
	assert(q.pace_inflight == 4 && !s2.pace_charged);

	/* Add a dispatched read and a read_resp, then reset + flush. */
	init_read(&q, &r1, 101, 3 * TBV_NATIVE_DATA_MAX_PAYLOAD);
	r1.dispatched = true;
	q.reads_inflight = 1;
	tbv_pace_charge_locked(&q.pace_inflight, &r1.pace_charged, r1.nfrags,
			       &r1.sent_ns);
	assert(q.pace_inflight == 7);

	memset(&rr1, 0, sizeof(rr1));
	rr1.tqp = &q;
	rr1.nfrags = 2;
	rr1.refs = 1;
	INIT_LIST_HEAD(&rr1.node);
	INIT_LIST_HEAD(&rr1.retry_node);
	assert(tbv_qp_queue_read_resp(&q, &rr1, q.reset_gen, NULL));
	assert(q.read_resp_inflight == 2 && rr1.pace_charged);

	tbv_qp_reset_locked(&q);
	assert(q.route_dst == 0 && q.route_via == 0 && q.route_bw_mbps == 0);
	assert(q.pace_window == TBV_PACE_INIT_WINDOW);
	assert(q.read_resp_window == TBV_PACE_INIT_WINDOW);
	assert(q.pace_inflight == 0 && q.read_resp_inflight == 0);

	/* Post-reset flush must not underflow or WARN. */
	tbv_qp_flush_sends(&q, &flush);
	tbv_qp_flush_reads(&q, &flush);
	tbv_qp_cancel_read_resps(&q, &flush);
	assert(q.pace_inflight == 0 && q.read_resp_inflight == 0 && warn_count == 0);
}

static void test_rtt_bdp_and_timeout_backoff(void)
{
	struct tbv_state st;
	struct tbv_qp q;
	struct tbv_send_ctx s1, s2;
	struct tbv_read_resp_ctx rr1, rr2;
	LIST_HEAD(retry_sends);
	LIST_HEAD(completed_sends);
	LIST_HEAD(timed_out_reads);
	LIST_HEAD(retry_rr);
	LIST_HEAD(drop_rr);
	LIST_HEAD(exp_rr);
	bool tx_failed = false;

	/* RTT EWMA and BDP cap clamping. */
	init_qp(&q, &st, 0x10, 20000);
	mock_ktime_ns = 2000000000ULL;
	tbv_pace_update_rtt_locked(&q, mock_ktime_ns - 800000ULL);
	assert(q.pace_rtt_us == 800);
	/* BDP(20000, 800) = 20000*800/32768 + 64 = 488 + 64 = 552. */
	assert(q.pace_max_window == 552);
	tbv_pace_update_rtt_locked(&q, mock_ktime_ns - 1600000ULL);
	assert(q.pace_rtt_us == 900);

	/* Small bw clamps pace_window down to pace_max_window. */
	q.route_bw_mbps = 1000;
	q.pace_rtt_us = 0;
	q.pace_window = 256;
	tbv_pace_update_rtt_locked(&q, mock_ktime_ns - 100000ULL);
	assert(q.pace_max_window == 67 && q.pace_window == 67);

	/* Reap skips pace_deferred send and halves active send once per RTT. */
	init_qp(&q, &st, 0x10, 0);
	q.pace_rtt_us = 2000; /* min_gap_ns = 2ms */
	init_send(&q, &s1, 100, 4096);
	s1.pace_deferred = true;
	s1.queued_jiffies = 100;
	init_send(&q, &s2, 101, 4096);
	s2.queued_jiffies = 100;
	jiffies = 500;
	mock_ktime_ns = 5000000000ULL;

	tbv_qp_timeout_reap_tx(&q, &retry_sends, &completed_sends,
			       &timed_out_reads, jiffies, 100, &tx_failed);
	assert(s1.pace_deferred && !s1.retrying);
	assert(s2.retrying && q.pace_window == 128);
	assert(st.data_wr_pace_backoff_timeout.counter == 1);

	/* Second timeout within 1 RTT (< 2ms) must NOT halve again. */
	s2.retrying = false;
	mock_ktime_ns += 500000ULL;
	tbv_qp_timeout_reap_tx(&q, &retry_sends, &completed_sends,
			       &timed_out_reads, jiffies, 100, &tx_failed);
	assert(q.pace_window == 128);
	assert(st.data_wr_pace_backoff_timeout.counter == 1);

	/* Advance past RTT repeatedly down to TBV_PACE_MIN_WINDOW (16). */
	for (int i = 0; i < 6; i++) {
		mock_ktime_ns += 3000000ULL;
		s2.retrying = false;
		tbv_qp_timeout_reap_tx(&q, &retry_sends, &completed_sends,
				       &timed_out_reads, jiffies, 100,
				       &tx_failed);
	}
	assert(q.pace_window == TBV_PACE_MIN_WINDOW);

	/* Read-response window backoff + pace_deferred skip. */
	memset(&rr1, 0, sizeof(rr1));
	rr1.tqp = &q;
	rr1.nfrags = 2;
	rr1.refs = 1;
	rr1.pace_deferred = true;
	rr1.queued_jiffies = 100;
	rr1.held_jiffies = 400;
	INIT_LIST_HEAD(&rr1.node);
	INIT_LIST_HEAD(&rr1.retry_node);
	list_add_tail(&rr1.node, &q.pending_read_resps);

	memset(&rr2, 0, sizeof(rr2));
	rr2.tqp = &q;
	rr2.nfrags = 2;
	rr2.refs = 1;
	rr2.response_sent = true;
	rr2.queued_jiffies = 100;
	rr2.held_jiffies = 400;
	INIT_LIST_HEAD(&rr2.node);
	INIT_LIST_HEAD(&rr2.retry_node);
	list_add_tail(&rr2.node, &q.pending_read_resps);

	tbv_qp_timeout_reap_read_resps(&q, &retry_rr, &drop_rr, &exp_rr,
				       jiffies, 100, 800);
	assert(!rr1.retrying && rr2.retrying);
	assert(q.read_resp_window == 128);
	assert(st.data_wr_pace_backoff_timeout.counter == 5);
}

static void test_read_resp_pacing(void)
{
	struct tbv_state st;
	struct tbv_qp q;
	struct tbv_read_resp_ctx rr1, rr2;
	bool send_now = false;

	init_qp(&q, &st, 0x10, 0);
	q.read_resp_window = 4;

	memset(&rr1, 0, sizeof(rr1));
	rr1.tqp = &q;
	rr1.nfrags = 3;
	rr1.req.psn = 50;
	rr1.refs = 1;
	INIT_LIST_HEAD(&rr1.node);
	INIT_LIST_HEAD(&rr1.retry_node);
	assert(tbv_qp_queue_read_resp(&q, &rr1, q.reset_gen, &send_now));
	assert(send_now && !rr1.pace_deferred && rr1.pace_charged);
	assert(q.read_resp_inflight == 3);

	memset(&rr2, 0, sizeof(rr2));
	rr2.tqp = &q;
	rr2.nfrags = 2;
	rr2.req.psn = 51;
	rr2.refs = 1;
	INIT_LIST_HEAD(&rr2.node);
	INIT_LIST_HEAD(&rr2.retry_node);
	assert(tbv_qp_queue_read_resp(&q, &rr2, q.reset_gen, &send_now));
	assert(!send_now && rr2.pace_deferred && !rr2.pace_charged);
	assert(q.read_resp_inflight == 3);
	assert(st.data_read_resp_pace_deferred.counter == 1);

	assert(tbv_qp_take_read_resp(&q, 50, q.reset_gen) == &rr1);
	assert(q.read_resp_inflight == 0 && !rr1.pace_charged);
}

static void test_held_send_expiry_behind_unacked_head(void)
{
	struct tbv_state st;
	struct tbv_qp q;
	struct tbv_send_ctx s0, s1;
	struct tbv_read_ctx r0;

	init_qp(&q, &st, 0x10, 0);
	q.pace_window = 4;
	q.tx_timeout = 10;
	mock_send_post_ret = -ENOMEM;

	/* s0 is already posted and un-ACKed at the head of pending_sends. */
	init_send(&q, &s0, 100, 2 * TBV_NATIVE_DATA_MAX_PAYLOAD);
	tbv_pace_charge_locked(&q.pace_inflight, &s0.pace_charged, s0.nfrags,
			       &s0.sent_ns);

	/* r0 is undispatched, so s1 behind it is held on held_sends. */
	init_read(&q, &r0, 101, TBV_NATIVE_DATA_MAX_PAYLOAD);
	init_send(&q, &s1, 102, 2 * TBV_NATIVE_DATA_MAX_PAYLOAD);
	assert(tbv_qp_hold_send_locked(&q, &s1));
	assert(q.pace_inflight == 2 && !list_empty(&q.held_sends));

	/* r0 completes and leaves pending_reads; s0 remains un-ACKed ahead of s1. */
	list_del_init(&r0.node);
	assert(tbv_qp_held_send_ready_locked(&q));

	jiffies = 2000;
	tbv_qp_release_held_sends(&q);
	assert(s1.busy_jiffies == 2000 && s1.pace_deferred && !s1.pace_charged);
	assert(q.pace_inflight == 2 && !list_empty(&q.held_sends));

	/*
	 * Advance past limit (10 * 8 = 80): s1 expires behind un-ACKed s0.
	 * failed cannot drain past s0, so s1 must still uncharge
	 * pace_inflight, clear pace_deferred, and mark the QP ERR.
	 */
	jiffies = 2080;
	tbv_qp_release_held_sends(&q);
	assert(s1.ready && s1.completion_status == -ETIMEDOUT);
	assert(!s1.pace_deferred && !s1.pace_charged);
	assert(q.pace_inflight == 2);
	assert(list_empty(&q.held_sends));
	assert(s1.completions == 0);
	assert(q.errors_marked == 1 && q.state == IB_QPS_ERR);
	assert(st.data_wr_retry_exhausted.counter == 1);
	mock_send_post_ret = 0;
}

static void test_read_resp_fifo_and_hold_expiry(void)
{
	struct tbv_state st;
	struct tbv_qp q;
	struct tbv_read_resp_ctx rr0, rr1, rr2;
	LIST_HEAD(retry_rr);
	LIST_HEAD(drop_rr);
	LIST_HEAD(exp_rr);
	bool send_now = false;

	init_qp(&q, &st, 0x10, 0);
	q.read_resp_window = 4;
	jiffies = 1000;

	/* rr0 (2 frags) admitted; inflight = 2. */
	memset(&rr0, 0, sizeof(rr0));
	rr0.tqp = &q;
	rr0.nfrags = 2;
	rr0.req.psn = 60;
	rr0.refs = 1;
	INIT_LIST_HEAD(&rr0.node);
	INIT_LIST_HEAD(&rr0.retry_node);
	assert(tbv_qp_queue_read_resp(&q, &rr0, q.reset_gen, &send_now));
	assert(send_now && !rr0.pace_deferred && rr0.pace_charged);
	rr0.response_sent = true;
	rr0.queued_jiffies = 1000;
	rr0.rerequested = true; /* Keep rr0 out of hold-expiry below. */

	/* rr1 (4 frags) > remaining window -> deferred. */
	memset(&rr1, 0, sizeof(rr1));
	rr1.tqp = &q;
	rr1.nfrags = 4;
	rr1.req.psn = 61;
	rr1.refs = 1;
	INIT_LIST_HEAD(&rr1.node);
	INIT_LIST_HEAD(&rr1.retry_node);
	assert(tbv_qp_queue_read_resp(&q, &rr1, q.reset_gen, &send_now));
	assert(!send_now && rr1.pace_deferred && !rr1.pace_charged);

	/*
	 * rr2 (1 frag) fits 2 + 1 <= 4, but MUST defer behind rr1 so large rr1
	 * is not starved by smaller READs.
	 */
	memset(&rr2, 0, sizeof(rr2));
	rr2.tqp = &q;
	rr2.nfrags = 1;
	rr2.req.psn = 62;
	rr2.refs = 1;
	INIT_LIST_HEAD(&rr2.node);
	INIT_LIST_HEAD(&rr2.retry_node);
	jiffies = 1100;
	assert(tbv_qp_queue_read_resp(&q, &rr2, q.reset_gen, &send_now));
	assert(!send_now && rr2.pace_deferred && !rr2.pace_charged);
	assert(st.data_read_resp_pace_deferred.counter == 2);
	assert(q.read_resp_inflight == 2);

	/* Before hold expiry (200 < 800), deferred entries are not retried. */
	jiffies = 1200;
	tbv_qp_timeout_reap_read_resps(&q, &retry_rr, &drop_rr, &exp_rr,
				       jiffies, 100, 800);
	assert(list_empty(&exp_rr) && list_empty(&drop_rr));
	assert(rr1.pace_deferred && rr2.pace_deferred);

	/* At rr1 hold expiry (1800 >= 1000 + 800), rr1 expires cleanly. */
	jiffies = 1800;
	tbv_qp_timeout_reap_read_resps(&q, &retry_rr, &drop_rr, &exp_rr,
				       jiffies, 100, 800);
	assert(!list_empty(&exp_rr) && exp_rr.next == &rr1.retry_node);
	assert(!rr1.pace_deferred && rr1.closing && !rr1.pace_charged);
	assert(rr2.pace_deferred && !rr2.closing);
	assert(q.read_resp_inflight == 2);
}

static void test_unqueue_read_redispatch(void)
{
	struct tbv_state st;
	struct tbv_qp q;
	struct tbv_read_ctx r0, r1;

	init_qp(&q, &st, 0x10, 0);
	q.pace_window = 2;

	init_read(&q, &r0, 100, 2 * TBV_NATIVE_DATA_MAX_PAYLOAD);
	r0.dispatched = true;
	q.reads_inflight = 1;
	tbv_pace_charge_locked(&q.pace_inflight, &r0.pace_charged, r0.nfrags,
			       &r0.sent_ns);

	init_read(&q, &r1, 101, TBV_NATIVE_DATA_MAX_PAYLOAD);
	r1.pace_deferred = true;

	q.schedules = 0;
	assert(tbv_qp_unqueue_read(&q, &r0));
	assert(q.pace_inflight == 0 && !r0.pace_charged && q.reads_inflight == 0);
	assert(q.reads_redispatch && q.schedules == 1);
}

static void test_reset_state_blocks_tx_and_reap(void)
{
	struct tbv_state st;
	struct tbv_qp q;
	struct tbv_send_ctx s0, s1;
	struct tbv_read_ctx r0;
	struct tbv_read_resp_ctx rr0, rr1;
	LIST_HEAD(retry_sends);
	LIST_HEAD(completed_sends);
	LIST_HEAD(timed_out_reads);
	LIST_HEAD(retry_rr);
	LIST_HEAD(drop_rr);
	LIST_HEAD(exp_rr);
	bool tx_failed = false;

	init_qp(&q, &st, 0x10, 0);
	init_send(&q, &s0, 100, TBV_NATIVE_DATA_MAX_PAYLOAD);
	s0.queued_jiffies = 100;
	tbv_pace_charge_locked(&q.pace_inflight, &s0.pace_charged, s0.nfrags,
			       &s0.sent_ns);
	init_send(&q, &s1, 101, TBV_NATIVE_DATA_MAX_PAYLOAD);
	list_add_tail(&s1.hold_node, &q.held_sends);
	init_read(&q, &r0, 102, TBV_NATIVE_DATA_MAX_PAYLOAD);

	memset(&rr0, 0, sizeof(rr0));
	rr0.tqp = &q;
	rr0.nfrags = 1;
	rr0.refs = 1;
	rr0.pace_deferred = true;
	INIT_LIST_HEAD(&rr0.node);
	INIT_LIST_HEAD(&rr0.retry_node);
	list_add_tail(&rr0.node, &q.pending_read_resps);

	memset(&rr1, 0, sizeof(rr1));
	rr1.tqp = &q;
	rr1.nfrags = 2;
	rr1.refs = 1;
	rr1.queued_jiffies = 100;
	tbv_pace_charge_locked(&q.read_resp_inflight, &rr1.pace_charged,
			       rr1.nfrags, &rr1.sent_ns);
	INIT_LIST_HEAD(&rr1.node);
	INIT_LIST_HEAD(&rr1.retry_node);
	list_add_tail(&rr1.node, &q.pending_read_resps);

	q.state = IB_QPS_RESET;
	assert(!tbv_qp_hold_send_locked(&q, &s0));
	assert(!tbv_qp_held_send_ready_locked(&q));
	assert(tbv_qp_dispatch_pending_reads(&q, NULL) == 0 && !r0.dispatched);

	jiffies = 500;
	tbv_qp_timeout_reap_tx(&q, &retry_sends, &completed_sends,
			       &timed_out_reads, jiffies, 100, &tx_failed);
	assert(list_empty(&retry_sends));
	assert(s0.ready && !s0.pace_charged && q.pace_inflight == 0);

	tbv_qp_timeout_reap_read_resps(&q, &retry_rr, &drop_rr, &exp_rr,
				       jiffies, 100, 800);
	assert(list_empty(&retry_rr) && list_empty(&q.pending_read_resps));
	assert(!rr0.pace_deferred && !rr1.pace_charged &&
	       q.read_resp_inflight == 0);
}

static void test_ecn_backoff_and_aimd_recovery(void)
{
	struct tbv_state st;
	struct tbv_qp q;
	struct tbv_send_ctx s;
	struct tbv_read_ctx r;
	LIST_HEAD(complete);
	unsigned long flags;
	u32 psn = 200;

	init_qp(&q, &st, 0x10, 0);
	q.pace_rtt_us = 2000; /* min_gap_ns = 2ms */
	q.pace_max_window = 32;
	q.pace_window = 64;
	q.pace_acked_frames = 50;
	mock_ktime_ns = 6000000000ULL;

	/* F_CONGESTED halves window once per RTT, resets acked_frames, counts ECN. */
	init_send(&q, &s, psn++, 4 * TBV_NATIVE_DATA_MAX_PAYLOAD);
	assert(tbv_qp_complete_send_ordered(&q, s.psn, 0, true, &complete, NULL, NULL));
	assert(q.pace_window == 32);
	assert(q.pace_acked_frames == 0);
	assert(st.data_wr_pace_backoff_ecn.counter == 1);

	/* Second F_CONGESTED within 1 RTT (< 2ms) does not halve again or add +1. */
	mock_ktime_ns += 500000ULL;
	init_send(&q, &s, psn++, 40 * TBV_NATIVE_DATA_MAX_PAYLOAD);
	assert(tbv_qp_complete_send_ordered(&q, s.psn, 0, true, &complete, NULL, NULL));
	assert(q.pace_window == 32);
	assert(q.pace_acked_frames == 0);
	assert(st.data_wr_pace_backoff_ecn.counter == 1);

	/* Advance past RTT -> halves 32 -> 16 (TBV_PACE_MIN_WINDOW). */
	mock_ktime_ns += 3000000ULL;
	init_send(&q, &s, psn++, TBV_NATIVE_DATA_MAX_PAYLOAD);
	assert(tbv_qp_complete_send_ordered(&q, s.psn, 0, true, &complete, NULL, NULL));
	assert(q.pace_window == TBV_PACE_MIN_WINDOW);
	assert(st.data_wr_pace_backoff_ecn.counter == 2);

	/* Already at MIN_WINDOW: does not go lower or increment ECN counter. */
	mock_ktime_ns += 3000000ULL;
	init_send(&q, &s, psn++, TBV_NATIVE_DATA_MAX_PAYLOAD);
	assert(tbv_qp_complete_send_ordered(&q, s.psn, 0, true, &complete, NULL, NULL));
	assert(q.pace_window == TBV_PACE_MIN_WINDOW);
	assert(st.data_wr_pace_backoff_ecn.counter == 2);

	/* Retried non-congested completion does NOT trigger additive increase. */
	init_send(&q, &s, psn++, 16 * TBV_NATIVE_DATA_MAX_PAYLOAD);
	s.retries = 1;
	assert(tbv_qp_complete_send_ordered(&q, s.psn, 0, false, &complete, NULL, NULL));
	assert(q.pace_window == TBV_PACE_MIN_WINDOW);
	assert(q.pace_acked_frames == 0);

	/* Clean completions recover +1/window all the way back to pace_max_window (32). */
	init_send(&q, &s, psn++, 8 * TBV_NATIVE_DATA_MAX_PAYLOAD);
	assert(tbv_qp_complete_send_ordered(&q, s.psn, 0, false, &complete, NULL, NULL));
	assert(q.pace_window == 16 && q.pace_acked_frames == 8);
	init_send(&q, &s, psn++, 8 * TBV_NATIVE_DATA_MAX_PAYLOAD);
	assert(tbv_qp_complete_send_ordered(&q, s.psn, 0, false, &complete, NULL, NULL));
	assert(q.pace_window == 17 && q.pace_acked_frames == 0);

	while (q.pace_window < q.pace_max_window) {
		init_send(&q, &s, psn++, TBV_NATIVE_DATA_MAX_PAYLOAD);
		assert(tbv_qp_complete_send_ordered(&q, s.psn, 0, false,
						    &complete, NULL, NULL));
	}
	assert(q.pace_window == 32);

	/* Further clean completions stay capped at pace_max_window. */
	init_send(&q, &s, psn++, 64 * TBV_NATIVE_DATA_MAX_PAYLOAD);
	assert(tbv_qp_complete_send_ordered(&q, s.psn, 0, false, &complete, NULL, NULL));
	assert(q.pace_window == 32);

	/* RDMA_READ_RESP completion: congested halves, clean recovers. */
	mock_ktime_ns += 3000000ULL;
	init_read(&q, &r, psn++, 4 * TBV_NATIVE_DATA_MAX_PAYLOAD);
	r.congested = true;
	assert(tbv_qp_complete_read_ordered(&q, &r, 0));
	assert(q.pace_window == 16 && q.pace_acked_frames == 0);
	assert(st.data_wr_pace_backoff_ecn.counter == 3);

	init_read(&q, &r, psn++, 16 * TBV_NATIVE_DATA_MAX_PAYLOAD);
	assert(tbv_qp_complete_read_ordered(&q, &r, 0));
	assert(q.pace_window == 17 && q.pace_acked_frames == 0);

	/* Responder read_resp_window AIMD: ECN halving and cap at pace_max_window. */
	q.read_resp_window = 40;
	q.read_resp_acked_frames = 10;
	spin_lock_irqsave(&q.lock, flags);
	mock_ktime_ns += 3000000ULL;
	tbv_pace_aimd_locked(&q, &q.read_resp_window,
			     &q.read_resp_acked_frames,
			     &q.read_resp_last_reduce_ns, q.pace_max_window,
			     4, true, true);
	assert(q.read_resp_window == 20 && q.read_resp_acked_frames == 0);
	assert(st.data_wr_pace_backoff_ecn.counter == 4);

	while (q.read_resp_window < q.pace_max_window)
		tbv_pace_aimd_locked(&q, &q.read_resp_window,
				     &q.read_resp_acked_frames,
				     &q.read_resp_last_reduce_ns,
				     q.pace_max_window, 4, false, true);
	tbv_pace_aimd_locked(&q, &q.read_resp_window,
			     &q.read_resp_acked_frames,
			     &q.read_resp_last_reduce_ns, q.pace_max_window,
			     40, false, true);
	assert(q.read_resp_window == q.pace_max_window);
	spin_unlock_irqrestore(&q.lock, flags);
}

static void test_relay_congested_marking(void)
{
	struct tbv_path p;
	struct tbv_data_frame f0, f1;
	struct tbv_native_data_header hdr = {
		.opcode = TBV_NATIVE_DATA_OP_RDMA_WRITE,
		.flags = TBV_NATIVE_DATA_F_LAST,
		.dest_qp = 10,
		.src_qp = 20,
		.psn = 1,
		.length = 64,
		.imm_data = 64,
		.routed = 1,
		.hop_limit = 7,
		.route_dst = 0x11,
		.route_src = 0x22,
	};
	struct tbv_native_data_header parsed;
	u8 in_buf[TBV_NATIVE_DATA_HDR_SIZE + 64];
	bool marked = false;

	memset(in_buf, 0, sizeof(in_buf));
	assert(tbv_native_data_build_header(in_buf, sizeof(in_buf), &hdr) ==
	       (int)TBV_NATIVE_DATA_HDR_SIZE);

	memset(&p, 0, sizeof(p));
	p.state = TBV_PATH_TUNNEL_ENABLED;
	p.tx_frame_count = 1024;
	p.tx_free_count = 2;
	INIT_LIST_HEAD(&p.tx_free);
	INIT_LIST_HEAD(&f0.node);
	INIT_LIST_HEAD(&f1.node);
	list_add_tail(&f0.node, &p.tx_free);
	list_add_tail(&f1.node, &p.tx_free);

	mock_enqueue_ret = 0;

	/* At 255 -> 256 queued (== max / 2): NOT marked. */
	p.relay_queued.counter = 255;
	mock_enqueued_frame = NULL;
	assert(tbv_path_relay_send(&p, in_buf, sizeof(in_buf), 512, NULL, NULL,
				   &marked) == 0);
	assert(!marked && mock_enqueued_frame == &f0);
	assert(!(f0.buf[TBV_NATIVE_DATA_FLAGS_OFFSET] &
		 TBV_NATIVE_DATA_F_CONGESTED));

	/* At 256 -> 257 queued (> max / 2): marked on TX frame only, not in_buf. */
	mock_enqueued_frame = NULL;
	assert(tbv_path_relay_send(&p, in_buf, sizeof(in_buf), 512, NULL, NULL,
				   &marked) == 0);
	assert(marked && mock_enqueued_frame == &f1);
	assert(f1.buf[TBV_NATIVE_DATA_FLAGS_OFFSET] &
	       TBV_NATIVE_DATA_F_CONGESTED);
	assert(!(in_buf[TBV_NATIVE_DATA_FLAGS_OFFSET] &
		 TBV_NATIVE_DATA_F_CONGESTED));
	assert(!tbv_native_data_parse_header(f1.buf, f1.len, &parsed));
	assert(parsed.flags ==
	       (TBV_NATIVE_DATA_F_LAST | TBV_NATIVE_DATA_F_CONGESTED));
}

/*
 * A routed QP without an ACK timeout whose link turned exclusive
 * (tbv_qp_fail_unresent_on_exclusive()), walking the posting order: its
 * oldest send that left and is not answered fails as retries exhausted,
 * once. One waiting out an RNR NAK was answered and its RNR timer sends
 * it again on the new link: then nothing fails.
 */
static void test_fail_unresent_on_exclusive(void)
{
	struct tbv_state st;
	struct tbv_qp q;
	struct tbv_send_ctx s0, s1;

	init_qp(&q, &st, 7, 10000);
	q.no_resend = true;
	init_send(&q, &s0, 100, 64);
	init_send(&q, &s1, 101, 64);
	list_add_tail(&s0.sqe.node, &q.sq_order);
	list_add_tail(&s1.sqe.node, &q.sq_order);
	/* A QP that sends again fails nothing. */
	q.no_resend = false;
	assert(!tbv_qp_fail_unresent_on_exclusive(&q));
	q.no_resend = true;
	/* The oldest waits out an RNR NAK: nothing fails, the next neither. */
	s0.rnr_waiting = true;
	assert(!tbv_qp_fail_unresent_on_exclusive(&q));
	assert(!s0.ready && !s1.ready && !s0.completions && !s1.completions);
	assert(!st.data_wr_timeout.counter && s0.refs == 1 && s1.refs == 1);
	/* A later send waiting out an RNR NAK behind the oldest: the oldest fails. */
	s0.rnr_waiting = false;
	s1.rnr_waiting = true;
	assert(tbv_qp_fail_unresent_on_exclusive(&q));
	assert(s0.ready && s0.completions == 1 && s0.completion_status == -ETIMEDOUT);
	assert(!s1.ready && !s1.completions && s1.refs == 1);
	assert(st.data_wr_timeout.counter == 1);
	s0.sqe.done = true;
	/* Now the oldest not done is the one waiting: nothing more. */
	assert(!tbv_qp_fail_unresent_on_exclusive(&q));
	assert(!s1.completions && st.data_wr_timeout.counter == 1);
	/* A QP in ERR flushes; this fails nothing. */
	s1.rnr_waiting = false;
	q.state = IB_QPS_ERR;
	assert(!tbv_qp_fail_unresent_on_exclusive(&q));
	assert(!s1.completions && st.data_wr_timeout.counter == 1);
}

/*
 * tbv_send_fail_posted() reports only a failure it made: a send answered
 * between its caller's look and the call (ready with status 0, pending
 * behind an older one) is not failed, so nothing counts or logs it.
 */
static void test_fail_posted_answered(void)
{
	struct tbv_state st;
	struct tbv_qp q;
	struct tbv_send_ctx s0, s1;
	LIST_HEAD(complete);
	bool set = false;

	init_qp(&q, &st, 7, 10000);
	init_send(&q, &s0, 100, 64);
	init_send(&q, &s1, 101, 64);
	/* s1 ACKed: ready with status 0, held behind s0. */
	assert(tbv_qp_complete_send_ordered(&q, 101, 0, false, &complete, NULL, &set));
	assert(set && list_empty(&complete) && s1.ready && !s1.completion_status);
	/* Found again, but it was ready: not set. */
	assert(tbv_qp_complete_send_ordered(&q, 101, -EIO, false, &complete, NULL, &set));
	assert(!set && !s1.completion_status && list_empty(&complete));
	assert(!tbv_qp_complete_send_ordered(&q, 105, 0, false, &complete, NULL, &set) && !set);
	assert(!tbv_send_fail_posted(&s1, -ETIMEDOUT));
	assert(!s1.completion_status && !s1.completions && s1.refs == 1);
	/* s0 fails: set, and s1 follows with its own status. */
	assert(tbv_send_fail_posted(&s0, -ETIMEDOUT));
	assert(s0.completions == 1 && s0.completion_status == -ETIMEDOUT);
	assert(s1.completions == 1 && !s1.completion_status);
	assert(list_empty(&q.pending_sends));
}

int main(void)
{
	test_fail_unresent_on_exclusive();
	test_fail_posted_answered();
	test_admit_and_large_msg();
	test_send_deferral_and_ack_release();
	test_psn_order_sends_and_reads();
	test_rnr_unpost_flush_reset();
	test_rtt_bdp_and_timeout_backoff();
	test_read_resp_pacing();
	test_held_send_expiry_behind_unacked_head();
	test_read_resp_fifo_and_hold_expiry();
	test_unqueue_read_redispatch();
	test_reset_state_blocks_tx_and_reap();
	test_ecn_backoff_and_aimd_recovery();
	test_relay_congested_marking();
	assert(warn_count == 0);
	puts("routed pacing: PASS (window admit, large-msg no-deadlock, PSN order, RNR/unpost/flush/reset, RTT/BDP, once-per-RTT backoff, ECN AIMD, relay marking, exclusive-link failure skips an RNR wait, only a failure made is reported)");
	return 0;
}
'''

run_c('routed-pacing', shim + body + test)
