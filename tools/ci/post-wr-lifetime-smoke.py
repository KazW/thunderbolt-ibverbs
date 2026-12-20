#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0
"""Verify tbv_post_send_impl and tbv_post_recv_impl never read cur->next after publishing cur."""
from smoke_support import ROOT, functions, run_c

ibdev = (ROOT / 'kernel/ibdev.c').read_text()
body = functions(ibdev, ('tbv_post_send_impl', 'tbv_post_recv_impl'))

shim = r'''
#include <assert.h>
#include <errno.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

typedef uint32_t u32;
typedef uint64_t u64;

#define container_of(p, t, m) ((t *)((char *)(p) - offsetof(t, m)))
#define READ_ONCE(x) (*(const volatile typeof(x) *)&(x))

enum ib_qp_state { IB_QPS_RESET = 0, IB_QPS_RTS = 4, IB_QPS_ERR = 6 };
enum ib_qp_type { IB_QPT_GSI = 1, IB_QPT_RC = 2 };

struct ib_sge {
	u64 addr;
	u32 length;
	u32 lkey;
};

struct ib_send_wr {
	struct ib_send_wr *next;
	u64 wr_id;
	struct ib_sge *sg_list;
	int num_sge;
	int opcode;
};

struct ib_recv_wr {
	struct ib_recv_wr *next;
	u64 wr_id;
	struct ib_sge *sg_list;
	int num_sge;
};

struct ib_qp {
	u32 qp_num;
};

struct tbv_state {
	int verbs_recv_wqes;
};

struct tbv_recv_wqe {
	u64 wr_id;
	u64 addr;
	u32 length;
	u32 lkey;
	bool kernel_dma;
};

struct tbv_qp {
	struct ib_qp base;
	struct tbv_state *owner;
	enum ib_qp_type type;
	enum ib_qp_state state;
	bool closing;
	u32 reset_gen;
	int post_lock;
	int rx_lock;
	int lock;
	struct tbv_recv_wqe recvq[8];
	u32 recvq_size;
	u32 recv_tail;
	u32 recv_count;
};

static bool dmabuf_enabled;
static bool tbv_dmabuf_verbs_enabled(void) { return dmabuf_enabled; }
static void mutex_lock(int *m) { (*m)++; }
static void mutex_unlock(int *m) { (*m)--; }
static void atomic_inc(int *v) { (*v)++; }

/* Send test hooks */
static int send_posted;
static int send_fail_at = -1;
static bool send_free_on_post;
static bool send_recycle_on_post;
static struct ib_send_wr *send_recycled_target;

static int tbv_post_send_one(struct tbv_qp *tqp, const struct ib_send_wr *wr)
{
	struct ib_send_wr *mut = (struct ib_send_wr *)wr;

	(void)tqp;
	if (send_posted == send_fail_at)
		return -ENOMEM;
	send_posted++;
	assert(send_posted <= 8);
	if (send_recycle_on_post) {
		/* Simulate ULP completing and immediately recycling wr into another live chain. */
		mut->next = send_recycled_target;
	} else if (send_free_on_post) {
		/* Simulate ULP completing and freeing wr on another CPU before return. */
		memset(mut, 0x6b, sizeof(*mut));
		free(mut);
	}
	return 0;
}

/* Recv test hooks */
static const struct ib_recv_wr *recv_pending_release;
static bool recv_free_on_unlock;
static bool recv_recycle_on_unlock;
static struct ib_recv_wr *recv_recycled_target;
static int recv_posted;
static int recv_credits_advertised;
static int recv_drain_calls;

static int tbv_validate_recv_sge(struct tbv_qp *tqp, const struct ib_sge *sge)
{
	(void)tqp;
	(void)sge;
	return 0;
}

static bool tbv_qp_accepts_kernel_dma_lkey(const struct tbv_qp *tqp, u32 lkey)
{
	(void)tqp;
	(void)lkey;
	return true;
}

static void tbv_recv_wqe_set_wr(struct tbv_qp *tqp, struct tbv_recv_wqe *wqe,
				const struct ib_recv_wr *wr)
{
	(void)tqp;
	wqe->wr_id = wr->wr_id;
	recv_pending_release = wr;
}

#define spin_lock_irqsave(l, f) do { (f) = 0; (*(l))++; } while (0)

static void spin_unlock_irqrestore(int *l, unsigned long flags)
{
	(void)flags;
	(*l)--;
	if (recv_pending_release) {
		struct ib_recv_wr *mut = (struct ib_recv_wr *)recv_pending_release;

		recv_pending_release = NULL;
		recv_posted++;
		assert(recv_posted <= 8);
		if (recv_recycle_on_unlock) {
			mut->next = recv_recycled_target;
		} else if (recv_free_on_unlock) {
			memset(mut, 0x6b, sizeof(*mut));
			free(mut);
		}
	}
}

static void tbv_qp_advertise_recv_credits(struct tbv_qp *tqp)
{
	(void)tqp;
	recv_credits_advertised++;
}

static void tbv_dmabuf_recv_posted(struct tbv_qp *tqp) { (void)tqp; }

static void tbv_rx_drain_reorder_locked(struct tbv_state *s, struct tbv_qp *tqp,
					void *path)
{
	(void)s;
	(void)tqp;
	(void)path;
	recv_drain_calls++;
}

static void tbv_qp_queue_recv_flush(struct tbv_qp *tqp, u32 gen)
{
	(void)tqp;
	(void)gen;
}
'''

cases = r'''
static void test_send_free_single(void)
{
	struct tbv_state st = {0};
	struct tbv_qp tqp = { .owner = &st, .type = IB_QPT_RC, .state = IB_QPS_RTS };
	struct ib_send_wr *wr = calloc(1, sizeof(*wr));
	const struct ib_send_wr *bad = NULL;

	assert(wr);
	wr->wr_id = 1;
	send_posted = 0;
	send_fail_at = -1;
	send_free_on_post = true;
	send_recycle_on_post = false;
	assert(tbv_post_send_impl(&tqp.base, wr, &bad) == 0);
	assert(send_posted == 1);
	assert(bad == NULL);
}

static void test_send_free_chain(void)
{
	struct tbv_state st = {0};
	struct tbv_qp tqp = { .owner = &st, .type = IB_QPT_RC, .state = IB_QPS_RTS };
	struct ib_send_wr *w1 = calloc(1, sizeof(*w1));
	struct ib_send_wr *w2 = calloc(1, sizeof(*w2));
	const struct ib_send_wr *bad = NULL;

	assert(w1 && w2);
	w1->wr_id = 10;
	w1->next = w2;
	w2->wr_id = 20;
	send_posted = 0;
	send_fail_at = -1;
	send_free_on_post = true;
	send_recycle_on_post = false;
	assert(tbv_post_send_impl(&tqp.base, w1, &bad) == 0);
	assert(send_posted == 2);
	assert(bad == NULL);
}

static void test_send_recycle_no_double_post(void)
{
	struct tbv_state st = {0};
	struct tbv_qp tqp = { .owner = &st, .type = IB_QPT_RC, .state = IB_QPS_RTS };
	struct ib_send_wr wr = { .wr_id = 30, .next = NULL };
	struct ib_send_wr unrelated = { .wr_id = 99, .next = NULL };
	const struct ib_send_wr *bad = NULL;

	send_posted = 0;
	send_fail_at = -1;
	send_free_on_post = false;
	send_recycle_on_post = true;
	send_recycled_target = &unrelated;
	assert(tbv_post_send_impl(&tqp.base, &wr, &bad) == 0);
	assert(send_posted == 1);
}

static void test_send_partial_error_bad_wr(void)
{
	struct tbv_state st = {0};
	struct tbv_qp tqp = { .owner = &st, .type = IB_QPT_RC, .state = IB_QPS_RTS };
	struct ib_send_wr *w1 = calloc(1, sizeof(*w1));
	struct ib_send_wr w2 = { .wr_id = 41, .next = NULL };
	const struct ib_send_wr *bad = NULL;

	assert(w1);
	w1->wr_id = 40;
	w1->next = &w2;
	send_posted = 0;
	send_fail_at = 1;
	send_free_on_post = true;
	send_recycle_on_post = false;
	assert(tbv_post_send_impl(&tqp.base, w1, &bad) == -ENOMEM);
	assert(send_posted == 1);
	assert(bad == &w2);
}

static void test_recv_free_chain(void)
{
	struct tbv_state st = {0};
	struct tbv_qp tqp = {
		.owner = &st,
		.type = IB_QPT_RC,
		.state = IB_QPS_RTS,
		.recvq_size = 8,
	};
	struct ib_recv_wr *r1 = calloc(1, sizeof(*r1));
	struct ib_recv_wr *r2 = calloc(1, sizeof(*r2));
	const struct ib_recv_wr *bad = NULL;

	assert(r1 && r2);
	r1->wr_id = 100;
	r1->next = r2;
	r2->wr_id = 101;
	recv_posted = 0;
	recv_credits_advertised = 0;
	recv_drain_calls = 0;
	recv_free_on_unlock = true;
	recv_recycle_on_unlock = false;
	assert(tbv_post_recv_impl(&tqp.base, r1, &bad) == 0);
	assert(recv_posted == 2);
	assert(bad == NULL);
	assert(recv_credits_advertised == 1);
	assert(recv_drain_calls == 1);
}

static void test_recv_recycle_no_double_post(void)
{
	struct tbv_state st = {0};
	struct tbv_qp tqp = {
		.owner = &st,
		.type = IB_QPT_RC,
		.state = IB_QPS_RTS,
		.recvq_size = 8,
	};
	struct ib_recv_wr r = { .wr_id = 200, .next = NULL };
	struct ib_recv_wr unrelated = { .wr_id = 299, .next = NULL };
	const struct ib_recv_wr *bad = NULL;

	recv_posted = 0;
	recv_free_on_unlock = false;
	recv_recycle_on_unlock = true;
	recv_recycled_target = &unrelated;
	assert(tbv_post_recv_impl(&tqp.base, &r, &bad) == 0);
	assert(recv_posted == 1);
}

int main(void)
{
	test_send_free_single();
	test_send_free_chain();
	test_send_recycle_no_double_post();
	test_send_partial_error_bad_wr();
	test_recv_free_chain();
	test_recv_recycle_no_double_post();
	puts("post WR lifetime: PASS (send/recv free-on-post, pool-recycle no double-post, partial bad_wr)");
	return 0;
}
'''

run_c('post-wr-lifetime', shim + body + cases)
