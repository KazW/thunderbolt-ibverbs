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
    'tbv_rx_lock_gen', 'tbv_qp_try_consume_remote_recv_credit',
    'tbv_qp_consume_remote_recv_credit', 'tbv_qp_return_remote_recv_credit'))
shim = r'''
#include <assert.h>
#include <errno.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
typedef uint32_t u32;
#define READ_ONCE(x) (x)
#define spin_lock_irqsave(l,f) ((f) = 0, (void)(l))
#define spin_unlock_irqrestore(l,f) ((void)(l), (void)(f))
#define check_add_overflow(a,b,p) __builtin_add_overflow((a),(b),(p))
struct mutex { int held; };
static void mutex_lock(struct mutex *m) { assert(!m->held); m->held = 1; }
static void mutex_unlock(struct mutex *m) { assert(m->held); m->held = 0; }
typedef struct { long counter; } atomic64_t;
static void atomic64_inc(atomic64_t *v) { v->counter++; }
static void wake_up_all(int *w) { (void)w; }
enum ib_qp_state { IB_QPS_RESET, IB_QPS_INIT, IB_QPS_RTR, IB_QPS_RTS,
		   IB_QPS_ERR = 6 };
enum tbv_rx_endpoint_status {
	TBV_RX_ENDPOINT_OK,
	TBV_RX_ENDPOINT_UNCONNECTED,
	TBV_RX_ENDPOINT_BAD_PEER,
	TBV_RX_ENDPOINT_QP_ERROR,
};
struct tbv_native_data_header { u32 dest_qp, src_qp, imm_data; };
struct tbv_state { atomic64_t data_rx_unconnected_qp; };
struct tbv_qp {
	struct { u32 qp_num; } base;
	struct { u32 dest_qp_num; } attr;
	struct tbv_state *owner;
	int lock;
	struct mutex rx_lock;
	int credit_wait;
	enum ib_qp_state state;
	bool closing;
	bool dest_qp_known;
	bool early_remote_recv_credit_src_known;
	u32 early_remote_recv_credit_src_qp;
	u32 remote_recv_credits;
	u32 reset_gen;
};
'''
test = r'''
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

	puts("qp reuse: PASS (old-peer frames and credits after a reset dropped; a credit returns to its generation only)");
	return 0;
}
'''
run_c('qp-reuse', shim + body + test)
