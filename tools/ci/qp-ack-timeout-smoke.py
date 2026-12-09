#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0
"""Run the production ACK timeout of a QP from IB_QP_TIMEOUT and qp_timeout_ms,
and what a QP without one does with a frame a path reset lost."""
from smoke_support import ROOT, declaration, functions, run_c

ibdev = (ROOT / 'kernel/ibdev.c').read_text()
reliability = (ROOT / 'proto/reliability.c').read_text()
# Its return type is on the line before the name.
tx_timeout = declaration(
    ibdev, r"^static [^\n]*\ntbv_qp_tx_timeout_jiffies_locked\([^;{]*?^\{[\s\S]*?^\}")
body = "\n".join([
    functions(reliability, ('tbv_rel_ack_timeout_ns',)),
    functions(ibdev, ('tbv_qp_fallback_timeout_jiffies',
                      'tbv_verbs_ack_timeout_jiffies')),
    tx_timeout,
    functions(ibdev, ('tbv_qp_resends_after_reset_locked',
                      'tbv_qp_reset_loss_status_locked')),
])
shim = r'''
#include <assert.h>
#include <errno.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include "proto/reliability.h"
typedef uint8_t u8;
typedef unsigned int uint;
#define HZ 250
#define READ_ONCE(x) (x)
#define lockdep_assert_held(l) ((void)(l))
static unsigned long msecs_to_jiffies(unsigned int ms)
{
	return (ms + 1000 / HZ - 1) / (1000 / HZ);
}
static unsigned long nsecs_to_jiffies(uint64_t ns)
{
	return ns / (1000000000ull / HZ);
}
enum ib_qp_state { IB_QPS_RESET, IB_QPS_INIT, IB_QPS_RTR, IB_QPS_RTS,
		   IB_QPS_ERR = 6 };
enum ib_qp_type { IB_QPT_GSI = 1, IB_QPT_RC = 2, IB_QPT_UC = 3 };
struct ib_qp_attr { u8 timeout; };
struct tbv_qp {
	int lock;
	bool closing;
	bool ack_timeout_set;
	enum ib_qp_type type;
	enum ib_qp_state state;
	struct ib_qp_attr attr;
};
static uint qp_timeout_ms = 5000;
'''
test = r'''
/* Sets IB_QP_TIMEOUT as tbv_modify_qp() does. */
static void set_timeout(struct tbv_qp *qp, u8 timeout)
{
	qp->attr.timeout = timeout;
	qp->ack_timeout_set = true;
}

int main(void)
{
	struct tbv_qp qp = { .type = IB_QPT_RC, .state = IB_QPS_RTS };
	unsigned long fallback = msecs_to_jiffies(5000);

	/* Never set: qp_timeout_ms. */
	assert(tbv_qp_tx_timeout_jiffies_locked(&qp) == fallback);
	/* 14: 4.096 us << 14, about 67 ms. */
	set_timeout(&qp, 14);
	assert(tbv_qp_tx_timeout_jiffies_locked(&qp) ==
	       nsecs_to_jiffies(4096ull << 14));
	assert(tbv_qp_tx_timeout_jiffies_locked(&qp) < fallback);
	/* 1: under a jiffy, still a timer of one. */
	set_timeout(&qp, 1);
	assert(tbv_qp_tx_timeout_jiffies_locked(&qp) == 1);

	/*
	 * 0 is an infinite timeout on IB, not a one-jiffy ACK timer: no
	 * timeout from the attribute, so qp_timeout_ms, as never set; also
	 * after a nonzero one.
	 */
	set_timeout(&qp, 0);
	assert(tbv_qp_tx_timeout_jiffies_locked(&qp) == fallback);
	assert(tbv_qp_resends_after_reset_locked(&qp));

	/*
	 * And with qp_timeout_ms=0 none at all: fb07b41's QP without a
	 * timeout. A frame a reset lost is not sent again; a running RC QP
	 * fails it as retries exhausted, one in ERR or closing flushes it.
	 */
	qp_timeout_ms = 0;
	assert(!tbv_qp_tx_timeout_jiffies_locked(&qp));
	assert(!tbv_qp_resends_after_reset_locked(&qp));
	assert(tbv_qp_reset_loss_status_locked(&qp) == -ETIMEDOUT);
	qp.state = IB_QPS_ERR;
	assert(tbv_qp_reset_loss_status_locked(&qp) == -ECANCELED);
	qp.state = IB_QPS_RTS;
	qp.closing = true;
	assert(tbv_qp_reset_loss_status_locked(&qp) == -ECANCELED);
	qp.closing = false;
	/* A nonzero IB_QP_TIMEOUT still gives one, qp_timeout_ms=0 or not. */
	set_timeout(&qp, 14);
	assert(tbv_qp_tx_timeout_jiffies_locked(&qp) ==
	       nsecs_to_jiffies(4096ull << 14));
	assert(tbv_qp_resends_after_reset_locked(&qp));

	/* A UC QP uses qp_timeout_ms whatever its attribute. */
	qp_timeout_ms = 5000;
	qp.type = IB_QPT_UC;
	set_timeout(&qp, 1);
	assert(tbv_qp_tx_timeout_jiffies_locked(&qp) == fallback);

	puts("qp ack timeout: PASS (IB_QP_TIMEOUT 0 means none: qp_timeout_ms, or no timeout and a lost frame fails as retries exhausted)");
	return 0;
}
'''
run_c('qp-ack-timeout', shim + body + test)
