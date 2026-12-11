#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0
"""Run the production replies of RX that finds no receive WQE: RNR for an
empty queue, nothing for a QP in ERR."""
import re

from smoke_support import ROOT, declaration, functions, run_c

ibdev = (ROOT / 'kernel/ibdev.c').read_text()
native_data = (ROOT / 'proto/native_data.h').read_text()
body = "\n".join([
    declaration(native_data,
                r"^enum tbv_native_send_ack_status \{[\s\S]*?^\};"),
    declaration(ibdev, r"^enum tbv_recv_pop \{[\s\S]*?^\};"),
    functions(ibdev, ('tbv_qp_pop_recv', 'tbv_rx_answer_rnr',
                      'tbv_rx_qp_error_locked',
                      'tbv_rx_deliver_reorder_msg_locked',
                      'tbv_rx_deliver_reorder_write_locked',
                      'tbv_rx_deliver_block_write_locked')),
])

# Every RNR RX answers for want of a receive WQE goes through
# tbv_rx_answer_rnr(), which says none for a QP in ERR: the handlers
# too large to run here (the SEND and WRITE fragment handlers) included.
pops = re.findall(r"tbv_qp_pop_recv\(tqp", ibdev)
assert len(pops) == 8, len(pops)
rnr_sends = [m.start() for m in re.finditer(
    r"tbv_send_ack_on_path\([^;]*TBV_NATIVE_SEND_ACK_RNR", ibdev)]
assert len(rnr_sends) == 6, len(rnr_sends)
for at in rnr_sends:
    before = ibdev[:at]
    guard = before.rfind("tbv_rx_answer_rnr(state, pop)")
    pop = before.rfind("tbv_qp_pop_recv(")
    assert guard > pop > before.rfind("\n}\n"), ibdev[pop:at + 80]
# The DMA-BUF receive answers RNR only for an empty queue.
assert re.search(r"if \(pop == TBV_RECV_EMPTY\)\n\t+ret = TBV_DMABUF_RNR;",
                 ibdev)
# The GSI QP drops the MAD whatever the reason.
assert "tbv_qp_pop_recv(tqp, &wqe) != TBV_RECV_POPPED" in ibdev
# The SEND and WRITE fragment handlers drop a frame for a QP in ERR or
# closing as soon as they hold rx_lock, before anything there can answer
# it: a later fragment of a message whose fragment 0 was dropped in ERR
# would otherwise find no active receive and send an ERROR ACK ("idle
# nonzero offset", or a WRITE_IMM at a nonzero offset).
for handler in ('tbv_rx_handle_send_fragment',
                'tbv_rx_handle_block_write_fragment',
                'tbv_rx_handle_rdma_write_fragment'):
    fn = functions(ibdev, (handler,))
    assert fn.count("tbv_rx_lock_gen(") == 1, handler
    assert ("\tif (!tbv_rx_lock_gen(tqp, rx_gen))\n\t\treturn;\n"
            "\tif (tbv_rx_qp_error_locked(state, tqp)) {\n"
            "\t\tmutex_unlock(&tqp->rx_lock);\n\t\treturn;\n\t}\n") in fn, \
        handler
assert ibdev.count("tbv_rx_qp_error_locked(state, tqp)") == 3

shim = r'''
#include <assert.h>
#include <errno.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
typedef uint8_t u8;
typedef uint32_t u32;
typedef uint64_t u64;
#define container_of(p,t,m) ((t *)((char *)(p) - offsetof(t,m)))
#define spin_lock_irqsave(l,f) ((f) = 0, (void)(l))
#define spin_unlock_irqrestore(l,f) ((void)(l), (void)(f))
#define lockdep_assert_held(l) ((void)(l))
#define cpu_to_be32(x) __builtin_bswap32(x)
#define check_add_overflow(a,b,d) __builtin_add_overflow(a,b,d)
struct list_head { struct list_head *next, *prev; };
#define list_for_each_entry(pos, h, m) \
	for (pos = container_of((h)->next, typeof(*pos), m); \
	     &pos->m != (h); \
	     pos = container_of(pos->m.next, typeof(*pos), m))
typedef struct { int counter; } atomic_t;
typedef struct { long counter; } atomic64_t;
static void atomic_dec(atomic_t *v) { v->counter--; }
static void atomic64_inc(atomic64_t *v) { v->counter++; }
enum ib_qp_state { IB_QPS_RESET, IB_QPS_INIT, IB_QPS_RTR, IB_QPS_RTS,
		   IB_QPS_ERR = 6 };
enum ib_wc_status { IB_WC_SUCCESS, IB_WC_LOC_LEN_ERR, IB_WC_LOC_PROT_ERR = 4,
		    IB_WC_GENERAL_ERR = 21 };
enum ib_wc_opcode { IB_WC_RECV = 128, IB_WC_RECV_RDMA_WITH_IMM };
enum { IB_WC_WITH_IMM = 2, IB_ACCESS_REMOTE_WRITE = 2 };
struct ib_qp { void *pd; void *recv_cq; u32 qp_num; };
struct ib_wc { u64 wr_id; void *wr_cqe; enum ib_wc_status status;
	       enum ib_wc_opcode opcode; struct ib_qp *qp; u32 byte_len;
	       u32 src_qp; int pkey_index; int port_num; int wc_flags;
	       union { u32 imm_data; } ex; };
struct tbv_cq { u64 base; int count; struct ib_wc wc[8]; };
static int tbv_cq_push(struct tbv_cq *cq, const struct ib_wc *wc)
{
	cq->wc[cq->count++] = *wc;
	return 0;
}
struct tbv_path { int unused; };
struct tbv_state {
	atomic_t verbs_recv_wqes;
	atomic64_t data_rx_rnr;
	atomic64_t data_rx_qp_error;
	atomic64_t data_rx_copy_error;
	atomic64_t data_rx_reorder_delivered;
	atomic64_t data_rx_block_write;
};
struct tbv_recv_wqe { u64 wr_id; void *wr_cqe; u64 addr; u32 length;
		      u32 lkey; bool kernel_cqe; };
struct tbv_rx_write { struct tbv_recv_wqe imm_wqe; };
struct tbv_qp {
	struct ib_qp base;
	struct tbv_state *owner;
	int lock;
	int rx_lock;
	enum ib_qp_state state;
	bool closing;
	struct tbv_recv_wqe recvq[4];
	u32 recvq_size;
	u32 recv_head;
	u32 recv_count;
	u64 recv_popped;
	u32 recv_credits_advertised;
	u32 rx_expected_psn;
	struct tbv_rx_write rx_write;
};
struct tbv_rx_reorder_frag { struct list_head node; u32 offset; u32 len;
			     const void *data; };
struct tbv_rx_reorder_msg {
	struct list_head frags;
	u64 remote_addr;
	u32 src_qp, psn, total_len, imm_data, rkey, received, retry_frags;
	bool with_imm, congested, linked;
};
struct tbv_mr { struct { void *pd; } base; u32 access; };
static struct tbv_mr the_mr = { .access = IB_ACCESS_REMOTE_WRITE };
static struct tbv_mr *tbv_mr_get(struct tbv_state *s, u32 key)
{
	return &the_mr;
}
static void tbv_mr_put(struct tbv_mr *mr) { (void)mr; }
static int tbv_umem_copy_to_iova(struct tbv_mr *mr, u64 a, const void *d,
				 u32 l)
{
	return 0;
}
static int tbv_rx_copy_to_wqe(struct tbv_state *s,
			      const struct tbv_recv_wqe *w, u32 off,
			      const void *d, u32 l, u32 *delivered)
{
	*delivered += l;
	return 0;
}
static void tbv_wc_set_recv_wr(struct ib_wc *wc, const struct tbv_recv_wqe *w)
{
	wc->wr_id = w->wr_id;
}
static void tbv_rx_record_send_error(struct tbv_state *s, const char *w,
				     struct tbv_qp *q, u32 a, u32 b, int c,
				     bool d, u32 e, u32 f, u32 g, u32 h, u32 i,
				     u32 j)
{
}
static u32 tbv_psn_next(u32 psn) { return psn + 1; }
static void tbv_qp_ack_history_store_locked(struct tbv_qp *q, u32 psn,
					    int status, bool congested)
{
}
static void tbv_rx_reorder_unlink_msg_locked(struct tbv_qp *q,
					     struct tbv_rx_reorder_msg *m)
{
	m->linked = false;
}
static void tbv_rx_reorder_free_msg(struct tbv_rx_reorder_msg *m) { (void)m; }
/* The ACKs RX sent, by status. */
static int acks[3];
static int tbv_send_ack_on_path(struct tbv_qp *q, struct tbv_path *p,
				u32 dest_qp, u32 src_qp, u32 psn, int status,
				bool congested)
{
	acks[status]++;
	return 0;
}
'''
test = r'''
static struct tbv_state state;
static struct tbv_cq rcq;
static struct tbv_qp qp;
static struct tbv_path path;
static struct tbv_rx_reorder_msg msg;

static void setup(enum ib_qp_state s, u32 posted)
{
	memset(&state, 0, sizeof(state));
	memset(&rcq, 0, sizeof(rcq));
	memset(acks, 0, sizeof(acks));
	qp = (struct tbv_qp){ .base.recv_cq = &rcq.base, .owner = &state,
			      .state = s, .recvq_size = 4 };
	for (u32 i = 0; i < posted; i++)
		qp.recvq[i].wr_id = 10 + i;
	qp.recv_count = posted;
	state.verbs_recv_wqes.counter = posted;
	msg = (struct tbv_rx_reorder_msg){ .src_qp = 3, .psn = 7,
					   .total_len = 0, .with_imm = true,
					   .linked = true, .retry_frags = 2 };
	msg.frags.next = msg.frags.prev = &msg.frags;
}

/* The reason a pop gives: a WQE, none posted, or a QP in ERR or closing. */
static void test_pop(void)
{
	struct tbv_recv_wqe wqe;

	setup(IB_QPS_RTS, 1);
	assert(tbv_qp_pop_recv(&qp, &wqe) == TBV_RECV_POPPED &&
	       wqe.wr_id == 10 && !qp.recv_count);
	assert(tbv_qp_pop_recv(&qp, &wqe) == TBV_RECV_EMPTY);
	setup(IB_QPS_ERR, 1);
	assert(tbv_qp_pop_recv(&qp, &wqe) == TBV_RECV_QP_ERROR);
	setup(IB_QPS_ERR, 0);
	assert(tbv_qp_pop_recv(&qp, &wqe) == TBV_RECV_QP_ERROR);
	setup(IB_QPS_RTS, 1);
	qp.closing = true;
	assert(tbv_qp_pop_recv(&qp, &wqe) == TBV_RECV_QP_ERROR);
	assert(qp.recv_count == 1);
}

typedef bool (*deliver_fn)(struct tbv_state *, struct tbv_qp *,
			   struct tbv_path *, struct tbv_rx_reorder_msg *);

/*
 * Each in-order delivery that needs a receive WQE: none posted, RNR (the
 * peer retries once one is); in ERR, no reply at all, counted as a frame
 * for a QP in ERR, the message left for the flush; posted, delivered.
 */
static void check_deliver(deliver_fn deliver)
{
	setup(IB_QPS_RTS, 0);
	assert(!deliver(&state, &qp, &path, &msg));
	assert(acks[TBV_NATIVE_SEND_ACK_RNR] == 1 && !acks[0] && !acks[2]);
	assert(state.data_rx_rnr.counter == 1 &&
	       !state.data_rx_qp_error.counter && msg.linked);

	setup(IB_QPS_ERR, 2);
	assert(!deliver(&state, &qp, &path, &msg));
	assert(!acks[0] && !acks[1] && !acks[2] && !rcq.count);
	assert(state.data_rx_qp_error.counter == 1 &&
	       !state.data_rx_rnr.counter);
	assert(qp.recv_count == 2 && msg.linked && msg.retry_frags == 2);

	setup(IB_QPS_RTS, 1);
	qp.closing = true;
	assert(!deliver(&state, &qp, &path, &msg));
	assert(!acks[1] && state.data_rx_qp_error.counter == 1);

	setup(IB_QPS_RTS, 1);
	assert(deliver(&state, &qp, &path, &msg));
	assert(acks[TBV_NATIVE_SEND_ACK_OK] == 1 && !acks[1]);
	assert(rcq.count == 1 && rcq.wc[0].wr_id == 10 && !msg.linked);
	assert(qp.rx_expected_psn == 8);
}

/*
 * Under rx_lock: a QP in ERR or closing drops the frame, counted as a
 * frame for a QP in ERR; one running takes it, counting nothing.
 */
static void test_qp_error_locked(void)
{
	setup(IB_QPS_RTS, 0);
	assert(!tbv_rx_qp_error_locked(&state, &qp));
	assert(!state.data_rx_qp_error.counter);
	setup(IB_QPS_RTR, 0);
	assert(!tbv_rx_qp_error_locked(&state, &qp));
	setup(IB_QPS_ERR, 1);
	assert(tbv_rx_qp_error_locked(&state, &qp));
	assert(state.data_rx_qp_error.counter == 1 && qp.recv_count == 1);
	setup(IB_QPS_RTS, 1);
	qp.closing = true;
	assert(tbv_rx_qp_error_locked(&state, &qp));
	assert(state.data_rx_qp_error.counter == 1);
	assert(!acks[0] && !acks[1] && !acks[2]);
}

int main(void)
{
	test_pop();
	test_qp_error_locked();
	check_deliver(tbv_rx_deliver_reorder_msg_locked);
	check_deliver(tbv_rx_deliver_reorder_write_locked);
	check_deliver(tbv_rx_deliver_block_write_locked);
	puts("recv err drop: PASS (no receive WQE: RNR for an empty queue; a QP in ERR or closing drops the frame unanswered, a later fragment too)");
	return 0;
}
'''
run_c('recv-err-drop', shim + body + test)
