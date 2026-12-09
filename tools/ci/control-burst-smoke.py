#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0
"""Run the production duplicate re-ACK limit and the RX credit take of credit-free frames."""
from smoke_support import ROOT, declaration, functions, run_c


def definitions(source, names):
    # Only definitions: comments may name the function too.
    return "\n".join(declaration(
        source, rf"^static [^\n]*\b{name}\([^;{{]*?^\{{[\s\S]*?^\}}"
    ) for name in names)


ibdev = (ROOT / 'kernel/ibdev.c').read_text()
path = (ROOT / 'kernel/path.c').read_text()
reack = functions(ibdev, ('tbv_psn_delta', 'tbv_rx_reack_duplicate_locked'))
credit = definitions(path, ('tbv_path_data_credit_window', 'tbv_path_rx_seq_mark_lost',
                          'tbv_path_rx_note_seq', 'tbv_path_rx_take_credits'))
shim = r'''
#include <assert.h>
#include <errno.h>
#include <stdio.h>
#include <string.h>
#include "proto/native_data.h"
typedef uint64_t u64;
typedef uint32_t u32;
typedef int32_t s32;
typedef uint16_t u16;
#define TBV_PSN_MASK 0x00ffffffu
#define NSEC_PER_USEC 1000ull
#define TBV_DATA_CREDIT_CONTROL_RESERVE 256
#define TBV_REACK_GAP_NS (500 * NSEC_PER_USEC)
#define TBV_REACK_SLOTS 16
#define lockdep_assert_held(l) ((void)(l))
#define atomic64_inc(p) (++*(p))
#define atomic64_add(n, p) (*(p) += (n))
#define atomic64_dec_if_positive(p) do { if (*(p) > 0) --*(p); } while (0)
#define TBV_RX_SEQ_LOST_BITS 1024
#define BITS_PER_LONG (8 * (int)sizeof(long))
#define __set_bit(b, a) ((a)[(b) / BITS_PER_LONG] |= 1UL << ((b) % BITS_PER_LONG))
#define __clear_bit(b, a) ((a)[(b) / BITS_PER_LONG] &= ~(1UL << ((b) % BITS_PER_LONG)))
#define test_bit(b, a) (!!((a)[(b) / BITS_PER_LONG] & (1UL << ((b) % BITS_PER_LONG))))
#define bitmap_zero(a, bits) memset((a), 0, (bits) / 8)
#define pr_warn_ratelimited(...) ((void)0)
static u64 now_ns = 1000000;
static u64 ktime_get_ns(void) { return now_ns; }
struct tbv_state { long data_rx_duplicate_ack, data_rx_duplicate_ack_skipped,
		   data_rx_ack_history_miss, data_rx_lost,
		   data_rx_reordered, data_rx_seq_restart; };
struct tbv_qp {
	int rx_lock;
	u32 rx_expected_psn;
	struct { u64 ns; u32 psn; bool first_last; bool second; } reack[TBV_REACK_SLOTS];
};
struct tbv_peer { int unused; };
struct tbv_rail { struct tbv_peer *peer; };
struct tbv_path {
	struct tbv_rail *rail;
	struct { u32 rx_ring_size; } cfg;
	bool rx_data_seq_valid;
	u32 rx_data_seq_next;
	long data_rx_lost, data_rx_unstamped, data_rx_reordered, data_rx_seq_restart;
	unsigned long rx_data_seq_lost[TBV_RX_SEQ_LOST_BITS / BITS_PER_LONG];
};
struct tbv_path;
static int acks, ack_psn[64], ack_ret;
static bool ack_congested[64];
static bool tbv_qp_ack_history_lookup_locked(struct tbv_qp *q, u32 psn, int *st,
					     bool *congested)
{
	(void)q; (void)psn; *st = 0;
	if (congested)
		*congested = false;
	return true;
}
static int tbv_send_ack_on_path(struct tbv_qp *q, struct tbv_path *p, u32 d,
				u32 s, u32 psn, int st, bool congested)
{
	(void)q; (void)p; (void)d; (void)s; (void)st;
	if (ack_ret)
		return ack_ret;
	assert(acks < 64);
	ack_congested[acks] = congested;
	ack_psn[acks++] = psn;
	return 0;
}
static struct tbv_state *tbv_path_state(struct tbv_path *p) { (void)p; return NULL; }
'''
test = r'''
static void frame(unsigned char *b, u16 v)
{
	memset(b, 0, TBV_NATIVE_DATA_HDR_SIZE);
	tbv_wire_put_le16(b + TBV_NATIVE_DATA_PATH_SEQ_OFFSET, v);
}

int main(void)
{
	struct tbv_state st = {0};
	struct tbv_qp q = { .rx_expected_psn = 100 };
	struct tbv_peer peer;
	struct tbv_rail rail = { .peer = &peer };
	struct tbv_path p = { .rail = &rail, .cfg = { .rx_ring_size = 1024 } };
	unsigned char b[TBV_NATIVE_DATA_HDR_SIZE];
	int i;

	/*
	 * A message sent again: its 256 fragments get two ACKs, for the
	 * first and the last (F_LAST) fragment, not 256.
	 */
	for (i = 0; i < 256; i++) {
		assert(tbv_rx_reack_duplicate_locked(&st, &q, NULL, 1, 2, 90,
						     i == 255, false));
		now_ns += 1000;
	}
	assert(acks == 2 && ack_psn[0] == 90 && ack_psn[1] == 90);
	assert(st.data_rx_duplicate_ack_skipped == 254);
	/* The last fragment again within the gap: nothing more. */
	assert(tbv_rx_reack_duplicate_locked(&st, &q, NULL, 1, 2, 90, true, false));
	assert(acks == 2);
	/* Still arriving after the gap: one more. */
	now_ns += 300000;
	assert(tbv_rx_reack_duplicate_locked(&st, &q, NULL, 1, 2, 90, false, true));
	assert(acks == 3 && ack_congested[2]);
	/* The next message sent again gets its own ACK at once. */
	assert(tbv_rx_reack_duplicate_locked(&st, &q, NULL, 1, 2, 91, false, false));
	assert(acks == 4 && ack_psn[3] == 91);
	/* The sender's next attempt (an ACK timeout later) gets an ACK. */
	now_ns += 1000000;
	assert(tbv_rx_reack_duplicate_locked(&st, &q, NULL, 1, 2, 91, false, false));
	assert(acks == 5);
	/* Not a duplicate: not handled here. */
	assert(!tbv_rx_reack_duplicate_locked(&st, &q, NULL, 1, 2, 100, false, false));
	assert(acks == 5);

	/*
	 * Messages sent again together, their fragments interleaved (striped
	 * rails): each keeps its own limit, two ACKs each, not one per
	 * fragment as when one PSN was kept per QP.
	 */
	now_ns += 1000000;
	acks = 0;
	for (i = 0; i < 64; i++) {
		assert(tbv_rx_reack_duplicate_locked(&st, &q, NULL, 1, 2,
						     60 + i % 4, i >= 60, false));
		now_ns += 1000;
	}
	assert(acks == 8);

	/*
	 * Out of order over striped rails, the last fragment comes first: the
	 * second ACK goes to the next fragment, still two, not one.
	 */
	now_ns += 1000000;
	acks = 0;
	for (i = 0; i < 16; i++) {
		assert(tbv_rx_reack_duplicate_locked(&st, &q, NULL, 1, 2, 70,
						     i == 0, false));
		now_ns += 1000;
	}
	assert(acks == 2);

	/*
	 * An ACK that could not be sent (no control TX frame) leaves the
	 * limit untouched: the next fragment tries again.
	 */
	now_ns += 1000000;
	acks = 0;
	ack_ret = -ENOMEM;
	assert(tbv_rx_reack_duplicate_locked(&st, &q, NULL, 1, 2, 50, false, false));
	ack_ret = 0;
	assert(tbv_rx_reack_duplicate_locked(&st, &q, NULL, 1, 2, 50, false, false));
	assert(acks == 1);
	assert(tbv_rx_reack_duplicate_locked(&st, &q, NULL, 1, 2, 50, false, false));
	assert(acks == 1);
	/* The F_LAST ACK failing is tried again by the next F_LAST copy. */
	ack_ret = -ENOMEM;
	assert(tbv_rx_reack_duplicate_locked(&st, &q, NULL, 1, 2, 50, true, false));
	ack_ret = 0;
	assert(tbv_rx_reack_duplicate_locked(&st, &q, NULL, 1, 2, 50, true, false));
	assert(acks == 2);

	/* Numbered frames return their credit and those lost before them. */
	frame(b, TBV_NATIVE_DATA_PATH_SEQ_PRESENT | 5);
	assert(tbv_path_rx_take_credits(&p, b) == 1);
	frame(b, TBV_NATIVE_DATA_PATH_SEQ_PRESENT | 8);
	assert(tbv_path_rx_take_credits(&p, b) == 3 && p.data_rx_lost == 2);
	/*
	 * A credit-free frame (sent as control) returns none and leaves the
	 * sequence alone: the next numbered frame shows no loss.
	 */
	frame(b, 0);
	assert(tbv_path_rx_take_credits(&p, b) == 0 && p.data_rx_unstamped == 1);
	assert(p.rx_data_seq_next == 9);
	frame(b, TBV_NATIVE_DATA_PATH_SEQ_PRESENT | 9);
	assert(tbv_path_rx_take_credits(&p, b) == 1 && p.data_rx_lost == 2);
	/* Near the wrap, the old code took a zero as hundreds lost. */
	p.rx_data_seq_next = 0x7f00;
	frame(b, 0);
	assert(tbv_path_rx_take_credits(&p, b) == 0 && p.data_rx_lost == 2);
	/* A path without a peer (ring loop) numbers nothing: one credit each. */
	rail.peer = NULL;
	p.rx_data_seq_valid = false;
	frame(b, 0);
	assert(tbv_path_rx_take_credits(&p, b) == 1);
	assert(tbv_path_rx_take_credits(&p, b) == 1);
	puts("duplicate message: ACKs for its first and last fragment per gap, per PSN, only once sent; credit-free frames return no credit and keep the path sequence");
	return 0;
}
'''
run_c('control-burst', shim + reack + credit + test)
