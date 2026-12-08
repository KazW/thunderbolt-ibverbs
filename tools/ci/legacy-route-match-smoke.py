#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0
"""Run legacy (domain, route) source matching across all five packet handlers."""
from smoke_support import ROOT, declaration, functions, run_c

native_control = (ROOT / 'kernel/native_control.c').read_text()
verbs_control = (ROOT / 'kernel/verbs_control.c').read_text()
verbs_dmabuf = (ROOT / 'kernel/verbs_dmabuf.c').read_text()


def split_func(source, name):
    return declaration(
        source, rf"^static [^\n]*\*\n{name}\([^;{{]*?^\{{[\s\S]*?^\}}"
    )


body = "\n".join([
    functions(verbs_control, ('tbv_control_handle_done',)),
    functions(verbs_dmabuf, ('tbv_dmabuf_credit_notified',
                             'tbv_dmabuf_handle_packet')),
    split_func(native_control, 'tbv_native_control_find_source'),
    split_func(native_control, 'tbv_native_control_host_info_peer_locked'),
    functions(native_control, ('tbv_native_control_handle_host_info',
                               'tbv_native_control_handle_packet')),
])

shim = r'''
#include <assert.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include "proto/verbs_dmabuf.h"

typedef uint8_t u8;
typedef uint16_t u16;
typedef uint32_t u32;
typedef uint64_t u64;

#define BIT(nr) (1ull << (nr))
#define READ_ONCE(x) (x)
#define container_of(p, t, m) ((t *)((char *)(p) - offsetof(t, m)))
#define mutex_lock(l) ((void)(l))
#define mutex_unlock(l) ((void)(l))
#define lockdep_assert_held(l) ((void)(l))
#define pr_debug(...) ((void)0)
#define pr_warn(...) ((void)0)
#define pr_warn_ratelimited(...) ((void)0)
#define pr_err_ratelimited(...) ((void)0)
#define TB_CFG_PKG_XDOMAIN_RESP 0

struct list_head { struct list_head *next, *prev; };
static void INIT_LIST_HEAD(struct list_head *h) { h->next = h->prev = h; }
static void list_add_tail(struct list_head *n, struct list_head *h)
{
	n->next = h;
	n->prev = h->prev;
	h->prev->next = n;
	h->prev = n;
}
#define list_for_each_entry(pos, h, m) \
	for (pos = container_of((h)->next, typeof(*pos), m); \
	     &pos->m != (h); \
	     pos = container_of(pos->m.next, typeof(*pos), m))

typedef struct { int refs; } refcount_t;
static void refcount_inc(refcount_t *r) { r->refs++; }
static void atomic64_inc(uint64_t *v) { (*v)++; }

enum { CTRL_RX, CTRL_COUNTERS };
enum { CREDIT_MISMATCH };

struct tb_xdomain {
	u64 route;
	u8 *local_uuid;
	u8 *remote_uuid;
};

struct tbv_control {
	struct tbv_peer *peer;
	uint64_t counters[CTRL_COUNTERS];
};

struct tbv_peer {
	struct list_head node;
	struct tb_xdomain *xd;
	bool remote_host_known;
	u8 remote_host_id[16];
	bool host_info_waiting;
	u32 host_info_seq;
	struct tbv_control *dmabuf_control;
	refcount_t refcnt;
};

struct tbv_state {
	int lock;
	struct list_head peers;
	u8 native_host_id[16];
};

static bool dmabuf_verbs = true;
static bool tbv_dmabuf_verbs_enabled(void) { return dmabuf_verbs; }
static bool tbv_control_xdomain_required(const struct tbv_peer *p)
{
	(void)p;
	return true;
}
static bool tbv_control_ready(const struct tbv_peer *p)
{
	return p->dmabuf_control != NULL;
}
static bool tbv_control_credits(const struct tbv_control *c)
{
	return c != NULL;
}
static int tbv_control_setup(struct tbv_peer *p)
{
	(void)p;
	return 0;
}
static struct tb_xdomain *tb_xdomain_get(struct tb_xdomain *xd) { return xd; }
static void tb_xdomain_put(struct tb_xdomain *xd) { (void)xd; }
static void tbv_peer_put(struct tbv_state *s, struct tbv_peer *p)
{
	(void)s;
	p->refcnt.refs--;
}
static uint64_t tbv_perf_clock(void) { return 0; }
static void tbv_perf_wire(const struct tbv_dmabuf_wire *m, bool tx,
			  const char *stage, uint64_t start, int status, u16 op)
{
	(void)m; (void)tx; (void)stage; (void)start; (void)status; (void)op;
}

static struct tbv_peer *last_done_peer;
static struct tbv_peer *last_credit_rx_peer;
static struct tbv_peer *last_credit_commit_peer;
static struct tbv_peer *last_request_peer;
static struct tb_xdomain *last_response_xd;
static int host_info_applied;
static const struct tb_xdomain *last_native_source_xd;
static int native_dispatch_calls;

static void reset_obs(void)
{
	last_done_peer = NULL;
	last_credit_rx_peer = NULL;
	last_credit_commit_peer = NULL;
	last_request_peer = NULL;
	last_response_xd = NULL;
	host_info_applied = 0;
	last_native_source_xd = NULL;
	native_dispatch_calls = 0;
}

static void tbv_ctrl_reply(struct tbv_control *ctrl,
			   const struct tbv_dmabuf_wire *m)
{
	(void)m;
	last_done_peer = ctrl->peer;
}
static void tbv_dmabuf_credit_received(struct tbv_peer *peer,
				       const struct tbv_dmabuf_wire *m)
{
	(void)m;
	last_credit_rx_peer = peer;
}
static void tbv_dmabuf_credit_commit(struct tbv_peer *peer,
				     const struct tbv_dmabuf_wire *m)
{
	(void)m;
	last_credit_commit_peer = peer;
}
static void tbv_dmabuf_credit_count(int counter) { (void)counter; }
static void tbv_dmabuf_control_request(struct tbv_peer *peer,
				       struct tbv_control *ctrl,
				       struct tbv_dmabuf_wire *m)
{
	(void)ctrl; (void)m;
	last_request_peer = peer;
}
static int tb_xdomain_response(struct tb_xdomain *xd, const void *buf,
			       size_t size, int type)
{
	(void)buf; (void)size; (void)type;
	last_response_xd = xd;
	return 0;
}
static void tbv_native_control_apply_host_info(
	struct tbv_state *s, const struct tbv_native_wire_host_info *hi)
{
	(void)s; (void)hi;
	host_info_applied++;
}
static void tbv_native_control_fill_host_info(
	struct tbv_state *s, const struct tb_xdomain *xd,
	struct tbv_native_wire_host_info *hi)
{
	memset(hi, 0, sizeof(*hi));
	memcpy(hi->src_domain, xd->local_uuid, 16);
	memcpy(hi->host_id, s->native_host_id, 16);
}
static int tbv_native_control_apply_ack(
	struct tbv_state *s, const struct tb_xdomain *source_xd,
	const struct tbv_native_wire_info *info,
	const struct tbv_native_wire_hello *remote)
{
	(void)s; (void)info; (void)remote;
	last_native_source_xd = source_xd;
	native_dispatch_calls++;
	return 0;
}
static int tbv_native_control_snapshot(
	struct tbv_state *s, const struct tb_xdomain *source_xd,
	const struct tbv_native_wire_info *info, u32 rail_id,
	bool req_rail, bool req_tunnel,
	struct tbv_native_wire_hello *hello, struct tb_xdomain **xd, u16 *tag)
{
	(void)s; (void)info; (void)rail_id; (void)req_rail; (void)req_tunnel;
	(void)tag;
	memset(hello, 0, sizeof(*hello));
	last_native_source_xd = source_xd;
	native_dispatch_calls++;
	*xd = (struct tb_xdomain *)source_xd;
	return source_xd ? 0 : -ENOENT;
}
static int tbv_native_control_mark_remote_ready(
	struct tbv_state *s, const struct tb_xdomain *source_xd,
	const struct tbv_native_wire_info *info,
	const struct tbv_native_wire_hello *remote)
{
	(void)s; (void)info; (void)remote;
	last_native_source_xd = source_xd;
	native_dispatch_calls++;
	return 0;
}
static int tbv_native_control_kick_matching_rail(
	struct tbv_state *s, const struct tb_xdomain *source_xd,
	const struct tbv_native_wire_info *info, u32 rail_id)
{
	(void)s; (void)info; (void)rail_id;
	last_native_source_xd = source_xd;
	native_dispatch_calls++;
	return 0;
}
static int tbv_native_control_mark_local_ready_sent(
	struct tbv_state *s, const struct tb_xdomain *source_xd,
	const struct tbv_native_wire_info *info, u32 rail_id)
{
	(void)s; (void)info; (void)rail_id;
	last_native_source_xd = source_xd;
	native_dispatch_calls++;
	return 0;
}
static void tbv_native_control_handle_rail_down(
	struct tbv_state *s, const struct tb_xdomain *source_xd,
	const struct tbv_native_wire_info *info,
	const struct tbv_native_wire_hello *remote)
{
	(void)s; (void)info; (void)remote;
	last_native_source_xd = source_xd;
	native_dispatch_calls++;
}
static bool tbv_native_control_hello_restarts(
	struct tbv_state *s, const struct tb_xdomain *source_xd,
	const struct tbv_native_wire_info *info,
	const struct tbv_native_wire_hello *remote)
{
	(void)s; (void)info; (void)remote;
	last_native_source_xd = source_xd;
	native_dispatch_calls++;
	return false;
}
static int tbv_native_control_apply_remote(
	struct tbv_state *s, const struct tb_xdomain *source_xd,
	const struct tbv_native_wire_info *info,
	const struct tbv_native_wire_hello *remote,
	bool req_rail, bool from_ack)
{
	(void)s; (void)info; (void)remote; (void)req_rail; (void)from_ack;
	last_native_source_xd = source_xd;
	native_dispatch_calls++;
	return 0;
}
'''

test = r'''
static u8 L0[16], L1[16], L_UNKNOWN[16];
static u8 R0[16], R1[16], R_UNKNOWN[16];
static u8 LOCAL_HOST[16], REMOTE_HOST[16];

static struct tbv_state state;
static struct tb_xdomain xds[3];
static struct tbv_peer peers[3];
static struct tbv_control ctrls[3];

static void setup_peers(void)
{
	memset(L0, 0x10, 16);
	memset(L1, 0x11, 16);
	memset(L_UNKNOWN, 0x1f, 16);
	memset(R0, 0x20, 16);
	memset(R1, 0x21, 16);
	memset(R_UNKNOWN, 0x2f, 16);
	memset(LOCAL_HOST, 0xa0, 16);
	memset(REMOTE_HOST, 0xb0, 16);

	memset(&state, 0, sizeof(state));
	INIT_LIST_HEAD(&state.peers);
	memcpy(state.native_host_id, LOCAL_HOST, 16);

	/* peer0: L0 / R0 / route=0x1 */
	xds[0] = (struct tb_xdomain){ .route = 0x1, .local_uuid = L0, .remote_uuid = R0 };
	/* peer1: L0 / R0 / route=0x3 (same domains as peer0, different cable route) */
	xds[1] = (struct tb_xdomain){ .route = 0x3, .local_uuid = L0, .remote_uuid = R0 };
	/* peer2: L1 / R1 / route=0x1 (same route as peer0, different controller/domains) */
	xds[2] = (struct tb_xdomain){ .route = 0x1, .local_uuid = L1, .remote_uuid = R1 };

	for (int i = 0; i < 3; i++) {
		ctrls[i] = (struct tbv_control){ .peer = &peers[i] };
		peers[i] = (struct tbv_peer){
			.xd = &xds[i],
			.remote_host_known = true,
			.dmabuf_control = &ctrls[i],
			.refcnt = { 1 },
		};
		memcpy(peers[i].remote_host_id, REMOTE_HOST, 16);
		list_add_tail(&peers[i].node, &state.peers);
	}
}

/* Simulate Thunderbolt/USB4 RX header where route_hi has BIT(31) (route bit 63) set. */
static void set_rx_route_bit63(u8 *pkt)
{
	tbv_wire_put_le32(pkt, tbv_wire_get_le32(pkt) | (1u << 31));
}

static void build_hello_pkt(u8 *buf, size_t sz, u16 op, const u8 *src_domain,
			    u64 route)
{
	struct tbv_native_wire_hello h = {
		.capabilities = TBV_NATIVE_WIRE_CAP_DMABUF_VERBS,
		.rail_id = 0,
		.route = route,
	};
	memcpy(h.src_domain, src_domain, 16);
	memcpy(h.host_id, REMOTE_HOST, 16);
	assert(tbv_native_wire_build_hello(buf, sz, &h, op, 1, 42, route, 1) ==
	       (int)sz);
	set_rx_route_bit63(buf);
}

static void build_host_info_pkt(u8 *buf, size_t sz, u16 op, u32 seq,
				const u8 *src_domain, u64 route)
{
	struct tbv_native_wire_host_info hi = { 0 };
	memcpy(hi.src_domain, src_domain, 16);
	memcpy(hi.host_id, REMOTE_HOST, 16);
	int len = tbv_native_wire_build_host_info(buf, sz, &hi, op, seq, route, 1);
	assert(len == (int)sz);
	set_rx_route_bit63(buf);
}

static void init_dmabuf_msg(struct tbv_dmabuf_wire *m, u16 op,
			    const u8 *src_host, const u8 *dst_host,
			    const u8 *src_domain, u64 token)
{
	memset(m, 0, sizeof(*m));
	m->op = op;
	m->token = token;
	memcpy(m->src_host, src_host, 16);
	memcpy(m->dst_host, dst_host, 16);
	memcpy(m->src_domain, src_domain, 16);
	m->hdr.opcode = TBV_NATIVE_DATA_OP_RDMA_WRITE_IMM;
	m->hdr.flags = TBV_NATIVE_DATA_F_RAW_STREAM;
	m->hdr.src_qp = 1;
	m->hdr.dest_qp = 2;
	m->hdr.psn = 3;
	m->hdr.length = 4096;
	m->bytes = 4096;
	m->count = 1;
	m->lanes[0].path = 8;
	if (tbv_dmabuf_credit_op(op))
		m->credit = 1;
	if (op == (TBV_DMABUF_COMPLETE | TBV_DMABUF_REPLY))
		m->status = TBV_DMABUF_DONE;
}

static void build_dmabuf_pkt(u8 *buf, size_t sz, const struct tbv_dmabuf_wire *m,
			     u64 route)
{
	assert(tbv_dmabuf_wire_build(buf, sz, m, route) == (int)sz);
	set_rx_route_bit63(buf);
}

static void test_native_control_find_source_and_handle(void)
{
	u8 pkt[TBV_NATIVE_WIRE_HELLO_MSG_SIZE];
	struct tbv_native_wire_hello parsed;
	struct tbv_native_wire_info info;

	struct { const u8 *dom; u64 route; int idx; } good[] = {
		{ R0, 0x1, 0 },
		{ R0, 0x3, 1 },
		{ R1, 0x1, 2 },
	};
	for (int i = 0; i < 3; i++) {
		u16 ops[] = {
			TBV_NATIVE_WIRE_OP_HELLO,
			TBV_NATIVE_WIRE_OP_HELLO_ACK,
			TBV_NATIVE_WIRE_OP_READY,
			TBV_NATIVE_WIRE_OP_READY_ACK,
			TBV_NATIVE_WIRE_OP_RAIL_DOWN,
		};
		for (size_t j = 0; j < sizeof(ops) / sizeof(ops[0]); j++) {
			int expect_ret = (ops[j] == TBV_NATIVE_WIRE_OP_HELLO_ACK ||
					  ops[j] == TBV_NATIVE_WIRE_OP_READY_ACK) ? 0 : 1;
			build_hello_pkt(pkt, sizeof(pkt), ops[j], good[i].dom,
					good[i].route);
			assert(tbv_native_wire_parse_hello(pkt, sizeof(pkt),
							   &parsed, &info) == 0);
			assert(info.route == good[i].route);
			assert(tbv_native_control_find_source(&state, &parsed,
							      info.route) ==
			       &xds[good[i].idx]);

			reset_obs();
			assert(tbv_native_control_handle_packet(&state, NULL,
								pkt, sizeof(pkt)) ==
			       expect_ret);
			if (ops[j] != TBV_NATIVE_WIRE_OP_READY_ACK) {
				assert(native_dispatch_calls > 0);
				assert(last_native_source_xd == &xds[good[i].idx]);
			}
		}
	}

	/* Negative/unknown cases: never fall through with source_xd == NULL. */
	struct { const u8 *dom; u64 route; } bad[] = {
		{ R0, 0x7 },        /* known domain, unknown route */
		{ R1, 0x3 },        /* mismatched (domain, route) pair */
		{ R_UNKNOWN, 0x1 }, /* unknown domain, known route */
	};
	for (size_t i = 0; i < sizeof(bad) / sizeof(bad[0]); i++) {
		u16 ops[] = {
			TBV_NATIVE_WIRE_OP_HELLO,
			TBV_NATIVE_WIRE_OP_HELLO_ACK,
			TBV_NATIVE_WIRE_OP_READY,
			TBV_NATIVE_WIRE_OP_READY_ACK,
			TBV_NATIVE_WIRE_OP_RAIL_DOWN,
		};
		for (size_t j = 0; j < sizeof(ops) / sizeof(ops[0]); j++) {
			int expect_ret = (ops[j] == TBV_NATIVE_WIRE_OP_HELLO_ACK ||
					  ops[j] == TBV_NATIVE_WIRE_OP_READY_ACK) ? 0 : 1;
			build_hello_pkt(pkt, sizeof(pkt), ops[j], bad[i].dom,
					bad[i].route);
			assert(tbv_native_wire_parse_hello(pkt, sizeof(pkt),
							   &parsed, &info) == 0);
			assert(tbv_native_control_find_source(&state, &parsed,
							      info.route) == NULL);
			reset_obs();
			assert(tbv_native_control_handle_packet(&state, NULL,
								pkt, sizeof(pkt)) ==
			       expect_ret);
			assert(native_dispatch_calls == 0);
			assert(last_native_source_xd == NULL);
		}
	}

	/* source_xd != NULL uses explicit source directly. */
	build_hello_pkt(pkt, sizeof(pkt), TBV_NATIVE_WIRE_OP_HELLO, R0, 0x1);
	reset_obs();
	assert(tbv_native_control_handle_packet(&state, &xds[1], pkt, sizeof(pkt)) == 1);
	assert(native_dispatch_calls > 0);
	assert(last_native_source_xd == &xds[1]);
}

static void test_host_info(void)
{
	u8 pkt[TBV_NATIVE_WIRE_HOST_INFO_MSG_SIZE(0)];
	struct tbv_native_wire_host_info parsed;
	struct tbv_native_wire_info info;

	struct { const u8 *dom; u64 route; int idx; } good[] = {
		{ R0, 0x1, 0 },
		{ R0, 0x3, 1 },
		{ R1, 0x1, 2 },
	};
	for (int i = 0; i < 3; i++) {
		build_host_info_pkt(pkt, sizeof(pkt), TBV_NATIVE_WIRE_OP_HOST_INFO,
				    99 + i, good[i].dom, good[i].route);
		assert(tbv_native_wire_parse_host_info(pkt, sizeof(pkt),
						       &parsed, &info) == 0);
		assert(info.route == good[i].route);
		assert(tbv_native_control_host_info_peer_locked(
			       &state, NULL, parsed.src_domain, info.route) ==
		       &peers[good[i].idx]);

		reset_obs();
		assert(tbv_native_control_handle_host_info(&state, NULL, pkt,
							   sizeof(pkt)) == 1);
		assert(host_info_applied == 1);
		assert(last_response_xd == &xds[good[i].idx]);

		/* HOST_INFO_ACK only passes through (ret 0) for matching waiting peer. */
		peers[good[i].idx].host_info_waiting = true;
		peers[good[i].idx].host_info_seq = 500 + i;
		build_host_info_pkt(pkt, sizeof(pkt),
				    TBV_NATIVE_WIRE_OP_HOST_INFO_ACK,
				    500 + i, good[i].dom, good[i].route);
		assert(tbv_native_control_handle_host_info(&state, NULL, pkt,
							   sizeof(pkt)) == 0);
		peers[good[i].idx].host_info_waiting = false;
	}

	/* Ensure HOST_INFO_ACK waiting on peer0 is NOT satisfied by peer1's route. */
	peers[0].host_info_waiting = true;
	peers[0].host_info_seq = 777;
	build_host_info_pkt(pkt, sizeof(pkt), TBV_NATIVE_WIRE_OP_HOST_INFO_ACK,
			    777, R0, 0x3);
	assert(tbv_native_control_handle_host_info(&state, NULL, pkt,
						   sizeof(pkt)) == 1);
	peers[0].host_info_waiting = false;

	struct { const u8 *dom; u64 route; } bad[] = {
		{ R0, 0x7 },
		{ R1, 0x3 },
		{ R_UNKNOWN, 0x1 },
	};
	for (size_t i = 0; i < sizeof(bad) / sizeof(bad[0]); i++) {
		build_host_info_pkt(pkt, sizeof(pkt), TBV_NATIVE_WIRE_OP_HOST_INFO,
				    1, bad[i].dom, bad[i].route);
		assert(tbv_native_wire_parse_host_info(pkt, sizeof(pkt),
						       &parsed, &info) == 0);
		assert(tbv_native_control_host_info_peer_locked(
			       &state, NULL, parsed.src_domain, info.route) ==
		       NULL);
		reset_obs();
		assert(tbv_native_control_handle_host_info(&state, NULL, pkt,
							   sizeof(pkt)) == 1);
		assert(host_info_applied == 0);
		assert(last_response_xd == NULL);
	}

	/* source_xd != NULL ignores domain/route mismatch. */
	assert(tbv_native_control_host_info_peer_locked(&state, &xds[1],
							R_UNKNOWN, 0x99) ==
	       &peers[1]);
	build_host_info_pkt(pkt, sizeof(pkt), TBV_NATIVE_WIRE_OP_HOST_INFO,
			    1, R0, 0x1);
	reset_obs();
	assert(tbv_native_control_handle_host_info(&state, &xds[1], pkt,
						   sizeof(pkt)) == 1);
	assert(host_info_applied == 1);
	assert(last_response_xd == &xds[1]);
}

static void test_dmabuf_done(void)
{
	u8 pkt[TBV_DMABUF_WIRE_SIZE];
	struct tbv_dmabuf_wire m;

	struct { const u8 *dom; u64 route; int idx; } good[] = {
		{ L0, 0x1, 0 },
		{ L0, 0x3, 1 },
		{ L1, 0x1, 2 },
	};
	for (int i = 0; i < 3; i++) {
		init_dmabuf_msg(&m, TBV_DMABUF_COMPLETE | TBV_DMABUF_REPLY,
				LOCAL_HOST, REMOTE_HOST, good[i].dom, 10 + i);
		build_dmabuf_pkt(pkt, sizeof(pkt), &m, good[i].route);
		assert(tbv_native_wire_xdomain_route(pkt) == good[i].route);
		reset_obs();
		assert(tbv_dmabuf_handle_packet(&state, NULL, pkt, sizeof(pkt)) == 1);
		assert(last_done_peer == &peers[good[i].idx]);

		init_dmabuf_msg(&m, TBV_DMABUF_CREDIT | TBV_DMABUF_REPLY,
				LOCAL_HOST, REMOTE_HOST, good[i].dom, 20 + i);
		build_dmabuf_pkt(pkt, sizeof(pkt), &m, good[i].route);
		reset_obs();
		assert(tbv_dmabuf_handle_packet(&state, NULL, pkt, sizeof(pkt)) == 1);
		assert(last_credit_rx_peer == &peers[good[i].idx]);
	}

	struct { const u8 *dom; u64 route; } bad[] = {
		{ L0, 0x7 },
		{ L1, 0x3 },
		{ L_UNKNOWN, 0x1 },
	};
	for (size_t i = 0; i < sizeof(bad) / sizeof(bad[0]); i++) {
		init_dmabuf_msg(&m, TBV_DMABUF_COMPLETE | TBV_DMABUF_REPLY,
				LOCAL_HOST, REMOTE_HOST, bad[i].dom, 30 + i);
		build_dmabuf_pkt(pkt, sizeof(pkt), &m, bad[i].route);
		reset_obs();
		assert(tbv_dmabuf_handle_packet(&state, NULL, pkt, sizeof(pkt)) == 1);
		assert(last_done_peer == NULL);

		init_dmabuf_msg(&m, TBV_DMABUF_CREDIT | TBV_DMABUF_REPLY,
				LOCAL_HOST, REMOTE_HOST, bad[i].dom, 40 + i);
		build_dmabuf_pkt(pkt, sizeof(pkt), &m, bad[i].route);
		reset_obs();
		assert(tbv_dmabuf_handle_packet(&state, NULL, pkt, sizeof(pkt)) == 1);
		assert(last_credit_rx_peer == NULL);
	}

	/* source_xd != NULL selects source peer directly. */
	init_dmabuf_msg(&m, TBV_DMABUF_COMPLETE | TBV_DMABUF_REPLY,
			LOCAL_HOST, REMOTE_HOST, L0, 50);
	build_dmabuf_pkt(pkt, sizeof(pkt), &m, 0x1);
	reset_obs();
	assert(tbv_dmabuf_handle_packet(&state, &xds[1], pkt, sizeof(pkt)) == 1);
	assert(last_done_peer == &peers[1]);

	/* Calling tbv_control_handle_done directly with mismatched source fails. */
	reset_obs();
	tbv_control_handle_done(&state, &xds[2], &m, 0x1);
	assert(last_done_peer == NULL);
}

static void test_dmabuf_credit_notified(void)
{
	u8 pkt[TBV_DMABUF_WIRE_SIZE];
	struct tbv_dmabuf_wire m;

	struct { const u8 *dom; u64 route; int idx; } good[] = {
		{ R0, 0x1, 0 },
		{ R0, 0x3, 1 },
		{ R1, 0x1, 2 },
	};
	for (int i = 0; i < 3; i++) {
		u16 ops[] = {
			TBV_DMABUF_COMMIT | TBV_DMABUF_REPLY,
			TBV_DMABUF_RELEASE | TBV_DMABUF_REPLY,
		};
		for (size_t j = 0; j < 2; j++) {
			init_dmabuf_msg(&m, ops[j], REMOTE_HOST, LOCAL_HOST,
					good[i].dom, 60 + i * 2 + j);
			build_dmabuf_pkt(pkt, sizeof(pkt), &m, good[i].route);
			reset_obs();
			assert(tbv_dmabuf_handle_packet(&state, NULL, pkt,
							sizeof(pkt)) == 1);
			assert(last_credit_commit_peer == &peers[good[i].idx]);
		}
	}

	struct { const u8 *dom; u64 route; } bad[] = {
		{ R0, 0x7 },
		{ R1, 0x3 },
		{ R_UNKNOWN, 0x1 },
	};
	for (size_t i = 0; i < sizeof(bad) / sizeof(bad[0]); i++) {
		init_dmabuf_msg(&m, TBV_DMABUF_COMMIT | TBV_DMABUF_REPLY,
				REMOTE_HOST, LOCAL_HOST, bad[i].dom, 70 + i);
		build_dmabuf_pkt(pkt, sizeof(pkt), &m, bad[i].route);
		reset_obs();
		assert(tbv_dmabuf_handle_packet(&state, NULL, pkt, sizeof(pkt)) == 1);
		assert(last_credit_commit_peer == NULL);
	}

	/* source != NULL selects source peer directly. */
	init_dmabuf_msg(&m, TBV_DMABUF_RELEASE | TBV_DMABUF_REPLY,
			REMOTE_HOST, LOCAL_HOST, R0, 80);
	build_dmabuf_pkt(pkt, sizeof(pkt), &m, 0x1);
	reset_obs();
	assert(tbv_dmabuf_handle_packet(&state, &xds[1], pkt, sizeof(pkt)) == 1);
	assert(last_credit_commit_peer == &peers[1]);
}

static void test_dmabuf_request(void)
{
	u8 pkt[TBV_DMABUF_WIRE_SIZE];
	struct tbv_dmabuf_wire m;

	struct { const u8 *dom; u64 route; int idx; } good[] = {
		{ R0, 0x1, 0 },
		{ R0, 0x3, 1 },
		{ R1, 0x1, 2 },
	};
	for (int i = 0; i < 3; i++) {
		init_dmabuf_msg(&m, TBV_DMABUF_PREPARE, REMOTE_HOST, LOCAL_HOST,
				good[i].dom, 90 + i);
		build_dmabuf_pkt(pkt, sizeof(pkt), &m, good[i].route);
		reset_obs();
		assert(tbv_dmabuf_handle_packet(&state, NULL, pkt, sizeof(pkt)) == 1);
		assert(last_request_peer == &peers[good[i].idx]);
		assert(last_response_xd == &xds[good[i].idx]);
	}

	struct { const u8 *dom; u64 route; } bad[] = {
		{ R0, 0x7 },
		{ R1, 0x3 },
		{ R_UNKNOWN, 0x1 },
	};
	for (size_t i = 0; i < sizeof(bad) / sizeof(bad[0]); i++) {
		init_dmabuf_msg(&m, TBV_DMABUF_PREPARE, REMOTE_HOST, LOCAL_HOST,
				bad[i].dom, 100 + i);
		build_dmabuf_pkt(pkt, sizeof(pkt), &m, bad[i].route);
		reset_obs();
		assert(tbv_dmabuf_handle_packet(&state, NULL, pkt, sizeof(pkt)) == 1);
		assert(last_request_peer == NULL);
		assert(last_response_xd == NULL);
	}

	/* source != NULL selects source peer directly. */
	init_dmabuf_msg(&m, TBV_DMABUF_PREPARE, REMOTE_HOST, LOCAL_HOST, R0, 110);
	build_dmabuf_pkt(pkt, sizeof(pkt), &m, 0x1);
	reset_obs();
	assert(tbv_dmabuf_handle_packet(&state, &xds[1], pkt, sizeof(pkt)) == 1);
	assert(last_request_peer == &peers[1]);
	assert(last_response_xd == &xds[1]);
}

int main(void)
{
	setup_peers();
	test_native_control_find_source_and_handle();
	test_host_info();
	test_dmabuf_done();
	test_dmabuf_credit_notified();
	test_dmabuf_request();

	for (int i = 0; i < 3; i++)
		assert(peers[i].refcnt.refs == 1);

	puts("legacy route match: PASS (find_source, host_info, handle_done, credit_notified, dmabuf_request across 3 peers + negatives + explicit source)");
	return 0;
}
'''

run_c('legacy-route-match', shim + body + test)
