#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0
"""Run the production choice of another link for a QP whose link goes away."""
from smoke_support import ROOT, declaration, functions, run_c

ibdev = (ROOT / 'kernel/ibdev.c').read_text()
native_control = (ROOT / 'kernel/native_control.c').read_text()


def split_functions(names):
    """Functions whose return type is on the line before the name."""
    return "\n".join(declaration(
        ibdev, rf"^static [^\n]*\*\n{name}\([^;{{]*?^\{{[\s\S]*?^\}}"
    ) for name in names)


body = functions(ibdev, ('tbv_rail_bindable_locked', 'tbv_qp_rr_distance',
                         'tbv_peer_is_self_locked',
                         'tbv_peer_same_nhi')) + "\n" + split_functions(
    ('tbv_select_peer_rail_locked', 'tbv_pick_peer_for_host_locked',
     'tbv_loop_cable_other_end_locked', 'tbv_qp_sibling_peer_locked',
     'tbv_qp_sibling_rail_locked')) + \
    "\n" + functions(native_control,
                     ('tbv_native_control_note_loop_twin_locked',))
shim = r'''
#include <assert.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>
typedef uint32_t u32;
typedef uint16_t u16;
typedef uint8_t u8;
#define U32_MAX 0xffffffffu
#define READ_ONCE(x) (x)
#define lockdep_assert_held(l) ((void)(l))
#define container_of(p,t,m) ((t *)((char *)(p) - offsetof(t,m)))
#define max_t(t,a,b) ((t)(a) > (t)(b) ? (t)(a) : (t)(b))
struct list_head { struct list_head *next, *prev; };
static void INIT_LIST_HEAD(struct list_head *h) { h->next = h->prev = h; }
static void list_add_tail(struct list_head *n, struct list_head *h)
{ n->next = h; n->prev = h->prev; h->prev->next = n; h->prev = n; }
#define list_for_each_entry(pos, h, m) \
	for (pos = container_of((h)->next, typeof(*pos), m); \
	     &pos->m != (h); \
	     pos = container_of(pos->m.next, typeof(*pos), m))
typedef struct { int counter; } atomic_t;
static int atomic_read(const atomic_t *v) { return v->counter; }
static void atomic_inc(atomic_t *v) { v->counter++; }
typedef struct { int refs; } refcount_t;
static void refcount_inc(refcount_t *r) { r->refs++; }
enum ib_qp_state { IB_QPS_RESET, IB_QPS_INIT, IB_QPS_RTR, IB_QPS_RTS,
		   IB_QPS_ERR = 6 };
enum ib_qp_type { IB_QPT_GSI = 1, IB_QPT_RC = 2 };
struct tb { int unused; };
struct tb_xdomain { struct tb *tb; };
struct tbv_state { int lock; struct list_head peers;
		   u8 native_host_id[16]; };
struct tbv_peer {
	struct list_head node;
	struct tbv_state *state;
	struct tb_xdomain *xd;
	struct list_head rails;
	bool remote_host_known;
	u8 remote_host_id[16];
	u32 native_qp_rr_rail_id;
};
struct tbv_ibdev;
struct tbv_rail {
	struct list_head node;
	struct tbv_peer *peer;
	u32 rail_id;
	u16 local_tag;
	u16 remote_tag;
	u16 first_tag;
	u16 loop_twin_tag;
	bool removing;
	bool ready;
	struct tbv_ibdev *ibdev;
	atomic_t native_qp_bind_count;
	refcount_t refcnt;
};
struct tbv_ibdev { struct tbv_rail *rail; };
struct tbv_qp {
	struct tbv_state *owner;
	enum ib_qp_type type;
	enum ib_qp_state state;
	unsigned short route_dst;
	struct tbv_rail *rail;
	bool rail_binding_counted;
};
static bool dmabuf;
static bool tbv_dmabuf_verbs_enabled(void) { return dmabuf; }
static bool tbv_dmabuf_rail_ready(struct tbv_rail *r) { (void)r; return true; }
static bool tbv_rail_data_ready(struct tbv_rail *r) { return r->ready; }
static u32 tbv_rail_pending_data_frames(struct tbv_rail *r) { (void)r; return 0; }
/* Only routed QPs ask; route-exclusive-smoke.py runs them. */
static bool tbv_rail_routed_ok_locked(const struct tbv_rail *r) { (void)r; return true; }
'''
test = r'''
static struct tbv_state state;
static struct tb nhi[2];
static struct tb_xdomain xd[3];
static struct tbv_peer peers[3];
static struct tbv_rail rails[3];
static struct tbv_ibdev devs[3];
static struct tbv_qp qp;

/*
 * Peer 0: this device's link to host B (NHI 0). Peers 1 and 2: links of
 * the other NHI, both to host A. The QP of device 0 targets host A and is
 * bound to peer 1's rail, which goes away.
 */
static void setup(void)
{
	memset(&state, 0, sizeof(state));
	INIT_LIST_HEAD(&state.peers);
	for (int i = 0; i < 3; i++) {
		xd[i].tb = &nhi[i ? 1 : 0];
		peers[i] = (struct tbv_peer){ .state = &state, .xd = &xd[i],
					      .remote_host_known = true };
		memset(peers[i].remote_host_id, i ? 0xa : 0xb, 16);
		INIT_LIST_HEAD(&peers[i].rails);
		list_add_tail(&peers[i].node, &state.peers);
		rails[i] = (struct tbv_rail){ .peer = &peers[i], .rail_id = 0,
					      .ready = true, .ibdev = &devs[i],
					      .refcnt = { 1 } };
		list_add_tail(&rails[i].node, &peers[i].rails);
		devs[i].rail = &rails[i];
	}
	rails[1].removing = true;
	atomic_inc(&rails[1].native_qp_bind_count);
	qp = (struct tbv_qp){ .owner = &state, .type = IB_QPT_RC,
			      .state = IB_QPS_RTS, .rail = &rails[1],
			      .rail_binding_counted = true };
	dmabuf = false;
}

/*
 * Loop cables back to this host (host id 5). Peer 0: this device's link
 * to host B (NHI 0). Cable 1: peers 1 and 2, both ends on NHI 0, which
 * negotiated with each other (tags 0x10 and 0x11). Cable 2: peers 3 and
 * 4, both on NHI 1 (tags 0x20 and 0x21). The QP of device 0 is bound to
 * peer 1's rail: cable 1 is pulled, and peer 2, its other end, is still
 * data-ready and on the QP's NHI.
 */
static struct tbv_peer lpeers[5];
static struct tbv_rail lrails[5];
static struct tbv_ibdev ldevs[5];
static struct tb_xdomain lxd[5];

static void setup_loop(int cables)
{
	static const u16 tags[5][2] = {
		{ 0, 0 }, { 0x10, 0x11 }, { 0x11, 0x10 },
		{ 0x20, 0x21 }, { 0x21, 0x20 },
	};
	int n = cables == 2 ? 5 : 3;

	memset(&state, 0, sizeof(state));
	memset(state.native_host_id, 5, 16);
	INIT_LIST_HEAD(&state.peers);
	for (int i = 0; i < n; i++) {
		lxd[i].tb = &nhi[i < 3 ? 0 : 1];
		lpeers[i] = (struct tbv_peer){ .state = &state, .xd = &lxd[i],
					       .remote_host_known = true };
		memset(lpeers[i].remote_host_id, i ? 5 : 0xb, 16);
		INIT_LIST_HEAD(&lpeers[i].rails);
		list_add_tail(&lpeers[i].node, &state.peers);
		lrails[i] = (struct tbv_rail){ .peer = &lpeers[i],
					       .local_tag = tags[i][0],
					       .first_tag = tags[i][0],
					       .ready = true, .ibdev = &ldevs[i],
					       .refcnt = { 1 } };
		list_add_tail(&lrails[i].node, &lpeers[i].rails);
		ldevs[i].rail = &lrails[i];
	}
	/* Each end applies the other's HELLO. */
	for (int i = 0; i < n; i++) {
		lrails[i].remote_tag = tags[i][1];
		tbv_native_control_note_loop_twin_locked(
			&state, &lrails[i], lpeers[i].remote_host_id);
	}
	lrails[1].removing = true;
	atomic_inc(&lrails[1].native_qp_bind_count);
	qp = (struct tbv_qp){ .owner = &state, .type = IB_QPT_RC,
			      .state = IB_QPS_RTS, .rail = &lrails[1],
			      .rail_binding_counted = true };
	dmabuf = false;
}

static void test_loop_cable(void)
{
	struct tbv_rail *next;
	bool counted;

	/* The other end of the pulled cable is found, from either tag. */
	setup_loop(2);
	assert(tbv_loop_cable_other_end_locked(&state, &lrails[1]) ==
	       &lpeers[2]);
	assert(tbv_loop_cable_other_end_locked(&state, &lrails[3]) ==
	       &lpeers[4]);
	assert(!tbv_loop_cable_other_end_locked(&state, &lrails[0]));

	/* The QP moves to the other cable, not to its own cable's far end. */
	next = tbv_qp_sibling_rail_locked(&qp, &ldevs[0], &lrails[1], &counted);
	assert(next && next->peer != &lpeers[2] && counted);
	assert(next == &lrails[3]);
	assert(lrails[3].refcnt.refs == 2 && lrails[2].refcnt.refs == 1);

	/* A stale reset gave the far end a new tag: still the far end. */
	setup_loop(2);
	lrails[2].local_tag = 0x99;
	assert(tbv_loop_cable_other_end_locked(&state, &lrails[1]) ==
	       &lpeers[2]);
	next = tbv_qp_sibling_rail_locked(&qp, &ldevs[0], &lrails[1], &counted);
	assert(next == &lrails[3]);

	/*
	 * The cable went bad: each end, stale, took a new tag in a reset,
	 * twice, and neither HELLO crossed it. Neither end's tag is one
	 * the other has seen: still the far end, from the first tags each
	 * noted of the other.
	 */
	setup_loop(2);
	lrails[1].local_tag = 0x97;
	lrails[1].local_tag = 0x98;
	lrails[2].local_tag = 0x99;
	lrails[2].local_tag = 0x9a;
	assert(tbv_loop_cable_other_end_locked(&state, &lrails[1]) ==
	       &lpeers[2]);
	assert(tbv_loop_cable_other_end_locked(&state, &lrails[2]) ==
	       &lpeers[1]);
	assert(tbv_loop_cable_other_end_locked(&state, &lrails[3]) ==
	       &lpeers[4]);
	next = tbv_qp_sibling_rail_locked(&qp, &ldevs[0], &lrails[1], &counted);
	assert(next == &lrails[3] && lrails[2].refcnt.refs == 1);

	/* The note: both ends, from one HELLO; none for another host. */
	setup_loop(2);
	assert(lrails[1].loop_twin_tag == 0x11 &&
	       lrails[2].loop_twin_tag == 0x10);
	assert(lrails[3].loop_twin_tag == 0x21 &&
	       lrails[4].loop_twin_tag == 0x20);
	assert(!lrails[0].loop_twin_tag);
	lrails[1].loop_twin_tag = lrails[2].loop_twin_tag = 0;
	lrails[2].local_tag = 0x99;
	lrails[1].remote_tag = 0x99;
	tbv_native_control_note_loop_twin_locked(&state, &lrails[1],
						 lpeers[1].remote_host_id);
	assert(lrails[1].loop_twin_tag == 0x11 &&
	       lrails[2].loop_twin_tag == 0x10);
	lrails[3].loop_twin_tag = lrails[4].loop_twin_tag = 0;
	tbv_native_control_note_loop_twin_locked(&state, &lrails[3],
						 lpeers[0].remote_host_id);
	assert(!lrails[3].loop_twin_tag && !lrails[4].loop_twin_tag);

	/* No other cable: no move (the QP goes to ERR). */
	setup_loop(1);
	assert(!tbv_qp_sibling_rail_locked(&qp, &ldevs[0], &lrails[1],
					   &counted));
	assert(lrails[2].refcnt.refs == 1 &&
	       !atomic_read(&lrails[2].native_qp_bind_count));

	/* A link to another host is never a loop cable's far end. */
	setup();
	assert(!tbv_loop_cable_other_end_locked(&state, &rails[1]));
}

int main(void)
{
	struct tbv_rail *next;
	bool counted;

	/* Another link to the same host: the QP moves there, counted. */
	setup();
	next = tbv_qp_sibling_rail_locked(&qp, &devs[0], &rails[1], &counted);
	assert(next == &rails[2] && counted);
	assert(rails[2].refcnt.refs == 2);
	assert(atomic_read(&rails[2].native_qp_bind_count) == 1);

	/* Never this device's own link to another host. */
	setup();
	rails[2].ready = false;
	next = tbv_qp_sibling_rail_locked(&qp, &devs[0], &rails[1], &counted);
	assert(!next && !counted);

	/* The last link to the host: none, the QP fails. */
	setup();
	rails[2].removing = true;
	assert(!tbv_qp_sibling_rail_locked(&qp, &devs[0], &rails[1], &counted));

	/* Routed, DMA-BUF, GSI and failed QPs are not moved. */
	setup();
	qp.route_dst = 0x12;
	assert(!tbv_qp_sibling_rail_locked(&qp, &devs[0], &rails[1], &counted));
	setup();
	dmabuf = true;
	assert(!tbv_qp_sibling_rail_locked(&qp, &devs[0], &rails[1], &counted));
	setup();
	qp.type = IB_QPT_GSI;
	assert(!tbv_qp_sibling_rail_locked(&qp, &devs[0], &rails[1], &counted));
	setup();
	qp.state = IB_QPS_ERR;
	assert(!tbv_qp_sibling_rail_locked(&qp, &devs[0], &rails[1], &counted));

	/* A link without a published ib_device is not bindable. */
	setup();
	rails[2].ibdev = NULL;
	assert(!tbv_qp_sibling_rail_locked(&qp, &devs[0], &rails[1], &counted));

	test_loop_cable();

	puts("rail sibling: PASS (moves to the host's other link; none for the last link, routed, DMA-BUF, GSI, ERR, or the other end of its own loop cable, also once both ends took new tags)");
	return 0;
}
'''
run_c('rail-sibling', '#include <stdio.h>\n' + shim + body + test)
