#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0
"""Run the production exclusive-link routing code on simulated hosts.

The distance-vector code (kernel/route.c) and the relay (kernel/relay.c) are
compiled as they are, over a fake fabric: hosts with peers and rails, each
rail wired to a rail of another host, so that one host's advertisements
reach the other's RX handler. Covers what an exclusive link may carry in
advertisements (sent and received), the FIB on a line and with mixed links,
routed QPs losing their route at once, the relay's refusals, the text form
of a link, and routes coming back once the setting is cleared.
"""
import re
from smoke_support import ROOT, run_c

route_h = (ROOT / 'kernel/route.h').read_text()
route_c = (ROOT / 'kernel/route.c').read_text()
relay_c = (ROOT / 'kernel/relay.c').read_text()
peer_c = (ROOT / 'kernel/peer.c').read_text()
rail_c = (ROOT / 'kernel/rail.c').read_text()
ibdev_c = (ROOT / 'kernel/ibdev.c').read_text()


def func(source, name):
    # The return type may sit on a line of its own above the name; a
    # comment that names the function is no definition.
    matches = re.findall(
        rf"^(?:(?:static )?[^\n(;]*\*\n)?(?![ \t]*/?\*)(?:static )?[^\n]*\b{name}\([^;{{]*?^\{{[\s\S]*?^\}}",
        source, re.M)
    if len(matches) != 1:
        raise RuntimeError(f'Expected one definition of {name}')
    return matches[0]


def funcs(source, names):
    found = sorted(((source.index(func(source, n)), func(source, n)) for n in names))
    return '\n\n'.join(body for _, body in found)


def struct(source, name):
    m = re.search(rf'^struct {name} {{[\s\S]*?^}};', source, re.M)
    if not m:
        raise RuntimeError(f'Missing struct {name}')
    return m.group(0)


defines = '\n'.join(
    re.findall(r'^#define TBV_(?:ROUTE|FIB)_\w+ .*$', route_h, re.M) +
    re.findall(r'^#define TBV_ROUTE_\w+ .*$', route_c, re.M) +
    re.findall(r'^#define TBV_RELAY_\w+ .*$', relay_c, re.M))
structs = '\n\n'.join(struct(route_h, n) for n in (
    'tbv_route_entry', 'tbv_fib_entry', 'tbv_fib', 'tbv_route_force',
    'tbv_route_withdrawn', 'tbv_route_excl_id', 'tbv_route_state')) + \
    '\n\n' + struct(route_c, 'tbv_route_rx_item')

route_body = funcs(route_c, (
    'tbv_route_link_lanes', 'tbv_route_rail_usable_locked',
    'tbv_route_path_exclusive', 'tbv_route_rail_live_locked',
    'tbv_route_rail_heard_locked', 'tbv_route_link_exclusive_locked',
    'tbv_route_peer_is_self_locked',
    'tbv_route_peer_to_locked', 'tbv_route_link_bw_locked',
    'tbv_route_transit_heard_at_locked',
    'tbv_route_transit_heard_locked', 'tbv_route_entry_del',
    'tbv_route_pick_locked', 'tbv_route_best_locked',
    'tbv_route_best_transit_locked', 'tbv_route_is_best_locked',
    'tbv_route_node_clash_locked', 'tbv_route_fib_put_paths',
    'tbv_route_fib_free_rcu', 'tbv_route_fib_build_locked',
    'tbv_route_fib_equal', 'tbv_route_fib_find',
    'tbv_route_note_withdrawn_locked', 'tbv_route_fib_update_locked',
    'tbv_route_has_link_locked', 'tbv_route_expire_locked', 'tbv_route_apply_adv_locked',
    'tbv_route_schedule_adv', 'tbv_route_schedule_qp_check',
    'tbv_route_rx_work', 'tbv_route_rx_adv', 'tbv_route_local_rx_allowed',
    'tbv_route_build_advs_locked',
    'tbv_route_adv_work', 'tbv_route_find_gid_locked',
    'tbv_route_neighbour_locked', 'tbv_route_next_hop_locked',
    'tbv_route_host_node_locked', 'tbv_route_rib_holds_locked',
    'tbv_route_qp_reachable_locked',
    'tbv_route_excl_sep', 'tbv_route_excl_hex', 'tbv_route_excl_parse_pci',
    'tbv_route_excl_parse_uuid', 'tbv_route_excl_parse_id',
    'tbv_route_excl_format', 'tbv_route_excl_equal', 'tbv_route_excl_matches',
    'tbv_route_excl_parse_list', 'tbv_route_excl_word', 'tbv_route_excl_cmd',
    'tbv_route_rail_excl_set_locked', 'tbv_route_rail_added_locked',
    'tbv_route_excl_apply_locked', 'tbv_route_excl_rails_locked',
    'tbv_route_excl_check_locked',
))
# The rail comes from production code too, so the hook that marks it is run.
peer_body = funcs(rail_c, ('tbv_rail_key_cmp',)) + '\n\n' + \
    funcs(peer_c, ('tbv_peer_add_rail',))

# How a QP binds and which rails its frames take (ibdev.c).
ibdev_body = funcs(ibdev_c, (
    'tbv_rail_get_data_ready_locked', 'tbv_rail_pending_data_frames',
    'tbv_qp_rr_distance', 'tbv_rail_routed_ok_locked',
    'tbv_rail_bindable_locked', 'tbv_qp_rail_same_host',
    'tbv_select_peer_rail_locked', 'tbv_peer_is_self_locked',
    'tbv_peer_same_nhi', 'tbv_pick_peer_for_host_locked',
    'tbv_qp_routed_rebind_locked', 'tbv_collect_peer_data_paths_locked',
    'tbv_collect_native_data_paths_for_qp_locked',
    'tbv_collect_qp_paths_locked', 'tbv_pick_least_loaded_path',
    'tbv_select_native_data_path_for_qp_locked',
    'tbv_native_control_path_score',
    'tbv_select_native_control_path_for_qp_locked',
    'tbv_select_read_response_path',
))
ibdev_enum = re.search(r'^enum tbv_qp_rebind \{[\s\S]*?^\};', ibdev_c, re.M).group(0)
# What the C below cannot run, checked in the source: a routed QP binds to
# a link and rail that carry routes, and one bound to a link that turned
# exclusive moves (ibdev.c).
select_dest = func(ibdev_c, 'tbv_qp_select_dest_rail_locked')
assert re.search(r'tbv_pick_peer_for_host_locked\(state, via, home,[^;]*NULL, true\);',
                 select_dest) and \
    'tbv_select_peer_rail_locked(chosen, *route_dst, counted)' in select_dest, \
    'ibdev.c: a routed QP must bind as routed'
check_qps = func(ibdev_c, 'tbv_ibdev_check_routed_qps')
assert re.search(r'if \(ok\)\s*res = tbv_qp_rebind_routed\(found, &moved\[nmoved\]\);', check_qps), \
    'ibdev.c: tbv_ibdev_check_routed_qps() must rebind routed QPs'
# Every QP that moves sends again before the one wait of its batch, and
# the old bindings go only after an RCU grace period: the readers of
# tqp->rail without the locks do so under RCU (the C below has no RCU).
assert re.search(r'res == TBV_QP_REBIND_MOVED\) \{[^}]*?tbv_qp_schedule_timeout_now\(found\);'
                 r'[^}]*?if \(\+\+nmoved == ARRAY_SIZE\(moved\)\) \{\s*'
                 r'tbv_qp_rebound_release\(moved, nmoved\);', check_qps) and \
    check_qps.rstrip().endswith('tbv_qp_rebound_release(moved, nmoved);\n\treturn waiting;\n}'), \
    'ibdev.c: moved QPs must send again first, then share one wait'
assert 'wait_event' not in func(ibdev_c, 'tbv_qp_rebind_routed'), \
    'ibdev.c: tbv_qp_rebind_routed() must not wait'
assert re.search(r'synchronize_rcu\(\);\s*for \(i = 0; i < count; i\+\+\) \{\s*'
                 r'tbv_rail_release_binding\(moved\[i\]\.old',
                 func(ibdev_c, 'tbv_qp_rebound_release')), \
    'ibdev.c: old bindings of moved QPs go after an RCU grace period'
assert re.search(r'synchronize_rcu\(\);\s*tbv_rail_release_binding\(rail, counted\);\s*\}$',
                 func(ibdev_c, 'tbv_qp_release_foreign_rail')), \
    'ibdev.c: a QP moved to ERR off a rail going away drops it after an RCU grace period'
# modify_qp, which binds a QP to a rail of another link on INIT -> RTR,
# drops the old binding the same way, once state->lock is released.
modify_qp = func(ibdev_c, 'tbv_modify_qp')
assert re.search(r'mutex_unlock\(&dev->state->lock\);\s*\}\s*(?:/\*[\s\S]*?\*/\s*)?'
                 r'if \(old_rail\) \{\s*synchronize_rcu\(\);\s*'
                 r'tbv_rail_release_binding\(old_rail, old_counted\);\s*\}', modify_qp) and \
    modify_qp.count('tbv_rail_release_binding(old_rail') == 1, \
    'ibdev.c: modify_qp drops the old binding after an RCU grace period, with no locks held'
assert re.search(r'rcu_read_lock\(\);\s*own = READ_ONCE\(tqp->rail\);[^}]*rcu_read_unlock\(\);',
                 func(ibdev_c, 'tbv_qp_rail_same_host')) and \
    re.search(r'rcu_read_lock\(\);\s*rail = READ_ONCE\(ctx->tqp->rail\);\s*'
              r'if \(rail && !refcount_inc_not_zero\(&rail->refcnt\)\)\s*rail = NULL;\s*'
              r'rcu_read_unlock\(\);', func(ibdev_c, 'tbv_dmabuf_post_send')), \
    'ibdev.c: tqp->rail is read without the locks only under RCU'
# Nothing else reads a QP's rail through it without the locks.
assert len(re.findall(r'tqp->rail->peer->remote_host_id', ibdev_c)) == 0, \
    'ibdev.c: use tbv_qp_rail_same_host() without the locks'
# A routed RC QP without an ACK timeout (IB_QP_TIMEOUT 0 or never set, and
# qp_timeout_ms=0) has nothing to send again what the exclusive link
# refused: moved or waiting, its oldest request out fails as retries
# exhausted, as qp-ack-timeout-smoke.py has it for a frame a reset lost.
fail_unresent = func(ibdev_c, 'tbv_qp_fail_unresent_on_exclusive')
assert re.search(r'if \(res == TBV_QP_REBIND_MOVED \|\| res == TBV_QP_REBIND_WAIT\)\s*'
                 r'tbv_qp_fail_unresent_on_exclusive\(found\);', check_qps) and \
    re.search(r'if \(!tbv_qp_resends_after_reset_locked\(tqp\) &&\s*'
              r'tbv_qp_reset_loss_status_locked\(tqp\) == -ETIMEDOUT\)', fail_unresent) and \
    'failed = tbv_send_fail_posted(send, -ETIMEDOUT);' in fail_unresent and \
    re.search(r'if \(failed\) \{\s*tbv_read_complete\(read, -ETIMEDOUT\);', fail_unresent) and \
    re.search(r'if \(!read->dispatched \|\| read->ready\) \{', fail_unresent) and \
    re.search(r'if \(send->ready \|\| send->pace_deferred \|\|\s*!list_empty\(&send->hold_node\)\) \{',
              fail_unresent), \
    'ibdev.c: a routed QP without an ACK timeout must fail what an exclusive link refused'
# A QP left waiting for a link is checked again each round (route.c).
assert 'waiting |= res == TBV_QP_REBIND_WAIT;' in check_qps and \
    'return waiting;' in check_qps and \
    re.search(r'atomic_set\(&rs->qp_rebind_waiting,\s*tbv_ibdev_check_routed_qps\(rs->state\)\);',
              func(route_c, 'tbv_route_qp_work')), \
    'ibdev.c, route.c: the QP check must report QPs that wait for a link'

# What the C below cannot run, checked in the source: RX hands a routed
# frame for this host to the verbs layer only past the exclusive check.
path_c = (ROOT / 'kernel/path.c').read_text()
assert path_c.count('tbv_ibdev_rx_frame(') == 1 and re.search(
    r'if \(ret \|\| !hdr\.routed \|\|\s*tbv_route_local_rx_allowed\(state, path,\s*'
    r'hdr\.route_src\)\)\s*tbv_ibdev_rx_frame\(', path_c), \
    'path.c: local delivery of routed frames must pass tbv_route_local_rx_allowed()'
relay_body = funcs(relay_c, (
    'tbv_relay_tx_done_batch', 'tbv_relay_tx_done', 'tbv_relay_path_usable',
    'tbv_relay_pick', 'tbv_relay_exclusive_allows',
    'tbv_relay_refuse_exclusive', 'tbv_relay_forward',
    'tbv_relay_arm_watchdog',
))

shim = r'''
#include <assert.h>
#include <errno.h>
#include <stdarg.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "proto/native_data.h"

#pragma GCC diagnostic ignored "-Wunused-function"

typedef uint8_t u8;
typedef uint16_t u16;
typedef uint32_t u32;
typedef uint64_t u64;
typedef int64_t s64;

#define U16_MAX 0xffffu
#define U32_MAX 0xffffffffu
#define U64_MAX 0xffffffffffffffffull
#define BIT(n) (1ul << (n))
#define READ_ONCE(x) (x)
#define WRITE_ONCE(x, v) ((x) = (v))
#define smp_rmb() do { } while (0)
#define smp_wmb() do { } while (0)
#define min(a, b) ((a) < (b) ? (a) : (b))
#define max(a, b) ((a) > (b) ? (a) : (b))
#define min_t(t, a, b) ((t)(a) < (t)(b) ? (t)(a) : (t)(b))
#define max_t(t, a, b) ((t)(a) > (t)(b) ? (t)(a) : (t)(b))
#define container_of(p, t, m) ((t *)((char *)(p) - offsetof(t, m)))
#define struct_size(p, m, n) (sizeof(*(p)) + (size_t)(n) * sizeof((p)->m[0]))
#define ARRAY_SIZE(a) (sizeof(a) / sizeof((a)[0]))
#define TBV_NATIVE_MAX_DATA_PATHS 8
#define GFP_KERNEL 0
#define GFP_ATOMIC 0
#define kzalloc(size, gfp) calloc(1, size)
#define kmalloc(size, gfp) malloc(size)
#define kcalloc(n, size, gfp) calloc(n, size)
#define kmalloc_array(n, size, gfp) malloc((size_t)(n) * (size))
#define kfree free
static int g_warns;
#define pr_warn(...) (g_warns++)
#define pr_warn_ratelimited(...) do { } while (0)
#define pr_debug_ratelimited(...) do { } while (0)
#define pr_info(...) do { } while (0)
#define __rcu
#define rcu_dereference_protected(p, c) (p)
#define rcu_dereference(p) (p)
#define rcu_assign_pointer(p, v) ((p) = (v))
#define rcu_read_lock() do { } while (0)
#define rcu_read_unlock() do { } while (0)
#define lockdep_is_held(l) 1
#define lockdep_assert_held(l) assert((l)->held)

struct rcu_head { int unused; };
static void call_rcu(struct rcu_head *head, void (*fn)(struct rcu_head *))
{
	fn(head);
}

static unsigned long jiffies = 100000;
#define msecs_to_jiffies(m) ((unsigned long)(m))
#define jiffies_to_msecs(j) ((unsigned int)(j))
#define time_after(a, b) ((long)((b) - (a)) < 0)
#define time_before(a, b) time_after(b, a)

struct list_head { struct list_head *next, *prev; };
#define LIST_HEAD(n) struct list_head n = { &(n), &(n) }
static void INIT_LIST_HEAD(struct list_head *l) { l->next = l->prev = l; }
static void list_add_tail(struct list_head *n, struct list_head *h)
{
	n->prev = h->prev;
	n->next = h;
	h->prev->next = n;
	h->prev = n;
}
static void list_del(struct list_head *e)
{
	e->prev->next = e->next;
	e->next->prev = e->prev;
	e->next = e->prev = NULL;
}
static int list_empty(const struct list_head *h) { return h->next == h; }
static void list_splice_init(struct list_head *list, struct list_head *head)
{
	if (list_empty(list))
		return;
	list->next->prev = head;
	list->prev->next = head->next;
	head->next->prev = list->prev;
	head->next = list->next;
	INIT_LIST_HEAD(list);
}
#define list_entry(p, t, m) container_of(p, t, m)
#define list_first_entry(h, t, m) list_entry((h)->next, t, m)
#define list_for_each_entry(pos, head, m) \
	for (pos = list_entry((head)->next, __typeof__(*pos), m); \
	     &pos->m != (head); \
	     pos = list_entry(pos->m.next, __typeof__(*pos), m))
#define list_for_each_entry_safe(pos, n, head, m) \
	for (pos = list_entry((head)->next, __typeof__(*pos), m), \
	     n = list_entry(pos->m.next, __typeof__(*pos), m); \
	     &pos->m != (head); \
	     pos = n, n = list_entry(n->m.next, __typeof__(*n), m))

typedef struct { int counter; } atomic_t;
typedef struct { long long counter; } atomic64_t;
#define atomic_read(v) ((v)->counter)
#define atomic_set(v, i) ((v)->counter = (i))
static int atomic_xchg(atomic_t *v, int n)
{
	int old = v->counter;

	v->counter = n;
	return old;
}
#define atomic_inc(v) ((v)->counter++)
#define atomic_dec(v) ((v)->counter--)
#define atomic_sub(n, v) ((v)->counter -= (n))
#define atomic64_read(v) ((v)->counter)
#define atomic64_inc(v) ((v)->counter++)
#define atomic64_add(n, v) ((v)->counter += (n))
typedef struct { int refs; } refcount_t;
#define refcount_inc(r) ((r)->refs++)
static bool refcount_inc_not_zero(refcount_t *r)
{
	if (!r->refs)
		return false;
	r->refs++;
	return true;
}
typedef int spinlock_t;
#define spin_lock_irqsave(l, f) ((void)(l), (f) = 0)
#define spin_unlock_irqrestore(l, f) ((void)(l), (void)(f))
struct mutex { int held; };
static void mutex_lock(struct mutex *m) { assert(!m->held); m->held = 1; }
static void mutex_unlock(struct mutex *m) { assert(m->held); m->held = 0; }

struct work_struct { int pending; };
struct delayed_work { struct work_struct work; unsigned long delay; };
struct workqueue_struct;
struct dentry;
#define to_delayed_work(w) container_of(w, struct delayed_work, work)
static bool queue_work(struct workqueue_struct *wq, struct work_struct *w)
{
	w->pending = 1;
	return true;
}
static bool mod_delayed_work(struct workqueue_struct *wq,
			     struct delayed_work *dw, unsigned long delay)
{
	dw->work.pending = 1;
	dw->delay = delay;
	return true;
}
#define queue_delayed_work mod_delayed_work
#define delayed_work_pending(dw) ((dw)->work.pending)

#define ERR_PTR(e) ((void *)(long)(e))
#define IS_ERR(p) ((unsigned long)(p) >= (unsigned long)-4095)
struct ida { int next; };
static int ida_alloc(struct ida *ida, int gfp) { return ida->next++; }
static void ida_free(struct ida *ida, int id) { }
struct completion { int done; };
#define init_completion(c) ((c)->done = 0)
#define refcount_set(r, n) ((r)->refs = (n))
#define RING_FLAG_E2E 1u

typedef void (*tbv_path_tx_done_fn)(void *ctx, int status);
typedef void (*tbv_path_tx_done_batch_fn)(void *ctx, u32 frames, int status);
#define TBV_PATH_SEND_CONTROL 1u

struct tbv_state;
struct tbv_path;
struct tbv_rail;

''' + defines + '\n\n' + structs + r'''

static void tbv_route_excl_check_locked(struct tbv_route_state *rs);

struct tbv_rail_key {
	u64 route;
	u32 local_adapter;
	u32 remote_adapter;
	u32 path_id;
};

struct tbv_path_config {
	u32 tx_flags;
	u32 rx_flags;
	bool e2e;
};

struct tbv_path {
	struct tbv_rail *rail;
	bool multihop;
	bool route_exclusive;
	bool route_exclusive_remote;
	u16 route_peer_node;
	unsigned long route_heard;
	unsigned long route_transit_heard;
	atomic64_t relay_exclusive_refused;
	atomic_t relay_queued;
	u32 tx_data_queued;
	u32 tx_control_queued;
	/* What ibdev.c weighs paths by. */
	bool rx_dead;
	atomic64_t data_tx_enqueued;
	atomic64_t data_tx_completed;
	atomic64_t control_tx_enqueued;
	atomic64_t control_tx_completed;
	spinlock_t tx_lock;
	u32 tx_claimed;
	/* The fake fabric: the far end, and what left here. */
	struct tbv_path *wire;
	struct tbv_state *owner;
	u32 adv_frames;
	u32 adv_own;
	u32 adv_own_excl;
	u32 adv_live_routes;
	u32 adv_live_route_hosts[8];
	u32 relayed;
	u32 control_sent;
};

struct tbv_peer;
struct tbv_ibdev { int unused; };
struct tb { int unused; };
struct tb_xdomain { struct tb *tb; };

struct tbv_rail {
	struct list_head node;
	struct tbv_peer *peer;
	struct tbv_path path;
	struct tbv_rail_key key;
	bool ready;
	bool removing;
	u32 link_speed;
	u32 link_width;
	refcount_t refcnt;
	u32 rail_id;
	/* Set by tbv_peer_add_rail(). */
	u32 native_lane;
	atomic_t native_qp_bind_count;
	struct completion refs_zero;
	bool active;
	int remote_transmit_path;
	int remote_tx_hop;
	int remote_rx_hop;
	int native_last_error;
	u32 native_tunnel_attempts;
	bool native_ready_sent;
	bool native_remote_ready;
	struct tbv_ibdev *ibdev;
};

struct tbv_peer {
	struct list_head node;
	struct list_head rails;
	struct tbv_state *state;
	u32 peer_id;
	bool remote_host_known;
	u8 remote_host_id[16];
	struct ida rail_ids;
	u32 nr_rails;
	struct tb_xdomain *xd;
	u32 native_qp_rr_rail_id;
	/* What the kernel reads from the NHI's PCI device and the XDomain. */
	u8 test_bus;
	u8 test_uuid[16];
};

struct tbv_state {
	struct mutex lock;
	struct list_head peers;
	u8 native_host_id[16];
	struct tbv_route_state *route;
	struct workqueue_struct *workqueue;
	bool native_fragment_striping;
	/* A build that predates TBV_NATIVE_ROUTE_F_EXCLUSIVE. */
	bool old_build;
};

static bool tbv_rail_data_ready(const struct tbv_rail *rail)
{
	return rail && rail->ready;
}

/* What ibdev.c binds and sends with. */
struct tbv_qp {
	struct tbv_state *owner;
	struct tbv_rail *rail;
	u8 last_host[16];
	bool last_host_known;
	u16 route_dst;
	bool rail_binding_counted;
	unsigned long route_rebind_since;
};

static bool tbv_dmabuf_verbs_enabled(void)
{
	return false;
}

static bool tbv_dmabuf_rail_ready(struct tbv_rail *rail)
{
	return true;
}

static bool tbv_path_tx_busy(struct tbv_path *path)
{
	return false;
}

static u32 tbv_collect_qp_paths_locked(struct tbv_qp *tqp,
				       struct tbv_path **paths, u32 max_paths,
				       bool any);

static void tbv_rail_put(struct tbv_rail *rail)
{
	assert(rail->refcnt.refs > 1);
	rail->refcnt.refs--;
}

static const u8 *g_gid;
static u32 tbv_native_control_local_gids(u8 (*gids)[16], u32 max, bool *truncated)
{
	memcpy(gids[0], g_gid, 16);
	*truncated = false;
	return 1;
}

/* The kernel reads these from the NHI's PCI device and the XDomain. */
static bool tbv_route_rail_excl_id_locked(const struct tbv_rail *rail,
					  struct tbv_route_excl_id *id)
{
	memset(id, 0, sizeof(*id));
	id->bus = rail->peer->test_bus;
	id->route = rail->key.route;
	memcpy(id->uuid, rail->peer->test_uuid, 16);
	return true;
}

static void tbv_native_control_init_rail(struct tbv_rail *rail,
					 struct tbv_peer *peer)
{
	rail->peer = peer;
}

static void tbv_path_default_config(struct tbv_path_config *cfg)
{
	memset(cfg, 0, sizeof(*cfg));
}

static bool tbv_native_e2e_enabled(struct tbv_peer *peer)
{
	return false;
}

static void tbv_path_init(struct tbv_path *path,
			  const struct tbv_path_config *cfg,
			  struct tbv_rail *rail)
{
	path->rail = rail;
}

void tbv_route_rx_adv(struct tbv_state *state, struct tbv_path *path,
		      const struct tbv_native_data_header *hdr,
		      const void *buf, u32 len);
void tbv_relay_arm_watchdog(struct tbv_state *state);

/* Logs what goes out on @path; ROUTE frames reach the far end's RX. */
static int tbv_path_send(struct tbv_path *path, const void *data, u32 len,
			 unsigned int flags, tbv_path_tx_done_fn done,
			 void *done_ctx)
{
	struct tbv_native_data_header hdr;
	struct tbv_native_route_adv adv;

	/* Relayed control frames here carry a bare test header. */
	if (tbv_native_data_parse_header(data, len, &hdr) ||
	    hdr.opcode != TBV_NATIVE_DATA_OP_ROUTE) {
		path->control_sent++;
		return 0;
	}
	assert(!tbv_native_route_parse(&hdr, (const u8 *)data +
				       TBV_NATIVE_DATA_HDR_SIZE,
				       len - TBV_NATIVE_DATA_HDR_SIZE, &adv));
	path->adv_frames++;
	if (!memcmp(adv.host_id, path->owner->native_host_id, 16)) {
		path->adv_own++;
		if (adv.flags & TBV_NATIVE_ROUTE_F_EXCLUSIVE)
			path->adv_own_excl++;
	} else if (adv.hops < TBV_NATIVE_ROUTE_HOPS_INFINITY) {
		path->adv_live_route_hosts[path->adv_live_routes++ % 8] =
			adv.node;
	}
	if (path->wire && path->wire->owner->old_build &&
	    (adv.flags & ~TBV_NATIVE_ROUTE_F_TRUNCATED)) {
		/* What its parse does with the flag mask it knows. */
		path->wire->owner->route->adv_rx.counter++;
		path->wire->owner->route->adv_rx_bad.counter++;
	} else if (path->wire) {
		tbv_route_rx_adv(path->wire->owner, path->wire, &hdr, data,
				 len);
	}
	return 0;
}

static int tbv_path_relay_send(struct tbv_path *path, const void *data,
			       u32 len, u32 max, tbv_path_tx_done_fn done,
			       tbv_path_tx_done_batch_fn done_batch,
			       bool *congested_marked)
{
	path->relayed++;
	done(path, 0);
	return 0;
}

static bool tbv_relay_test_drop(struct tbv_route_state *rs)
{
	return false;
}
'''

test = r'''
struct host {
	struct tbv_state st;
	/* One per NHI (PCI bus). */
	struct tb nhi[256];
	u8 id[16];
	u8 gid[16];
	u16 node;
};

static u32 next_peer_id;

static void host_init(struct host *h, u8 tag, u16 node)
{
	struct tbv_route_state *rs = calloc(1, sizeof(*rs));

	memset(h, 0, sizeof(*h));
	memset(h->id, tag, 16);
	h->gid[0] = 0xfe;
	h->gid[15] = tag;
	h->node = node;
	INIT_LIST_HEAD(&h->st.peers);
	memcpy(h->st.native_host_id, h->id, 16);
	rs->state = &h->st;
	rs->node_id = node;
	INIT_LIST_HEAD(&rs->rib);
	INIT_LIST_HEAD(&rs->rx_queue);
	h->st.route = rs;
}

/* A rail as the kernel adds one, which also marks it exclusive or not. */
static struct tbv_rail *rail_new(struct host *h, struct tbv_peer *peer,
				 u64 route, u32 lane)
{
	struct tbv_rail_key key = { .route = route, .path_id = 8 + lane };
	struct tbv_rail *r = tbv_peer_add_rail(peer, &key, lane);

	assert(!IS_ERR(r) && r->peer == peer && r->path.rail == r);
	r->path.owner = &h->st;
	r->path.multihop = true;
	r->ready = true;
	r->link_speed = 40;
	r->link_width = 2;
	r->ibdev = (struct tbv_ibdev *)&h->nhi[0];
	return r;
}

/*
 * @h's link to @to, from @h's NHI on PCI bus @bus to @to's on @far_bus:
 * the far host router's UUID is @to's tag and @far_bus, then as Linux
 * builds one from a router UID.
 */
static struct tbv_peer *peer_new(struct host *h, struct host *to, u8 bus,
				 u8 far_bus)
{
	static const u8 tail[14] = { 0x38, 0x04, 0x51, 0x45, 0xd5, 0x49,
				     0xff, 0xff, 0xff, 0xff, 0xff, 0xff,
				     0xff, 0xff };
	struct tbv_peer *p = calloc(1, sizeof(*p));

	INIT_LIST_HEAD(&p->rails);
	p->state = &h->st;
	p->peer_id = next_peer_id++;
	p->remote_host_known = true;
	memcpy(p->remote_host_id, to->id, 16);
	p->test_bus = bus;
	p->xd = calloc(1, sizeof(*p->xd));
	p->xd->tb = &h->nhi[bus];
	p->test_uuid[0] = to->id[0];
	p->test_uuid[1] = far_bus;
	memcpy(p->test_uuid + 2, tail, sizeof(tail));
	list_add_tail(&p->node, &h->st.peers);
	return p;
}

/*
 * One cable from a's NHI on PCI bus @abus, port @aroute, to b's on @bbus,
 * @broute, with two rails (lanes). *@pa and *@pb: the first rail's ends.
 */
static void cable(struct host *a, u8 abus, u64 aroute, struct host *b,
		  u8 bbus, u64 broute, struct tbv_path **pa,
		  struct tbv_path **pb)
{
	struct tbv_peer *ap = peer_new(a, b, abus, bbus);
	struct tbv_peer *bp = peer_new(b, a, bbus, abus);
	int lane;

	for (lane = 0; lane < 2; lane++) {
		struct tbv_rail *ar = rail_new(a, ap, aroute, lane);
		struct tbv_rail *br = rail_new(b, bp, broute, lane);

		ar->rail_id = br->rail_id = lane;
		ar->path.wire = &br->path;
		br->path.wire = &ar->path;
		if (!lane) {
			*pa = &ar->path;
			*pb = &br->path;
		}
	}
}

static void host_free(struct host *h)
{
	struct tbv_route_state *rs = h->st.route;
	struct tbv_route_entry *e, *et;
	struct tbv_peer *p, *pt;
	struct tbv_rail *r, *rt;

	while (!list_empty(&rs->rx_queue)) {
		struct tbv_route_rx_item *it =
			list_first_entry(&rs->rx_queue,
					 struct tbv_route_rx_item, node);

		list_del(&it->node);
		free(it);
	}
	list_for_each_entry_safe(e, et, &rs->rib, node)
		tbv_route_entry_del(e);
	if (rs->fib) {
		tbv_route_fib_put_paths(rs->fib);
		free(rs->fib);
	}
	list_for_each_entry_safe(p, pt, &h->st.peers, node) {
		list_for_each_entry_safe(r, rt, &p->rails, node) {
			assert(r->refcnt.refs == 1);
			list_del(&r->node);
			free(r);
		}
		list_del(&p->node);
		free(p->xd);
		free(p);
	}
	free(rs);
}

/* Every rail holds one reference plus one per FIB slot that names it. */
static void check_refs(struct host *h)
{
	const struct tbv_fib *fib = h->st.route->fib;
	struct tbv_peer *p;
	struct tbv_rail *r;

	list_for_each_entry(p, &h->st.peers, node)
		list_for_each_entry(r, &p->rails, node) {
			int want = 1;
			u32 i, j;

			for (i = 0; fib && i < fib->count; i++)
				for (j = 0; j < fib->e[i].npaths; j++)
					want += fib->e[i].paths[j] == &r->path;
			assert(r->refcnt.refs == want);
		}
}

static struct host *hosts[4];
static int nhosts;

static void clear_logs(void)
{
	int i;

	for (i = 0; i < nhosts; i++) {
		struct tbv_peer *p;
		struct tbv_rail *r;

		list_for_each_entry(p, &hosts[i]->st.peers, node)
			list_for_each_entry(r, &p->rails, node) {
				r->path.adv_frames = 0;
				r->path.adv_own = 0;
				r->path.adv_own_excl = 0;
				r->path.adv_live_routes = 0;
			}
	}
}

/* Each host advertises once, then each applies what it heard. */
static void rounds(int n)
{
	int k, i;

	for (k = 0; k < n; k++) {
		jiffies += 200;
		clear_logs();
		for (i = 0; i < nhosts; i++) {
			struct tbv_route_state *rs = hosts[i]->st.route;

			g_gid = hosts[i]->gid;
			rs->adv_work.work.pending = 0;
			tbv_route_adv_work(&rs->adv_work.work);
		}
		for (i = 0; i < nhosts; i++) {
			struct tbv_route_state *rs = hosts[i]->st.route;

			if (!rs->rx_work.pending)
				continue;
			rs->rx_work.pending = 0;
			tbv_route_rx_work(&rs->rx_work);
		}
	}
	for (i = 0; i < nhosts; i++)
		check_refs(hosts[i]);
}

static void use(int n, ...)
{
	va_list ap;
	int i;

	va_start(ap, n);
	nhosts = n;
	for (i = 0; i < n; i++)
		hosts[i] = va_arg(ap, struct host *);
	va_end(ap);
}

static void done(void)
{
	int i;

	for (i = 0; i < nhosts; i++)
		host_free(hosts[i]);
	nhosts = 0;
}

/* What debugfs route_exclusive does with a command. */
static void excl(struct host *h, const char *cmd)
{
	struct tbv_route_state *rs = h->st.route;

	mutex_lock(&h->st.lock);
	assert(!tbv_route_excl_cmd(cmd, rs->excl, &rs->nexcl));
	tbv_route_excl_apply_locked(rs);
	mutex_unlock(&h->st.lock);
	tbv_route_schedule_adv(rs, 0);
	tbv_route_schedule_qp_check(rs);
}

static int next_hop(struct host *h, struct host *dst, u16 *via_node)
{
	u8 via[16];
	u16 v = 0;
	int ret;

	mutex_lock(&h->st.lock);
	ret = tbv_route_next_hop_locked(&h->st, dst->node, via, &v, NULL);
	mutex_unlock(&h->st.lock);
	if (via_node)
		*via_node = v;
	return ret;
}

static bool reachable(struct host *h, struct host *dst, struct host *via)
{
	bool ok;

	mutex_lock(&h->st.lock);
	ok = tbv_route_qp_reachable_locked(&h->st, dst->node, via->node);
	mutex_unlock(&h->st.lock);
	return ok;
}

static bool rib_has_via(struct host *h, struct host *x, struct host *via)
{
	struct tbv_route_entry *e;

	list_for_each_entry(e, &h->st.route->rib, node)
		if (!memcmp(e->host, x->id, 16) && !memcmp(e->via, via->id, 16))
			return true;
	return false;
}

static u16 host_node(struct host *h, struct host *x)
{
	u16 node;

	mutex_lock(&h->st.lock);
	node = tbv_route_host_node_locked(&h->st, x->id);
	mutex_unlock(&h->st.lock);
	return node;
}

/* The most hops any host in use has for @x: no counting to infinity. */
static u32 max_hops(struct host *x)
{
	struct tbv_route_entry *e;
	u32 most = 0;
	int i;

	for (i = 0; i < nhosts; i++)
		list_for_each_entry(e, &hosts[i]->st.route->rib, node)
			if (!memcmp(e->host, x->id, 16) && e->hops > most)
				most = e->hops;
	return most;
}

static long long fib_changes(void)
{
	long long n = 0;
	int i;

	for (i = 0; i < nhosts; i++)
		n += hosts[i]->st.route->fib_changes.counter;
	return n;
}

/* Relayed frames over every lane of @path's cable. */
static u32 cable_relayed(struct tbv_path *path)
{
	struct tbv_rail *r;
	u32 n = 0;

	list_for_each_entry(r, &path->rail->peer->rails, node)
		n += r->path.relayed;
	return n;
}

/* Every lane of @path's cable is being removed, at both ends. */
static void unplug(struct tbv_path *path)
{
	struct tbv_rail *r;

	list_for_each_entry(r, &path->rail->peer->rails, node) {
		r->removing = true;
		r->path.wire->rail->removing = true;
	}
}

/* Frames from the far end of @path's cable reach @path's host, or not. */
static void hear(struct tbv_path *path, bool on)
{
	struct tbv_rail *r;

	list_for_each_entry(r, &path->rail->peer->rails, node)
		r->path.wire->wire = on ? &r->path : NULL;
}

static bool finds_gid(struct host *h, struct host *of)
{
	u8 host[16];
	u16 node;
	bool ok;

	mutex_lock(&h->st.lock);
	ok = tbv_route_find_gid_locked(&h->st, of->gid, host, &node);
	mutex_unlock(&h->st.lock);
	return ok;
}

static bool rib_has(struct host *h, struct host *x)
{
	struct tbv_route_entry *e;

	list_for_each_entry(e, &h->st.route->rib, node)
		if (!memcmp(e->host, x->id, 16))
			return true;
	return false;
}

static const struct tbv_fib_entry *fib_entry(struct host *h, struct host *x)
{
	return tbv_route_fib_find(h->st.route->fib, x->node);
}

/* Whether any FIB entry of @h, or the one for @x, lists @path. */
static bool fib_lists(struct host *h, struct host *x, struct tbv_path *path)
{
	const struct tbv_fib *fib = h->st.route->fib;
	u32 i, j;

	for (i = 0; fib && i < fib->count; i++) {
		if (x && fib->e[i].node_id != x->node)
			continue;
		for (j = 0; j < fib->e[i].npaths; j++)
			if (fib->e[i].paths[j] == path)
				return true;
	}
	return false;
}

/* @path carried only the own advertisement in the last round. */
static void only_own(struct tbv_path *path, bool flagged)
{
	assert(path->adv_frames == 1 && path->adv_own == 1);
	assert(path->adv_own_excl == (flagged ? 1u : 0u));
	assert(!path->adv_live_routes);
}

static bool advertised_live(struct tbv_path *path, struct host *x)
{
	u32 i;

	for (i = 0; i < path->adv_live_routes && i < 8; i++)
		if (path->adv_live_route_hosts[i] == x->node)
			return true;
	return false;
}

/*
 * A - B exclusive, B - C normal, set at @a_set and/or @b_set: no transit
 * route over A - B either way, the neighbours still know each other.
 */
static void line(bool a_set, bool b_set)
{
	struct host A, B, C;
	struct tbv_path *ab, *ba, *bc, *cb;

	host_init(&A, 0xa0, 0x0a);
	host_init(&B, 0xb0, 0x0b);
	host_init(&C, 0xc0, 0x0c);
	use(3, &A, &B, &C);
	if (a_set)
		excl(&A, "add 0000:67:00.0/1");
	if (b_set)
		excl(&B, "add 67:00.0/0x3");
	cable(&A, 0x67, 1, &B, 0x67, 3, &ab, &ba);
	cable(&B, 0xc6, 2, &C, 0x63, 1, &bc, &cb);
	assert(ab->route_exclusive == a_set && ba->route_exclusive == b_set);
	rounds(8);

	/* Each end knows the link is exclusive: its own setting or the flag. */
	assert(tbv_route_path_exclusive(ab) && tbv_route_path_exclusive(ba));
	assert(ab->route_exclusive_remote == b_set);
	assert(ba->route_exclusive_remote == a_set);
	/* Sending: only the own advertisement crosses it, flagged by a setter. */
	only_own(ab, a_set);
	only_own(ba, b_set);
	assert(!advertised_live(bc, &A));
	assert(!advertised_live(ab, &C) && !advertised_live(ba, &C));
	/* The neighbours stay in each other's RIB; nothing beyond them does. */
	assert(rib_has(&A, &B) && rib_has(&B, &A));
	assert(!rib_has(&A, &C) && !rib_has(&C, &A));
	assert(rib_has(&B, &C) && rib_has(&C, &B));
	/* No FIB lists the exclusive rails; C - B - A has no route, nor A - C. */
	assert(!fib_lists(&A, NULL, ab) && !fib_lists(&B, NULL, ba));
	assert(next_hop(&A, &C, NULL) == -EHOSTUNREACH);
	assert(next_hop(&C, &A, NULL) == -EHOSTUNREACH);
	assert(!finds_gid(&C, &A) && !finds_gid(&A, &C));
	assert(fib_entry(&B, &C) && fib_lists(&B, &C, bc));
	assert(!next_hop(&C, &B, NULL));
	/* Routed QPs through B, from either end, have no route. */
	assert(!reachable(&A, &C, &B) && !reachable(&C, &A, &B));

	/* Receiving: a route to another host over the link is not taken. */
	{
		struct tbv_native_route_adv adv = { 0 };
		struct tbv_native_data_header hdr;
		u8 buf[256];
		int len;
		long long before =
			A.st.route->adv_rx_exclusive_filtered.counter;

		memset(adv.host_id, 0xd0, 16);
		adv.node = 0x0d;
		adv.hops = 1;
		adv.bw_mbps = 40000;
		len = tbv_native_route_build(buf, sizeof(buf), &adv);
		assert(len > 0);
		assert(!tbv_native_data_parse_header(buf, len, &hdr));
		tbv_route_rx_adv(&A.st, ab, &hdr, buf, len);
		A.st.route->rx_work.pending = 0;
		tbv_route_rx_work(&A.st.route->rx_work);
		assert(A.st.route->adv_rx_exclusive_filtered.counter ==
		       before + 1);
		assert(A.st.route->rib.next != &A.st.route->rib);
		{
			struct tbv_route_entry *e;

			list_for_each_entry(e, &A.st.route->rib, node)
				assert(e->node_id != 0x0d);
		}
		/* The same frame over B - C is taken: the filter is per link. */
		tbv_route_rx_adv(&C.st, cb, &hdr, buf, len);
		C.st.route->rx_work.pending = 0;
		tbv_route_rx_work(&C.st.route->rx_work);
		{
			struct tbv_route_entry *e;
			bool seen = false;

			list_for_each_entry(e, &C.st.route->rib, node)
				seen |= e->node_id == 0x0d;
			assert(seen);
		}
	}

	/* Cleared at the end(s) that set it: the routes come back. */
	if (a_set)
		excl(&A, "del 0000:67:00.0/1");
	if (b_set)
		excl(&B, "clear");
	assert(!ab->route_exclusive && !ba->route_exclusive);
	rounds(8);
	assert(!tbv_route_path_exclusive(ab) && !tbv_route_path_exclusive(ba));
	assert(rib_has(&A, &C) && rib_has(&C, &A));
	{
		u16 via;

		assert(!next_hop(&A, &C, &via) && via == B.node);
		assert(!next_hop(&C, &A, &via) && via == B.node);
	}
	assert(fib_lists(&A, &C, ab) && fib_lists(&B, &A, ba));
	assert(finds_gid(&C, &A) && finds_gid(&A, &C));
	assert(reachable(&A, &C, &B) && reachable(&C, &A, &B));
	assert(ab->adv_frames > 1 && ab->adv_own == 1 && !ab->adv_own_excl);
	done();
}

/*
 * A - B over two cables, one exclusive (set at A only), one normal; B - C
 * normal. A and C reach each other through B over the normal cable only;
 * the exclusive one still links A and B.
 */
static void mixed(void)
{
	struct host A, B, C;
	struct tbv_path *ab1, *ba1, *ab2, *ba2, *bc, *cb;
	u16 via;

	host_init(&A, 0xa0, 0x0a);
	host_init(&B, 0xb0, 0x0b);
	host_init(&C, 0xc0, 0x0c);
	use(3, &A, &B, &C);
	excl(&A, "set 0000:67:00.0/1");
	cable(&A, 0x67, 1, &B, 0x67, 3, &ab1, &ba1);
	cable(&A, 0xc6, 2, &B, 0xc6, 2, &ab2, &ba2);
	cable(&B, 0xc7, 2, &C, 0x63, 1, &bc, &cb);
	rounds(8);

	assert(tbv_route_path_exclusive(ab1) && tbv_route_path_exclusive(ba1));
	assert(!tbv_route_path_exclusive(ab2) && !tbv_route_path_exclusive(ba2));
	/* The full set goes over the normal cable, only the own one over the other. */
	only_own(ab1, true);
	only_own(ba1, false);
	assert(advertised_live(ab2, &C) || advertised_live(ba2, &C));
	assert(advertised_live(bc, &A));
	/* Transit both ways, over the normal cable only. */
	assert(!next_hop(&A, &C, &via) && via == B.node);
	assert(!next_hop(&C, &A, &via) && via == B.node);
	assert(fib_lists(&A, &C, ab2) && !fib_lists(&A, NULL, ab1));
	assert(fib_lists(&B, &A, ba2) && !fib_lists(&B, NULL, ba1));
	assert(fib_entry(&A, &B) && fib_lists(&A, &B, ab2));
	assert(reachable(&A, &C, &B) && reachable(&C, &A, &B));
	mutex_lock(&A.st.lock);
	assert(!tbv_route_rail_heard_locked(ab1->rail));
	assert(tbv_route_rail_heard_locked(ab2->rail));
	mutex_unlock(&A.st.lock);

	/* The normal cable goes: A and B stay neighbours, the transit goes. */
	ab2->rail->removing = true;
	ba2->rail->removing = true;
	{
		struct tbv_rail *r2 = list_entry(ab2->rail->node.next,
						 struct tbv_rail, node);
		struct tbv_rail *s2 = list_entry(ba2->rail->node.next,
						 struct tbv_rail, node);

		r2->removing = true;
		s2->removing = true;
	}
	rounds(3);
	assert(rib_has(&A, &B) && rib_has(&B, &A));
	assert(next_hop(&A, &C, NULL) == -EHOSTUNREACH);
	assert(next_hop(&C, &A, NULL) == -EHOSTUNREACH);
	done();
}

/* A routed QP loses its route as soon as its next hop's link turns exclusive. */
static void qp_recheck(void)
{
	struct host A, B, C;
	struct tbv_path *ab, *ba, *bc, *cb;

	host_init(&A, 0xa0, 0x0a);
	host_init(&B, 0xb0, 0x0b);
	host_init(&C, 0xc0, 0x0c);
	use(3, &A, &B, &C);
	cable(&A, 0x67, 1, &B, 0x67, 3, &ab, &ba);
	cable(&B, 0xc6, 2, &C, 0x63, 1, &bc, &cb);
	rounds(8);
	assert(reachable(&A, &C, &B));
	A.st.route->qp_work.pending = 0;
	A.st.route->adv_work.work.pending = 0;
	B.st.route->qp_work.pending = 0;
	C.st.route->qp_work.pending = 0;

	excl(&A, "add 0000:67:00.0/1");
	/* At once, before any advertisement round. */
	assert(!rib_has(&A, &C) && rib_has(&A, &B));
	assert(A.st.route->qp_work.pending);
	assert(A.st.route->adv_work.work.pending &&
	       A.st.route->adv_work.delay == 0);
	assert(!reachable(&A, &C, &B));
	assert(next_hop(&A, &C, NULL) == -EHOSTUNREACH);
	assert(!fib_lists(&A, NULL, ab));
	check_refs(&A);
	/*
	 * B hears it with A's next advertisement (here before B's own goes
	 * out), withdraws A from C, and both re-check their QPs.
	 */
	rounds(1);
	assert(ba->route_exclusive_remote && !fib_lists(&B, NULL, ba));
	assert(B.st.route->qp_work.pending && C.st.route->qp_work.pending);
	assert(!reachable(&C, &A, &B));
	assert(next_hop(&C, &A, NULL) == -EHOSTUNREACH);
	done();
}

static void fill_hdr(struct tbv_native_data_header *hdr, u8 opcode,
		     struct host *src, struct host *dst)
{
	memset(hdr, 0, sizeof(*hdr));
	hdr->opcode = opcode;
	hdr->routed = 1;
	hdr->hop_limit = TBV_NATIVE_DATA_ROUTE_HOP_LIMIT;
	hdr->route_src = src->node;
	hdr->route_dst = dst->node;
}

static void relay(void)
{
	struct host A, B, C;
	struct tbv_path *ab, *ba, *ba1, *bc, *cb;
	struct tbv_native_data_header hdr;
	struct tbv_route_state *rs;
	u8 buf[256] = { 0 };
	u32 len = TBV_NATIVE_DATA_HDR_SIZE;

	host_init(&A, 0xa0, 0x0a);
	host_init(&B, 0xb0, 0x0b);
	host_init(&C, 0xc0, 0x0c);
	use(3, &A, &B, &C);
	cable(&A, 0x67, 1, &B, 0x67, 3, &ab, &ba);
	cable(&B, 0xc6, 2, &C, 0x63, 1, &bc, &cb);
	rounds(8);
	rs = B.st.route;
	ba1 = &list_entry(ba->rail->node.next, struct tbv_rail, node)->path;
	assert(fib_lists(&B, &A, ba) && fib_lists(&B, &A, ba1));

	/* Normal links: A to C goes through. */
	fill_hdr(&hdr, TBV_NATIVE_DATA_OP_RDMA_WRITE, &A, &C);
	tbv_relay_forward(&B.st, ba, buf, len, &hdr, true);
	assert(rs->relay_fwd_data.counter == 1 && bc->relayed == 1);

	/*
	 * Lane 0 of B - A turns exclusive while the FIB still lists it (the
	 * FIB is replaced right after): the pick takes lane 1, for data and
	 * control alike, and nothing is refused.
	 */
	ba->route_exclusive = true;
	fill_hdr(&hdr, TBV_NATIVE_DATA_OP_RDMA_WRITE, &C, &A);
	tbv_relay_forward(&B.st, cb, buf, len, &hdr, true);
	assert(ba1->relayed == 1 && !ba->relayed);
	fill_hdr(&hdr, TBV_NATIVE_DATA_OP_SEND_ACK, &C, &A);
	tbv_relay_forward(&B.st, cb, buf, len, &hdr, false);
	assert(ba1->control_sent == 1 && !ba->control_sent);
	assert(!rs->relay_drop_exclusive.counter &&
	       !rs->relay_drop_nopath.counter);
	/* Lane 1 too, set by A (the flag): nothing from C crosses it. */
	ba1->route_exclusive_remote = true;
	fill_hdr(&hdr, TBV_NATIVE_DATA_OP_RDMA_WRITE, &C, &A);
	tbv_relay_forward(&B.st, cb, buf, len, &hdr, true);
	fill_hdr(&hdr, TBV_NATIVE_DATA_OP_SEND_ACK, &C, &A);
	tbv_relay_forward(&B.st, cb, buf, len, &hdr, false);
	assert(rs->relay_drop_nopath.counter == 2);
	assert(cable_relayed(ba) == 1 && ba1->control_sent == 1);
	/* Nor anything for C that comes in on it, on either lane. */
	fill_hdr(&hdr, TBV_NATIVE_DATA_OP_RDMA_WRITE, &A, &C);
	tbv_relay_forward(&B.st, ba, buf, len, &hdr, true);
	tbv_relay_forward(&B.st, ba1, buf, len, &hdr, true);
	fill_hdr(&hdr, TBV_NATIVE_DATA_OP_SEND_ACK, &A, &C);
	tbv_relay_forward(&B.st, ba1, buf, len, &hdr, false);
	/* Nor C's frame back to A: it is not between the link's hosts. */
	fill_hdr(&hdr, TBV_NATIVE_DATA_OP_RDMA_WRITE, &C, &A);
	tbv_relay_forward(&B.st, ba, buf, len, &hdr, true);
	assert(rs->relay_drop_exclusive.counter == 4);
	assert(ba->relay_exclusive_refused.counter == 2 &&
	       ba1->relay_exclusive_refused.counter == 2);
	assert(cable_relayed(bc) == 1 && !bc->control_sent &&
	       !bc->relay_exclusive_refused.counter);
	/* From A back to A it may come in; no path takes it out. */
	fill_hdr(&hdr, TBV_NATIVE_DATA_OP_RDMA_WRITE, &A, &A);
	tbv_relay_forward(&B.st, ba, buf, len, &hdr, true);
	assert(rs->relay_drop_exclusive.counter == 4 &&
	       rs->relay_drop_nopath.counter == 3);
	/* With lane 1 normal again, it goes out on it. */
	ba1->route_exclusive_remote = false;
	tbv_relay_forward(&B.st, ba, buf, len, &hdr, true);
	assert(ba1->relayed == 2 && !ba->relayed);
	ba->route_exclusive = false;
	ba->route_exclusive_remote = false;
	done();
}

static void parse(void)
{
	struct tbv_route_excl_id ids[TBV_ROUTE_MAX_EXCLUSIVE];
	struct tbv_route_excl_id id;
	char out[64];
	u32 n = 0;
	int i;
	static const char *const good[] = {
		"0000:67:00.0/1", "67:00.0/3", "0000:c6:00.5/0x301",
		"0001:C6:1F.7/0XABC", "ffff:ff:1f.7/ffffffffffffffff",
		"host:31933804-5145-d549-ffff-ffffffffffff",
		"host:31933804-5145-D549-FFFF-FFFFFFFFFFFF/0000:67:00.0",
		"host:319338045145d549ffffffffffffffff/c6:00.5",
	};
	static const char *const bad[] = {
		"", "67:00.0", "67:00.0/", "67:00.0/0", "67:00.0/0x",
		"/1", "67/1", "1:2:3:4/1", "100:00.0/1", "67:20.0/1",
		"67:00.8/1", "67:00.00/1", "67:00/1", "67:00.0/1/2",
		"67:00.0/1x", "67:00.0/12345678901234567", "123456789:00:00.0/1",
		"67:00.0 /1", "g7:00.0/1", ":67:00.0/1",
		"host:", "host:3193", "host:/67:00.0",
		"host:31933804-5145-d549-ffff-fffffffffff",
		"host:31933804-5145-d549-ffff-fffffffffffff",
		"host:319338045-145-d549-ffff-ffffffffffff",
		"host:31933804-5145-d549-ffff-fffffffffffg",
		"host:319338045145d549ffffffffffffff",
		"host:00000000-0000-0000-0000-000000000000",
		"host:31933804-5145-d549-ffff-ffffffffffff/",
		"host:31933804-5145-d549-ffff-ffffffffffff/1",
		"host:31933804-5145-d549-ffff-ffffffffffff/67:00.0/1",
		"HOST:31933804-5145-d549-ffff-ffffffffffff",
		"host31933804-5145-d549-ffff-ffffffffffff",
		"host:31933804-5145-d549-ffff-ffffffffffff:67:00.0",
		"host:31933804x5145-d549-ffff-ffffffffffff",
	};

	for (i = 0; i < (int)(sizeof(good) / sizeof(good[0])); i++)
		assert(!tbv_route_excl_parse_id(good[i], strlen(good[i]), &id));
	for (i = 0; i < (int)(sizeof(bad) / sizeof(bad[0])); i++)
		assert(tbv_route_excl_parse_id(bad[i], strlen(bad[i]), &id) ==
		       -EINVAL);
	/* Only @len bytes count. */
	assert(!tbv_route_excl_parse_id("67:00.0/1,junk", 9, &id));

	assert(!tbv_route_excl_parse_id("0000:c6:00.5/0x301", 18, &id));
	assert(id.pci_domain == 0 && id.bus == 0xc6 && id.slot == 0 &&
	       id.func == 5 && id.route == 0x301);
	tbv_route_excl_format(&id, out, sizeof(out));
	assert(!strcmp(out, "0000:c6:00.5/301"));
	assert(!tbv_route_excl_parse_id("ffff:ff:1f.7/ffffffffffffffff", 29, &id));
	tbv_route_excl_format(&id, out, sizeof(out));
	assert(!strcmp(out, "ffff:ff:1f.7/ffffffffffffffff"));
	assert(!tbv_route_excl_parse_id(out, strlen(out), &id));
	/* The host form, as unique_id shows the UUID; dashes and case. */
	assert(!tbv_route_excl_parse_id(good[7], strlen(good[7]), &id));
	assert(id.host && !id.any_nhi && id.bus == 0xc6 && id.func == 5 &&
	       id.uuid[0] == 0x31 && id.uuid[7] == 0x49 && id.uuid[15] == 0xff);
	tbv_route_excl_format(&id, out, sizeof(out));
	assert(!strcmp(out, "host:31933804-5145-d549-ffff-ffffffffffff/0000:c6:00.5"));
	assert(!tbv_route_excl_parse_id(good[5], strlen(good[5]), &id));
	assert(id.host && id.any_nhi && !id.route);
	tbv_route_excl_format(&id, out, sizeof(out));
	assert(!strcmp(out, good[5]));
	{
		struct tbv_route_excl_id link = { 0 }, set;

		/* Any NHI, or one; never a port name for a host name. */
		memcpy(link.uuid, id.uuid, 16);
		link.bus = 0x67;
		link.route = 3;
		assert(tbv_route_excl_matches(&id, &link));
		assert(!tbv_route_excl_parse_id(good[6], strlen(good[6]), &set));
		assert(tbv_route_excl_matches(&set, &link));
		link.bus = 0x68;
		assert(!tbv_route_excl_matches(&set, &link));
		assert(tbv_route_excl_matches(&id, &link));
		link.uuid[15] = 0xfe;
		assert(!tbv_route_excl_matches(&id, &link));
		/* An unknown UUID (zero) matches no host name. */
		memset(link.uuid, 0, 16);
		assert(!tbv_route_excl_matches(&id, &link));
		assert(!tbv_route_excl_parse_id("68:00.0/3", 9, &set));
		assert(tbv_route_excl_matches(&set, &link));
		link.route = 1;
		assert(!tbv_route_excl_matches(&set, &link));
		assert(!tbv_route_excl_equal(&id, &set));
	}

	/* Lists, as the module parameter takes them. */
	assert(tbv_route_excl_parse_list("", ids, &n) == 0 && n == 0);
	assert(tbv_route_excl_parse_list("0000:67:00.0/1,0000:67:00.0/3", ids,
					 &n) == 2 && n == 2);
	assert(ids[0].route == 1 && ids[1].route == 3);
	assert(tbv_route_excl_parse_list(" 67:00.0/1 ,\n0000:67:00.0/1\t", ids,
					 &n) == 2 && n == 2);
	/* Both forms in one list; a host named with and without dashes once. */
	assert(tbv_route_excl_parse_list("host:319338045145d549ffffffffffffffff,"
					 "67:00.0/1 host:31933804-5145-d549-ffff-ffffffffffff",
					 ids, &n) == 3 && n == 3 && ids[2].host);
	assert(tbv_route_excl_parse_list("host:31933804-5145-d549-ffff-ffffffffffff/67:00.0",
					 ids, &n) == 1 && n == 4);
	n = 2;
	assert(tbv_route_excl_parse_list("67:00.0/5,bad", ids, &n) == -EINVAL &&
	       n == 2);
	n = 0;
	for (i = 1; i <= (int)TBV_ROUTE_MAX_EXCLUSIVE; i++) {
		snprintf(out, sizeof(out), "67:00.0/%x", i);
		assert(tbv_route_excl_parse_list(out, ids, &n) == 1);
	}
	assert(n == TBV_ROUTE_MAX_EXCLUSIVE);
	assert(tbv_route_excl_parse_list("67:00.0/100", ids, &n) == -ENOSPC &&
	       n == TBV_ROUTE_MAX_EXCLUSIVE);
	assert(tbv_route_excl_parse_list("67:00.0/1", ids, &n) == 1);

	/* Commands, as debugfs route_exclusive takes them. */
	n = 0;
	assert(!tbv_route_excl_cmd("add 0000:67:00.0/1\n", ids, &n) && n == 1);
	assert(!tbv_route_excl_cmd("add 67:00.0/3,67:00.0/1", ids, &n) && n == 2);
	assert(tbv_route_excl_cmd("add", ids, &n) == -EINVAL && n == 2);
	assert(tbv_route_excl_cmd("add 67:00.0/9 bad", ids, &n) == -EINVAL &&
	       n == 2);
	assert(tbv_route_excl_cmd("del 67:00.0/1 67:00.0/9", ids, &n) ==
	       -ENOENT && n == 2);
	assert(!tbv_route_excl_cmd("del 67:00.0/1", ids, &n) && n == 1 &&
	       ids[0].route == 3);
	assert(!tbv_route_excl_cmd("set 67:00.0/4, 67:00.0/5\n", ids, &n) &&
	       n == 2 && ids[0].route == 4 && ids[1].route == 5);
	assert(tbv_route_excl_cmd("set 67:00.0/6 nope", ids, &n) == -EINVAL &&
	       n == 2 && ids[0].route == 4);
	assert(tbv_route_excl_cmd("clear now", ids, &n) == -EINVAL && n == 2);
	assert(tbv_route_excl_cmd("adder 67:00.0/1", ids, &n) == -EINVAL);
	assert(tbv_route_excl_cmd("", ids, &n) == -EINVAL && n == 2);
	assert(!tbv_route_excl_cmd("clear\n", ids, &n) && n == 0);
	assert(!tbv_route_excl_cmd("set", ids, &n) && n == 0);

	/* The flag: only in a host's own advertisement; unknown bits fail. */
	{
		struct tbv_native_route_adv adv = { 0 }, got;
		struct tbv_native_data_header hdr;
		u8 buf[256];
		int len;

		memset(adv.host_id, 0xa0, 16);
		adv.node = 0x0a;
		adv.flags = TBV_NATIVE_ROUTE_F_EXCLUSIVE;
		len = tbv_native_route_build(buf, sizeof(buf), &adv);
		assert(len > 0 && !tbv_native_data_parse_header(buf, len, &hdr));
		assert(!tbv_native_route_parse(&hdr, buf + TBV_NATIVE_DATA_HDR_SIZE,
					       len - TBV_NATIVE_DATA_HDR_SIZE,
					       &got));
		assert(got.flags == TBV_NATIVE_ROUTE_F_EXCLUSIVE);
		adv.hops = 1;
		assert(tbv_native_route_build(buf, sizeof(buf), &adv) == -EINVAL);
		buf[TBV_NATIVE_DATA_HDR_SIZE + 18] = 1;
		assert(tbv_native_route_parse(&hdr, buf + TBV_NATIVE_DATA_HDR_SIZE,
					      len - TBV_NATIVE_DATA_HDR_SIZE,
					      &got) == -EINVAL);
		buf[TBV_NATIVE_DATA_HDR_SIZE + 18] = 0;
		buf[TBV_NATIVE_DATA_HDR_SIZE + 19] = 0x4;
		assert(tbv_native_route_parse(&hdr, buf + TBV_NATIVE_DATA_HDR_SIZE,
					      len - TBV_NATIVE_DATA_HDR_SIZE,
					      &got) == -EINVAL);
	}
}

/* A four-host line, the middle link exclusive: each side stays whole. */
static void four(void)
{
	struct host A, B, C, D;
	struct tbv_path *ab, *ba, *bc, *cb, *cd, *dc;
	u16 via;

	host_init(&A, 0xa0, 0x0a);
	host_init(&B, 0xb0, 0x0b);
	host_init(&C, 0xc0, 0x0c);
	host_init(&D, 0xd0, 0x0d);
	use(4, &A, &B, &C, &D);
	excl(&C, "add 0000:67:00.0/3");
	cable(&A, 0xc6, 1, &B, 0xc6, 2, &ab, &ba);
	cable(&B, 0x67, 1, &C, 0x67, 3, &bc, &cb);
	cable(&C, 0xc6, 2, &D, 0x63, 1, &cd, &dc);
	rounds(10);
	assert(!next_hop(&A, &B, NULL) && !next_hop(&C, &D, NULL));
	assert(next_hop(&A, &C, NULL) == -EHOSTUNREACH);
	assert(next_hop(&A, &D, NULL) == -EHOSTUNREACH);
	assert(next_hop(&B, &D, NULL) == -EHOSTUNREACH);
	assert(next_hop(&D, &B, NULL) == -EHOSTUNREACH);
	assert(next_hop(&D, &A, NULL) == -EHOSTUNREACH);
	assert(rib_has(&B, &C) && rib_has(&C, &B));
	excl(&C, "clear");
	rounds(10);
	assert(!next_hop(&A, &D, &via) && via == B.node);
	assert(!next_hop(&D, &A, &via) && via == C.node);
	done();
}

/*
 * A ring of three, A - B exclusive (set at A), A - C and C - B normal, and
 * P behind A: P reaches B the long way round, through A and C, and the
 * direct entry still names B. Stable over further rounds, and once C - B
 * goes, B is unreachable from P and C at once, without counting up.
 */
static void triangle(void)
{
	struct host A, B, C, P;
	struct tbv_path *ab, *ba, *ac, *ca, *cb, *bc, *pa, *ap;
	struct tbv_native_data_header hdr;
	u8 buf[256] = { 0 };
	long long changes;
	u16 via;
	int k;

	host_init(&A, 0xa0, 0x0a);
	host_init(&B, 0xb0, 0x0b);
	host_init(&C, 0xc0, 0x0c);
	host_init(&P, 0xe0, 0x0e);
	use(4, &A, &B, &C, &P);
	excl(&A, "add 0000:67:00.0/1");
	cable(&A, 0x67, 1, &B, 0x67, 3, &ab, &ba);
	cable(&A, 0xc6, 2, &C, 0x63, 1, &ac, &ca);
	cable(&C, 0x64, 1, &B, 0xc6, 2, &cb, &bc);
	cable(&P, 0x63, 1, &A, 0xc7, 2, &pa, &ap);
	rounds(10);

	assert(!fib_lists(&A, NULL, ab) && !fib_lists(&B, NULL, ba));
	only_own(ab, true);
	only_own(ba, false);
	/* A to B through C; the direct entry gives B's node id. */
	assert(!next_hop(&A, &B, &via) && via == C.node);
	assert(fib_lists(&A, &B, ac) && fib_entry(&A, &B)->hops == 2);
	assert(rib_has_via(&A, &B, &B) && host_node(&A, &B) == B.node);
	assert(!next_hop(&B, &A, &via) && via == C.node);
	/* A offers B to P and poisons it back to C. */
	assert(advertised_live(ap, &B) && !advertised_live(ac, &B));
	assert(!next_hop(&P, &B, &via) && via == A.node);
	assert(fib_entry(&P, &B)->hops == 3);
	assert(reachable(&P, &B, &A) && finds_gid(&P, &B));
	assert(!next_hop(&B, &P, &via) && via == C.node);
	assert(reachable(&B, &P, &C) && finds_gid(&B, &P));
	/* A relays P's frames to B out over A - C. */
	fill_hdr(&hdr, TBV_NATIVE_DATA_OP_RDMA_WRITE, &P, &B);
	tbv_relay_forward(&A.st, ap, buf, TBV_NATIVE_DATA_HDR_SIZE, &hdr,
			  true);
	assert(cable_relayed(ac) == 1 && !cable_relayed(ab));
	assert(!A.st.route->relay_drop_exclusive.counter &&
	       !A.st.route->relay_drop_noroute.counter);
	/* Steady: no route changes. */
	changes = fib_changes();
	rounds(10);
	assert(fib_changes() == changes);
	assert(!next_hop(&P, &B, &via) && via == A.node);

	/* C - B goes: B is left behind the exclusive link only. */
	unplug(cb);
	for (k = 0; k < 8; k++) {
		rounds(1);
		assert(max_hops(&B) <= 3);
	}
	assert(next_hop(&A, &B, NULL) == -EHOSTUNREACH);
	assert(next_hop(&C, &B, NULL) == -EHOSTUNREACH);
	assert(next_hop(&P, &B, NULL) == -EHOSTUNREACH);
	assert(!reachable(&P, &B, &A) && !rib_has(&P, &B) && !rib_has(&C, &B));
	assert(host_node(&A, &B) == B.node && max_hops(&B) == 1);
	done();
}

/*
 * A - B over an exclusive cable and a normal one, P behind A, C behind B.
 * B's frames on the normal cable stop reaching A while the cable stays: A
 * still hears B over the exclusive one. Within the hold time nothing
 * changes (as for a reset); after it A offers neither B nor C to P, and
 * P's routed QPs lose their route instead of A dropping their frames.
 */
static void silent(void)
{
	struct host A, B, C, P;
	struct tbv_path *ab1, *ba1, *ab2, *ba2, *bc, *cb, *pa, *ap;
	u16 via;

	host_init(&A, 0xa0, 0x0a);
	host_init(&B, 0xb0, 0x0b);
	host_init(&C, 0xc0, 0x0c);
	host_init(&P, 0xe0, 0x0e);
	use(4, &A, &B, &C, &P);
	excl(&A, "set 0000:67:00.0/1");
	cable(&A, 0x67, 1, &B, 0x67, 3, &ab1, &ba1);
	cable(&A, 0xc6, 2, &B, 0xc6, 2, &ab2, &ba2);
	cable(&B, 0xc7, 2, &C, 0x63, 1, &bc, &cb);
	cable(&P, 0x63, 1, &A, 0xc7, 1, &pa, &ap);
	rounds(10);
	assert(!next_hop(&P, &B, &via) && via == A.node);
	assert(!next_hop(&P, &C, &via) && via == A.node);
	assert(reachable(&P, &B, &A) && reachable(&P, &C, &A));

	hear(ab2, false);
	rounds(5);
	assert(advertised_live(ap, &B) && reachable(&P, &C, &A));
	rounds(15);
	assert(!advertised_live(ap, &B) && !advertised_live(ap, &C));
	assert(next_hop(&A, &C, NULL) == -EHOSTUNREACH);
	assert(next_hop(&P, &B, NULL) == -EHOSTUNREACH);
	assert(next_hop(&P, &C, NULL) == -EHOSTUNREACH);
	assert(!reachable(&P, &B, &A) && !reachable(&P, &C, &A));
	/* A and B still know each other over the exclusive cable. */
	assert(rib_has_via(&A, &B, &B) && host_node(&A, &B) == B.node);
	mutex_lock(&A.st.lock);
	assert(!tbv_route_rib_holds_locked(A.st.route, B.node, true));
	mutex_unlock(&A.st.lock);

	/* Heard again: the routes come back. */
	hear(ab2, true);
	rounds(6);
	assert(!next_hop(&P, &C, &via) && via == A.node);
	assert(reachable(&P, &B, &A) && reachable(&P, &C, &A));
	done();
}

/*
 * B runs a build that predates the flag (its parse knows only TRUNCATED):
 * it rejects A's flagged advertisement every round (adv_rx_bad), so it
 * never hears the link and never routes over it, and A filters the full
 * set B sends over it (adv_rx_exclusive_filtered), and takes B's node id
 * for local delivery from B's own entry only.
 */
static void old_build(void)
{
	struct host A, B, C;
	struct tbv_path *ab, *ba, *bc, *cb;

	host_init(&A, 0xa0, 0x0a);
	host_init(&B, 0xb0, 0x0b);
	host_init(&C, 0xc0, 0x0c);
	use(3, &A, &B, &C);
	B.st.old_build = true;
	excl(&A, "add 0000:67:00.0/1");
	cable(&A, 0x67, 1, &B, 0x67, 3, &ab, &ba);
	cable(&B, 0xc6, 2, &C, 0x63, 1, &bc, &cb);
	rounds(8);

	assert(B.st.route->adv_rx_bad.counter >= 8);
	assert(A.st.route->adv_rx_exclusive_filtered.counter >= 6);
	only_own(ab, true);
	assert(ba->adv_frames > 1);
	assert(!ba->route_heard && !ba->route_exclusive_remote);
	assert(rib_has(&A, &B) && !rib_has(&B, &A));
	assert(!rib_has(&A, &C) && !rib_has(&C, &A));
	assert(!fib_lists(&A, NULL, ab) && !fib_lists(&B, NULL, ba));
	assert(next_hop(&A, &C, NULL) == -EHOSTUNREACH);
	assert(next_hop(&C, &A, NULL) == -EHOSTUNREACH);
	assert(!reachable(&C, &A, &B));
	/*
	 * The node id A takes routed frames from on the link is B's, from
	 * B's own advertisement, not that of a host B relays (C).
	 */
	assert(ab->route_peer_node == B.node);
	assert(!tbv_route_local_rx_allowed(&A.st, ab, C.node));
	assert(tbv_route_local_rx_allowed(&A.st, ab, B.node));
	done();
}

/*
 * B's RX queue is full when A's first flagged advertisement comes: the
 * frames are dropped, but B applies the change at once all the same, in
 * rx_work, or in its own next round (adv_work) when rx_work did not run.
 */
static void overflow(void)
{
	struct host A, B, C;
	struct tbv_path *ab, *ba, *bc, *cb;
	struct tbv_route_state *rs;
	int k;

	host_init(&A, 0xa0, 0x0a);
	host_init(&B, 0xb0, 0x0b);
	host_init(&C, 0xc0, 0x0c);
	use(3, &A, &B, &C);
	cable(&A, 0x67, 1, &B, 0x67, 3, &ab, &ba);
	cable(&B, 0xc6, 2, &C, 0x63, 1, &bc, &cb);
	rounds(8);
	rs = B.st.route;
	for (k = 0; k < 2; k++) {
		long long dropped = rs->adv_rx_dropped.counter;

		assert(fib_lists(&B, &A, ba) && !ba->route_exclusive_remote);
		excl(&A, "add 0000:67:00.0/1");
		rs->rx_queued = TBV_ROUTE_RX_QUEUE_MAX;
		rs->rx_work.pending = 0;
		rs->qp_work.pending = 0;
		rs->adv_work.work.pending = 0;
		/* A's next round: its own advertisement, flagged, per lane. */
		jiffies += 200;
		g_gid = A.gid;
		tbv_route_adv_work(&A.st.route->adv_work.work);
		assert(rs->adv_rx_dropped.counter == dropped + 2);
		assert(ba->route_exclusive_remote && rs->rx_work.pending);
		assert(fib_lists(&B, &A, ba));
		if (!k) {
			rs->rx_work.pending = 0;
			tbv_route_rx_work(&rs->rx_work);
			assert(rs->adv_work.work.pending &&
			       rs->adv_work.delay == 0);
		} else {
			g_gid = B.gid;
			tbv_route_adv_work(&rs->adv_work.work);
		}
		assert(!atomic_read(&rs->excl_changed));
		assert(rs->qp_work.pending);
		assert(!fib_lists(&B, NULL, ba));
		assert(next_hop(&B, &A, NULL) == -EHOSTUNREACH);
		check_refs(&B);
		rs->rx_queued = 0;
		excl(&A, "clear");
		rounds(8);
	}
	done();
}

/*
 * Names by host: "host:<uuid>" covers every link to that remote host
 * router, in any port here, so a cable moved to another port stays
 * exclusive; "host:<uuid>/<NHI>" only those on one NHI here. A name that
 * parses but matches no link (a wrong route, a wrong UUID) is warned about
 * at once after the change, then once a minute while it lasts.
 */
static void host_id(void)
{
	struct host A, B, C;
	struct tbv_path *ab1, *ba1, *ab2, *ba2, *ab3, *ba3, *ab4, *ba4, *bc, *cb;
	struct tbv_route_state *rs;
	int warns;

	host_init(&A, 0xa0, 0x0a);
	host_init(&B, 0xb0, 0x0b);
	host_init(&C, 0xc0, 0x0c);
	use(3, &A, &B, &C);
	rs = A.st.route;
	/* B's router on its NHI 67. */
	excl(&A, "add host:b0673804-5145-d549-ffff-ffffffffffff");
	cable(&A, 0x67, 1, &B, 0x67, 3, &ab1, &ba1);
	cable(&A, 0xc6, 2, &B, 0x67, 5, &ab2, &ba2);
	cable(&A, 0xc7, 2, &B, 0xc6, 2, &ab3, &ba3);
	cable(&B, 0xc7, 1, &C, 0x63, 1, &bc, &cb);
	assert(ab1->route_exclusive && ab2->route_exclusive);
	assert(!ab3->route_exclusive);
	rounds(8);
	assert(ba1->route_exclusive_remote && ba2->route_exclusive_remote);
	/* The first cable moves to another port of A's NHI 67. */
	unplug(ab1);
	cable(&A, 0x67, 4, &B, 0x67, 1, &ab4, &ba4);
	assert(ab4->route_exclusive);
	rounds(6);
	assert(!fib_lists(&A, NULL, ab2) && !fib_lists(&A, NULL, ab4));
	assert(fib_lists(&A, &C, ab3) && fib_lists(&B, &A, ba3));
	assert(!fib_lists(&B, NULL, ba4) && !fib_lists(&B, NULL, ba2));

	/* Only on A's NHI 67: the cable from NHI c6 is normal again. */
	excl(&A, "set host:b0673804-5145-d549-ffff-ffffffffffff/0000:67:00.0");
	assert(ab4->route_exclusive && !ab2->route_exclusive);
	assert(!ab3->route_exclusive);
	mutex_lock(&A.st.lock);
	assert(tbv_route_excl_rails_locked(rs, &rs->excl[0]) == 2);
	mutex_unlock(&A.st.lock);
	warns = g_warns;
	rounds(6);
	assert(g_warns == warns && !rs->excl_unmatched_warnings.counter);
	assert(fib_lists(&A, &C, ab2) || fib_lists(&A, &C, ab3));
	assert(!fib_lists(&A, NULL, ab4));

	/* Two typos that parse. */
	excl(&A, "add 0000:67:00.0/9 host:b0663804-5145-d549-ffff-ffffffffffff");
	rounds(1);
	assert(g_warns == warns + 2 && rs->excl_unmatched_warnings.counter == 2);
	rounds(10);
	assert(g_warns == warns + 2);
	jiffies += 60000;
	rounds(1);
	assert(g_warns == warns + 4);
	/* A change is checked at once, whenever the last warning was. */
	excl(&A, "add 0000:67:00.0/a");
	rounds(1);
	assert(g_warns == warns + 7);
	excl(&A, "del 0000:67:00.0/9 0000:67:00.0/a host:b0663804-5145-d549-ffff-ffffffffffff");
	rounds(1);
	assert(g_warns == warns + 7);
	done();
}

/*
 * Routed frames for A that come in on the exclusive A - B link are taken
 * only from B, or from A itself (a loop through B); from C, which only a
 * neighbour that ignores the setting would relay, they are dropped and
 * counted. Over a normal link they come from anyone.
 */
static void local_drop(void)
{
	struct host A, B, C;
	struct tbv_path *ab, *ba, *bc, *cb;
	struct tbv_route_state *rs;

	host_init(&A, 0xa0, 0x0a);
	host_init(&B, 0xb0, 0x0b);
	host_init(&C, 0xc0, 0x0c);
	use(3, &A, &B, &C);
	excl(&A, "add 0000:67:00.0/1");
	cable(&A, 0x67, 1, &B, 0x67, 3, &ab, &ba);
	cable(&B, 0xc6, 2, &C, 0x63, 1, &bc, &cb);
	rounds(8);
	rs = A.st.route;
	assert(ab->route_peer_node == B.node && ba->route_peer_node == A.node);
	assert(!tbv_route_local_rx_allowed(&A.st, ab, C.node));
	assert(rs->endpoint_drop_exclusive.counter == 1);
	assert(tbv_route_local_rx_allowed(&A.st, ab, B.node));
	assert(tbv_route_local_rx_allowed(&A.st, ab, A.node));
	/* B, which knows it from the flag, at its end. */
	assert(!tbv_route_local_rx_allowed(&B.st, ba, C.node));
	assert(tbv_route_local_rx_allowed(&B.st, ba, A.node));
	assert(B.st.route->endpoint_drop_exclusive.counter == 1);
	assert(tbv_route_local_rx_allowed(&B.st, bc, C.node));
	assert(tbv_route_local_rx_allowed(&C.st, cb, A.node));
	assert(!C.st.route->endpoint_drop_exclusive.counter);
	/* Before the neighbour's own frame came: only from this host. */
	ab->route_peer_node = 0;
	assert(!tbv_route_local_rx_allowed(&A.st, ab, B.node));
	assert(tbv_route_local_rx_allowed(&A.st, ab, A.node));
	assert(rs->endpoint_drop_exclusive.counter == 2);
	excl(&A, "clear");
	rounds(4);
	assert(!tbv_route_path_exclusive(ab) && !tbv_route_path_exclusive(ba));
	assert(tbv_route_local_rx_allowed(&A.st, ab, C.node));
	assert(tbv_route_local_rx_allowed(&B.st, ba, C.node));
	assert(rs->endpoint_drop_exclusive.counter == 2);
	done();
}

static void unbind(struct tbv_rail *rail, bool counted)
{
	if (counted)
		atomic_dec(&rail->native_qp_bind_count);
	tbv_rail_put(rail);
}

/* @path was returned referenced: whether it is a rail of @peer. */
static bool put_on(struct tbv_path *path, struct tbv_peer *peer)
{
	bool on = path && path->rail->peer == peer;

	if (path)
		tbv_rail_put(path->rail);
	return on;
}

/*
 * As the MS-S1 pair with a PX13: A - B over an exclusive cable (set at A)
 * on B's NHI 67, where B's verbs device is, and a normal cable on NHI c6;
 * P behind A. On B, a direct QP to A may bind to and send over either
 * cable; a QP routed to P through A binds to the normal one only, and its
 * control frames, data and READ responses never take the exclusive one,
 * even when it was bound there before the cable turned exclusive, until
 * it moves. Without the normal cable it has nowhere to go (ERR).
 */
static void qp_paths(void)
{
	struct host A, B, P;
	struct tbv_path *ab1, *ba1, *ab2, *ba2, *pa, *ap;
	struct tbv_peer *b1, *b2;
	struct tbv_qp routed, direct, routed2, moved;
	struct tbv_path *path;
	struct tbv_rail *rail, *old;
	bool counted, sel;

	host_init(&A, 0xa0, 0x0a);
	host_init(&B, 0xb0, 0x0b);
	host_init(&P, 0xe0, 0x0e);
	use(3, &A, &B, &P);
	excl(&A, "add 0000:67:00.0/1");
	cable(&A, 0x67, 1, &B, 0x67, 3, &ab1, &ba1);
	cable(&A, 0xc6, 2, &B, 0xc6, 2, &ab2, &ba2);
	cable(&P, 0x63, 1, &A, 0xc7, 2, &pa, &ap);
	rounds(8);
	assert(reachable(&B, &P, &A));
	b1 = ba1->rail->peer;
	b2 = ba2->rail->peer;
	routed = (struct tbv_qp){ .owner = &B.st, .rail = ba1->rail,
				  .route_dst = P.node };
	direct = (struct tbv_qp){ .owner = &B.st, .rail = ba1->rail };
	routed2 = (struct tbv_qp){ .owner = &B.st, .rail = ba2->rail,
				   .route_dst = P.node };

	mutex_lock(&B.st.lock);
	/* Binding: the near cable for a direct QP, the normal one if routed. */
	assert(tbv_pick_peer_for_host_locked(&B.st, A.id, b1, NULL, false,
					     NULL, false) == b1);
	assert(tbv_pick_peer_for_host_locked(&B.st, A.id, b1, NULL, false,
					     NULL, true) == b2);
	assert(!tbv_select_peer_rail_locked(b1, true, &counted) && !counted);
	rail = tbv_select_peer_rail_locked(b2, true, &counted);
	assert(rail && rail->peer == b2 && counted);
	unbind(rail, counted);
	rail = tbv_select_peer_rail_locked(b1, false, &counted);
	assert(rail && rail->peer == b1 && counted);
	unbind(rail, counted);
	/* Control frames (ACK, NAK, RNR) and data of a QP bound to cable 1. */
	path = tbv_select_native_control_path_for_qp_locked(&routed, ba1);
	assert(put_on(path, b2));
	path = tbv_select_native_control_path_for_qp_locked(&direct, ba1);
	assert(put_on(path, b1));
	path = tbv_select_native_data_path_for_qp_locked(&routed);
	assert(put_on(path, b2));
	path = tbv_select_native_data_path_for_qp_locked(&direct);
	assert(path == ba1 && put_on(path, b1));
	/* It moves to cable 2; a direct QP, or one on cable 2, stays. */
	moved = routed;
	assert(tbv_qp_routed_rebind_locked(&moved, b1, &old, &counted) ==
	       TBV_QP_REBIND_MOVED);
	assert(old == ba1->rail && !counted && moved.rail->peer == b2 &&
	       moved.rail_binding_counted && !moved.route_rebind_since);
	unbind(moved.rail, moved.rail_binding_counted);
	assert(tbv_qp_routed_rebind_locked(&direct, b1, &old, &counted) ==
	       TBV_QP_REBIND_STAY && !old && !counted &&
	       direct.rail == ba1->rail);
	assert(tbv_qp_routed_rebind_locked(&routed2, b1, &old, &counted) ==
	       TBV_QP_REBIND_STAY && !old && routed2.rail == ba2->rail);
	mutex_unlock(&B.st.lock);

	/* READ responses to a request that came in on cable 1. */
	path = tbv_select_read_response_path(&B.st, &routed, ba1, &sel);
	assert(sel && put_on(path, b2));
	path = tbv_select_read_response_path(&B.st, &direct, ba1, &sel);
	assert(path == ba1 && !sel);
	path = tbv_select_read_response_path(&B.st, &routed, ba2, &sel);
	assert(path == ba2 && !sel);

	/* Cable 2 goes: nothing left for the routed QP. */
	unplug(ba2);
	mutex_lock(&B.st.lock);
	assert(!tbv_pick_peer_for_host_locked(&B.st, A.id, b1, NULL, false,
					      NULL, true));
	moved = routed;
	assert(tbv_qp_routed_rebind_locked(&moved, b1, &old, &counted) ==
	       TBV_QP_REBIND_WAIT && !old && moved.rail == ba1->rail);
	assert(!tbv_select_native_control_path_for_qp_locked(&routed, ba1));
	assert(!tbv_select_native_data_path_for_qp_locked(&routed));
	path = tbv_select_native_control_path_for_qp_locked(&direct, NULL);
	assert(put_on(path, b1));
	mutex_unlock(&B.st.lock);
	path = tbv_select_read_response_path(&B.st, &routed, ba1, &sel);
	assert(!path && !sel);
	done();
}

static enum tbv_qp_rebind rebind(struct host *h, struct tbv_qp *qp,
				  struct tbv_peer *home, struct tbv_rail **old,
				  bool *old_counted)
{
	enum tbv_qp_rebind ret;

	mutex_lock(&h->st.lock);
	ret = tbv_qp_routed_rebind_locked(qp, home, old, old_counted);
	mutex_unlock(&h->st.lock);
	return ret;
}

/*
 * The pair of qp_paths(): B's QP routed to P through A, bound to the
 * exclusive cable 1. While the normal cable 2 is only reset (not heard
 * yet), the route stays and the QP keeps its binding, and moves once the
 * cable is heard again. While cable 2 is heard but takes no QPs, the QP
 * waits TBV_ROUTE_HOLD_MS, then goes to ERR. A check that leaves a QP
 * waiting has adv_work check again each round.
 */
static void qp_rebind_wait(void)
{
	struct host A, B, P;
	struct tbv_path *ab1, *ba1, *ab2, *ba2, *pa, *ap;
	struct tbv_route_state *rs;
	struct tbv_peer *b1, *b2;
	struct tbv_rail *r, *old;
	struct tbv_qp routed;
	unsigned long t0;
	bool counted;

	host_init(&A, 0xa0, 0x0a);
	host_init(&B, 0xb0, 0x0b);
	host_init(&P, 0xe0, 0x0e);
	use(3, &A, &B, &P);
	excl(&A, "add 0000:67:00.0/1");
	cable(&A, 0x67, 1, &B, 0x67, 3, &ab1, &ba1);
	cable(&A, 0xc6, 2, &B, 0xc6, 2, &ab2, &ba2);
	cable(&P, 0x63, 1, &A, 0xc7, 2, &pa, &ap);
	rounds(8);
	rs = B.st.route;
	b1 = ba1->rail->peer;
	b2 = ba2->rail->peer;
	routed = (struct tbv_qp){ .owner = &B.st, .rail = ba1->rail,
				  .route_dst = P.node };

	/* Cable 2 resets at B: none of its rails is heard now. */
	list_for_each_entry(r, &b2->rails, node)
		r->path.route_heard = 0;
	assert(reachable(&B, &P, &A));
	t0 = jiffies;
	assert(rebind(&B, &routed, b1, &old, &counted) == TBV_QP_REBIND_WAIT);
	assert(!old && routed.rail == ba1->rail && routed.route_rebind_since == t0);
	jiffies += TBV_ROUTE_HOLD_MS / 2;
	assert(reachable(&B, &P, &A));
	assert(rebind(&B, &routed, b1, &old, &counted) == TBV_QP_REBIND_WAIT);
	assert(routed.rail == ba1->rail && routed.route_rebind_since == t0);
	/* Heard again: it moves, and no longer waits. */
	rounds(1);
	assert(rebind(&B, &routed, b1, &old, &counted) == TBV_QP_REBIND_MOVED);
	assert(old == ba1->rail && !counted && routed.rail->peer == b2 &&
	       !routed.route_rebind_since);
	unbind(routed.rail, routed.rail_binding_counted);
	rounds(8);

	/* Cable 2 is heard, but its rails have no verbs device to bind. */
	list_for_each_entry(r, &b2->rails, node)
		r->ibdev = NULL;
	routed = (struct tbv_qp){ .owner = &B.st, .rail = ba1->rail,
				  .route_dst = P.node };
	t0 = jiffies;
	assert(rebind(&B, &routed, b1, &old, &counted) == TBV_QP_REBIND_WAIT);
	rounds(TBV_ROUTE_HOLD_MS / 200 - 1);
	assert(reachable(&B, &P, &A));
	assert(rebind(&B, &routed, b1, &old, &counted) == TBV_QP_REBIND_WAIT);
	assert(routed.route_rebind_since == t0);
	rounds(2);
	assert(reachable(&B, &P, &A));
	assert(rebind(&B, &routed, b1, &old, &counted) == TBV_QP_REBIND_LOST);
	assert(!old && routed.rail == ba1->rail);
	list_for_each_entry(r, &b2->rails, node)
		r->ibdev = (struct tbv_ibdev *)&B.nhi[0];

	/* Checked again each round while one waits, and only then. */
	rounds(2);
	rs->qp_work.pending = 0;
	rs->qp_rebind_waiting.counter = 1;
	rounds(1);
	assert(rs->qp_work.pending);
	rs->qp_work.pending = 0;
	rs->qp_rebind_waiting.counter = 0;
	rounds(1);
	assert(!rs->qp_work.pending);
	done();
}

/*
 * A and B with two cables of two lanes each, and P behind A; nothing set
 * exclusive yet. A sets cable 1 exclusive, and its flag has reached only
 * lane 0 at B so far: A refuses routed frames on both lanes already. A QP
 * routed through A and bound to lane 0 moves to cable 2, not to lane 1,
 * and the frames of routed QPs keep off lane 1 too, READ responses
 * included; a direct QP does not care. A lane that is not live does not
 * count, whatever it heard last, but a QP bound to it still moves when a
 * live lane of its link is flagged.
 */
static void qp_lane_flip(void)
{
	struct host A, B, P;
	struct tbv_path *ab1, *ba1, *ab2, *ba2, *pa, *ap;
	struct tbv_rail *lane1, *old;
	struct tbv_peer *b1, *b2;
	struct tbv_qp routed, on_lane1, direct, stale;
	struct tbv_path *path;
	bool counted, sel;

	host_init(&A, 0xa0, 0x0a);
	host_init(&B, 0xb0, 0x0b);
	host_init(&P, 0xe0, 0x0e);
	use(3, &A, &B, &P);
	cable(&A, 0x67, 1, &B, 0x67, 3, &ab1, &ba1);
	cable(&A, 0xc6, 2, &B, 0xc6, 2, &ab2, &ba2);
	cable(&P, 0x63, 1, &A, 0xc7, 2, &pa, &ap);
	rounds(8);
	assert(reachable(&B, &P, &A));
	b1 = ba1->rail->peer;
	b2 = ba2->rail->peer;
	lane1 = list_entry(b1->rails.prev, struct tbv_rail, node);
	assert(lane1 != ba1->rail);
	routed = (struct tbv_qp){ .owner = &B.st, .rail = ba1->rail,
				  .route_dst = P.node };
	on_lane1 = (struct tbv_qp){ .owner = &B.st, .rail = lane1,
				    .route_dst = P.node };
	direct = (struct tbv_qp){ .owner = &B.st, .rail = lane1 };

	mutex_lock(&B.st.lock);
	assert(!tbv_route_link_exclusive_locked(b1));
	ba1->route_exclusive_remote = true;
	assert(tbv_route_link_exclusive_locked(b1) &&
	       tbv_route_rail_heard_locked(lane1));
	assert(tbv_pick_peer_for_host_locked(&B.st, A.id, b1, NULL, false,
					     NULL, true) == b2);
	assert(!tbv_select_peer_rail_locked(b1, true, &counted));
	assert(tbv_qp_routed_rebind_locked(&routed, b1, &old, &counted) ==
	       TBV_QP_REBIND_MOVED);
	assert(old == ba1->rail && routed.rail->peer == b2);
	unbind(routed.rail, routed.rail_binding_counted);
	path = tbv_select_native_data_path_for_qp_locked(&on_lane1);
	assert(put_on(path, b2));
	path = tbv_select_native_control_path_for_qp_locked(&on_lane1, NULL);
	assert(put_on(path, b2));
	path = tbv_select_native_data_path_for_qp_locked(&direct);
	assert(path == &lane1->path && put_on(path, b1));
	mutex_unlock(&B.st.lock);
	/*
	 * A READ request of the routed QP came in on lane 1, not flagged
	 * here yet: A refuses routed frames on it already, so the response
	 * takes cable 2. A direct QP's answers on lane 1.
	 */
	path = tbv_select_read_response_path(&B.st, &on_lane1, &lane1->path, &sel);
	assert(sel && put_on(path, b2));
	path = tbv_select_read_response_path(&B.st, &direct, &lane1->path, &sel);
	assert(path == &lane1->path && !sel);
	mutex_lock(&B.st.lock);
	/* Lane 0 goes down: what it heard last no longer counts. */
	ba1->rail->ready = false;
	assert(!tbv_route_link_exclusive_locked(b1));
	path = tbv_select_native_data_path_for_qp_locked(&on_lane1);
	assert(path == &lane1->path && put_on(path, b1));
	/*
	 * The other way round: lane 0, down, kept its last flag, clear, and
	 * live lane 1 is flagged. A QP bound to lane 0 moves all the same.
	 */
	ba1->route_exclusive_remote = false;
	lane1->path.route_exclusive_remote = true;
	assert(tbv_route_link_exclusive_locked(b1) &&
	       !tbv_route_path_exclusive(ba1));
	stale = (struct tbv_qp){ .owner = &B.st, .rail = ba1->rail,
				 .route_dst = P.node };
	assert(tbv_qp_routed_rebind_locked(&stale, b1, &old, &counted) ==
	       TBV_QP_REBIND_MOVED);
	assert(old == ba1->rail && stale.rail->peer == b2);
	unbind(stale.rail, stale.rail_binding_counted);
	lane1->path.route_exclusive_remote = false;
	ba1->rail->ready = true;
	/* Nothing flagged: it stays. */
	stale = (struct tbv_qp){ .owner = &B.st, .rail = ba1->rail,
				 .route_dst = P.node };
	assert(tbv_qp_routed_rebind_locked(&stale, b1, &old, &counted) ==
	       TBV_QP_REBIND_STAY && !old && stale.rail == ba1->rail);
	mutex_unlock(&B.st.lock);
	done();
}

int main(void)
{
	/* ROUTE_EXCLUSIVE_ONLY=<name>: one scenario, as for mutant runs. */
	const char *only = getenv("ROUTE_EXCLUSIVE_ONLY");

#define RUN(name, call) do { if (!only || !strcmp(only, name)) call; } while (0)
	RUN("parse", parse());
	RUN("line-both", line(true, true));
	RUN("line-near", line(true, false));
	RUN("line-far", line(false, true));
	RUN("mixed", mixed());
	RUN("qp-recheck", qp_recheck());
	RUN("relay", relay());
	RUN("four", four());
	RUN("triangle", triangle());
	RUN("silent", silent());
	RUN("old-build", old_build());
	RUN("overflow", overflow());
	RUN("host-id", host_id());
	RUN("local-drop", local_drop());
	RUN("qp-paths", qp_paths());
	RUN("qp-rebind-wait", qp_rebind_wait());
	RUN("qp-lane-flip", qp_lane_flip());
#undef RUN
	puts("route exclusive: PASS (advertisements sent and taken, line/mixed/four-host FIBs, QP recheck, relay refusal, link names, cleared routes return, the long way round, silent normal links, old-build neighbours, a flag change past a full RX queue, names by host and names that match nothing, local delivery over an exclusive link, routed QP binding and control paths, routed QPs waiting for a link to move to, a link turning exclusive one lane at a time)");
	return 0;
}
'''

run_c('route-exclusive', shim + route_body + '\n\n' + relay_body + '\n\n' +
      peer_body + '\n\n' + ibdev_enum + '\n\n' + ibdev_body + test)
