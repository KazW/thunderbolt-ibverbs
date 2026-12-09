#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0
"""Run the production decisions for an ib_device kept without a link: when
it is kept, which kept device a rail that comes up takes, what becomes of
the QPs of a link that goes away (moved to another link to their host,
waiting unbound for one, or in ERR), where an unbound QP's frames go, and
the binding of a waiting QP once a link to its host is back.

What the C below cannot run is checked in the source: the order of the
removal (device kept, then its QPs released), the port events and GID
calls with no lock held, the NHI unbind notifier, the work that binds
waiting QPs, and the lockless dev->rail readers being gone.
"""
import re

from smoke_support import ROOT, run_c

ibdev = (ROOT / 'kernel/ibdev.c').read_text()
peer_c = (ROOT / 'kernel/peer.c').read_text()


def func(source, name):
    # The return type may sit on a line of its own above the name (a
    # pointer or an enum); a comment that names the function is no
    # definition.
    matches = re.findall(
        rf"^(?:static (?:enum [a-z_]+|[^\n(;]*\*)\n)?(?![ \t]*/?\*)(?:static )?"
        rf"[^\n]*\b{name}\([^;{{]*?^\{{[\s\S]*?^\}}",
        source, re.M)
    if len(matches) != 1:
        raise RuntimeError(f'Expected one definition of {name}')
    return matches[0]


def at(source, text, what):
    """Where @text is in @source; a missing one fails as an assertion."""
    assert text in source, f'ibdev.c: {what}: {text!r} is gone'
    return source.index(text)


def funcs(source, names):
    found = sorted((source.index(func(source, n)), func(source, n))
                   for n in names)
    return '\n\n'.join(body for _, body in found)


# --- Checked in the source -------------------------------------------------

rail_event = func(ibdev, '__tbv_ibdev_rail_event')
down = rail_event[:at(rail_event, '\n\tmutex_lock(&state->rail_register_lock);\n\tif (!state->register_enabled)', 'the up edge')]
up = rail_event[len(down):]
# Down edge: a kept device leaves the rail under the lock; the kept message
# and the device reference are taken before the lock drops (an NHI unbind
# may free the device after); GIDs, PORT_ERR and the reference's put after.
assert re.search(r'keep = dev && tbv_ibdev_keeps_locked\(state, dev\);\s*'
                 r'if \(keep\) \{\s*gsi_unbound = tbv_ibdev_keep_locked\(', down), \
    'ibdev.c: the down edge keeps a device tbv_ibdev_keeps_locked() allows'
keep_unlock = at(down, 'mutex_unlock(&state->rail_register_lock);', 'the down edge')
for text in ('pr_info("ib_device %s kept without a link',
             'held = ib_device_try_get(&dev->base);',
             'tbv_ibdev_detach_netdev(dev);'):
    assert at(down, text, 'keep') < keep_unlock, f'ibdev.c: {text} under rail_register_lock'
for text in ('roce_del_all_netdev_gids(&dev->base, 1,',
             'tbv_ibdev_port_event(dev, IB_EVENT_PORT_ERR);',
             'ib_device_put(&dev->base);'):
    assert at(down, text, 'keep') > keep_unlock, f'ibdev.c: {text} with no lock held'
assert re.search(r'if \(held\) \{[^}]*tbv_ibdev_port_event\(dev, IB_EVENT_PORT_ERR\);\s*'
                 r'ib_device_put\(&dev->base\);', down), \
    'ibdev.c: PORT_ERR under the registration reference'
assert re.search(r'if \(gsi_unbound\) \{\s*synchronize_rcu\(\);\s*'
                 r'tbv_rail_release_binding\(rail, gsi_counted\);', down), \
    "ibdev.c: the GSI QP's old binding goes after an RCU grace period"
# Up edge: a kept device of the NHI and lane takes the rail before any new
# registration; PORT_ACTIVE and the GID rescan (RTNL) with no lock held.
adopt = at(up, 'tbv_ibdev_find_kept_locked(state,', 'adoption')
assert adopt < at(up, 'ret = tbv_ibdev_register_one(state, rail, name, &dev);', 'registration'), \
    'ibdev.c: a kept device is looked for before a new one registers'
assert 'rail->path.ring_ops->dma_device(' in up[adopt - 200:adopt + 200] and \
    'rail->native_lane, name)' in up[adopt:adopt + 300], \
    "ibdev.c: the kept device is matched on the rail's NHI, lane and name"
up_unlock = up.index('mutex_unlock(&state->rail_register_lock);', adopt)
for text in ('tbv_ibdev_adopt_locked(state, dev, rail);',
             'pr_info("ib_device %s has a link again',
             'held = ib_device_try_get(&dev->base);'):
    assert adopt < at(up, text, 'adoption') < up_unlock, f'ibdev.c: {text} under rail_register_lock'
for text in ('rdma_roce_rescan_port(&dev->base, 1);',
             'tbv_ibdev_port_event(dev, IB_EVENT_PORT_ACTIVE);'):
    assert up_unlock < at(up, text, 'adoption'), f'ibdev.c: {text} with no lock held'
# Every published or ready-again rail lets waiting QPs bind.
wrapper = func(ibdev, 'tbv_ibdev_rail_event')
assert re.search(r'int ret = __tbv_ibdev_rail_event\(state, rail, joined\);[\s\S]*'
                 r'if \(joined && state && rail && READ_ONCE\(rail->ibdev\) &&\s*'
                 r'state->workqueue\)\s*queue_work\(state->workqueue, &state->ibdev_unpark_work\);',
                 wrapper), 'ibdev.c: a rail that comes up queues the unpark work'
# The removal keeps the device, then releases the rail's QPs, its own too.
remove = func(peer_c, 'tbv_peer_remove_rail')
assert re.search(r'tbv_ibdev_rail_event\(state, rail, false\);\s*/\*[\s\S]*?\*/\s*'
                 r'tbv_ibdev_release_rail_qps\(state, rail\);', remove), \
    "peer.c: a kept device's QPs are released right after the down edge"
# The NHI's driver unbind (before its remove()) ends the keeping.
nhi_event = func(ibdev, 'tbv_ibdev_nhi_event')
assert 'action == BUS_NOTIFY_UNBIND_DRIVER' in nhi_event and \
    'tbv_ibdev_nhi_unbinding(state, data);' in nhi_event, \
    'ibdev.c: the NHI unbind notifier'
unbinding = func(ibdev, 'tbv_ibdev_nhi_unbinding')
assert re.search(r'pos->nhi_gone = true;\s*if \(!pos->rail && !dev\)\s*dev = pos;', unbinding) and \
    re.search(r'tbv_ibdev_unlist_locked\(state, dev\);\s*mutex_unlock\(&state->rail_register_lock\);'
              r'[\s\S]*tbv_ibdev_unregister\(dev\);', unbinding), \
    'ibdev.c: an NHI unbind marks its devices and unregisters the kept ones'
start = func(ibdev, 'tbv_ibdev_start')
assert at(start, 'bus_register_notifier(&pci_bus_type, &state->ibdev_nhi_nb)', 'start') < \
    at(start, 'state->register_enabled = true;', 'start'), \
    'ibdev.c: the NHI notifier is up before any device registers'
stop = func(ibdev, 'tbv_ibdev_stop')
assert re.search(r'dev = list_first_entry\(&state->ibdevs, struct tbv_ibdev,\s*node\);\s*'
                 r'tbv_ibdev_unlist_locked\(state, dev\);', stop) and \
    at(stop, 'tbv_ibdev_unregister(dev);', 'stop') < \
    at(stop, 'bus_unregister_notifier(&pci_bus_type, &state->ibdev_nhi_nb);', 'stop') < \
    at(stop, 'cancel_work_sync(&state->ibdev_unpark_work);', 'stop'), \
    'ibdev.c: unload unregisters every listed device, kept ones too'
assert re.search(r'list_for_each_entry\(dev, &state->ibdevs, node\)',
                 func(ibdev, 'tbv_ibdev_detach_matching_netdev')), \
    'ibdev.c: a netdev change reaches kept devices too'
# A QP waiting for a link drops its old binding after a grace period and
# sends again at once, so its sends count retries until a link is back.
release = func(ibdev, 'tbv_qp_release_foreign_rail')
assert re.search(r'if \(!next && lost == TBV_QP_LOST_WAIT\) \{[\s\S]*?'
                 r'synchronize_rcu\(\);\s*tbv_rail_release_binding\(rail, counted\);'
                 r'[\s\S]*?tbv_qp_schedule_timeout_now\(tqp\);\s*return;', release), \
    'ibdev.c: a waiting QP drops its binding after a grace period and resends'
# A device's rail changes now: no reader without state->lock.
assert 'READ_ONCE(dev->rail)' not in ibdev, 'ibdev.c: dev->rail read without the lock'
assert re.search(r'mutex_lock\(&dev->state->lock\);\s*if \(!dev->rail\)',
                 func(ibdev, 'tbv_get_hw_stats')), \
    'ibdev.c: the hardware counters read dev->rail under state->lock'
assert 'dev->xdomain' in func(ibdev, 'tbv_qp_routes_by_dest') and \
    'dev->rail' not in func(ibdev, 'tbv_qp_routes_by_dest'), \
    'ibdev.c: route by destination does not read dev->rail without the lock'
destroy = ibdev[ibdev.index('\nstatic int tbv_destroy_qp(struct ib_qp *qp,'):]
destroy = destroy[:destroy.index('\n}\n')]
assert re.search(r'struct tbv_ibdev \*dev = tbv_to_ibdev\(qp->device\);\s*'
                 r'mutex_lock\(&tqp->owner->lock\);\s*if \(dev->gsi_qp == tqp\)\s*'
                 r'dev->gsi_qp = NULL;', destroy) and 'tqp->rail->ibdev' not in ibdev, \
    "ibdev.c: a GSI QP's destroy clears its own device, not its rail's"
# An unbound QP: the control path takes the host's links, never tqp->rail.
control = func(ibdev, 'tbv_select_native_control_path_for_qp_locked')
assert re.search(r'if \(!tqp->rail\)\s*goto other_links;\s*peer = tqp->rail->peer;', control), \
    'ibdev.c: the control path of an unbound QP'
assert re.search(r'if \(tqp->rail && !tqp->rail->peer\)\s*return 0;', func(ibdev, 'tbv_qp_select_dest_rail_locked')) and \
    'if (tqp->rail && chosen == tqp->rail->peer)' in func(ibdev, 'tbv_qp_select_dest_rail_locked'), \
    'ibdev.c: INIT to RTR binds an unbound QP by destination'
for name in ('tbv_cancel_send_ctx_packets', 'tbv_cancel_read_ctx_packets'):
    assert not re.search(r'READ_ONCE\((send|read)->tqp->rail\)\)\s*return;', func(ibdev, name)), \
        f'ibdev.c: {name}() cancels the frames of an unbound QP too'

# --- Run -------------------------------------------------------------------

lost_enum = re.search(r'^enum tbv_qp_link_lost \{[\s\S]*?^\};', ibdev, re.M).group(0)
body = funcs(ibdev, (
    'tbv_to_ibdev', 'tbv_qp_rr_distance', 'tbv_ibdev_rail_publish_ready_locked',
    'tbv_rail_bindable_locked', 'tbv_select_peer_rail_locked',
    'tbv_select_qp_rail_locked', 'tbv_rail_release_binding',
    'tbv_peer_is_self_locked', 'tbv_peer_same_nhi',
    'tbv_pick_peer_for_host_locked', 'tbv_qp_sibling_rail_locked',
    'tbv_qp_link_lost_locked', 'tbv_qp_unbind_lost_rail_locked',
    'tbv_qp_release_foreign_rail', 'tbv_qp_waits_for_link_locked',
    'tbv_qp_rebind_waiting', 'tbv_rail_get_data_ready_locked',
    'tbv_collect_peer_data_paths_locked',
    'tbv_collect_native_data_paths_for_qp_locked',
    'tbv_collect_qp_paths_locked', 'tbv_pick_least_loaded_path',
    'tbv_select_native_data_path_for_qp_locked',
    'tbv_select_native_control_path_for_qp_locked',
    'tbv_ibdev_port_active', 'tbv_ibdev_keeps_locked',
    'tbv_ibdev_find_kept_locked', 'tbv_ibdev_keep_locked',
    'tbv_ibdev_adopt_locked',
))

shim = r'''
#include <assert.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
typedef uint32_t u32;
typedef uint16_t u16;
typedef uint8_t u8;
#define SHIM static __attribute__((unused))
#define U32_MAX 0xffffffffu
#define IB_DEVICE_NAME_MAX 64
#define TBV_NATIVE_MAX_DATA_PATHS 8
#define ARRAY_SIZE(a) (sizeof(a) / sizeof((a)[0]))
#define READ_ONCE(x) (x)
#define WRITE_ONCE(x, v) ((x) = (v))
#define lockdep_assert_held(l) ((void)(l))
#define container_of(p,t,m) ((t *)((char *)(p) - offsetof(t,m)))
#define max_t(t,a,b) ((t)(a) > (t)(b) ? (t)(a) : (t)(b))
/* A lock taken twice, or dropped unheld, fails the run. */
struct mutex { int held; };
SHIM void mutex_lock(struct mutex *m) { assert(!m->held); m->held = 1; }
SHIM void mutex_unlock(struct mutex *m) { assert(m->held); m->held = 0; }
struct list_head { struct list_head *next, *prev; };
SHIM void INIT_LIST_HEAD(struct list_head *h) { h->next = h->prev = h; }
SHIM void list_add_tail(struct list_head *n, struct list_head *h)
{ n->next = h; n->prev = h->prev; h->prev->next = n; h->prev = n; }
#define list_for_each_entry(pos, h, m) \
	for (pos = container_of((h)->next, typeof(*pos), m); \
	     &pos->m != (h); \
	     pos = container_of(pos->m.next, typeof(*pos), m))
typedef struct { int counter; } atomic_t;
SHIM int atomic_read(const atomic_t *v) { return v->counter; }
SHIM void atomic_inc(atomic_t *v) { v->counter++; }
SHIM void atomic_dec(atomic_t *v) { assert(v->counter > 0); v->counter--; }
typedef struct { int refs; } refcount_t;
SHIM void refcount_inc(refcount_t *r) { assert(r->refs > 0); r->refs++; }
SHIM bool refcount_inc_not_zero(refcount_t *r)
{ if (!r->refs) return false; r->refs++; return true; }
enum ib_qp_state { IB_QPS_RESET, IB_QPS_INIT, IB_QPS_RTR, IB_QPS_RTS,
		   IB_QPS_SQD, IB_QPS_SQE, IB_QPS_ERR };
enum ib_qp_type { IB_QPT_GSI = 1, IB_QPT_RC = 2 };
struct device { int id; };
struct ib_device { int unused; };
struct ib_qp { struct ib_device *device; u32 qp_num; };
struct tb { int unused; };
struct tb_xdomain { struct tb *tb; };
struct tbv_state {
	struct mutex lock;
	struct mutex rail_register_lock;
	struct list_head peers;
	struct list_head ibdevs;
	u8 native_host_id[16];
	bool register_enabled;
};
struct tbv_peer {
	struct list_head node;
	struct tbv_state *state;
	struct tb_xdomain *xd;
	struct list_head rails;
	u32 peer_id;
	bool remote_host_known;
	u8 remote_host_id[16];
	u32 native_qp_rr_rail_id;
};
struct tbv_rail;
struct tbv_path { struct tbv_rail *rail; bool rx_dead; bool busy; };
struct tbv_ibdev;
struct tbv_rail {
	struct list_head node;
	struct tbv_peer *peer;
	struct tbv_path path;
	u32 rail_id;
	bool removing;
	bool ready;
	struct tbv_ibdev *ibdev;
	atomic_t native_qp_bind_count;
	refcount_t refcnt;
};
struct tbv_qp {
	struct ib_qp base;
	struct tbv_state *owner;
	struct tbv_rail *rail;
	u8 last_host[16];
	bool last_host_known;
	struct mutex post_lock;
	enum ib_qp_type type;
	enum ib_qp_state state;
	u16 route_dst;
	bool rail_binding_counted;
	bool closing;
};
struct tbv_ibdev {
	struct ib_device base;
	struct tbv_state *state;
	struct tbv_qp *gsi_qp;
	struct tbv_rail *rail;
	struct list_head node;
	struct device *nhi;
	u32 lane;
	bool xdomain;
	bool dying;
	bool nhi_watched;
	bool nhi_gone;
	char name[IB_DEVICE_NAME_MAX];
};
static bool dmabuf;
static bool device_keep = true;
static int rcu_syncs, timeouts_now, errors;
SHIM bool tbv_dmabuf_verbs_enabled(void) { return dmabuf; }
SHIM bool tbv_dmabuf_rail_ready(struct tbv_rail *r) { (void)r; return true; }
SHIM bool tbv_rail_data_ready(const struct tbv_rail *r) { return r && r->ready; }
SHIM u32 tbv_rail_pending_data_frames(struct tbv_rail *r) { (void)r; return 0; }
/* Only routed QPs ask; route-exclusive-smoke.py runs them. */
SHIM bool tbv_rail_routed_ok_locked(const struct tbv_rail *r) { (void)r; return true; }
SHIM bool tbv_path_tx_busy(struct tbv_path *p) { return p->busy; }
SHIM void tbv_native_control_path_score(struct tbv_path *p, u32 *d, u32 *c)
{ (void)p; *d = 0; *c = 0; }
/* Loop cables: rail-sibling-smoke.py runs the real one. */
SHIM struct tbv_peer *tbv_loop_cable_other_end_locked(struct tbv_state *s,
						      const struct tbv_rail *r)
{ (void)s; (void)r; return NULL; }
/* Every rail keeps the reference its peer list holds. */
SHIM void tbv_rail_put(struct tbv_rail *r) { assert(r->refcnt.refs > 1); r->refcnt.refs--; }
SHIM void synchronize_rcu(void) { rcu_syncs++; }
SHIM void tbv_qp_schedule_timeout_now(struct tbv_qp *q) { (void)q; timeouts_now++; }
SHIM bool tbv_qp_mark_error(struct tbv_qp *q) { q->state = IB_QPS_ERR; errors++; return true; }
SHIM void tbv_smoke_log(const char *fmt, ...) { (void)fmt; }
#define pr_info(...) tbv_smoke_log(__VA_ARGS__)
static u32 tbv_collect_qp_paths_locked(struct tbv_qp *tqp,
				       struct tbv_path **paths, u32 max_paths,
				       bool any);
'''

test = r'''
/*
 * This host (id 5) with two NHIs, each with one link to host B: link A on
 * NHI 0 (peer 0, rail 0, device 0, "usb4_rdma0"), link B on NHI 1 (peer
 * 1, rail 1, device 1, "usb4_rdma5"). Rail 2: link B again after a rebind
 * (peer 2, not listed until a test adds it). The fault: this host unbinds
 * link B with a QP of device 1 on it.
 */
static struct tbv_state state;
static struct device nhi[2];
static struct tb tbs[2];
static struct tb_xdomain xd[3];
static struct tbv_peer peers[3];
static struct tbv_rail rails[3];
static struct tbv_ibdev devs[2];
static struct tbv_qp qp, gsi;

static void add_peer(int i, int domain, u8 host)
{
	xd[i].tb = &tbs[domain];
	peers[i] = (struct tbv_peer){ .state = &state, .xd = &xd[i],
				      .peer_id = 10 + i,
				      .remote_host_known = true };
	memset(peers[i].remote_host_id, host, 16);
	INIT_LIST_HEAD(&peers[i].rails);
	list_add_tail(&peers[i].node, &state.peers);
	rails[i] = (struct tbv_rail){ .peer = &peers[i], .rail_id = 0,
				      .ready = true, .refcnt = { 1 } };
	rails[i].path.rail = &rails[i];
	list_add_tail(&rails[i].node, &peers[i].rails);
}

static void add_dev(int i, struct tbv_rail *rail, int domain, const char *name)
{
	devs[i] = (struct tbv_ibdev){ .state = &state, .rail = rail,
				      .nhi = &nhi[domain], .lane = 0,
				      .xdomain = true, .nhi_watched = true };
	snprintf(devs[i].name, sizeof(devs[i].name), "%s", name);
	list_add_tail(&devs[i].node, &state.ibdevs);
	rail->ibdev = &devs[i];
}

/* @qp of device @d on @rail (counted), RTS. */
static void bind_qp(struct tbv_qp *q, int d, struct tbv_rail *rail)
{
	*q = (struct tbv_qp){ .base = { .device = &devs[d].base, .qp_num = 0x100 + d },
			      .owner = &state, .rail = rail, .type = IB_QPT_RC,
			      .state = IB_QPS_RTS, .rail_binding_counted = true };
	refcount_inc(&rail->refcnt);
	atomic_inc(&rail->native_qp_bind_count);
}

static void setup(void)
{
	memset(&state, 0, sizeof(state));
	memset(state.native_host_id, 5, 16);
	INIT_LIST_HEAD(&state.peers);
	INIT_LIST_HEAD(&state.ibdevs);
	state.register_enabled = true;
	add_peer(0, 0, 0xb);
	add_peer(1, 1, 0xb);
	add_dev(0, &rails[0], 0, "usb4_rdma0");
	add_dev(1, &rails[1], 1, "usb4_rdma5");
	/* The GSI QP of device 1, on its own rail (not counted). */
	gsi = (struct tbv_qp){ .base = { .device = &devs[1].base, .qp_num = 1 },
			       .owner = &state, .rail = &rails[1], .type = IB_QPT_GSI,
			       .state = IB_QPS_RTS };
	refcount_inc(&rails[1].refcnt);
	devs[1].gsi_qp = &gsi;
	bind_qp(&qp, 1, &rails[1]);
	dmabuf = false;
	device_keep = true;
	rcu_syncs = timeouts_now = errors = 0;
}

/* Link B goes away on this host, as tbv_peer_remove_rail() does it. */
static void remove_link_b(void)
{
	bool gsi_counted = true;

	rails[1].removing = true;
	assert(tbv_ibdev_keeps_locked(&state, &devs[1]));
	assert(tbv_ibdev_keep_locked(&state, &devs[1], &rails[1], &gsi_counted));
	assert(!gsi_counted);
	/* The caller drops the GSI QP's binding after a grace period. */
	tbv_rail_release_binding(&rails[1], gsi_counted);
	tbv_qp_release_foreign_rail(&qp, &rails[1]);
}

static void test_keep(void)
{
	/* Kept: no rail, port DOWN, its GSI QP unbound; device 0 untouched. */
	setup();
	assert(tbv_ibdev_port_active(&devs[1]));
	remove_link_b();
	assert(!devs[1].rail && !rails[1].ibdev && !gsi.rail);
	assert(!tbv_ibdev_port_active(&devs[1]) && tbv_ibdev_port_active(&devs[0]));
	assert(devs[0].rail == &rails[0] && rails[0].ibdev == &devs[0]);
	/* A kept device takes no new QP, and does not warn. */
	{
		bool counted = true;

		assert(!tbv_select_qp_rail_locked(&devs[1], false, &counted) &&
		       !counted);
		assert(!tbv_select_qp_rail_locked(&devs[1], true, &counted));
	}
	/* The lock helpers left nothing held. */
	assert(!state.lock.held && !qp.post_lock.held);

	/* Never kept: NHI going away, unwatched NHI, loopback rail,
	 * unloading, the parameter off, already dying. */
	setup();
	devs[1].nhi_gone = true;
	assert(!tbv_ibdev_keeps_locked(&state, &devs[1]));
	setup();
	devs[1].nhi_watched = false;
	assert(!tbv_ibdev_keeps_locked(&state, &devs[1]));
	setup();
	devs[1].xdomain = false;
	assert(!tbv_ibdev_keeps_locked(&state, &devs[1]));
	setup();
	state.register_enabled = false;
	assert(!tbv_ibdev_keeps_locked(&state, &devs[1]));
	setup();
	device_keep = false;
	assert(!tbv_ibdev_keeps_locked(&state, &devs[1]));
	setup();
	devs[1].dying = true;
	assert(!tbv_ibdev_keeps_locked(&state, &devs[1]));
}

static void test_qp_moves(void)
{
	/* The hardware fault: link A still reaches host B, the QP moves. */
	setup();
	remove_link_b();
	assert(qp.rail == &rails[0] && qp.rail_binding_counted);
	assert(qp.state == IB_QPS_RTS && !errors && timeouts_now == 1);
	assert(atomic_read(&rails[0].native_qp_bind_count) == 1 &&
	       rails[0].refcnt.refs == 2);
	assert(rails[1].refcnt.refs == 1 &&
	       !atomic_read(&rails[1].native_qp_bind_count));
	/* It stripes over every link to its host, link A included. */
	{
		struct tbv_path *paths[TBV_NATIVE_MAX_DATA_PATHS];

		mutex_lock(&state.lock);
		assert(tbv_collect_native_data_paths_for_qp_locked(&qp, paths, 8) == 1 &&
		       paths[0] == &rails[0].path);
		mutex_unlock(&state.lock);
		tbv_rail_put(&rails[0]);
	}
}

static void test_qp_waits(void)
{
	struct tbv_path *paths[TBV_NATIVE_MAX_DATA_PATHS];
	struct tbv_path *path;

	/* No other link to host B: unbound, still RTS, sending again. */
	setup();
	rails[0].ready = false;
	remove_link_b();
	assert(!qp.rail && !qp.rail_binding_counted && qp.state == IB_QPS_RTS);
	assert(qp.last_host_known && qp.last_host[0] == 0xb && !errors);
	assert(rcu_syncs == 1 && timeouts_now == 1);
	assert(rails[1].refcnt.refs == 1 &&
	       !atomic_read(&rails[1].native_qp_bind_count));

	/* Its frames find no path: each try counts a retry, not a crash. */
	mutex_lock(&state.lock);
	assert(!tbv_select_native_data_path_for_qp_locked(&qp));
	assert(!tbv_select_native_control_path_for_qp_locked(&qp, NULL));
	assert(!tbv_collect_native_data_paths_for_qp_locked(&qp, paths, 8));
	/* Cancels still search host B's links for its frames. */
	rails[0].path.busy = true;
	assert(tbv_collect_qp_paths_locked(&qp, NULL, U32_MAX, true) == 1);
	assert(tbv_qp_waits_for_link_locked(&qp));
	mutex_unlock(&state.lock);
	rails[0].path.busy = false;

	/* Nothing up yet: the work leaves it waiting. */
	tbv_qp_rebind_waiting(&qp);
	assert(!qp.rail && timeouts_now == 1);

	/* Link A is ready again: data and ACKs take it before the rebind. */
	rails[0].ready = true;
	mutex_lock(&state.lock);
	path = tbv_select_native_data_path_for_qp_locked(&qp);
	assert(path == &rails[0].path);
	tbv_rail_put(&rails[0]);
	path = tbv_select_native_control_path_for_qp_locked(&qp, NULL);
	assert(path == &rails[0].path);
	tbv_rail_put(&rails[0]);
	mutex_unlock(&state.lock);

	/* The work binds it, counted, and sends again at once. */
	tbv_qp_rebind_waiting(&qp);
	assert(qp.rail == &rails[0] && qp.rail_binding_counted);
	assert(atomic_read(&rails[0].native_qp_bind_count) == 1 &&
	       rails[0].refcnt.refs == 2 && timeouts_now == 2);
	assert(!state.lock.held && !qp.post_lock.held);
	/* Once bound it is not taken again. */
	tbv_qp_rebind_waiting(&qp);
	assert(rails[0].refcnt.refs == 2 && timeouts_now == 2);

	/* Link B itself comes back (a new rail): the QP waits for it too. */
	setup();
	rails[0].ready = false;
	remove_link_b();
	add_peer(2, 1, 0xb);
	rails[2].ibdev = &devs[1];
	tbv_qp_rebind_waiting(&qp);
	assert(qp.rail == &rails[2] && qp.rail_binding_counted);
}

static void test_qp_fails(void)
{
	/* Routed, DMA-BUF, ERR, or to this host (a loop cable): ERR, unbound. */
	setup();
	rails[0].ready = false;
	qp.route_dst = 0x12;
	remove_link_b();
	assert(!qp.rail && qp.state == IB_QPS_ERR && errors == 1);
	assert(rails[1].refcnt.refs == 1 && rcu_syncs == 1 && !timeouts_now);
	mutex_lock(&state.lock);
	assert(!tbv_qp_waits_for_link_locked(&qp));
	mutex_unlock(&state.lock);

	setup();
	dmabuf = true;
	remove_link_b();
	assert(!qp.rail && qp.state == IB_QPS_ERR && errors == 1);

	setup();
	rails[0].ready = false;
	qp.state = IB_QPS_ERR;
	remove_link_b();
	assert(!qp.rail && qp.state == IB_QPS_ERR && rails[1].refcnt.refs == 1);
	assert(!timeouts_now && rcu_syncs == 1);
	/* In ERR it does not wait: a link back binds nothing. */
	rails[0].ready = true;
	tbv_qp_rebind_waiting(&qp);
	assert(!qp.rail && rails[0].refcnt.refs == 1);

	setup();
	rails[0].ready = false;
	memset(peers[1].remote_host_id, 5, 16);
	remove_link_b();
	assert(!qp.rail && qp.state == IB_QPS_ERR && errors == 1);
}

static void test_qp_today(void)
{
	/*
	 * A QP of device 0 on link B, device 0 keeping link A, which does not
	 * reach host B now: ERR and back to link A, as before.
	 */
	setup();
	rails[1].refcnt.refs--;
	atomic_dec(&rails[1].native_qp_bind_count);
	bind_qp(&qp, 0, &rails[1]);
	rails[0].ready = false;
	rails[1].removing = true;
	tbv_qp_release_foreign_rail(&qp, &rails[1]);
	assert(qp.rail == &rails[0] && !qp.rail_binding_counted);
	assert(qp.state == IB_QPS_ERR && errors == 1 && rcu_syncs == 1);
	assert(rails[1].refcnt.refs == 2);	/* the GSI QP's */

	/* Its device is being unregistered: the destroy drops the binding. */
	setup();
	devs[1].dying = true;
	devs[1].rail = NULL;
	rails[1].removing = true;
	tbv_qp_release_foreign_rail(&qp, &rails[1]);
	assert(qp.rail == &rails[1] && qp.state == IB_QPS_RTS && !errors);

	/*
	 * Its device's own link is going away at the same time: nothing yet,
	 * no ERR; the next pass finds the device kept or dying.
	 */
	setup();
	rails[1].refcnt.refs--;
	atomic_dec(&rails[1].native_qp_bind_count);
	bind_qp(&qp, 0, &rails[1]);
	rails[0].removing = true;
	rails[1].removing = true;
	tbv_qp_release_foreign_rail(&qp, &rails[1]);
	assert(qp.rail == &rails[1] && qp.state == IB_QPS_RTS && !errors);

	/* Bound elsewhere already (its device's live link): nothing. */
	setup();
	rails[0].removing = true;
	tbv_qp_release_foreign_rail(&qp, &rails[0]);
	assert(qp.rail == &rails[1] && !errors && !timeouts_now);
	assert(atomic_read(&rails[1].native_qp_bind_count) == 1 &&
	       !atomic_read(&rails[0].native_qp_bind_count));
}

static void test_adopt(void)
{
	struct tbv_ibdev *dev;
	bool gsi_counted;

	/* Link B back on NHI 1: device 1 takes it, its GSI QP binds again. */
	setup();
	remove_link_b();
	add_peer(2, 1, 0xb);
	mutex_lock(&state.rail_register_lock);
	dev = tbv_ibdev_find_kept_locked(&state, &nhi[1], 0, "usb4_rdma5");
	assert(dev == &devs[1]);
	tbv_ibdev_adopt_locked(&state, dev, &rails[2]);
	mutex_unlock(&state.rail_register_lock);
	assert(devs[1].rail == &rails[2] && rails[2].ibdev == &devs[1]);
	assert(gsi.rail == &rails[2] && !gsi.rail_binding_counted &&
	       rails[2].refcnt.refs == 2);
	assert(tbv_ibdev_port_active(&devs[1]));
	/* Linked again: never taken by another rail. */
	mutex_lock(&state.rail_register_lock);
	assert(!tbv_ibdev_find_kept_locked(&state, &nhi[1], 0, "usb4_rdma5"));
	mutex_unlock(&state.rail_register_lock);
	/* And kept again when that rail goes. */
	rails[2].removing = true;
	gsi_counted = true;
	assert(tbv_ibdev_keep_locked(&state, &devs[1], &rails[2], &gsi_counted));
	assert(!gsi.rail && !devs[1].rail);
	tbv_rail_release_binding(&rails[2], gsi_counted);

	/* Only a kept device of the same NHI and lane. */
	setup();
	remove_link_b();
	mutex_lock(&state.rail_register_lock);
	assert(!tbv_ibdev_find_kept_locked(&state, &nhi[0], 0, "usb4_rdma5"));
	assert(!tbv_ibdev_find_kept_locked(&state, &nhi[1], 1, "usb4_rdma6"));
	/* Another name on that NHI and lane (a route name): still device 1. */
	assert(tbv_ibdev_find_kept_locked(&state, &nhi[1], 0, "usb4_rdma5_1") ==
	       &devs[1]);
	/* Its NHI going away: never. */
	devs[1].nhi_gone = true;
	assert(!tbv_ibdev_find_kept_locked(&state, &nhi[1], 0, "usb4_rdma5"));
	devs[1].nhi_gone = false;
	devs[1].dying = true;
	assert(!tbv_ibdev_find_kept_locked(&state, &nhi[1], 0, "usb4_rdma5"));
	mutex_unlock(&state.rail_register_lock);

	/*
	 * Two kept on one NHI and lane (a route-named link's device listed
	 * first): the one registered under the rail's own name.
	 */
	setup();
	devs[0].nhi = &nhi[1];
	devs[0].rail = NULL;
	rails[0].ibdev = NULL;
	snprintf(devs[0].name, sizeof(devs[0].name), "usb4_rdma5_1");
	remove_link_b();
	mutex_lock(&state.rail_register_lock);
	assert(tbv_ibdev_find_kept_locked(&state, &nhi[1], 0, "usb4_rdma5") ==
	       &devs[1]);
	assert(tbv_ibdev_find_kept_locked(&state, &nhi[1], 0, "usb4_rdma5_1") ==
	       &devs[0]);
	assert(tbv_ibdev_find_kept_locked(&state, &nhi[1], 0, "usb4_rdma5_2") ==
	       &devs[0]);
	mutex_unlock(&state.rail_register_lock);
}

static void test_unbound_paths(void)
{
	struct tbv_path *paths[TBV_NATIVE_MAX_DATA_PATHS];

	/* Unbound with no host known: nothing at all. */
	setup();
	qp.rail = NULL;
	qp.last_host_known = false;
	rails[0].path.busy = rails[1].path.busy = true;
	mutex_lock(&state.lock);
	assert(!tbv_collect_qp_paths_locked(&qp, NULL, U32_MAX, true));
	assert(!tbv_collect_native_data_paths_for_qp_locked(&qp, paths, 8));
	assert(!tbv_select_native_data_path_for_qp_locked(&qp));
	assert(!tbv_select_native_control_path_for_qp_locked(&qp, NULL));
	assert(!tbv_qp_waits_for_link_locked(&qp));
	mutex_unlock(&state.lock);

	/* Unbound with host B known: both links to it, not other hosts'. */
	setup();
	qp.rail = NULL;
	qp.last_host_known = true;
	memset(qp.last_host, 0xb, 16);
	add_peer(2, 0, 0xc);
	rails[2].ibdev = &devs[0];
	mutex_lock(&state.lock);
	assert(tbv_collect_native_data_paths_for_qp_locked(&qp, paths, 8) == 2);
	assert(paths[0] != &rails[2].path && paths[1] != &rails[2].path);
	mutex_unlock(&state.lock);
	tbv_rail_put(paths[0]->rail);
	tbv_rail_put(paths[1]->rail);

	/* Bound: its own link first, then the host's others, as before. */
	setup();
	mutex_lock(&state.lock);
	assert(tbv_collect_native_data_paths_for_qp_locked(&qp, paths, 8) == 2 &&
	       paths[0] == &rails[1].path && paths[1] == &rails[0].path);
	mutex_unlock(&state.lock);
	tbv_rail_put(&rails[0]);
	tbv_rail_put(&rails[1]);
}

int main(void)
{
	test_keep();
	test_qp_moves();
	test_qp_waits();
	test_qp_fails();
	test_qp_today();
	test_adopt();
	test_unbound_paths();
	puts("device keep: PASS (a device whose link goes away is kept while its NHI is; its QPs move to another link to their host, or wait unbound and bind to a link that comes back; routed, DMA-BUF, ERR and loop QPs fail; a link back on the NHI and lane takes the kept device; an unbound QP's frames take its host's links)");
	return 0;
}
'''
run_c('device-keep', shim + lost_enum + '\n' + body + test)
